//! `nav.*` on [`proto::socket::NAV`], answered from Navette's runtime ([`Session`]).
//!
//! A connection may ask any number of questions, one at a time, until it asks for
//! [`proto::Call::NavStream`] — then it becomes a stream of [`proto::method::NAV_STATE`]
//! notifications and reads nothing more, like every other subscription in this system (`mapd`'s
//! shape exactly).

use std::io::ErrorKind;
use std::sync::Arc;
use std::time::Duration;

use duck_ipc_proto as proto;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::UnixStream;

use crate::session::{Session, mode_of};

/// How often a stream subscriber hears the status: a few times a second, about the look rate.
const STREAM_PERIOD: Duration = Duration::from_millis(250);

#[derive(Clone)]
pub struct Ctx {
    pub session: Arc<Session>,
}

fn pose(p: [f64; 3]) -> proto::NavPose {
    proto::NavPose {
        x: p[0],
        y: p[1],
        yaw: p[2],
    }
}

impl Ctx {
    pub fn status(&self) -> proto::NavStatusResult {
        status(&self.session)
    }

    fn grid(&self) -> proto::NavGridResult {
        grid(&self.session)
    }

    async fn blocking<T: Send + 'static>(
        &self,
        f: impl FnOnce(&Session) -> T + Send + 'static,
    ) -> T {
        let s = self.session.clone();
        tokio::task::spawn_blocking(move || f(&s))
            .await
            .expect("a nav.* switch panicked")
    }
}

/// `nav.status` from the runtime's status page snapshot (navette_runtime::runtime::StatusReply).
pub fn status(session: &Session) -> proto::NavStatusResult {
    let now = navd_now_ns();
    let Some(h) = session.handle() else {
        return proto::NavStatusResult {
            t_ns: now,
            mode: session.mode(),
            state: if session.opening() { "opening" } else { "off" }.to_owned(),
            goal: session.goal(),
            why: session.why(),
            ..Default::default()
        };
    };
    let s = h.snapshot();
    let view = h.view();
    let (c, r) = (&s.ctrl, &s.run);
    let scan = r
        .scan
        .as_ref()
        .map(|sc| {
            (0..sc.seen.len())
                .map(|k| {
                    let (o, f) = (sc.obstacle[k], sc.floor[k]);
                    let free = if !sc.seen[k] || o.is_nan() || f.is_nan() {
                        f64::NAN
                    } else {
                        o.min(f)
                    };
                    if free.is_finite() { free as f32 } else { -1.0 }
                })
                .collect()
        })
        .unwrap_or_default();
    // Most telling first: why the run stopped, then why it cannot drive, then a notice.
    let why = [
        c.reason.clone(),
        c.base.as_ref().map(|b| b.fault.clone()).unwrap_or_default(),
        session.why().unwrap_or_default(),
        c.notice.clone(),
    ]
    .into_iter()
    .find(|w| !w.is_empty());
    proto::NavStatusResult {
        t_ns: now,
        mode: mode_of(&s),
        state: r.nav_state.to_lowercase(),
        pose: r.pose.map(pose),
        command: [c.v, c.w],
        request: [r.v_req, r.w_req],
        goal: session.goal().or(r.goal.map(|g| [g[0], g[1]])),
        goal_state: r.goal_state.clone(),
        finished: view.as_ref().is_some_and(|v| v.out.finished),
        blind_stop: view.as_ref().is_some_and(|v| v.out.blind_stop),
        scan,
        scan_from: r.pose.map(pose),
        floor_age_ms: session.floor_age_ms(),
        floor_hz: r.hz,
        why,
    }
}

fn navd_now_ns() -> u64 {
    (navette_runtime::clock::monotonic() * 1e9) as u64
}

/// `nav.grid` from the runtime's last preview view: `?` unknown, `.` free, `#` occupied, rows from
/// the lowest y.
pub fn grid(session: &Session) -> proto::NavGridResult {
    let Some(h) = session.handle() else {
        return proto::NavGridResult::default();
    };
    let s = h.snapshot();
    let mut out = proto::NavGridResult {
        frontier: s.run.frontier.clone(),
        path: s.run.path.clone().unwrap_or_default(),
        goal: session.goal(),
        pose: s.run.pose.map(pose),
        ..Default::default()
    };
    let Some(view) = h.view() else {
        return out;
    };
    let Some(g) = view.grid.as_ref() else {
        return out;
    };
    let n = g.n;
    // The view's cell (i, j) covers x0 + i res, y0 + j res, at [i * n + j]; the wire's rows are y.
    let mut cells = String::with_capacity(n * n);
    for j in 0..n {
        for i in 0..n {
            let k = i * n + j;
            cells.push(if g.obstacle[k] {
                '#'
            } else if g.free[k] {
                '.'
            } else {
                '?'
            });
        }
    }
    out.res_m = g.res;
    out.origin = [g.x0, g.y0];
    out.width = n as u32;
    out.height = n as u32;
    out.cells = cells;
    out
}

pub async fn connection(stream: UnixStream, ctx: Ctx) -> std::io::Result<()> {
    let (read, mut write) = stream.into_split();
    let mut reader = BufReader::new(read);
    let mut line = String::new();
    loop {
        line.clear();
        if reader.read_line(&mut line).await? == 0 {
            return Ok(());
        }
        let request: proto::Request = match serde_json::from_str(line.trim()) {
            Ok(r) => r,
            Err(e) => {
                let r = proto::Response::err(
                    None,
                    proto::Error::new(proto::code::PARSE_ERROR, e.to_string()),
                );
                write_line(&mut write, &r).await?;
                continue;
            }
        };
        let id = request.id.clone();
        let response = match request.as_call() {
            Ok(proto::Call::NavStatus) => proto::Response::ok(id, &ctx.status()),
            Ok(proto::Call::NavGrid) => {
                let ctx = ctx.clone();
                // A 24 m map is a quarter of a million cells to walk: off the async thread.
                match tokio::task::spawn_blocking(move || ctx.grid()).await {
                    Ok(grid) => proto::Response::ok(id, &grid),
                    Err(e) => proto::Response::err(
                        id,
                        proto::Error::new(proto::code::INTERNAL_ERROR, e.to_string()),
                    ),
                }
            }
            Ok(proto::Call::NavGoal(p)) => {
                // Refused switches are said in the status's `why`, as everything else that
                // stops navigation is.
                let _ = ctx.blocking(move |s| s.set_goal(p.goal)).await;
                proto::Response::ok(id, &ctx.status())
            }
            Ok(proto::Call::NavMode(p)) => {
                let _ = ctx.blocking(move |s| s.set_mode(p.mode)).await;
                proto::Response::ok(id, &ctx.status())
            }
            Ok(proto::Call::NavStream) => {
                write_line(&mut write, &proto::Response::ok(id, &ctx.status())).await?;
                let mut sink = tokio::io::sink();
                return tokio::select! {
                    r = stream_states(&mut write, &ctx) => r,
                    r = tokio::io::copy(&mut reader, &mut sink) => r.map(|_| ()),
                };
            }
            // A method this build does not know at all is the version skew CLAUDE.md allows a
            // refusal for: a genuinely missing route.
            Err(e) => proto::Response::err(id, e),
            Ok(_) => proto::Response::err(
                id,
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "navd serves nav.* and nothing else",
                ),
            ),
        };
        write_line(&mut write, &response).await?;
    }
}

async fn stream_states(
    write: &mut tokio::net::unix::OwnedWriteHalf,
    ctx: &Ctx,
) -> std::io::Result<()> {
    let mut tick = tokio::time::interval(STREAM_PERIOD);
    loop {
        tick.tick().await;
        let note = proto::Request {
            jsonrpc: proto::JSONRPC_VERSION.to_owned(),
            id: None,
            method: proto::method::NAV_STATE.to_owned(),
            params: serde_json::to_value(ctx.status()).ok(),
        };
        match write_line(write, &note).await {
            Err(e) if e.kind() == ErrorKind::BrokenPipe => return Ok(()),
            other => other?,
        }
    }
}

async fn write_line(
    write: &mut tokio::net::unix::OwnedWriteHalf,
    message: &impl serde::Serialize,
) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(message)?;
    line.push(b'\n');
    write.write_all(&line).await
}

#[cfg(test)]
mod tests {
    use super::*;

    async fn call(stream: &mut BufReader<UnixStream>, c: &proto::Call) -> proto::Response {
        let line = serde_json::to_string(&proto::Request::call(proto::Id::Number(7), c)).unwrap();
        stream
            .get_mut()
            .write_all(format!("{line}\n").as_bytes())
            .await
            .unwrap();
        let mut back = String::new();
        stream.read_line(&mut back).await.unwrap();
        serde_json::from_str(&back).unwrap()
    }

    /// The socket end to end without robotd or mediad: off says nothing is wrong; a goal while off
    /// is remembered and switches nothing on; switching on without robotd says why and stays off;
    /// a stream answers with the status and then pushes `nav.state`.
    #[tokio::test]
    async fn the_switches_and_the_stream_over_the_socket() {
        let dir = std::env::temp_dir().join(format!("navd-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let socket = dir.join("nav.sock");
        let _ = std::fs::remove_file(&socket);
        let (cfg, duck, _) = crate::config::build(
            &robotd_params::NavParams::default(),
            &dir.join("no-robotd.sock"),
            &dir.join("no-mediad.sock"),
        )
        .unwrap();
        let ctx = Ctx {
            session: Session::with_open_timeout(
                cfg,
                duck,
                dir.join("runs"),
                Duration::from_millis(300),
            ),
        };
        let listener = tokio::net::UnixListener::bind(&socket).unwrap();
        let serving = ctx.clone();
        tokio::spawn(async move {
            loop {
                let (s, _) = listener.accept().await.unwrap();
                tokio::spawn(connection(s, serving.clone()));
            }
        });
        let mut c = BufReader::new(UnixStream::connect(&socket).await.unwrap());

        let status: proto::NavStatusResult = call(&mut c, &proto::Call::NavStatus)
            .await
            .result_as()
            .unwrap();
        assert_eq!(status.mode, proto::NavMode::Off);
        assert_eq!(status.why, None);

        let goal = proto::Call::NavGoal(proto::NavGoalParams {
            goal: Some([1.0, 0.0]),
        });
        let status: proto::NavStatusResult = call(&mut c, &goal).await.result_as().unwrap();
        assert_eq!(
            status.mode,
            proto::NavMode::Off,
            "a goal does not switch it on"
        );
        assert_eq!(status.goal, Some([1.0, 0.0]));

        let on = proto::Call::NavMode(proto::NavModeParams {
            mode: proto::NavMode::Watch,
        });
        let status: proto::NavStatusResult = call(&mut c, &on).await.result_as().unwrap();
        assert_eq!(status.mode, proto::NavMode::Off, "no robotd: not on");
        assert!(
            status.why.unwrap().contains("robot.state"),
            "and it says why"
        );

        let grid: proto::NavGridResult = call(&mut c, &proto::Call::NavGrid)
            .await
            .result_as()
            .unwrap();
        assert_eq!(grid.width, 0, "no runtime: an empty grid, not an error");

        let ack: proto::NavStatusResult = call(&mut c, &proto::Call::NavStream)
            .await
            .result_as()
            .unwrap();
        assert_eq!(ack.mode, proto::NavMode::Off);
        let mut raw = String::new();
        c.read_line(&mut raw).await.unwrap();
        let note: proto::Request = serde_json::from_str(&raw).unwrap();
        assert_eq!(note.method, proto::method::NAV_STATE);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
