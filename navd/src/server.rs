//! `nav.*` on [`proto::socket::NAV`].
//!
//! A connection may ask any number of questions, one at a time, until it asks for
//! [`proto::Call::NavStream`] — then it becomes a stream of [`proto::method::NAV_STATE`]
//! notifications and reads nothing more, like every other subscription in this system (`mapd`'s
//! shape exactly).

use std::io::ErrorKind;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use duck_ipc_proto as proto;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::UnixStream;

use crate::navigator::Core;
use crate::shared::Hub;

/// How often a stream subscriber hears the status: a few times a second, about the look rate.
const STREAM_PERIOD: Duration = Duration::from_millis(250);

#[derive(Clone)]
pub struct Ctx {
    pub hub: Arc<Hub>,
    /// The navigator, while navigation is on.
    pub core: Arc<Mutex<Option<Core>>>,
}

impl Ctx {
    pub fn status(&self) -> proto::NavStatusResult {
        self.hub.lock().status()
    }

    fn grid(&self) -> proto::NavGridResult {
        let core = self.core.lock().unwrap_or_else(|p| p.into_inner());
        core.as_ref().map(Core::grid).unwrap_or_default()
    }

    pub fn set_mode(&self, mode: proto::NavMode) {
        let mut s = self.hub.lock();
        if s.mode != mode {
            tracing::warn!(from = ?s.mode, to = ?mode, "nav.mode");
            s.mode = mode;
        }
        drop(s);
        self.hub.wake.notify_all();
    }

    /// A goal switches navigation to going there, unless it is off: a goal is not a reason to
    /// start moving a duck nobody switched on.
    fn set_goal(&self, goal: Option<[f64; 2]>) {
        let mut s = self.hub.lock();
        tracing::warn!(?goal, "nav.goal");
        s.goal = goal;
        if goal.is_some() && s.mode != proto::NavMode::Off {
            s.mode = proto::NavMode::Goto;
        }
        drop(s);
        self.hub.wake.notify_all();
    }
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
                ctx.set_goal(p.goal);
                proto::Response::ok(id, &ctx.status())
            }
            Ok(proto::Call::NavMode(p)) => {
                ctx.set_mode(p.mode);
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

    /// The socket end to end, minus robotd and mediad: switched on it waits for the floor and
    /// says so; a goal switches it to goto; a stream answers with the status and then pushes
    /// `nav.state`; switched off it says nothing is wrong, because nothing is asked of it.
    #[tokio::test]
    async fn the_switches_and_the_stream_over_the_socket() {
        let dir = std::env::temp_dir().join(format!("navd-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let socket = dir.join("nav.sock");
        let _ = std::fs::remove_file(&socket);
        let ctx = Ctx {
            hub: Arc::new(Hub::default()),
            core: Arc::new(Mutex::new(None)),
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
        assert_eq!(status.mode, proto::NavMode::Watch);
        ctx.hub.lock().floor_down = Some("mediad is not answering".to_owned());
        let status: proto::NavStatusResult = call(&mut c, &proto::Call::NavStatus)
            .await
            .result_as()
            .unwrap();
        assert!(status.why.unwrap().contains("mediad"));

        let status: proto::NavStatusResult = call(&mut c, &goal).await.result_as().unwrap();
        assert_eq!(status.mode, proto::NavMode::Goto, "on, a goal is a goto");

        let grid: proto::NavGridResult = call(&mut c, &proto::Call::NavGrid)
            .await
            .result_as()
            .unwrap();
        assert_eq!(
            grid.width, 0,
            "no navigator yet: an empty grid, not an error"
        );

        let ack: proto::NavStatusResult = call(&mut c, &proto::Call::NavStream)
            .await
            .result_as()
            .unwrap();
        assert_eq!(ack.mode, proto::NavMode::Goto);
        let mut raw = String::new();
        c.read_line(&mut raw).await.unwrap();
        let note: proto::Request = serde_json::from_str(&raw).unwrap();
        assert_eq!(note.method, proto::method::NAV_STATE);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
