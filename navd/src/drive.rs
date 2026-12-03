//! The legs: the navigator's command to `robotd` as an ordinary `robot.move`, at `[nav] cmd_hz`,
//! or nothing.
//!
//! **Arbitration is `robotd`'s, not a new one here.** The twist slot is last-writer-wins and
//! expires with the deadman (`architecture.md` §6); `robot.state.movement.source` says whose it
//! is. `navd` names itself (`hello` with `client: "navd"`) and, like `autod` does for the pad,
//! stands aside whenever someone else is driving: a live twist from another source holds it off
//! for [`GRACE`] after the last one. It never drives while the duck on its own is on — `autod`'s
//! brain owns the legs then — and never stands the robot up: a policy that is not walking is
//! somebody's choice. Each of these is a `why` on `nav.status`, not a silent stall.
//!
//! **Stopping is one zero twist.** When it stops driving — the mode left, the look gone stale, the
//! robot taken by someone else — it sends a single `robot.move` of zeros if it was the one
//! driving, then nothing: sending zeros at rate would fight the pad that just took over.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use robotd_params::NavParams;

use crate::shared::{Hub, Robot, Want, now_ns};

/// The name `navd` drives under: what `robot.state.movement.source` says while it does.
pub const CLIENT: &str = "navd";

/// Someone else's twist holds `navd` off this long after their last one: a pad heartbeats every
/// 100 ms while held, and this rides over a radio hiccup. `autod`'s `PAD_GRACE`.
const GRACE: Duration = Duration::from_secs(1);

/// A `robot.state` older than this is a `robotd` that is not answering.
const ROBOT_STALE: Duration = Duration::from_secs(1);

const RECONNECT: Duration = Duration::from_secs(2);

/// What to do this tick.
#[derive(Debug, Clone, PartialEq)]
pub enum Decision {
    Drive {
        v: f64,
        w: f64,
    },
    /// Send nothing (after one stop, if driving). `Some` says why, for `nav.status`.
    Hold(Option<String>),
    /// Someone else has the legs: send nothing at all, not even a stop — their twist is already in
    /// the slot, and a zero from here would interrupt it.
    Yield(String),
}

/// The policies that walk: the legs are the gait's to move. Anything else (`held`, a skill, `sit`)
/// is somebody else's state of the robot.
fn walking(policy: &str) -> bool {
    matches!(policy, "walk" | "stand")
}

/// Scale `(v, w)` together under the caps: keeping `w / v` keeps the arc the navigator chose.
pub fn cap(v: f64, w: f64, v_max: f64, w_max: f64) -> (f64, f64) {
    let mut k = 1.0f64;
    if v != 0.0 {
        k = k.min(v_max / v.abs());
    }
    if w != 0.0 {
        k = k.min(w_max / w.abs());
    }
    (v * k, w * k)
}

/// The tick's decision. `yield_until` carries the grace across ticks.
pub fn decide(
    mode: proto::NavMode,
    want: Option<Want>,
    robot: Option<&Robot>,
    now: Instant,
    now_ns: u64,
    yield_until: &mut Option<Instant>,
    p: &NavParams,
) -> Decision {
    if !matches!(mode, proto::NavMode::Explore | proto::NavMode::Goto) {
        return Decision::Hold(None);
    }
    let Some(robot) = robot.filter(|r| now.duration_since(r.at) < ROBOT_STALE) else {
        return Decision::Hold(Some("no robot.state from robotd".to_owned()));
    };
    if robot.autonomous {
        return Decision::Yield(
            "the duck on its own is on — autod drives the legs, navd does not fight it \
             (robotctl autonomous off)"
                .to_owned(),
        );
    }
    if robot.source.as_deref().is_some_and(|s| s != CLIENT) && !robot.deadman {
        *yield_until = Some(now + GRACE);
    }
    if yield_until.is_some_and(|until| now < until) {
        let who = robot
            .source
            .as_deref()
            .filter(|s| *s != CLIENT)
            .unwrap_or("someone else");
        // A connected pad heartbeats a zero twist every 100 ms even at rest, and that is a pad
        // holding the legs as far as the slot can say: navd waits for the deadman to free it, as
        // `autod` waits for the pad, rather than interleaving its twists with the pad's zeros.
        return Decision::Yield(format!(
            "{who} holds the legs (a connected pad does even at rest) — navd stands aside until \
             its twist expires"
        ));
    }
    if robot.fallen {
        return Decision::Hold(Some("the robot is down".to_owned()));
    }
    if !walking(&robot.policy) {
        return Decision::Hold(Some(format!(
            "the robot is not walking (policy {}) — navd does not stand it up",
            robot.policy
        )));
    }
    let Some(want) = want else {
        // The navigator's own reason, if any, is already on the status.
        return Decision::Hold(None);
    };
    let age_s = now_ns.saturating_sub(want.t_ns) as f64 * 1e-9;
    if age_s > p.stale_s {
        return Decision::Hold(Some(format!(
            "the newest floor look is {:.0} ms old (more than [nav] stale_s) — stopped",
            age_s * 1e3
        )));
    }
    let (v, w) = cap(want.v, want.w, p.v_max, p.w_max);
    Decision::Drive { v, w }
}

/// The drive thread: decide every tick, send what was decided, reconnect to `robotd` while it is
/// away. Returns at shutdown, after the stop.
pub fn run(hub: Arc<Hub>, params: NavParams, socket: PathBuf) {
    let period = Duration::from_secs_f64(1.0 / params.cmd_hz);
    let mut said: Option<String> = None;
    loop {
        let why = match connect(&socket) {
            Ok(stream) => match drive(&hub, &params, stream, period) {
                Ok(()) => return,
                Err(e) => format!("robotd: {e}"),
            },
            Err(e) => format!("cannot reach robotd: {e}"),
        };
        {
            let mut s = hub.lock();
            s.sent = [0.0; 2];
            if s.shutdown {
                return;
            }
        }
        if said.as_deref() != Some(&why) {
            tracing::warn!(why = %why, socket = %socket.display(), "no command connection; retrying");
            said = Some(why);
        }
        std::thread::sleep(RECONNECT);
    }
}

/// Connect and say who this is, so `movement.source` names `navd` while it drives. An older
/// `robotd` is logged and driven all the same.
fn connect(socket: &PathBuf) -> std::io::Result<UnixStream> {
    let mut stream = UnixStream::connect(socket)?;
    stream.set_read_timeout(Some(Duration::from_secs(2)))?;
    let hello = proto::Call::Hello(proto::HelloParams {
        api_version: proto::API_VERSION,
        client: Some(CLIENT.to_owned()),
    });
    let mut line = serde_json::to_vec(&proto::Request::call(proto::Id::Number(1), &hello))?;
    line.push(b'\n');
    stream.write_all(&line)?;
    let mut answer = String::new();
    BufReader::new(stream.try_clone()?).read_line(&mut answer)?;
    let api = serde_json::from_str::<proto::Response>(&answer)
        .ok()
        .and_then(|r| r.result_as::<proto::HelloResult>().ok())
        .map_or(0, |h| h.api_version);
    if api < 60 {
        tracing::warn!(
            api,
            "robotd predates v60 — it cannot say who is driving, so navd cannot see the pad take \
             over; updating moves every daemon together"
        );
    } else if api != proto::API_VERSION {
        tracing::info!(
            robotd = api,
            navd = proto::API_VERSION,
            "API versions differ"
        );
    }
    // Notifications only from here on: nothing is read, so nothing may block on a reply.
    stream.set_read_timeout(None)?;
    Ok(stream)
}

fn send(stream: &mut UnixStream, v: f64, w: f64) -> std::io::Result<()> {
    let call = proto::Call::RobotMove(proto::MoveParams {
        vx: v,
        vy: 0.0,
        vyaw: w,
    });
    let mut line = serde_json::to_vec(&proto::Request::notify(&call))?;
    line.push(b'\n');
    stream.write_all(&line)
}

fn drive(
    hub: &Hub,
    params: &NavParams,
    mut stream: UnixStream,
    period: Duration,
) -> std::io::Result<()> {
    let mut driving = false;
    let mut yield_until = None;
    let mut said: Option<Decision> = None;
    // `robotd` answers nothing to a notification, but the hello's reply path stays open: drain it
    // so a refusal never fills the socket buffer.
    let mut drain = stream.try_clone()?;
    std::thread::spawn(move || {
        let mut sink = [0u8; 1024];
        while matches!(std::io::Read::read(&mut drain, &mut sink), Ok(n) if n > 0) {}
    });
    loop {
        let tick = Instant::now();
        let (mode, want, robot, shutdown) = {
            let s = hub.lock();
            (s.mode, s.step.want, s.robot.clone(), s.shutdown)
        };
        if shutdown {
            if driving {
                tracing::info!("stopping on the way out");
                send(&mut stream, 0.0, 0.0)?;
            }
            return Ok(());
        }
        let decision = decide(
            mode,
            want,
            robot.as_ref(),
            tick,
            now_ns(),
            &mut yield_until,
            params,
        );
        match &decision {
            Decision::Drive { v, w } => {
                send(&mut stream, *v, *w)?;
                driving = true;
            }
            Decision::Hold(_) => {
                if driving {
                    send(&mut stream, 0.0, 0.0)?;
                    driving = false;
                }
            }
            Decision::Yield(_) => driving = false,
        }
        {
            let mut s = hub.lock();
            (s.sent, s.drive_why) = match &decision {
                Decision::Drive { v, w } => ([*v, *w], None),
                Decision::Hold(why) => ([0.0; 2], why.clone()),
                Decision::Yield(why) => ([0.0; 2], Some(why.clone())),
            };
        }
        // Log transitions between driving and each reason for not, not every tick.
        let kind = |d: &Decision| match d {
            Decision::Drive { .. } => Decision::Drive { v: 0.0, w: 0.0 },
            other => other.clone(),
        };
        if said.as_ref().map(kind) != Some(kind(&decision)) {
            match &decision {
                Decision::Drive { .. } => tracing::info!("driving the legs"),
                Decision::Hold(Some(why)) | Decision::Yield(why) => {
                    tracing::warn!(why = %why, "not driving")
                }
                Decision::Hold(None) => tracing::info!(?mode, "not driving"),
            }
            said = Some(decision);
        }
        if let Some(rest) = period.checked_sub(tick.elapsed()) {
            std::thread::sleep(rest);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn robot() -> Robot {
        Robot {
            at: Instant::now(),
            autonomous: false,
            source: None,
            deadman: false,
            policy: "walk".to_owned(),
            fallen: false,
            started_s: 1,
        }
    }

    fn want(t_ns: u64) -> Option<Want> {
        Some(Want {
            v: 0.3,
            w: 0.2,
            t_ns,
        })
    }

    fn run(mode: proto::NavMode, r: &Robot, yielded: &mut Option<Instant>) -> Decision {
        decide(
            mode,
            want(1_000_000_000),
            Some(r),
            Instant::now(),
            1_100_000_000,
            yielded,
            &NavParams::default(),
        )
    }

    /// Exploring with a fresh look and nobody else on the legs, it drives — capped, on the same
    /// arc; watching, it never does.
    #[test]
    fn it_drives_only_when_asked_to_and_capped() {
        let p = NavParams::default();
        let d = run(proto::NavMode::Explore, &robot(), &mut None);
        let Decision::Drive { v, w } = d else {
            panic!("{d:?}")
        };
        assert!((v - p.v_max).abs() < 1e-12, "{v}");
        assert!((w / v - 0.2 / 0.3).abs() < 1e-9, "the arc is kept");
        assert_eq!(
            run(proto::NavMode::Watch, &robot(), &mut None),
            Decision::Hold(None)
        );
    }

    /// The duck on its own is autod's, and navd yields without so much as a stop; a live pad holds
    /// navd off, and keeps holding it for the
    /// grace after the deadman says the pad let go; its own name in the slot is not someone else.
    #[test]
    fn it_stands_aside_for_autod_and_the_pad() {
        let mut r = robot();
        r.autonomous = true;
        let Decision::Yield(why) = run(proto::NavMode::Explore, &r, &mut None) else {
            panic!()
        };
        assert!(why.contains("autod"), "{why}");

        let mut yielded = None;
        let mut r = robot();
        r.source = Some("padd".to_owned());
        let Decision::Yield(why) = run(proto::NavMode::Goto, &r, &mut yielded) else {
            panic!()
        };
        assert!(why.contains("padd"), "{why}");
        r.deadman = true;
        assert!(
            matches!(
                run(proto::NavMode::Goto, &r, &mut yielded),
                Decision::Yield(_)
            ),
            "still within the grace"
        );
        yielded = Some(Instant::now() - Duration::from_millis(1));
        assert!(matches!(
            run(proto::NavMode::Goto, &r, &mut yielded),
            Decision::Drive { .. }
        ));

        let mut r = robot();
        r.source = Some(CLIENT.to_owned());
        assert!(matches!(
            run(proto::NavMode::Explore, &r, &mut None),
            Decision::Drive { .. }
        ));
    }

    /// A stale look, a robot not walking, a robot down, no state at all: each holds with its reason.
    #[test]
    fn it_holds_with_a_reason() {
        let p = NavParams::default();
        let stale = decide(
            proto::NavMode::Explore,
            want(1_000_000_000),
            Some(&robot()),
            Instant::now(),
            1_000_000_000 + 2_000_000_000,
            &mut None,
            &p,
        );
        assert!(
            matches!(stale, Decision::Hold(Some(ref w)) if w.contains("old")),
            "{stale:?}"
        );
        let mut r = robot();
        r.policy = "held".to_owned();
        assert!(
            matches!(run(proto::NavMode::Explore, &r, &mut None), Decision::Hold(Some(ref w)) if w.contains("not walking"))
        );
        let mut r = robot();
        r.fallen = true;
        assert!(matches!(
            run(proto::NavMode::Explore, &r, &mut None),
            Decision::Hold(Some(_))
        ));
        let none = decide(
            proto::NavMode::Explore,
            want(1),
            None,
            Instant::now(),
            2,
            &mut None,
            &p,
        );
        assert!(matches!(none, Decision::Hold(Some(_))));
    }

    #[test]
    fn cap_keeps_the_curvature() {
        assert_eq!(cap(0.1, 0.2, 0.15, 0.6), (0.1, 0.2));
        let (v, w) = cap(0.3, 1.2, 0.15, 0.6);
        assert!((v - 0.15).abs() < 1e-12 && (w - 0.6).abs() < 1e-12);
        let (v, w) = cap(0.0, -2.0, 0.15, 0.6);
        assert!(v == 0.0 && (w + 0.6).abs() < 1e-12);
    }
}
