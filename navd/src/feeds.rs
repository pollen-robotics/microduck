//! The two inputs: `robot.state` from `robotd`, and the floor from `mediad`.
//!
//! Each is a plain thread holding one subscription and reconnecting when it drops — `mapd`'s
//! feeds, for `mapd`'s reason: a daemon restarting under us is ordinary (an update restarts every
//! one), and navigation must pick up without anyone restarting `navd`. The floor is held only
//! while navigation is on: `media.floorSubscribe` runs the model on the camera, and `off` means
//! nothing here costs the NPU anything. Its connection handling mirrors `robotd`'s `media.detect`
//! client (`robotd/src/follow.rs`).

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use duck_ipc_proto as proto;

use crate::navigator::Sample;
use crate::shared::{Hub, Robot};

const RECONNECT: Duration = Duration::from_secs(2);

/// How often a floor read wakes with nothing arriving, to notice navigation switched off.
const WAKE: Duration = Duration::from_millis(300);

/// The state stream's rate: a look is paired with the nearest sample, 20 ms away at worst, and
/// parsing fifty states a second for nothing is a cost on an A55.
const STATE_HZ: u32 = 25;

/// Read `robot.state` into the history and the latest, forever.
pub fn spawn_robot(socket: PathBuf, hub: Arc<Hub>) {
    std::thread::Builder::new()
        .name("feed-robotd".to_owned())
        .spawn(move || {
            let mut said = None::<String>;
            loop {
                let why = format!("robotd: {}", robot(&socket, &hub));
                if hub.lock().shutdown {
                    return;
                }
                if said.as_deref() != Some(&why) {
                    tracing::warn!(why = %why, socket = %socket.display(), "no robot state; retrying");
                    said = Some(why.clone());
                }
                hub.lock().robot_down = Some(why);
                std::thread::sleep(RECONNECT);
            }
        })
        .expect("spawn the state feed");
}

fn robot(socket: &PathBuf, hub: &Hub) -> String {
    let stream = match UnixStream::connect(socket) {
        Ok(s) => s,
        Err(e) => return format!("cannot connect: {e}"),
    };
    let mut writer = match stream.try_clone() {
        Ok(w) => w,
        Err(e) => return format!("clone: {e}"),
    };
    let call = proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(STATE_HZ) });
    let Ok(mut line) = serde_json::to_vec(&proto::Request::call(proto::Id::Number(1), &call))
    else {
        return "encode".to_owned();
    };
    line.push(b'\n');
    if let Err(e) = writer.write_all(&line) {
        return format!("subscribe: {e}");
    }
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    let mut flowing = false;
    loop {
        raw.clear();
        match reader.read_line(&mut raw) {
            Err(e) => return format!("read: {e}"),
            Ok(0) => return "closed the state stream".to_owned(),
            Ok(_) => {}
        }
        let Ok(msg) = serde_json::from_str::<proto::Request>(&raw) else {
            if let Ok(r) = serde_json::from_str::<proto::Response>(&raw)
                && let Some(e) = r.error
            {
                return format!("refused the subscription: {}", e.message);
            }
            continue;
        };
        let Some(state) = msg.as_state() else {
            continue;
        };
        if state.t_ns == 0 {
            // A `robotd` predating v24's capture clock: nothing can be paired with a look.
            hub.lock().robot_down = Some(
                "robotd's state carries no capture clock (predates API v24) — update the robot"
                    .to_owned(),
            );
            continue;
        }
        if !flowing {
            flowing = true;
            tracing::info!("robot state flowing");
        }
        let mut s = hub.lock();
        s.history.push(Sample::of(&state));
        s.robot = Some(Robot::of(&state));
        s.robot_down = None;
    }
}

/// Hold a floor subscription while navigation is on, forever.
pub fn spawn_floor(socket: PathBuf, hz: Option<f64>, hub: Arc<Hub>) {
    std::thread::Builder::new()
        .name("feed-mediad".to_owned())
        .spawn(move || {
            let mut said = None::<String>;
            loop {
                let (on, shutdown) = {
                    let s = hub.lock();
                    (s.mode != proto::NavMode::Off, s.shutdown)
                };
                if shutdown {
                    return;
                }
                if !on {
                    std::thread::sleep(WAKE);
                    continue;
                }
                let why = floor(&socket, hz, &hub);
                let mut s = hub.lock();
                if s.shutdown {
                    return;
                }
                if s.mode == proto::NavMode::Off {
                    s.floor_down = None;
                    s.floor = None;
                    tracing::info!("floor subscription closed: navigation is off");
                    said = None;
                    continue;
                }
                if said.as_deref() != Some(&why) {
                    tracing::warn!(why = %why, socket = %socket.display(), "no floor looks; retrying");
                    said = Some(why.clone());
                }
                s.floor_down = Some(why);
                drop(s);
                std::thread::sleep(RECONNECT);
            }
        })
        .expect("spawn the floor feed");
}

/// One subscription, from the request to whatever ended it — returned as the line to show.
fn floor(socket: &PathBuf, hz: Option<f64>, hub: &Hub) -> String {
    let stream = match UnixStream::connect(socket) {
        Ok(s) => s,
        Err(e) => return format!("mediad is not answering on {}: {e}", socket.display()),
    };
    if let Err(e) = stream.set_read_timeout(Some(WAKE)) {
        return format!("socket: {e}");
    }
    let mut writer = match stream.try_clone() {
        Ok(w) => w,
        Err(e) => return format!("socket: {e}"),
    };
    // Not a `Call`: `media.floorSubscribe` is local-only, like `media.detect`.
    let request = proto::Request {
        jsonrpc: proto::JSONRPC_VERSION.to_owned(),
        id: Some(proto::Id::Number(1)),
        method: proto::method::MEDIA_FLOOR_SUBSCRIBE.to_owned(),
        params: serde_json::to_value(proto::FloorSubscribeParams { hz }).ok(),
    };
    let Ok(mut line) = serde_json::to_vec(&request) else {
        return "encode".to_owned();
    };
    line.push(b'\n');
    if let Err(e) = writer.write_all(&line) {
        return format!("subscribe: {e}");
    }
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    let mut answered = false;
    loop {
        if hub.lock().mode == proto::NavMode::Off {
            return "off".to_owned();
        }
        raw.clear();
        match reader.read_line(&mut raw) {
            Ok(0) => return "mediad closed the floor subscription".to_owned(),
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return format!("read: {e}"),
        }
        // The answer: the first line with an id. A look can beat it.
        if !answered
            && let Ok(response) = serde_json::from_str::<proto::Response>(&raw)
            && response.id.is_some()
        {
            answered = true;
            if let Some(error) = response.error {
                // An older mediad does not know the method: the install consequence to name.
                return if error.code == proto::code::METHOD_NOT_FOUND {
                    "this mediad has no media.floorSubscribe — update the robot".to_owned()
                } else {
                    format!("mediad refused the floor: {}", error.message)
                };
            }
            tracing::info!(?hz, "floor subscribed");
            continue;
        }
        let Ok(note) = serde_json::from_str::<proto::Request>(&raw) else {
            continue;
        };
        if note.method != proto::method::MEDIA_FLOOR_SEEN {
            continue;
        }
        let Some(Ok(seen)) = note.params.map(serde_json::from_value::<proto::FloorSeen>) else {
            continue;
        };
        let mut s = hub.lock();
        s.floor_arrived(seen);
        hub.wake.notify_all();
    }
}
