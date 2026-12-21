//! `robotctl motion-watch` — the duck sits and turns its head to whatever moves.
//!
//! A bench test of `media.motion` alone, without the rest of `autod`: no wandering, no people,
//! no ball. It subscribes to the motion looks on `mediad`'s local socket, keeps the looks taken
//! while the head was still (a look taken on the move sees the room slide — the detector takes
//! the slide out, but a still head is the honest test), and turns the head to the biggest region.
//! The console draws the same regions over the picture, so what the duck turns to
//! and what the detector saw can be compared side by side.
//!
//! Built only from what robotd and mediad already serve, like `object-offer`.
//!
//! The head is steered with `robot.head` the whole run, never left alone: robotd's idle
//! look-around starts when nobody has steered the head for `[idle] after_s`, and a glance moves the
//! camera under a look. The gaze is solved here with [`HeadFk::look_at`], as `autod` does, because
//! `robot.look` is a request (it answers with the joints) and robotd drops it sent as a
//! notification.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use kinematics::head::HeadFk;

use crate::{Client, Failure, decode, exit, result_of};

pub struct Options {
    /// How far along the ray the aimed point is put, metres: a ray has no distance.
    pub dist_m: f64,
    /// Forwarded to `media.motion`.
    pub params: proto::MotionDetectParams,
    /// Do not sit the duck down (it watches standing).
    pub standing: bool,
}

/// Head joints, `[neck_pitch, head_pitch, head_yaw, head_roll]`, in `robot.state`'s joints.
const HEAD: std::ops::Range<usize> = 5..9;
/// A look counts only if no head joint moved more than this across it, radians.
const STILL_RAD: f64 = 0.03;
/// Camera exposure and delivery before mediad has the frame, on top of its own `took_ms`.
const CAPTURE_LAG: Duration = Duration::from_millis(40);
/// How long the head stays on a region after the last look that saw something.
const HOLD: Duration = Duration::from_millis(1500);
/// Without motion for this long, the head goes back to straight ahead.
const IDLE: Duration = Duration::from_secs(3);
/// How often the head is resent — robotd's idle look-around waits for `[idle] after_s` without one.
const RESEND: Duration = Duration::from_millis(100);
/// The head's smoothing toward a new gaze: the snap `autod` gives a motion track.
const HEAD_ALPHA: f64 = 0.35;
/// How much of the way to a new region one look takes the gaze: two looks agreeing is a turn,
/// one stray look is a glance.
const BLEND: f64 = 0.6;
/// Seconds of head history kept, enough for a look at 2 Hz.
const HISTORY: Duration = Duration::from_millis(1200);

enum Update {
    State(Box<proto::RobotState>),
    Moved(Box<proto::MotionSeen>, Instant),
    Lost(String),
}

/// `robotctl motion-watch`: until Ctrl-C.
pub fn run(robot_socket: &Path, media_socket: &Path, options: Options) -> Result<(), Failure> {
    let mut control = Client::connect_to("robotd", robot_socket)?;
    control.hello()?;
    let mode: proto::ModeResult = decode(&result_of(control.call(&proto::Call::RobotMode)?)?)?;
    if mode.autonomous {
        return Err(Failure::new(
            exit::REFUSED,
            "the duck is on its own and would fight this for the head — `robotctl autonomous off` first"
                .to_owned(),
        ));
    }

    let (tx, rx) = mpsc::channel();
    {
        let tx = tx.clone();
        let socket = robot_socket.to_path_buf();
        thread::spawn(move || read_state(&socket, &tx));
    }
    {
        let socket = media_socket.to_path_buf();
        let params = options.params.clone();
        thread::spawn(move || read_motion(&socket, &params, &tx));
    }

    // SAFETY: a handler whose whole body is one relaxed atomic store.
    unsafe {
        libc::signal(
            libc::SIGINT,
            crate::note_interrupt as *const () as libc::sighandler_t,
        );
    }

    let mut history: VecDeque<(Instant, [f64; 4])> = VecDeque::new();
    let mut policy = String::new();
    let mut pending: Vec<(Box<proto::MotionSeen>, Instant)> = Vec::new();

    // Wait for the first state.
    let deadline = Instant::now() + Duration::from_secs(2);
    while policy.is_empty() {
        if Instant::now() > deadline {
            return Err(Failure::new(
                exit::UNREACHABLE,
                "no robot.state from robotd in 2 s".to_owned(),
            ));
        }
        drain(
            &rx,
            Duration::from_millis(50),
            &mut history,
            &mut policy,
            &mut pending,
        );
        if interrupted() {
            return Ok(());
        }
    }

    let mut sat_it = false;
    if !options.standing && !seated(&policy) {
        if policy == "held" {
            return Err(Failure::new(
                exit::REFUSED,
                "the policy is not driving — press Start on the pad, then run this again"
                    .to_owned(),
            ));
        }
        sit_toggle(&mut control)?;
        sat_it = true;
        println!("sitting down…");
        let deadline = Instant::now() + Duration::from_secs(6);
        while !seated(&policy) && Instant::now() < deadline && !interrupted() {
            send_head(&mut control, proto::HeadParams::default())?;
            drain(
                &rx,
                Duration::from_millis(50),
                &mut history,
                &mut policy,
                &mut pending,
            );
        }
        if !seated(&policy) {
            println!("⚠ still not seated after 6 s (policy {policy}) — watching anyway");
        }
    }
    println!(
        "watching for motion · aiming {:.1} m out · the console draws what it sees · Ctrl-C to stop",
        options.dist_m
    );

    let fk = HeadFk::alpha();
    let mut target: Option<[f64; 3]> = None;
    let mut last_seen: Option<Instant> = None;
    let mut last_sent = Instant::now() - RESEND;
    let mut counts = Counts::default();
    let mut line = String::from("waiting for the first look…");
    let mut last_drawn = Instant::now() - Duration::from_secs(1);

    while !interrupted() {
        drain(
            &rx,
            Duration::from_millis(20),
            &mut history,
            &mut policy,
            &mut pending,
        );

        for (seen, received) in pending.drain(..) {
            counts.looks += 1;
            let Some(biggest) = seen.moved.first() else {
                line = format!(
                    "nothing      changed {:>4.1}%  slid {:+.0},{:+.0} px  {:.0} Hz {:.1} ms",
                    seen.changed * 100.0,
                    seen.shift_px[0],
                    seen.shift_px[1],
                    seen.hz,
                    seen.took_ms
                );
                continue;
            };
            counts.moved += 1;
            let lag = Duration::from_secs_f64(seen.took_ms.max(0.0) / 1000.0) + CAPTURE_LAG;
            let taken = received.checked_sub(lag).unwrap_or(received);
            let gap = Duration::from_secs_f64(1.0 / seen.hz.max(0.5));
            let Some(head) = still_head(&history, taken, gap) else {
                counts.moving += 1;
                line = format!("{} moved, head was moving — skipped", seen.moved.len());
                continue;
            };
            let point = aim(&fk, head, biggest.ray, options.dist_m);
            let blended = match target {
                Some(t) if last_seen.is_some_and(|at| at.elapsed() < HOLD) => [
                    t[0] + BLEND * (point[0] - t[0]),
                    t[1] + BLEND * (point[1] - t[1]),
                    t[2] + BLEND * (point[2] - t[2]),
                ],
                _ => point,
            };
            target = Some(blended);
            last_seen = Some(Instant::now());
            counts.aimed += 1;
            let bearing = blended[1].atan2(blended[0]).to_degrees();
            let rise = blended[2].atan2(blended[0].hypot(blended[1])).to_degrees();
            line = format!(
                "{} moved ({} cells)  → {bearing:+4.0}° {rise:+3.0}°  changed {:>4.1}%  {:.0} Hz {:.1} ms",
                seen.moved.len(),
                biggest.cells,
                seen.changed * 100.0,
                seen.hz,
                seen.took_ms
            );
        }

        if last_sent.elapsed() >= RESEND {
            last_sent = Instant::now();
            let quiet = last_seen.map_or(Duration::MAX, |at| at.elapsed());
            if let Some(t) = target.filter(|_| quiet < IDLE) {
                let [neck_pitch, head_pitch, head_yaw, head_roll] = fk.look_at(t, 0.0).joints;
                send_head(
                    &mut control,
                    proto::HeadParams {
                        neck_pitch,
                        head_pitch,
                        head_yaw,
                        head_roll,
                        alpha: Some(HEAD_ALPHA),
                    },
                )?;
            } else {
                // Straight ahead, held: the idle look-around would move the head and spoil looks.
                target = None;
                send_head(&mut control, proto::HeadParams::default())?;
            }
        }

        if last_drawn.elapsed() >= Duration::from_millis(200) {
            last_drawn = Instant::now();
            print!(
                "\r  {line:<72} looks {} moved {} aimed {} skipped {}  policy {policy:<6} ",
                counts.looks, counts.moved, counts.aimed, counts.moving
            );
            let _ = std::io::stdout().flush();
        }
    }

    println!();
    if sat_it {
        println!("standing back up…");
        // Released from the hold first, so the rise starts from straight ahead.
        let _ = control.send(&proto::Request::notify(&proto::Call::RobotHead(
            proto::HeadParams::default(),
        )));
        if let Err(e) = sit_toggle(&mut control) {
            println!(
                "⚠ could not stand up: {} — press the pad's sit button",
                e.message
            );
        }
    }
    Ok(())
}

#[derive(Default)]
struct Counts {
    looks: u64,
    moved: u64,
    aimed: u64,
    moving: u64,
}

/// Parked on the sitstand network — the same test `autod` makes.
fn seated(policy: &str) -> bool {
    matches!(policy, "sit" | "seated")
}

fn sit_toggle(control: &mut Client) -> Result<(), Failure> {
    let outcome: proto::IntentResult = decode(&result_of(control.call(
        &proto::Call::RobotDo(proto::DoParams {
            skill: "sit_toggle".to_owned(),
            command: None,
        }),
    )?)?)?;
    if outcome.accepted {
        Ok(())
    } else {
        Err(Failure::new(
            exit::REFUSED,
            outcome
                .reason
                .unwrap_or_else(|| "sit_toggle refused".to_owned()),
        ))
    }
}

/// The head at `taken`, if it held still since one look earlier.
fn still_head(
    history: &VecDeque<(Instant, [f64; 4])>,
    taken: Instant,
    gap: Duration,
) -> Option<[f64; 4]> {
    let from = taken.checked_sub(gap)?;
    // The history must reach back past the look before, or stillness is unknown.
    if history.front().is_none_or(|(t, _)| *t > from) {
        return None;
    }
    let span: Vec<[f64; 4]> = history
        .iter()
        .filter(|(t, _)| *t >= from && *t <= taken)
        .map(|(_, h)| *h)
        .collect();
    let first = *span.first()?;
    let still = span.iter().all(|h| {
        h.iter()
            .zip(first.iter())
            .all(|(a, b)| (a - b).abs() <= STILL_RAD)
    });
    still.then(|| *span.last().unwrap_or(&first))
}

fn send_head(control: &mut Client, head: proto::HeadParams) -> Result<(), Failure> {
    control.send(&proto::Request::notify(&proto::Call::RobotHead(head)))
}

/// A point `dist_m` out along the camera ray `[x, y, 1]`, in the trunk frame — what
/// [`HeadFk::look_at`] takes. No gravity levelling: the gaze is solved in the trunk frame too.
fn aim(fk: &HeadFk, head: [f64; 4], ray: [f64; 2], dist_m: f64) -> [f64; 3] {
    let cam = fk.camera_in_trunk_cv2(head);
    let v = cam.quat.rotate([ray[0], ray[1], 1.0]);
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
    [
        cam.pos[0] + dist_m * v[0] / n,
        cam.pos[1] + dist_m * v[1] / n,
        cam.pos[2] + dist_m * v[2] / n,
    ]
}

fn interrupted() -> bool {
    crate::INTERRUPTED.load(std::sync::atomic::Ordering::Relaxed)
}

fn drain(
    rx: &mpsc::Receiver<Update>,
    wait: Duration,
    history: &mut VecDeque<(Instant, [f64; 4])>,
    policy: &mut String,
    pending: &mut Vec<(Box<proto::MotionSeen>, Instant)>,
) {
    let mut next = rx.recv_timeout(wait).ok();
    while let Some(update) = next {
        match update {
            Update::State(s) => {
                let now = Instant::now();
                if let Some(j) = s.joints.get(HEAD) {
                    history.push_back((now, [j[0], j[1], j[2], j[3]]));
                }
                while history
                    .front()
                    .is_some_and(|(t, _)| now.duration_since(*t) > HISTORY)
                {
                    history.pop_front();
                }
                policy.clone_from(&s.policy);
            }
            Update::Moved(seen, at) => pending.push((seen, at)),
            Update::Lost(why) => println!("\r⚠ {why}{:40}", ""),
        }
        next = rx.try_recv().ok();
    }
}

/// How long a reader waits before reconnecting a stream that ended.
const RETRY: Duration = Duration::from_secs(2);

fn read_state(socket: &Path, tx: &mpsc::Sender<Update>) {
    loop {
        let why = stream_state(socket, tx).unwrap_or_else(|why| why);
        if tx
            .send(Update::Lost(format!("robot.state: {why}")))
            .is_err()
        {
            return;
        }
        thread::sleep(RETRY);
    }
}

fn stream_state(socket: &Path, tx: &mpsc::Sender<Update>) -> Result<String, String> {
    let mut client = Client::connect_to("robotd", socket).map_err(|e| e.message)?;
    client.hello().map_err(|e| e.message)?;
    client
        .send(&proto::Request::call(
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(25) }),
        ))
        .map_err(|e| e.message)?;
    let mut line = String::new();
    loop {
        line.clear();
        match client.reader.read_line(&mut line) {
            Err(e) => return Err(format!("the stream stopped: {e}")),
            Ok(0) => return Err("robotd closed the stream".to_owned()),
            Ok(_) => {}
        }
        if let Some(state) = serde_json::from_str::<proto::Request>(&line)
            .ok()
            .and_then(|r| r.as_state())
            && tx.send(Update::State(Box::new(state))).is_err()
        {
            return Ok(String::new());
        }
    }
}

fn read_motion(socket: &Path, params: &proto::MotionDetectParams, tx: &mpsc::Sender<Update>) {
    loop {
        let why = stream_motion(socket, params, tx).unwrap_or_else(|why| why);
        if tx
            .send(Update::Lost(format!("media.motion: {why}")))
            .is_err()
        {
            return;
        }
        thread::sleep(RETRY);
    }
}

fn stream_motion(
    socket: &Path,
    params: &proto::MotionDetectParams,
    tx: &mpsc::Sender<Update>,
) -> Result<String, String> {
    // Local-only and not a `Call`, so written by hand, as `autod` does.
    let mut stream =
        UnixStream::connect(socket).map_err(|e| format!("{}: {e}", socket.display()))?;
    let request = serde_json::json!({
        "jsonrpc": proto::JSONRPC_VERSION,
        "id": 1,
        "method": proto::method::MEDIA_MOTION,
        "params": params,
    });
    stream
        .write_all(format!("{request}\n").as_bytes())
        .map_err(|e| format!("could not subscribe: {e}"))?;
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    loop {
        line.clear();
        match reader.read_line(&mut line) {
            Err(e) => return Err(format!("the stream stopped: {e}")),
            Ok(0) => return Err("mediad closed the stream".to_owned()),
            Ok(_) => {}
        }
        if let Ok(response) = serde_json::from_str::<proto::Response>(&line)
            && let Some(error) = response.error
        {
            return Err(if error.code == proto::code::METHOD_NOT_FOUND {
                "this mediad has no media.motion — update the robot".to_owned()
            } else {
                format!("mediad refused: {}", error.message)
            });
        }
        let Ok(note) = serde_json::from_str::<proto::Request>(&line) else {
            continue;
        };
        if note.method != proto::method::MEDIA_MOVED {
            continue;
        }
        if let Some(seen) = note
            .params
            .and_then(|p| serde_json::from_value::<proto::MotionSeen>(p).ok())
            && tx
                .send(Update::Moved(Box::new(seen), Instant::now()))
                .is_err()
        {
            return Ok(String::new());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_straight_out_of_a_level_head_aims_ahead() {
        let p = aim(&HeadFk::alpha(), [0.0; 4], [0.0, 0.0], 1.5);
        assert!(p[0] > 1.0, "{p:?}");
        assert!(p[1].abs() < 0.2, "{p:?}");
    }

    #[test]
    fn a_ray_to_the_right_of_the_picture_aims_right() {
        // cv2: +x is right in the picture; trunk +y is left.
        let p = aim(&HeadFk::alpha(), [0.0; 4], [0.4, 0.0], 1.5);
        let centre = aim(&HeadFk::alpha(), [0.0; 4], [0.0, 0.0], 1.5);
        assert!(p[1] < centre[1] - 0.3, "{p:?} vs {centre:?}");
    }

    #[test]
    fn the_solved_head_puts_the_region_in_the_middle_of_the_picture() {
        let fk = HeadFk::alpha();
        let head = [0.0, 0.1, -0.2, 0.0];
        let target = aim(&fk, head, [0.3, -0.1], 1.5);
        let joints = fk.look_at(target, 0.0).joints;
        let cam = fk.camera_in_trunk_cv2(joints);
        let to = [
            target[0] - cam.pos[0],
            target[1] - cam.pos[1],
            target[2] - cam.pos[2],
        ];
        let n = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
        let axis = cam.quat.rotate([0.0, 0.0, 1.0]);
        let cos = (axis[0] * to[0] + axis[1] * to[1] + axis[2] * to[2]) / n;
        assert!(cos > 0.999, "off by {:.1}°", cos.acos().to_degrees());
    }

    #[test]
    fn a_moving_head_is_not_still() {
        let now = Instant::now();
        let mut h = VecDeque::new();
        for i in 0..20u32 {
            let t = now + Duration::from_millis(40 * u64::from(i));
            h.push_back((t, [0.0, 0.0, f64::from(i) * 0.01, 0.0]));
        }
        let taken = now + Duration::from_millis(700);
        assert!(still_head(&h, taken, Duration::from_millis(200)).is_none());
        let mut still = VecDeque::new();
        for i in 0..20u32 {
            still.push_back((
                now + Duration::from_millis(40 * u64::from(i)),
                [0.0, 0.1, 0.2, 0.0],
            ));
        }
        assert_eq!(
            still_head(&still, taken, Duration::from_millis(200)),
            Some([0.0, 0.1, 0.2, 0.0])
        );
        // History that does not reach back far enough says nothing.
        assert!(
            still_head(
                &still,
                now + Duration::from_millis(100),
                Duration::from_millis(200)
            )
            .is_none()
        );
    }
}
