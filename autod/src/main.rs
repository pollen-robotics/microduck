//! `autod` — the autonomous brain, as an intent client.
//!
//! `docs/design/autonomous.md` is the design. In one paragraph: while `robotd`'s autonomy switch
//! is on (`robot.state.autonomous` — `[autonomous] enabled` at boot, `robot.autonomous` or an NFC
//! tag after), this stands the robot up with no pad, then reads `robot.state` and the head ToF and
//! sends ordinary intents, driven by a state machine (`brain.rs`) and an obstacle model
//! (`obstacle.rs`). It switches laser tracking and autonomous soccer on and off as the brain
//! wants, and stands aside while `robotd` drives the dot or the ball. It steps aside entirely
//! whenever `robot.state.move.source` says the pad is driving. Switched off, it touches nothing.
//!
//! Like `padd`, it holds no privileged access: it is a socket client in group `robot`, and the
//! deadman stops the robot within `[safety] deadman_ms` of this process dying.
//!
//! Its connections:
//!
//! - **commands** to `robotd`, answered requests and notifications, used by the tick loop alone;
//! - **state** from `robotd`, a `robot.subscribe` stream read by a thread of its own;
//! - **depth** from `tofd`, a `tof.stream` read by another, retried while `tofd` is down.
//!   A duck with no depth never advances: the brain only walks a path it has seen.
//! - **looks** from `mediad`: `media.detect` for people and ducks and `media.motion` for what
//!   moved, each read by a thread of its own — what the duck looks at (`attention.rs`). Hung up
//!   while `robotd` has the camera for a dot or the ball.
//!
//! A broken connection to `robotd` ends the process and systemd starts it again, as with `padd`.

mod attention;
mod brain;
mod circle;
mod ducks;
mod getup;
mod hand_attention;
mod map;
mod obstacle;
mod personality;
mod shot;

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use clap::Parser;
use duck_ipc_proto as proto;

#[derive(Parser, Debug)]
#[command(name = "autod", about = "The robot's own brain", version)]
struct Args {
    /// `robotd`'s socket.
    #[arg(long, default_value = proto::socket::ROBOT)]
    socket: PathBuf,

    /// `tofd`'s socket.
    #[arg(long, default_value = proto::socket::TOF)]
    tof_socket: PathBuf,

    /// `mapd`'s socket. No `mapd`, or one not mapping, and the brain walks on odometry alone.
    #[arg(long, default_value = proto::socket::MAP)]
    map_socket: PathBuf,

    /// `nfcd`'s socket, where the duck's own photos are kept (`photo.snap`). No `nfcd`, and it
    /// takes none.
    #[arg(long, default_value = proto::socket::NFC)]
    nfc_socket: PathBuf,

    /// The robot's configuration, for `[pad_drive]`'s speeds.
    #[arg(long, default_value = robotd_params::DEFAULT_PATH)]
    config: PathBuf,

    /// Where "the robot was stood up on this boot" is remembered: the unit's `StateDirectory`.
    #[arg(long, default_value = "/var/lib/robot/autod")]
    state_dir: PathBuf,

    /// Brain ticks per second. The control rate: a target sent faster is never read.
    #[arg(long, default_value_t = 50, value_parser = clap::value_parser!(u32).range(1..=200))]
    hz: u32,
}

/// The pad's twist must have been gone this long before the brain takes back over: a pad that is
/// still being driven heartbeats every 100 ms, and this rides over a radio hiccup.
const PAD_GRACE: Duration = Duration::from_secs(1);

/// The duck's own sounds come back through its microphone. A noise or a voice heard within this
/// long after the brain asked for a sound is its own, and is dropped — it must never answer itself.
const SELF_AUDIO: Duration = Duration::from_millis(1500);

/// How long to wait at boot for the robot to come up after `robot.enable`.
const STAND_UP: Duration = Duration::from_secs(20);

/// After a fall, what `autod` is doing about the get-up — `getup.rs` decides, this acts.
enum Recovery {
    Idle,
    /// The policy is working the robot upright; `since` is when the watch started.
    Watching {
        g: getup::Getup,
        since: Instant,
    },
    /// The policy cut by `autod`, the robot settling into its init pose until `until`.
    Cut {
        g: getup::Getup,
        since: Instant,
        until: Instant,
    },
}

/// A laser or soccer switch `robotd` did not take is asked again after this, not every tick.
const SWITCH_RETRY: Duration = Duration::from_secs(3);
/// Switching the laser off is asked again much sooner: it is how the legs come back at an edge.
const SWITCH_OFF_RETRY: Duration = Duration::from_millis(500);

/// `robot.object` is a lease: asked again this often while the brain is in the mood for an object,
/// and left to run out when it is not.
const OBJECT_ASK: Duration = Duration::from_secs(1);
/// Long enough to outlast a survey or a turn between two spells of standing about: the brain
/// steps in and out of the mood every few seconds, and a lease that lapsed at each step had
/// `robotd` hang up and `mediad` load the object model onto the NPU again a moment later — a
/// reload every few seconds beside the camera, for a detector costing 23 ms at 2 Hz to keep on.
const OBJECT_HOLD_MS: u64 = 10_000;

/// How long a camera feed the brain stopped wanting stays open, in case it wants it back: the
/// held-object feed follows a hand near the beak, which comes and goes from one tick to the next,
/// and every new subscription is a model loaded onto the NPU again. A robot hands-off hangs up at
/// once.
const FEED_LINGER: Duration = Duration::from_secs(5);

/// A depth frame older than this shows no hand.
const HAND_STALE: Duration = Duration::from_millis(500);
/// The fetch calls a beak open by `[fetch] held_mouth_deg` holding; this much under it, whatever
/// it held is gone. A beak with nothing in it shuts to about -3 degrees, and the gap is for what
/// a small object reads while the duck walks.
const JAW_EMPTY_BELOW_DEG: f64 = 3.0;

/// `map.stream` says something four times a second; silence this long is no map.
const MAP_STALE: Duration = Duration::from_secs(2);
/// A map pose is paired with the odometry sample nearest its `t_ns`, if one is this close.
const MAP_PAIR_NS: u64 = 60_000_000;
/// How often the grid is fetched while the map knows where the robot is. A few milliseconds of
/// `mapd`'s time and tens of kilobytes; the room does not change faster than this.
const GRID_EVERY: Duration = Duration::from_secs(20);
/// The grid's cell size for the brain: goals are judged at 15 cm from a wall, so finer buys
/// nothing.
const GRID_RES_M: f64 = 0.1;
/// How often the novelty grid is written to the state directory, while it is in the map's frame.
const VISITS_EVERY: Duration = Duration::from_secs(60);

/// What the duck looks for, and how often: a person or another duck is worth turning the head
/// for, and twice a second is enough to notice one walk in. Faster while something is in view, so
/// the gaze keeps up with it.
const LOOK_FOR: [&str; 2] = ["person", "duck"];
/// And hands, beside a person, with `[autonomous] hands` (`hand_attention.rs`).
const HANDS: &str = "hand";
/// Looks a second at what a hand holds out.
const HELD_HZ: f64 = 8.0;
/// What the hand held, seen longer ago than this, is not what it holds now.
const HELD_STALE: Duration = Duration::from_secs(3);
const LOOK_SEARCH_HZ: f64 = 2.0;
const LOOK_TRACK_HZ: f64 = 4.0;

fn main() -> std::process::ExitCode {
    let args = Args::parse();
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();
    duck_ipc_proto::log_startup_identity!("autod");

    let params = match robotd_params::Params::load(&args.config, false) {
        Ok(params) => params,
        Err(e) => {
            // The same file `robotd` refuses to start on, so there is no robot to drive either.
            tracing::error!(error = %e, "cannot read the configuration");
            return std::process::ExitCode::FAILURE;
        }
    };
    match run(&args, &params) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            tracing::error!(error = %e, "lost robotd");
            std::process::ExitCode::FAILURE
        }
    }
}

/// What the state thread last saw, and what the depth thread has made of the room.
#[derive(Default)]
struct Shared {
    /// The newest depth frame, ranges and statuses, and when it came: what a hand is looked for in.
    depth: Option<(Vec<i16>, Vec<u8>, Instant)>,
    history: obstacle::History,
    model: obstacle::Model,
    latest: Option<Latest>,
    /// The state stream ended: `robotd` is gone.
    lost: bool,
    /// The session is over (the duck was switched off): every stream thread hangs up.
    ended: bool,
    /// What `mapd` last said, and when.
    map: Option<(brain::MapFix, Instant)>,
    /// The newest grid, and a counter bumped with each, so the loop hands each one over once.
    grid: Option<(Arc<map::Grid>, u64)>,
    /// People and ducks seen since the loop last looked, placed in the odometry frame.
    sightings: Vec<attention::Sighting>,
    /// Hands seen since, placed the same way.
    hand_sightings: Vec<hand_attention::HandSighting>,
    /// How hard the camera works ([`proto::MotionSeen::camera_ms`]), as last read.
    camera_ms: Option<f64>,
    /// The brain wants the camera's looks: not while `robotd` has it for a dot or the ball.
    looking: bool,
    /// A hand is coming to the beak: the camera looks at what it holds.
    eyeing: bool,
    /// What the hand held, as the camera last saw it.
    held: Option<(brain::Held, Instant)>,
}

/// The fields of a `robot.state` frame the tick loop reads.
#[derive(Debug, Clone)]
struct Latest {
    sample: obstacle::Sample,
    /// How fast the trunk turns, rad/s, in its own frame.
    gyro: [f64; 3],
    policy: String,
    fallen: bool,
    source: Option<String>,
    deadman: bool,
    hearing: Option<proto::HearingState>,
    /// `robotd`'s autonomy switch: whether this process should be doing anything at all.
    autonomous: bool,
    /// Somebody has the robot to themselves (`robot.reserve`).
    reserved: Option<String>,
    /// Other ducks heard over Bluetooth.
    ducks: Vec<proto::DuckAround>,
    /// `robotd`'s chorale, while it is up.
    chorale: Option<proto::ChoraleState>,
    laser: brain::Laser,
    ball: brain::Ball,
    /// Soccer mode is on at all — by hand or playing by itself.
    soccer_mode: bool,
    fetch: brain::Fetch,
    object: Option<brain::Thing>,
    /// Somebody is steering the head by the object estimate: their ask, not to be replaced.
    object_theirs: bool,
    /// The beak's measured opening and what it is commanded to, radians, and its current.
    jaw_rad: Option<f64>,
    jaw_target_rad: Option<f64>,
    jaw_ma: Option<f64>,
    /// When this `robotd` started, whole seconds of `CLOCK_MONOTONIC`: which `robotd` it is. A new
    /// one comes up with the robot limp, which nobody chose.
    robotd_started_s: i64,
}

/// What the robot has, from the subscribe ack.
#[derive(Debug, Clone, Copy)]
struct Abilities {
    ground_pick: bool,
    sit_stand: bool,
    /// The robot speaks v60: `robot.head` takes `alpha`.
    head_alpha: bool,
    /// v80: `robot.fetch`. Whether its grasp is installed is said when a fetch is asked for.
    fetch: bool,
}

fn run(args: &Args, params: &robotd_params::Params) -> std::io::Result<()> {
    let mut commands = UnixStream::connect(&args.socket)?;
    let mut next_id = 1u64;

    let hello = proto::Call::Hello(proto::HelloParams {
        api_version: proto::API_VERSION,
        client: Some("autod".to_owned()),
    });
    let api = request(&mut commands, &mut next_id, &hello)?
        .and_then(|r| r.result_as::<proto::HelloResult>().ok())
        .map_or(0, |h| h.api_version);
    if api < 60 {
        // Logged and served, never refused: this robot cannot say who is driving, so the brain
        // cannot see a pad take over. Updating moves every daemon together.
        tracing::warn!(
            api,
            "robotd predates v60 — the pad's takeover is invisible to the brain on this robot"
        );
    }

    // Off, this process holds one connection and asks one question a second — no state stream,
    // no depth, no map: a duck nobody switched on pays nothing for the brain it is not using. On,
    // a session opens all three, and closes them when the duck is switched off again.
    let mut at_start = true;
    loop {
        let on_at_start = wait_until_on(&mut commands, &mut next_id)?;
        let first_sight = at_start && on_at_start;
        at_start = false;

        let shared = Arc::new(Mutex::new(Shared {
            model: obstacle::Model::measured(),
            ..Shared::default()
        }));
        let abilities = subscribe(&args.socket, &shared, api)?;
        tracing::warn!(?abilities, "autonomous — the duck is on its own");
        spawn_depth(args.tof_socket.clone(), Arc::clone(&shared));
        spawn_map(args.map_socket.clone(), Arc::clone(&shared));
        spawn_camera(
            params.follow.socket.clone(),
            Arc::clone(&shared),
            detect_feed(params.autonomous.hands),
        );
        spawn_camera(
            params.follow.socket.clone(),
            Arc::clone(&shared),
            motion_feed(),
        );
        spawn_camera(
            params.follow.socket.clone(),
            Arc::clone(&shared),
            held_feed(),
        );
        let result = drive(
            args,
            params,
            &mut commands,
            &mut next_id,
            &shared,
            abilities,
            first_sight,
        );
        shared.lock().unwrap_or_else(|p| p.into_inner()).ended = true;
        result?;
    }
}

/// How often a switched-off `autod` asks whether it has been switched on.
const OFF_POLL: Duration = Duration::from_secs(1);

/// Wait, asking `robot.mode` once a second, until the duck on its own is switched on. Says
/// whether it already was at the first ask — the switch on at boot, or under a restart, rather
/// than somebody switching it on now (§2 treats the two differently).
fn wait_until_on(commands: &mut UnixStream, next_id: &mut u64) -> std::io::Result<bool> {
    let mut first = true;
    loop {
        let on = request(commands, next_id, &proto::Call::RobotMode)?
            .and_then(|r| r.result_as::<proto::ModeResult>().ok())
            .is_some_and(|m| m.autonomous);
        if on {
            return Ok(first);
        }
        if first {
            tracing::info!(
                "the duck on its own is off — idle (robotctl autonomous on, or an \
                 autonomous_mode tag, switches it on)"
            );
        }
        first = false;
        std::thread::sleep(OFF_POLL);
    }
}

fn ended(shared: &Mutex<Shared>) -> bool {
    shared.lock().map(|s| s.ended).unwrap_or(true)
}

/// A line from a stream that may go quiet, or `None` once the session has ended. A read timeout
/// is only a chance to look at `ended`.
fn next_line(
    reader: &mut BufReader<UnixStream>,
    raw: &mut String,
    shared: &Mutex<Shared>,
) -> std::io::Result<Option<usize>> {
    loop {
        if ended(shared) {
            return Ok(None);
        }
        raw.clear();
        match reader.read_line(raw) {
            Ok(n) => return Ok(Some(n)),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(e) => return Err(e),
        }
    }
}

/// How long a stream read waits before looking at whether the session has ended.
const READ_WAKE: Duration = Duration::from_secs(1);

/// Open the state stream, and read it on a thread of its own from then on.
fn subscribe(socket: &Path, shared: &Arc<Mutex<Shared>>, api: u32) -> std::io::Result<Abilities> {
    let (head_alpha, fetch) = (api >= 60, api >= 80);
    let mut stream = UnixStream::connect(socket)?;
    let call = proto::Request::call(
        proto::Id::Number(1),
        &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: None }),
    );
    let mut line = serde_json::to_vec(&call)?;
    line.push(b'\n');
    stream.write_all(&line)?;
    let mut reader = BufReader::new(stream);
    // The ack is the first line that is not a notification; a state frame can beat it.
    let ack = loop {
        let mut raw = String::new();
        if reader.read_line(&mut raw)? == 0 {
            return Err(std::io::Error::other("robotd closed the state stream"));
        }
        if let Ok(response) = serde_json::from_str::<proto::Response>(&raw)
            && response.id.is_some()
        {
            break response.result_as::<proto::SubscribeResult>().ok();
        }
    };
    let abilities = match ack {
        Some(ack) => Abilities {
            ground_pick: ack.ground_pick.is_some(),
            sit_stand: ack.sitstand.is_some(),
            head_alpha,
            fetch,
        },
        None => Abilities {
            ground_pick: false,
            sit_stand: false,
            head_alpha,
            fetch,
        },
    };

    let shared = Arc::clone(shared);
    std::thread::spawn(move || {
        let mut raw = String::new();
        loop {
            raw.clear();
            match reader.read_line(&mut raw) {
                Ok(0) | Err(_) => break,
                Ok(_) => {}
            }
            if ended(&shared) {
                return;
            }
            let Some(state) = proto::Request::parse_state(&raw) else {
                continue;
            };
            let mouth = proto::JOINT_NAMES.iter().position(|n| *n == "mouth");
            let latest = Latest {
                sample: obstacle::Sample::of(&state),
                gyro: state.imu.as_ref().map_or([0.0; 3], |i| i.gyro),
                policy: state.policy,
                fallen: state.safety.fallen,
                source: state.movement.source,
                deadman: state.movement.limited_by.iter().any(|l| l == "deadman"),
                hearing: state.hearing,
                autonomous: state.autonomous,
                reserved: state.reserved,
                ducks: state.ducks,
                chorale: state.chorale,
                laser: brain::Laser {
                    on: state.laser.is_some(),
                    dot: state.laser.as_ref().is_some_and(|l| l.target_m.is_some()),
                },
                ball: state.soccer.as_ref().filter(|s| s.autonomous).map_or_else(
                    brain::Ball::default,
                    |s| brain::Ball {
                        on: true,
                        seen: s.target_m.is_some(),
                        kicks: s.kicks,
                    },
                ),
                soccer_mode: state.soccer.is_some(),
                fetch: state
                    .fetch
                    .as_ref()
                    .map_or_else(brain::Fetch::default, fetch_of),
                object: state.object.as_ref().and_then(thing_of),
                object_theirs: state.object.as_ref().is_some_and(|o| o.head != "off"),
                jaw_rad: mouth.and_then(|i| state.joints.get(i).copied()),
                jaw_target_rad: mouth.and_then(|i| state.targets.get(i).copied()),
                jaw_ma: mouth.and_then(|i| state.currents_ma.get(i).copied()),
                robotd_started_s: (state.t_ns as f64 / 1e9 - state.t).round() as i64,
            };
            let mut shared = shared.lock().unwrap_or_else(|p| p.into_inner());
            shared.history.push(latest.sample);
            shared.latest = Some(latest);
        }
        shared.lock().unwrap_or_else(|p| p.into_inner()).lost = true;
    });
    Ok(abilities)
}

fn fetch_of(f: &proto::FetchState) -> brain::Fetch {
    brain::Fetch {
        running: f.running,
        moving: f.running && matches!(f.phase.as_str(), "finding" | "approaching" | "placing"),
        held: !f.running && f.phase == "held",
    }
}

fn thing_of(o: &proto::ObjectState) -> Option<brain::Thing> {
    Some(brain::Thing {
        xy: o.odom_m?,
        seen: o.seen,
        clipped: o.clipped,
        looks: o.looks,
        score: o.score.unwrap_or(0.0),
        shape: o.elongation.zip(o.extent_m.map(|e| e[0])),
        colour: o.colour.as_deref().and_then(personality::Colour::of),
    })
}

/// Read depth frames into the obstacle model, forever. `tofd` being down is not fatal — the duck
/// simply stops advancing, because the path is never observed — and it is retried.
fn spawn_depth(socket: PathBuf, shared: Arc<Mutex<Shared>>) {
    std::thread::spawn(move || {
        let mut warned = false;
        while !ended(&shared) {
            if let Err(e) = depth(&socket, &shared) {
                if !warned {
                    tracing::warn!(
                        error = %e, socket = %socket.display(),
                        "no depth frames — the duck will look around but not walk until they come"
                    );
                    warned = true;
                }
                std::thread::sleep(Duration::from_secs(5));
            }
        }
    });
}

fn depth(socket: &Path, shared: &Mutex<Shared>) -> std::io::Result<()> {
    let mut stream = UnixStream::connect(socket)?;
    stream.set_read_timeout(Some(READ_WAKE))?;
    let call = proto::Request::call(proto::Id::Number(1), &proto::Call::TofStream);
    let mut line = serde_json::to_vec(&call)?;
    line.push(b'\n');
    stream.write_all(&line)?;
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    let mut announced = false;
    loop {
        match next_line(&mut reader, &mut raw, shared)? {
            None => return Ok(()),
            Some(0) => return Err(std::io::Error::other("tofd closed the depth stream")),
            Some(_) => {}
        }
        let Ok(request) = serde_json::from_str::<proto::Request>(&raw) else {
            // The ack, or a refusal: a sensor that is unavailable says so here.
            if let Ok(response) = serde_json::from_str::<proto::Response>(&raw)
                && let Ok(ack) = response.result_as::<proto::TofStreamResult>()
                && !ack.accepted
            {
                return Err(std::io::Error::other(format!(
                    "tofd refused the stream: {}",
                    ack.unavailable.unwrap_or_default()
                )));
            }
            continue;
        };
        let Some(frame) = request.as_tof_frame() else {
            continue;
        };
        if !announced {
            tracing::info!("depth frames arriving — obstacle avoidance on");
            announced = true;
        }
        let mut shared = shared.lock().unwrap_or_else(|p| p.into_inner());
        if let Some(at) = shared.history.nearest(frame.t_ns) {
            shared.model.observe(&frame, &at);
        }
        shared.depth = Some((frame.distance_mm, frame.status, Instant::now()));
    }
}

/// One of `mediad`'s local subscriptions, as `autod` holds it: what to ask, and what to make of
/// each answer.
struct CameraFeed {
    /// For the journal: "looking for {what}", "the duck will not notice {what}".
    what: &'static str,
    method: &'static str,
    params: serde_json::Value,
    answer: &'static str,
    /// One answer's params, with the shared state locked: place what it saw.
    take: fn(serde_json::Value, &mut Shared, &kinematics::head::HeadFk, &mut bool),
    /// Whether the brain wants this feed now.
    wanted: fn(&Shared) -> bool,
}

/// Read one camera feed into sightings while the brain wants them — reconnecting while `mediad`
/// is away, and hanging up while `robotd` has the camera.
fn spawn_camera(socket: PathBuf, shared: Arc<Mutex<Shared>>, feed: CameraFeed) {
    std::thread::spawn(move || {
        let fk = kinematics::head::HeadFk::alpha();
        let mut said = String::new();
        while !ended(&shared) {
            let looking = shared.lock().map(|s| (feed.wanted)(&s)).unwrap_or(false);
            if !looking {
                std::thread::sleep(Duration::from_millis(200));
                continue;
            }
            let why = match camera_feed(&socket, &shared, &fk, &feed) {
                Ok(()) => continue,
                Err(e) => e.to_string(),
            };
            // Once per reason, not every retry: a robot with no person model says so once.
            if why != said {
                tracing::warn!(
                    socket = %socket.display(),
                    "the duck will not notice {}: {why}",
                    feed.what
                );
                said = why;
            }
            std::thread::sleep(Duration::from_secs(5));
        }
    });
}

/// One subscription, until the session ends or the brain stops looking.
fn camera_feed(
    socket: &Path,
    shared: &Mutex<Shared>,
    fk: &kinematics::head::HeadFk,
    feed: &CameraFeed,
) -> std::io::Result<()> {
    let mut stream = UnixStream::connect(socket)?;
    stream.set_read_timeout(Some(Duration::from_millis(250)))?;
    let request = serde_json::json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": feed.method,
        "params": feed.params,
    });
    stream.write_all(format!("{request}\n").as_bytes())?;
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    let mut answered = false;
    let mut said = false;
    let mut unwanted_since: Option<Instant> = None;
    loop {
        {
            let s = shared.lock().unwrap_or_else(|p| p.into_inner());
            if s.ended || !s.looking {
                return Ok(());
            }
            if (feed.wanted)(&s) {
                unwanted_since = None;
            } else if unwanted_since.get_or_insert_with(Instant::now).elapsed() >= FEED_LINGER {
                return Ok(());
            }
        }
        raw.clear();
        match reader.read_line(&mut raw) {
            Ok(0) => return Err(std::io::Error::other("mediad closed the subscription")),
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return Err(e),
        }
        if !answered {
            answered = true;
            if let Ok(response) = serde_json::from_str::<proto::Response>(&raw)
                && let Some(error) = response.error
            {
                // An older mediad does not know the method: the install consequence to name.
                return Err(std::io::Error::other(
                    if error.code == proto::code::METHOD_NOT_FOUND {
                        format!("this mediad has no {} — update the robot", feed.method)
                    } else {
                        format!("mediad refused: {}", error.message)
                    },
                ));
            }
            tracing::info!("looking for {}", feed.what);
            continue;
        }
        let Some(params) = serde_json::from_str::<proto::Request>(&raw)
            .ok()
            .filter(|n| n.method == feed.answer)
            .and_then(|n| n.params)
        else {
            continue;
        };
        let mut s = shared.lock().unwrap_or_else(|p| p.into_inner());
        (feed.take)(params, &mut s, fk, &mut said);
    }
}

/// People and ducks, from `media.detect` — and their hands, with `hands`.
fn detect_feed(hands: bool) -> CameraFeed {
    let mut detectors: Vec<String> = LOOK_FOR.iter().map(|d| (*d).to_owned()).collect();
    if hands {
        detectors.push(HANDS.to_owned());
    }
    CameraFeed {
        what: if hands {
            "people, ducks and hands"
        } else {
            "people and ducks"
        },
        method: proto::method::MEDIA_DETECT,
        params: serde_json::to_value(proto::DetectParams {
            detectors,
            search_hz: LOOK_SEARCH_HZ,
            track_hz: LOOK_TRACK_HZ,
        })
        .unwrap_or_default(),
        answer: proto::method::MEDIA_DETECTED,
        take: |params, s, fk, said| {
            let Ok(seen) = serde_json::from_value::<proto::ObjectsSeen>(params) else {
                return;
            };
            if !seen.missing.is_empty() && !*said {
                tracing::warn!(
                    "the camera is not looking for everything: {}",
                    seen.missing.join("; ")
                );
                *said = true;
            }
            if seen.objects.is_empty() {
                return;
            }
            if let Some((at, _)) = look_taken(s, seen.took_ms, None) {
                // Hands are placed by their size, not by a foot on the floor, and are watched
                // apart from what attention tracks.
                let hands = hand_attention::place(fk, &seen, &at);
                let mut rest = seen;
                rest.objects.retain(|o| o.label != HANDS);
                let placed = attention::place(fk, &rest, &at);
                s.sightings.extend(placed);
                s.hand_sightings.extend(hands);
            }
        },
        wanted: |s| s.looking,
    }
}

/// Ask `nfcd` for a photo of what the duck is looking at, on a thread of its own: the loop does not
/// wait for a picture. `nfcd` answers once it has asked the camera, and keeps the picture.
fn snap(socket: PathBuf, why: &'static str) {
    std::thread::spawn(move || {
        let call = proto::Call::PhotoSnap(proto::PhotoSnapParams {
            why: Some(why.to_owned()),
        });
        let asked = (|| -> std::io::Result<proto::Response> {
            let mut stream = UnixStream::connect(&socket)?;
            stream.set_read_timeout(Some(Duration::from_secs(2)))?;
            stream.write_all(&line_of(&proto::Request::call(
                proto::Id::Number(1),
                &call,
            ))?)?;
            let mut raw = String::new();
            BufReader::new(stream).read_line(&mut raw)?;
            serde_json::from_str(&raw).map_err(std::io::Error::other)
        })();
        match asked {
            Ok(proto::Response {
                error: Some(error), ..
            }) => tracing::info!(error = error.message, "no photo: nfcd said no"),
            Ok(response) => {
                if let Some(refused) = response
                    .result
                    .and_then(|r| serde_json::from_value::<proto::IntentResult>(r).ok())
                    .filter(|r| !r.accepted)
                {
                    tracing::info!(reason = ?refused.reason, "no photo: nfcd said not now");
                }
            }
            Err(error) => tracing::info!(%error, socket = %socket.display(), "no photo: no nfcd"),
        }
    });
}

/// What a hand holds out, from `media.detect`'s object detector: only while a hand comes to the
/// beak, so the detector costs nothing the rest of the time. Read from the picture itself, not
/// from `robotd`'s estimate, which places a thing on the floor and drops one in the air.
fn held_feed() -> CameraFeed {
    CameraFeed {
        what: "what a hand holds out",
        method: proto::method::MEDIA_DETECT,
        params: serde_json::to_value(proto::DetectParams {
            detectors: vec!["object".to_owned()],
            search_hz: HELD_HZ,
            track_hz: HELD_HZ,
        })
        .unwrap_or_default(),
        answer: proto::method::MEDIA_DETECTED,
        take: |params, s, _, _| {
            let Ok(seen) = serde_json::from_value::<proto::ObjectsSeen>(params) else {
                return;
            };
            if let Some(held) = seen.objects.iter().find_map(held_of) {
                s.held = Some((held, Instant::now()));
            }
        },
        wanted: |s| s.looking && s.eyeing,
    }
}

/// The colour and the shape of a box `mediad` read one from, as the picture shows them.
fn held_of(o: &proto::SeenObject) -> Option<brain::Held> {
    let colour = o.colour.as_deref().and_then(personality::Colour::of);
    // How long for its width across the picture: the axes' ends are rays, about proportional to
    // pixels this near the middle.
    let long = o.axis_rays.and_then(|[a, b, c, d]| {
        let span = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
        let (major, minor) = (span(a, b), span(c, d));
        (minor > 1e-6).then_some(major / minor)
    });
    (o.label == "object" && colour.is_some()).then_some(brain::Held { colour, long })
}

/// What moved, from `media.motion`: only a look the robot was still for counts, since a head that
/// moved between the two frames compared makes motion of the whole room.
fn motion_feed() -> CameraFeed {
    CameraFeed {
        what: "motion",
        method: proto::method::MEDIA_MOTION,
        params: serde_json::to_value(proto::MotionDetectParams::default()).unwrap_or_default(),
        answer: proto::method::MEDIA_MOVED,
        take: |params, s, fk, _| {
            let Ok(seen) = serde_json::from_value::<proto::MotionSeen>(params) else {
                return;
            };
            s.camera_ms = seen.camera_ms.or(s.camera_ms);
            if seen.moved.is_empty() || seen.hz <= 0.0 {
                return;
            }
            let Some((at, still)) = look_taken(s, seen.took_ms, Some(1.0 / seen.hz)) else {
                return;
            };
            if still {
                let placed = attention::place_motion(fk, &seen, &at);
                s.sightings.extend(placed);
            }
        },
        wanted: |s| s.looking,
    }
}

/// The head may range this much, radians a joint, across two looks compared for motion, the trunk
/// tilt this much (projected gravity, so about radians), and the body this much, metres and
/// radians. `mediad` slides out a shift of one cell, an eightieth of the picture — about 0.015 rad
/// of camera — and anything more turns the edges of a still room into motion.
const STILL_HEAD_RAD: f64 = 0.015;
const STILL_TILT: f64 = 0.012;
const STILL_BODY_M: f64 = 0.01;
const STILL_YAW_RAD: f64 = 0.015;
/// The robot must have been still from this long before the older look to this long after the
/// newer one: a look's capture time is known to a frame or so, and a head that has just stopped
/// leaves the body swaying.
const STILL_BEFORE_S: f64 = 0.15;
const STILL_AFTER_S: f64 = 0.05;

/// Where the robot was when a look was taken — a look carries no capture time: it was taken
/// before its inference, and the frame before that — and, given the gap to the look it was
/// compared with, whether the robot was still across the two.
fn look_taken(s: &Shared, took_ms: f64, gap_s: Option<f64>) -> Option<(attention::At, bool)> {
    look_in(&s.history, s.latest.as_ref()?.sample.t_ns, took_ms, gap_s)
}

/// [`look_taken`], from the robot's history and its newest sample's time.
fn look_in(
    history: &obstacle::History,
    newest: u64,
    took_ms: f64,
    gap_s: Option<f64>,
) -> Option<(attention::At, bool)> {
    let back_ns = ((took_ms / 1e3 + attention::CAPTURE_LATENCY_S) * 1e9) as u64;
    let at = history.nearest(newest.saturating_sub(back_ns))?;
    let still = gap_s.is_some_and(|gap| {
        let Some(before) = history
            .nearest(at.t_ns.saturating_sub((gap * 1e9) as u64))
            // History is a second long: an older partner is not the one compared with.
            .filter(|b| at.t_ns - b.t_ns >= (gap * 0.5e9) as u64)
        else {
            return false;
        };
        // Still across the whole stretch, not at its two ends: a head that went and came back,
        // or one that stopped a moment before the older look, was not still.
        let from = before.t_ns.saturating_sub((STILL_BEFORE_S * 1e9) as u64);
        let to = at.t_ns + (STILL_AFTER_S * 1e9) as u64;
        // Unit vectors, whatever scale the IMU reports gravity in.
        let unit = |g: [f64; 3]| {
            let n = g.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
            g.map(|v| v / n)
        };
        let down = unit(at.gravity);
        history.between(from, to).all(|s| {
            let head = (0..4)
                .map(|i| (s.head[i] - at.head[i]).abs())
                .fold(0.0, f64::max);
            let g = unit(s.gravity);
            let tilt = (0..3).map(|i| (g[i] - down[i]).abs()).fold(0.0, f64::max);
            let moved = (s.pose[0] - at.pose[0]).hypot(s.pose[1] - at.pose[1]);
            let turned = brain::wrap_angle(s.pose[2] - at.pose[2]).abs();
            head <= STILL_HEAD_RAD
                && tilt <= STILL_TILT
                && moved <= STILL_BODY_M
                && turned <= STILL_YAW_RAD
        })
    });
    let place = attention::At {
        head: at.head,
        pose: at.pose,
        gravity: at.gravity,
        trunk_height_m: at
            .trunk_height_m
            .unwrap_or_else(|| kinematics::Model::alpha().trunk_height_m()),
    };
    Some((place, still))
}

/// Read `map.stream` into what the brain needs, forever, reconnecting while `mapd` is away; and
/// fetch the grid every [`GRID_EVERY`] while the map knows where the robot is.
fn spawn_map(socket: PathBuf, shared: Arc<Mutex<Shared>>) {
    let stream_socket = socket.clone();
    let stream_shared = Arc::clone(&shared);
    std::thread::spawn(move || {
        let mut warned = false;
        while !ended(&stream_shared) {
            if let Err(e) = map_stream(&stream_socket, &stream_shared)
                && !warned
            {
                tracing::info!(error = %e, "no map — walking on odometry alone");
                warned = true;
            }
            std::thread::sleep(Duration::from_secs(5));
        }
    });
    std::thread::spawn(move || {
        let mut seq = 0u64;
        loop {
            std::thread::sleep(GRID_EVERY);
            if ended(&shared) {
                return;
            }
            let known = shared
                .lock()
                .map(|s| matches!(s.map, Some((brain::MapFix::Known(_), _))))
                .unwrap_or(false);
            if !known {
                continue;
            }
            match fetch_grid(&socket) {
                Ok(Some(grid)) => {
                    seq += 1;
                    if let Ok(mut s) = shared.lock() {
                        s.grid = Some((Arc::new(grid), seq));
                    }
                }
                Ok(None) => {}
                Err(e) => tracing::debug!(error = %e, "no grid from mapd"),
            }
        }
    });
}

fn map_stream(socket: &Path, shared: &Mutex<Shared>) -> std::io::Result<()> {
    let mut stream = UnixStream::connect(socket)?;
    stream.set_read_timeout(Some(READ_WAKE))?;
    stream.write_all(&line_of(&proto::Request::call(
        proto::Id::Number(1),
        &proto::Call::MapStream,
    ))?)?;
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    loop {
        let read = next_line(&mut reader, &mut raw, shared)?;
        if read.is_none() {
            return Ok(());
        }
        if read == Some(0) {
            if let Ok(mut s) = shared.lock() {
                s.map = None;
            }
            return Err(std::io::Error::other("mapd closed the map stream"));
        }
        let Some(state) = serde_json::from_str::<proto::Request>(&raw)
            .ok()
            .and_then(|r| r.as_map_state())
        else {
            continue;
        };
        let mut s = shared.lock().unwrap_or_else(|p| p.into_inner());
        let fix = match (state.pose, state.lost) {
            (Some(pose), _) => {
                // Paired with the odometry of the same instant; a pose that cannot be paired is
                // skipped rather than paired with the wrong one — the next comes in 250 ms.
                match s
                    .history
                    .nearest(state.t_ns)
                    .filter(|o| o.t_ns.abs_diff(state.t_ns) <= MAP_PAIR_NS)
                {
                    Some(odom) => {
                        brain::MapFix::Known(map::offset([pose.x, pose.y, pose.yaw], odom.pose))
                    }
                    None => continue,
                }
            }
            // A nearby search: the robot is most likely where it was.
            (None, Some(why)) if matches!(why.as_str(), "sat" | "bumped") => brain::MapFix::Unsure,
            (None, Some(_)) => brain::MapFix::Lost,
            // Neither a pose nor a reason: `mapd` is not mapping.
            (None, None) => brain::MapFix::Off,
        };
        s.map = Some((fix, Instant::now()));
    }
}

fn fetch_grid(socket: &Path) -> std::io::Result<Option<map::Grid>> {
    let mut stream = UnixStream::connect(socket)?;
    stream.set_read_timeout(Some(Duration::from_secs(10)))?;
    let mut next_id = 1;
    let call = proto::Call::MapGrid(proto::MapGridParams {
        res_m: Some(GRID_RES_M),
    });
    Ok(request(&mut stream, &mut next_id, &call)?
        .and_then(|r| r.result_as::<proto::MapGridResult>().ok())
        .and_then(|g| map::Grid::of(&g)))
}

/// The novelty grid as it is kept on disk: map-frame cells, and when it was written.
#[derive(serde::Serialize, serde::Deserialize)]
struct SavedVisits {
    saved_at: u64,
    cells: Vec<(i32, i32, f32)>,
}

fn unix_now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// The ducks it has met, written through a temporary file like the visits.
fn save_ducks(path: &Path, known: &std::collections::BTreeMap<u16, ducks::Known>) {
    let tmp = path.with_extension("tmp");
    let result = serde_json::to_vec(known)
        .map_err(std::io::Error::other)
        .and_then(|bytes| std::fs::write(&tmp, bytes))
        .and_then(|()| std::fs::rename(&tmp, path));
    if let Err(e) = result {
        tracing::debug!(error = %e, path = %path.display(), "ducks not saved");
    }
}

/// The ducks it met before, or none: an unreadable file is a duck that has met nobody yet.
fn load_ducks(path: &Path) -> std::collections::BTreeMap<u16, ducks::Known> {
    let Ok(bytes) = std::fs::read(path) else {
        return std::collections::BTreeMap::new();
    };
    serde_json::from_slice(&bytes).unwrap_or_else(|_| {
        tracing::warn!(path = %path.display(), "unreadable ducks — it has met nobody");
        std::collections::BTreeMap::new()
    })
}

/// What it learned of the circle game, written through a temporary file like the visits.
fn save_circle(path: &Path, circle: &circle::Circle) {
    let tmp = path.with_extension("tmp");
    let result = serde_json::to_vec(circle)
        .map_err(std::io::Error::other)
        .and_then(|bytes| std::fs::write(&tmp, bytes))
        .and_then(|()| std::fs::rename(&tmp, path));
    if let Err(e) = result {
        tracing::warn!(error = %e, path = %path.display(), "the circle game's lesson is not saved");
    }
}

/// What it learned before, or nothing: a duck without the file is a gullible one.
fn load_circle(path: &Path) -> circle::Circle {
    let Ok(text) = std::fs::read_to_string(path) else {
        return circle::Circle::default();
    };
    circle::Circle::read(&text).unwrap_or_else(|| {
        tracing::warn!(path = %path.display(), "unreadable circle lessons — gullible again");
        circle::Circle::default()
    })
}

fn save_visits(path: &Path, visits: Vec<((i32, i32), f32)>) {
    let saved = SavedVisits {
        saved_at: unix_now(),
        cells: visits.into_iter().map(|((i, j), w)| (i, j, w)).collect(),
    };
    let tmp = path.with_extension("tmp");
    let result = serde_json::to_vec(&saved)
        .map_err(std::io::Error::other)
        .and_then(|bytes| std::fs::write(&tmp, bytes))
        .and_then(|()| std::fs::rename(&tmp, path));
    if let Err(e) = result {
        tracing::debug!(error = %e, path = %path.display(), "visits not saved");
    }
}

/// The novelty grid from an earlier run, faded by the time since — the same 3 % per 30 s the brain
/// fades it by while running, so a place visited yesterday is new again.
fn load_visits(path: &Path) -> Vec<((i32, i32), f32)> {
    let Ok(bytes) = std::fs::read(path) else {
        return Vec::new();
    };
    let Ok(saved) = serde_json::from_slice::<SavedVisits>(&bytes) else {
        tracing::warn!(path = %path.display(), "unreadable visits — starting afresh");
        return Vec::new();
    };
    let fade = 0.97f32.powf(unix_now().saturating_sub(saved.saved_at) as f32 / 30.0);
    saved
        .cells
        .into_iter()
        .map(|(i, j, w)| ((i, j), w * fade))
        .filter(|(_, w)| *w > 0.05)
        .collect()
}

fn latest(shared: &Mutex<Shared>) -> (Option<Latest>, bool) {
    let shared = shared.lock().unwrap_or_else(|p| p.into_inner());
    (shared.latest.clone(), shared.lost)
}

/// Driving labels: the policy is on and the robot is the brain's to move.
fn standing(policy: &str) -> bool {
    matches!(policy, "walk" | "stand")
}

/// Parked on the sitstand network. The loop labels a robot sat down by `sit_toggle` `sit` for as
/// long as it stays down (`rise` is the way back up, and busy); `seated` is the same network as the
/// driving state names it. Head and mouth stay live while seated, which is what the nap animates.
fn seated(policy: &str) -> bool {
    matches!(policy, "sit" | "seated")
}

/// `robotd`'s label while the duck plays dead, and the skill's name.
const PLAY_DEAD: &str = "play_dead";

fn tag_of(sound: brain::Sound) -> proto::SoundTag {
    match sound {
        brain::Sound::Chirp => proto::SoundTag::Chirp,
        brain::Sound::Coo => proto::SoundTag::Coo,
        brain::Sound::Bwep => proto::SoundTag::Bwep,
        brain::Sound::Inquire => proto::SoundTag::Inquire,
        brain::Sound::Alarm => proto::SoundTag::Alarm,
    }
}

/// Not driving at all: limp, homing, or the policy is off. The brain sends nothing — it never
/// re-enables what somebody else disabled.
fn off(policy: &str) -> bool {
    matches!(policy, "held" | "homing" | "limp_fall" | "limp_pose")
}

/// This boot's identity, from the kernel. `None` off Linux, where every start is a first one.
fn boot_id() -> Option<String> {
    std::fs::read_to_string("/proc/sys/kernel/random/boot_id")
        .ok()
        .map(|id| id.trim().to_owned())
}

/// Which `robotd` stood the robot up: the boot, and when that `robotd` started on it.
fn instance(boot: &str, robotd_started_s: i64) -> String {
    format!("{boot} {robotd_started_s}")
}

/// Whether the marker says this very `robotd`, on this boot, was already stood up. A `robotd` that
/// restarted since (an update) came back limp by itself, so it is not the same one: the robot did
/// not stop because somebody stopped it. A marker from before `robotd` was part of it matches
/// nothing, which stands up once.
fn stood_up_on(marker: &Path, boot: Option<&str>, robotd_started_s: i64) -> bool {
    let (Ok(recorded), Some(boot)) = (std::fs::read_to_string(marker), boot) else {
        return false;
    };
    let mut parts = recorded.split_whitespace();
    let same_boot = parts.next() == Some(boot);
    // Two seconds of slack: `t` and `t_ns` are read a few microseconds apart, and rounding.
    let same_robotd = parts
        .next()
        .and_then(|s| s.parse::<i64>().ok())
        .is_some_and(|s| s.abs_diff(robotd_started_s) <= 2);
    same_boot && same_robotd
}

/// Stand the robot up: `robot.enable`, then wait until it is driving. `Ok(false)` when
/// `robotd` would not.
fn stand_up(
    commands: &mut UnixStream,
    next_id: &mut u64,
    shared: &Mutex<Shared>,
    policy: &str,
) -> std::io::Result<bool> {
    if !off(policy) {
        return Ok(true);
    }
    tracing::warn!("standing up — no pad needed (robot.enable)");
    let call = proto::Call::RobotEnable(proto::EnableParams {
        on: true,
        toggle: false,
    });
    let accepted = request(commands, next_id, &call)?
        .and_then(|r| r.result_as::<proto::IntentResult>().ok())
        .is_some_and(|r| r.accepted);
    if !accepted {
        return Ok(false);
    }
    let deadline = Instant::now() + STAND_UP;
    while Instant::now() < deadline {
        let (state, lost) = latest(shared);
        if lost {
            return Err(std::io::Error::other("robotd closed the state stream"));
        }
        if state.as_ref().is_some_and(|s| !off(&s.policy)) {
            break;
        }
        // Switched off while it was coming up: stop waiting, the loop takes it from there.
        if state.is_some_and(|s| !s.autonomous) {
            break;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok(true)
}

/// The duck on its own was just switched on. Stands the robot up — except the first time this
/// process sees the switch on, with the same `robotd` it already stood the robot up with: that is
/// this unit alone restarting (a crash), and somebody may have stopped the robot since. A `robotd`
/// that restarted (an update restarts both) came back limp on its own, and is stood up again.
/// `docs/design/autonomous.md` §2.
fn switched_on(
    commands: &mut UnixStream,
    next_id: &mut u64,
    shared: &Mutex<Shared>,
    state_dir: &Path,
    state: &Latest,
    first_sight: bool,
) -> std::io::Result<()> {
    let marker = state_dir.join("started");
    let boot = boot_id();
    if first_sight && stood_up_on(&marker, boot.as_deref(), state.robotd_started_s) {
        tracing::warn!(
            policy = %state.policy,
            "already stood up with this robotd — leaving the policy as it is (Start on the pad, or \
             robotctl autonomous off then on, stands it up)"
        );
        return Ok(());
    }
    let mark = instance(boot.as_deref().unwrap_or_default(), state.robotd_started_s);
    // Not marked when refused: the next switch-on, or the next start of this unit, tries again.
    if stand_up(commands, next_id, shared, &state.policy)?
        && let Err(e) = std::fs::write(&marker, mark)
    {
        tracing::warn!(error = %e, path = %marker.display(), "cannot remember the stand-up");
    }
    Ok(())
}

/// Ask `robotd` for a switch, answered. A refusal is logged by [`request`].
fn switch(commands: &mut UnixStream, next_id: &mut u64, call: proto::Call) -> std::io::Result<()> {
    request(commands, next_id, &call).map(|_| ())
}

fn laser_switch(active: bool) -> proto::Call {
    proto::Call::RobotLaserTrack(proto::LaserTrackParams { active })
}

/// Whether to ask `robotd` to switch laser tracking to `want` now. A change of mind goes out at
/// once; only the same request, not taken, waits to be asked again — [`SWITCH_RETRY`] for on,
/// [`SWITCH_OFF_RETRY`] for off, which is how the legs come back at an edge. Holding a change back
/// would leave `robotd` following the dot through a brace or a petting that starts within
/// [`SWITCH_RETRY`] of the laser coming on.
fn ask_laser(asked: Option<(bool, Instant)>, want: bool, now: Instant) -> bool {
    let again = if want { SWITCH_RETRY } else { SWITCH_OFF_RETRY };
    asked.is_none_or(|(was, at)| was != want || now.duration_since(at) > again)
}

fn chorale_switch(active: bool) -> proto::Call {
    proto::Call::RobotChorale(proto::ChoraleParams {
        active,
        piece: None,
    })
}

fn fetch_switch(on: bool) -> proto::Call {
    proto::Call::RobotFetch(proto::FetchParams { stop: !on })
}

/// Whose fetch is running. The brain's own is asked for once and stopped for as long as it takes;
/// one anybody else started is theirs, as a ball game is.
#[derive(Debug, Default)]
struct FetchHold {
    /// The brain asked for one, and has not let go of it since.
    asked: bool,
    /// The brain let go of its own: until `robot.state` says it ended, it is still not somebody
    /// else's.
    released: Option<Instant>,
    stopped: Option<Instant>,
}

impl FetchHold {
    /// The fetch `robot.state` says is running was started by somebody else.
    fn theirs(&mut self, running: bool, now: Instant) -> bool {
        if !running
            && self
                .released
                .is_some_and(|at| now.duration_since(at) >= SWITCH_OFF_RETRY)
        {
            self.released = None;
        }
        running
            && !self.asked
            && !self
                .released
                .is_some_and(|at| now.duration_since(at) < SWITCH_RETRY)
    }

    /// What to tell `robotd` this tick: start, stop, or nothing.
    fn ask(&mut self, want: bool, running: bool, now: Instant) -> Option<bool> {
        if want {
            let first = !std::mem::replace(&mut self.asked, true);
            return (first && !running).then_some(true);
        }
        if std::mem::take(&mut self.asked) {
            self.released = Some(now);
            self.stopped = None;
        }
        // A fetch asked for a tick ago may not show yet, so the first stop goes out regardless.
        let due = match self.stopped {
            None => true,
            Some(at) => running && now.duration_since(at) > SWITCH_OFF_RETRY,
        };
        if self.released.is_some() && due {
            self.stopped = Some(now);
            return Some(false);
        }
        None
    }
}

fn soccer_switch(on: bool) -> proto::Call {
    proto::Call::RobotSoccer(proto::SoccerParams {
        active: on,
        autonomous: on,
    })
}

/// How long after the brain last wanted its light the light goes off; and the one for the dark, which
/// stays on through a skill, a hand or the pad.
const LIGHT_LINGER: Duration = Duration::from_millis(60);
const NIGHT_LINGER: Duration = Duration::from_secs(60);

fn flashlight(level: Option<f64>) -> proto::Call {
    proto::Call::RobotFlashlight(proto::FlashlightParams {
        on: level.is_some(),
        brightness: level,
        ..proto::FlashlightParams::default()
    })
}

/// The beak reads shut further than on anything held.
fn jaw_empty(state: &Latest, params: &robotd_params::Params) -> bool {
    state
        .jaw_rad
        .is_some_and(|rad| rad.to_degrees() < params.fetch.held_mouth_deg - JAW_EMPTY_BELOW_DEG)
}

/// How the duck was when somebody reserved the robot, to carry on from there.
struct Aside {
    stood: bool,
    carried: bool,
}

/// How long the duck may stay labelled seated after it was asked to stand back up.
const RISE_WITHIN: Duration = Duration::from_secs(2);

/// The tick loop.
fn drive(
    args: &Args,
    params: &robotd_params::Params,
    commands: &mut UnixStream,
    next_id: &mut u64,
    shared: &Mutex<Shared>,
    abilities: Abilities,
    first_sight: bool,
) -> std::io::Result<()> {
    let seed = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0x5eed, |d| d.as_nanos() as u64);
    // The pad's full stick, so the duck on its own never goes faster — or slower — than the
    // person holding the pad could make it. Read once, like the rest of `[autonomous]`.
    let mut hands = kinematics::hand::Tracker::new(kinematics::offer::tracker_config(
        kinematics::offer::Config::default().leave_m + 0.10,
    ));
    let mut brain = brain::Brain::new(params.pad_drive.vx_max, params.pad_drive.vyaw_max, seed);
    let persona = personality::Personality::of_this_duck(&params.personality);
    tracing::info!(%persona, "who this duck is");
    brain.set_personality(persona);
    let period = Duration::from_secs_f64(1.0 / f64::from(args.hz));
    let mut last_tick = Instant::now();
    // The pad: when its twist was last live, and whether the brain is standing aside for it.
    let mut pad_at: Option<Instant> = None;
    let mut yielded = false;
    let mut aside: Option<Aside> = None;
    let mut rising_until: Option<Instant> = None;
    // What the microphone had counted, and until when what it hears is the duck itself.
    let mut heard_before: Option<proto::HearingState> = None;
    let mut quiet_until = Instant::now();
    let mut wheee_on = false;
    let mut posing = false;
    let mut idle_reason: Option<&'static str> = None;
    let mut frame: Vec<u8> = Vec::with_capacity(512);
    // The autonomy switch as last seen; `None` before the first state frame.
    let mut was_on: Option<bool> = None;
    // Autonomous soccer was switched on by the brain, so it is the brain's to switch off. A game
    // somebody else started (the pad's D-pad down) is theirs, and the brain stands aside for it.
    let mut soccer_mine = false;
    let mut external_soccer = false;
    // When each switch was last asked for (and, for the laser, which way), so a refusal is not
    // asked again fifty times a second.
    let mut laser_asked: Option<(bool, Instant)> = None;
    let mut soccer_asked: Option<Instant> = None;
    // When the brain last switched its own game off: `robot.state` can still say on for a frame
    // or two, and that is not somebody else's game.
    let mut soccer_released: Option<Instant> = None;
    let mut fetch = FetchHold::default();
    let mut external_fetch = false;
    let mut object_asked: Option<Instant> = None;
    // After a fall: watching the get-up, or resetting it. See [`Recovery`].
    let mut recovery = Recovery::Idle;
    // Playing dead: since when, and how many of its sounds it has made.
    let mut dead: Option<(Instant, usize)> = None;
    // The map: the last grid handed to the brain, and the novelty grid kept across reboots.
    let mut grid_seq = 0u64;
    let visits_path = args.state_dir.join("visits.json");
    let restored = load_visits(&visits_path);
    if !restored.is_empty() {
        tracing::info!(
            cells = restored.len(),
            "remembering where the duck has been"
        );
        brain.restore_visits(restored);
    }
    let ducks_path = args.state_dir.join("ducks.json");
    let known = load_ducks(&ducks_path);
    if !known.is_empty() {
        tracing::info!(ducks = known.len(), "remembering the ducks it has met");
    }
    brain.restore_ducks(known);
    let circle_path = args.state_dir.join("circle.json");
    let circle = load_circle(&circle_path);
    tracing::info!(
        lessons = circle.lessons,
        chance = format!("{:.2}", circle.chance(persona.cunning)),
        "the circle game: what it has learned"
    );
    brain.restore_circle(circle);
    let mut visits_saved = Instant::now();
    // The flashlight, when the brain lit it: how bright, and when it last wanted it.
    let mut lit: Option<(f64, Instant)> = None;
    // A song: whether the chorale up is the brain's own, and when it last asked.
    let mut chorale_mine = false;
    let mut chorale_asked: Option<(bool, Instant)> = None;

    loop {
        let tick = Instant::now();
        let dt = tick.duration_since(last_tick).as_secs_f64().min(0.1);
        last_tick = tick;

        let (state, lost) = latest(shared);
        // Whatever took the robot from the brain, its light does not stay on behind it.
        if lit.is_some_and(|(level, at)| {
            let night = level == brain::NIGHT_LIGHT && state.as_ref().is_some_and(|s| s.autonomous);
            tick.duration_since(at) > if night { NIGHT_LINGER } else { LIGHT_LINGER }
        }) {
            lit = None;
            switch(commands, next_id, flashlight(None))?;
        }
        if lost {
            return Err(std::io::Error::other("robotd closed the state stream"));
        }
        let Some(state) = state else {
            std::thread::sleep(period);
            continue;
        };

        // The microphone's counters move whether or not the brain is listening; keep up with them
        // so a backlog is never delivered as a burst of fresh events later.
        let heard = match (heard_before, state.hearing) {
            (Some(before), Some(now)) if tick >= quiet_until => {
                if now.noises != before.noises {
                    Some(brain::Heard::Noise)
                } else if now.voices != before.voices {
                    Some(brain::Heard::Voice)
                } else {
                    None
                }
            }
            _ => None,
        };
        heard_before = state.hearing;

        // The switch. Edges only: switched on stands the robot up, switched off stops it and
        // hands back the camera; in between, off is silence.
        if was_on.is_none() && state.ball.on {
            // A game already running when this process starts is most likely its own, from before
            // a restart — nobody would know to switch it off otherwise. Adopted, so the brain
            // (not in BallPlay) switches it off.
            soccer_mine = true;
        }
        if was_on != Some(state.autonomous) {
            if state.autonomous {
                tracing::warn!("the duck is on its own");
                switched_on(
                    commands,
                    next_id,
                    shared,
                    &args.state_dir,
                    &state,
                    first_sight && was_on.is_none(),
                )?;
                brain.reset();
            } else if was_on.is_some() {
                tracing::warn!("the duck on its own is switched off — standing still");
                for call in [
                    proto::Call::RobotMove(proto::MoveParams::default()),
                    proto::Call::RobotMouth(proto::MouthParams { open: 0.0 }),
                ] {
                    commands.write_all(&line_of(&proto::Request::notify(&call))?)?;
                }
                if posing {
                    let rest = proto::Call::RobotPose(proto::PoseParams {
                        active: false,
                        ..Default::default()
                    });
                    commands.write_all(&line_of(&proto::Request::notify(&rest))?)?;
                }
                if wheee_on {
                    let quiet = proto::Call::RobotSound(proto::SoundParams {
                        tag: proto::SoundTag::Wheee,
                        hold: Some(false),
                        muffled: false,
                    });
                    commands.write_all(&line_of(&proto::Request::notify(&quiet))?)?;
                }
                commands.flush()?;
                // Kept for the next session, which starts a fresh brain.
                if let Some(visits) = brain.visits_in_map() {
                    save_visits(&visits_path, visits);
                }
                if fetch.ask(false, state.fetch.running, tick).is_some() {
                    switch(commands, next_id, fetch_switch(false))?;
                }
                // The laser and the brain's ball game: `robotd` switches them off with the switch.
                // The session ends; the streams close.
                return Ok(());
            } else {
                // Switched off between the ask and the first frame.
                return Ok(());
            }
            was_on = Some(state.autonomous);
        }

        // Somebody has the robot to themselves: the photo. Everything let go of once, then not a word
        // until they give it back. `robotd` has ended the emotion, the fetch and the games already.
        if let Some(by) = &state.reserved {
            if aside.is_none() {
                tracing::warn!(by = %by, "the robot is reserved — dropping everything");
                aside = Some(Aside {
                    stood: !seated(&state.policy),
                    carried: brain.carries(),
                });
                recovery = Recovery::Idle;
                for call in [
                    proto::Call::RobotMove(proto::MoveParams::default()),
                    proto::Call::RobotMouth(proto::MouthParams { open: 0.0 }),
                    proto::Call::RobotPose(proto::PoseParams {
                        active: false,
                        ..Default::default()
                    }),
                ] {
                    commands.write_all(&line_of(&proto::Request::notify(&call))?)?;
                }
                if wheee_on {
                    let quiet = proto::Call::RobotSound(proto::SoundParams {
                        tag: proto::SoundTag::Wheee,
                        hold: Some(false),
                        muffled: false,
                    });
                    commands.write_all(&line_of(&proto::Request::notify(&quiet))?)?;
                }
                commands.flush()?;
                wheee_on = false;
                posing = false;
                soccer_mine = false;
                soccer_released = Some(tick);
                if std::mem::take(&mut chorale_mine) {
                    switch(commands, next_id, chorale_switch(false))?;
                }
                if fetch.ask(false, state.fetch.running, tick).is_some() {
                    switch(commands, next_id, fetch_switch(false))?;
                }
                if lit.take().is_some() {
                    switch(commands, next_id, flashlight(None))?;
                }
            }
            sleep_rest(period, tick);
            continue;
        }
        if let Some(was) = aside.take() {
            tracing::warn!("the robot is given back — the duck takes back over");
            brain.reset();
            // What the microphone counted was the shutter and the people posing.
            quiet_until = tick + SELF_AUDIO;
            if was.carried && !jaw_empty(&state, params) {
                brain.fetched_elsewhere(true);
            }
            // The tag's sequence sits the robot down. Seated, the brain would take a nap.
            if was.stood && seated(&state.policy) {
                skill(commands, next_id, "sit_toggle")?;
                rising_until = Some(tick + RISE_WITHIN);
            }
        }
        if rising_until.is_some_and(|until| tick < until) && seated(&state.policy) {
            sleep_rest(period, tick);
            continue;
        }
        rising_until = None;

        // The pad is driving: say nothing at all, so it has the head, mouth and voice too.
        let pad_live = state.source.as_deref() == Some("padd") && !state.deadman;
        if pad_live {
            pad_at = Some(tick);
        }
        if pad_at.is_some_and(|at| tick.duration_since(at) < PAD_GRACE) {
            if !yielded {
                tracing::warn!("the pad is driving — standing aside");
                yielded = true;
                // Whatever the get-up was, the pad's person has the robot now.
                recovery = Recovery::Idle;
                wheee_on = false;
                posing = false;
                // A game the brain started would take the legs back the moment the stick is
                // centred: the pad's person did not ask for it.
                if soccer_mine {
                    switch(commands, next_id, soccer_switch(false))?;
                    soccer_mine = false;
                }
                // Nor would a fetch wait for the stick to move: the person has the robot.
                if fetch.ask(false, state.fetch.running, tick).is_some() {
                    switch(commands, next_id, fetch_switch(false))?;
                }
            }
            sleep_rest(period, tick);
            continue;
        }
        if yielded {
            tracing::warn!("the pad let go — the duck takes back over");
            yielded = false;
            brain.reset();
        }
        // Somebody else's ball game — the pad's D-pad down — is theirs until it ends. The brain's
        // own switch-off is still landing until robotd first says off, for at most `SWITCH_RETRY`;
        // a game on after that is somebody else's, however soon.
        if !state.ball.on {
            soccer_released = None;
        }
        let releasing = soccer_released.is_some_and(|at| tick.duration_since(at) < SWITCH_RETRY);
        if state.ball.on && !soccer_mine && !releasing {
            if !external_soccer {
                tracing::warn!("playing soccer by somebody else's say — standing aside");
                external_soccer = true;
                wheee_on = false;
                posing = false;
            }
            sleep_rest(period, tick);
            continue;
        }
        if external_soccer {
            tracing::warn!("the game is over — the duck takes back over");
            external_soccer = false;
            brain.reset();
        }

        // A fetch somebody else started (`robotctl robot fetch`, the console) is theirs too. Not a
        // word meanwhile: the laser, a twist or the beak would each spoil it.
        if fetch.theirs(state.fetch.running, tick) {
            if !external_fetch {
                tracing::warn!("fetching by somebody else's say — standing aside");
                external_fetch = true;
                wheee_on = false;
                posing = false;
                if state.laser.on {
                    switch(commands, next_id, laser_switch(false))?;
                }
            }
            sleep_rest(period, tick);
            continue;
        }
        if external_fetch {
            tracing::warn!(
                held = state.fetch.held,
                "the fetch is over — the duck takes back over"
            );
            external_fetch = false;
            brain.reset();
            brain.fetched_elsewhere(state.fetch.held);
        }

        // Down after a fall, with the policy trying to get it up. Given `getup.rs`'s timeout,
        // then the policy cut so the robot settles into its init pose, then given back for a
        // second try; after that, torque off and a call for help. Before the `off` check below:
        // during the cut, the policy is off because `autod` turned it off.
        let secs = |since: Instant| tick.duration_since(since).as_secs_f64();
        recovery = match recovery {
            // Not while a fetch runs: a missed grasp tips the duck onto its beak, and `robotd` gets
            // it up and tries again on footsteps, which read as down here — the watch would cut the
            // legs under the second try. A fall it cannot get out of ends the fetch.
            Recovery::Idle if state.fallen && standing(&state.policy) && !state.fetch.running => {
                tracing::warn!("down — the policy is getting the duck up");
                Recovery::Watching {
                    g: getup::Getup::new(getup::Timing::default()),
                    since: tick,
                }
            }
            Recovery::Idle => Recovery::Idle,
            // Somebody else turned the policy off (Start, Select): theirs now.
            Recovery::Watching { .. } if matches!(state.policy.as_str(), "held" | "homing") => {
                tracing::warn!(policy = %state.policy, "the policy went off during the get-up — leaving it");
                Recovery::Idle
            }
            Recovery::Watching { mut g, since } => {
                // A robot going over again mid-try is down, whatever the label says.
                match g.tick(secs(since), state.fallen || !standing(&state.policy)) {
                    getup::Verdict::Waiting => Recovery::Watching { g, since },
                    getup::Verdict::GotUp {
                        seconds,
                        after_reset,
                    } => {
                        tracing::warn!(seconds, after_reset, "up again");
                        brain.reset();
                        Recovery::Idle
                    }
                    getup::Verdict::Reset => {
                        tracing::warn!(
                            timeout_s = g.timing.timeout,
                            reset_s = g.timing.reset,
                            "still down — back to the init pose, then trying again"
                        );
                        let off = proto::Call::RobotEnable(proto::EnableParams {
                            on: false,
                            toggle: false,
                        });
                        switch(commands, next_id, off)?;
                        let until = tick + Duration::from_secs_f64(g.timing.reset);
                        Recovery::Cut { g, since, until }
                    }
                    getup::Verdict::GaveUp => {
                        tracing::warn!(
                            "still down after the reset — torque off; it needs a hand (Start on the \
                             pad once it is back on its feet)"
                        );
                        switch(commands, next_id, proto::Call::RobotRelax)?;
                        let ask = proto::Call::RobotSound(proto::SoundParams {
                            tag: proto::SoundTag::Inquire,
                            hold: None,
                            muffled: false,
                        });
                        commands.write_all(&line_of(&proto::Request::notify(&ask))?)?;
                        commands.flush()?;
                        Recovery::Idle
                    }
                }
            }
            Recovery::Cut { g, since, until } if tick < until => Recovery::Cut { g, since, until },
            Recovery::Cut { mut g, since, .. } => {
                let on = proto::Call::RobotEnable(proto::EnableParams {
                    on: true,
                    toggle: false,
                });
                switch(commands, next_id, on)?;
                g.resumed(secs(since));
                Recovery::Watching { g, since }
            }
        };
        if !matches!(recovery, Recovery::Idle) {
            sleep_rest(period, tick);
            continue;
        }

        if off(&state.policy) {
            if idle_reason != Some("off") {
                tracing::warn!(
                    policy = %state.policy,
                    "the policy is not driving — waiting (Start on the pad turns it on)"
                );
                idle_reason = Some("off");
            }
            if state.policy == "held" {
                // Set down somewhere else, perhaps: what was around it is not any more.
                brain.picked_up();
                let mut shared = shared.lock().unwrap_or_else(|p| p.into_inner());
                shared.model.forget();
            }
            sleep_rest(period, tick);
            continue;
        }
        idle_reason = None;

        // On its back: the brain waits for it to be up, and the death goes on without it. From the
        // label alone, so it dies the same told from the pad.
        if state.policy == PLAY_DEAD {
            let (since, mut said) = *dead.get_or_insert((tick, 0));
            let t = tick.duration_since(since).as_secs_f64();
            let f = shot::dead(t);
            frame.clear();
            let mut calls = vec![
                proto::Call::RobotHead(proto::HeadParams {
                    neck_pitch: f.head[0],
                    head_pitch: -f.head[1],
                    head_yaw: f.head[2],
                    head_roll: f.head[3],
                    alpha: abilities.head_alpha.then_some(f.alpha),
                }),
                proto::Call::RobotMouth(proto::MouthParams { open: f.mouth }),
            ];
            if let Some(&(at, sound)) = shot::DEAD_SOUNDS.get(said)
                && t >= at
            {
                said += 1;
                quiet_until = tick + SELF_AUDIO;
                calls.push(proto::Call::RobotSound(proto::SoundParams {
                    tag: tag_of(sound),
                    hold: None,
                    muffled: false,
                }));
            }
            for call in &calls {
                serde_json::to_writer(&mut frame, &proto::Request::notify(call))?;
                frame.push(b'\n');
            }
            commands.write_all(&frame)?;
            dead = Some((since, said));
            sleep_rest(period, tick);
            continue;
        }
        if dead.is_some() && standing(&state.policy) && !state.fallen {
            dead = None;
            brain.risen();
        }

        let sitting = seated(&state.policy);
        let busy = state.fallen || !(standing(&state.policy) || sitting);
        let (obstacle, ways, footing) = {
            let shared = shared.lock().unwrap_or_else(|p| p.into_inner());
            let model = &shared.model;
            (
                model.summary(&state.sample),
                model.ways(&state.sample),
                model.footing(&state.sample),
            )
        };
        let fix = {
            let mut s = shared.lock().unwrap_or_else(|p| p.into_inner());
            if let Some((grid, seq)) = s.grid.as_ref()
                && *seq != grid_seq
            {
                grid_seq = *seq;
                brain.set_grid(Arc::clone(grid));
            }
            match s.map {
                Some((fix, at)) if tick.duration_since(at) < MAP_STALE => fix,
                Some(_) => {
                    s.map = None;
                    brain::MapFix::Off
                }
                None => brain::MapFix::Off,
            }
        };
        if tick.duration_since(visits_saved) >= VISITS_EVERY {
            visits_saved = tick;
            if let Some(visits) = brain.visits_in_map() {
                save_visits(&visits_path, visits);
            }
            if let Some(known) = brain.known_ducks() {
                save_ducks(&ducks_path, &known);
            }
        }
        if let Some(circle) = brain.circle_news() {
            save_circle(&circle_path, &circle);
        }
        let seen = std::mem::take(&mut shared.lock().unwrap_or_else(|p| p.into_inner()).sightings);
        if !seen.is_empty() {
            brain.see(&seen);
        }
        let hands_seen = std::mem::take(
            &mut shared
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .hand_sightings,
        );
        if !hands_seen.is_empty() {
            brain.see_hands(&hands_seen);
        }
        let hand = {
            let shared = shared.lock().unwrap_or_else(|p| p.into_inner());
            shared
                .depth
                .as_ref()
                .filter(|(.., at)| tick.duration_since(*at) < HAND_STALE)
                .and_then(|(mm, status, _)| hands.track(mm, status, tick))
        };
        // Read on its own line: the lock in the literal below lives to the end of it, and a second
        // one there would wait for itself.
        let held = shared
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .held
            .filter(|(_, at)| tick.duration_since(*at) < HELD_STALE)
            .map(|(h, _)| h);
        let world = brain::World {
            busy,
            petting: state.hearing.is_some_and(|h| h.petting),
            heard,
            can_ground_pick: abilities.ground_pick,
            can_sit_stand: abilities.sit_stand,
            sitting,
            obstacle,
            ways,
            footing,
            gyro: state.gyro,
            camera_ms: shared.lock().unwrap_or_else(|p| p.into_inner()).camera_ms,
            pose: state.sample.pose,
            laser: state.laser,
            ball: state.ball,
            map: fix,
            can_fetch: abilities.fetch,
            fetch: state.fetch,
            object: state.object,
            held,
            jaw_empty: jaw_empty(&state, params),
            ducks: state
                .ducks
                .iter()
                .map(|d| ducks::Heard {
                    id: d.id,
                    rssi: d.rssi,
                    willing: d.willing,
                })
                .collect(),
            chorale_on: state.chorale.is_some(),
            chorale_beats: state.chorale.as_ref().and_then(|c| c.beats),
            unix: unix_now(),
            offer: brain::OfferInput {
                hand,
                jaw_rad: state.jaw_rad,
                jaw_target_rad: state.jaw_target_rad,
                jaw_ma: state.jaw_ma,
            },
        };
        let step = brain.step(dt, &world);
        {
            let mut s = shared.lock().unwrap_or_else(|p| p.into_inner());
            s.looking = !step.hands_off;
            s.eyeing = step.eyeing;
            if !step.eyeing {
                s.held = None;
            }
        }

        // Before the `busy` below: most of a fetch is busy, and stopping it at an edge cannot wait
        // for it to finish.
        if let Some(on) = fetch.ask(step.fetch, state.fetch.running, tick) {
            tracing::info!(on, "fetch");
            switch(commands, next_id, fetch_switch(on))?;
        }

        if let Some(level) = step.light {
            if lit.is_none_or(|(was, _)| was != level) {
                switch(commands, next_id, flashlight(Some(level)))?;
            }
            lit = Some((level, tick));
        } else if lit.is_some() {
            lit = None;
            switch(commands, next_id, flashlight(None))?;
        }

        if busy {
            // Something else owns the robot. A head target now would yank it mid-skill. The one
            // exception is the beak, when the brain's own ground pick is putting something down
            // gently: robotd keeps the mouth live through a ground pick for exactly this.
            if step.mouth_in_skill {
                frame.clear();
                serde_json::to_writer(
                    &mut frame,
                    &proto::Request::notify(&proto::Call::RobotMouth(proto::MouthParams {
                        open: step.mouth,
                    })),
                )?;
                frame.push(b'\n');
                commands.write_all(&frame)?;
            }
            sleep_rest(period, tick);
            continue;
        }

        // The camera's two jobs, held to what the brain wants. Soccer first: switching it off is
        // what lets the laser come back on (`robotd` runs one at a time).
        let retry_after = |asked: Option<Instant>, after: Duration| {
            asked.is_none_or(|at| tick.duration_since(at) > after)
        };
        let retry = |asked: Option<Instant>| retry_after(asked, SWITCH_RETRY);
        if step.soccer && !state.ball.on && retry(soccer_asked) {
            tracing::info!("looking for the ball (autonomous soccer on)");
            switch(commands, next_id, soccer_switch(true))?;
            soccer_mine = true;
            soccer_asked = Some(tick);
        } else if !step.soccer && soccer_mine {
            // A game asked for a tick ago may not show in `robot.state` yet, and it can end that
            // soon: at an edge.
            if state.soccer_mode || !retry(soccer_asked) {
                switch(commands, next_id, soccer_switch(false))?;
            }
            soccer_mine = false;
            soccer_released = Some(tick);
        }
        if step.laser != state.laser.on && !step.soccer && ask_laser(laser_asked, step.laser, tick)
        {
            tracing::info!(on = step.laser, "laser tracking");
            switch(commands, next_id, laser_switch(step.laser))?;
            laser_asked = Some((step.laser, tick));
        }

        // One write for the tick's continuous intents: they describe one instant.
        frame.clear();
        let mut push = |call: &proto::Call| -> std::io::Result<()> {
            serde_json::to_writer(&mut frame, &proto::Request::notify(call))?;
            frame.push(b'\n');
            Ok(())
        };
        // While `robotd` chases the dot or the ball, the twist and the head go out as exact zeros:
        // `robotd` reads a zero twist and a centred head as nobody asking, and gives both to the
        // chase at once — where staying silent would leave the last nonzero command winning until
        // it went stale. The quack's head toss stays out of it for the same reason.
        let head = if step.hands_off { [0.0; 4] } else { step.head };
        push(&proto::Call::RobotMove(proto::MoveParams {
            vx: step.cmd[0],
            vy: step.cmd[1],
            vyaw: step.cmd[2],
        }))?;
        push(&proto::Call::RobotHead(proto::HeadParams {
            neck_pitch: head[0],
            // The brain's pitch is "positive = up"; the alpha's +head_pitch looks down.
            head_pitch: -head[1],
            head_yaw: head[2],
            head_roll: head[3],
            alpha: (abilities.head_alpha && !step.hands_off).then_some(step.head_alpha),
        }))?;
        push(&proto::Call::RobotMouth(proto::MouthParams {
            open: step.mouth,
        }))?;
        // Body pose works on the velstand gait as well as on a standing network, so it goes out
        // whenever the brain poses, and once more with `active: false` when it stops.
        if step.body_active || posing {
            push(&proto::Call::RobotPose(proto::PoseParams {
                z: step.body[0],
                pitch: step.body[1],
                roll: step.body[2],
                active: step.body_active,
            }))?;
            posing = step.body_active;
        }
        if let Some(sound) = step.sound {
            quiet_until = tick + SELF_AUDIO;
            push(&proto::Call::RobotSound(proto::SoundParams {
                tag: tag_of(sound),
                hold: None,
                muffled: step.muffled,
            }))?;
        }
        if step.wheee || wheee_on {
            if step.wheee {
                quiet_until = tick + SELF_AUDIO;
            }
            push(&proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Wheee,
                hold: Some(step.wheee),
                muffled: step.muffled,
            }))?;
            wheee_on = step.wheee;
        }
        commands.write_all(&frame)?;
        commands.flush()?;

        if step.look_for_objects
            && !state.object_theirs
            && object_asked.is_none_or(|at| tick.duration_since(at) >= OBJECT_ASK)
        {
            object_asked = Some(tick);
            let look = proto::Call::RobotObject(proto::ObjectAskParams {
                hold_ms: Some(OBJECT_HOLD_MS),
                head: Some("off".to_owned()),
                truth_m: None,
            });
            // Answered, not a notification: `robotd` takes it no other way.
            switch(commands, next_id, look)?;
        }

        if let Some((emotion, secs)) = step.emotion {
            quiet_until = tick + Duration::from_secs_f64(secs) + SELF_AUDIO;
            skill(commands, next_id, emotion)?;
        }
        if step.ground_pick {
            skill(commands, next_id, "ground_pick")?;
        }
        if let Some(why) = step.photo {
            snap(args.nfc_socket.clone(), why);
        }
        if step.sit_toggle {
            skill(commands, next_id, "sit_toggle")?;
        }
        if step.play_dead {
            skill(commands, next_id, PLAY_DEAD)?;
        }
        // A song: the chorale on while the brain wants it, and off again — only the brain's own:
        // one somebody started by hand is theirs.
        let up = state.chorale.is_some();
        let again = |want: bool| {
            chorale_asked
                .is_none_or(|(w, at): (bool, Instant)| w != want || at.elapsed() > SWITCH_RETRY)
        };
        if step.chorale && !up && again(true) {
            switch(commands, next_id, chorale_switch(true))?;
            chorale_asked = Some((true, tick));
            chorale_mine = true;
        } else if !step.chorale && chorale_mine {
            if !up {
                chorale_mine = false;
            } else if again(false) {
                switch(commands, next_id, chorale_switch(false))?;
                chorale_asked = Some((false, tick));
            }
        }

        sleep_rest(period, tick);
    }
}

/// One notification or request as the line it goes out as.
fn line_of(request: &proto::Request) -> std::io::Result<Vec<u8>> {
    let mut line = serde_json::to_vec(request)?;
    line.push(b'\n');
    Ok(line)
}

fn sleep_rest(period: Duration, tick: Instant) {
    if let Some(remaining) = period.checked_sub(tick.elapsed()) {
        std::thread::sleep(remaining);
    }
}

/// Ask for a skill, answered: a refusal is logged with its reason by [`request`].
fn skill(commands: &mut UnixStream, next_id: &mut u64, name: &str) -> std::io::Result<()> {
    let call = proto::Call::RobotDo(proto::DoParams {
        skill: name.to_owned(),
        command: None,
    });
    request(commands, next_id, &call).map(|_| ())
}

/// Send a request and read its answer, on a connection that carries nothing else.
fn request(
    stream: &mut UnixStream,
    next_id: &mut u64,
    call: &proto::Call,
) -> std::io::Result<Option<proto::Response>> {
    let id = proto::Id::Number(*next_id);
    *next_id += 1;
    let mut line = serde_json::to_vec(&proto::Request::call(id, call))?;
    line.push(b'\n');
    stream.write_all(&line)?;
    stream.flush()?;

    let mut reader = BufReader::new(stream.try_clone()?);
    let mut answer = String::new();
    if reader.read_line(&mut answer)? == 0 {
        return Err(std::io::Error::other("robotd closed the connection"));
    }
    match serde_json::from_str::<proto::Response>(&answer) {
        Ok(response) => {
            if let Some(error) = &response.error {
                tracing::warn!(code = error.code, message = %error.message, "refused");
            } else if let Ok(result) = response.result_as::<proto::IntentResult>()
                && !result.accepted
            {
                tracing::warn!(reason = ?result.reason, "not accepted");
            }
            Ok(Some(response))
        }
        Err(e) => {
            tracing::warn!(error = %e, raw = %answer.trim(), "unparsable answer");
            Ok(None)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A second of robot at 50 Hz, the head yaw at `yaw(t)` seconds.
    fn history(yaw: impl Fn(f64) -> f64) -> obstacle::History {
        swaying(yaw, |_| 0.0)
    }

    /// The same, the trunk pitched by `tilt(t)` radians.
    fn swaying(yaw: impl Fn(f64) -> f64, tilt: impl Fn(f64) -> f64) -> obstacle::History {
        let mut h = obstacle::History::default();
        for k in 0..50 {
            let t = f64::from(k) * 0.02;
            h.push(obstacle::Sample {
                t_ns: (t * 1e9) as u64,
                head: [0.0, 0.0, yaw(t), 0.0],
                gravity: [9.81 * tilt(t).sin(), 0.0, -9.81 * tilt(t).cos()],
                trunk_height_m: Some(0.12),
                pose: [0.0; 3],
            });
        }
        h
    }

    /// Motion counts only from looks the robot was still for: a calm head's drift is still, a
    /// glance is not, and a look with nothing to compare with is not.
    #[test]
    fn motion_counts_only_when_the_robot_was_still() {
        let newest = 980_000_000;
        let calm = history(|t| 0.01 * t);
        assert!(look_in(&calm, newest, 10.0, Some(0.2)).unwrap().1);
        let glance = history(|t| 0.8 * t);
        assert!(!look_in(&glance, newest, 10.0, Some(0.2)).unwrap().1);
        assert!(
            !look_in(&calm, newest, 10.0, None).unwrap().1,
            "no gap, nothing compared"
        );
        // Compared with a look older than the history holds: not judged still.
        assert!(!look_in(&calm, newest, 10.0, Some(5.0)).unwrap().1);
    }

    /// Still means still all the way across, body included. The newer look here is at 0.93 s and
    /// the older at 0.73 s.
    #[test]
    fn a_head_that_just_stopped_or_a_swaying_trunk_is_not_still() {
        let newest = 980_000_000;
        // The head was turning until 0.68 s and has not moved since: both looks see the same
        // joints, and the older one was taken a frame after the stop.
        let stopped = history(|t| 0.8 * t.min(0.68));
        assert!(!look_in(&stopped, newest, 10.0, Some(0.2)).unwrap().1);
        // The same stop, long enough ago.
        let settled = history(|t| 0.8 * t.min(0.4));
        assert!(look_in(&settled, newest, 10.0, Some(0.2)).unwrap().1);
        // A glance away and back between the two looks.
        let flick = history(|t| if (0.8..0.86).contains(&t) { 0.1 } else { 0.0 });
        assert!(!look_in(&flick, newest, 10.0, Some(0.2)).unwrap().1);
        // The head still on a trunk that sways 2 degrees: the camera moved all the same.
        let sway = swaying(|_| 0.0, |t| 0.035 * (12.0 * t).sin());
        assert!(!look_in(&sway, newest, 10.0, Some(0.2)).unwrap().1);
        // A trunk that barely breathes is still.
        let calm = swaying(|_| 0.0, |t| 0.003 * (12.0 * t).sin());
        assert!(look_in(&calm, newest, 10.0, Some(0.2)).unwrap().1);
    }

    /// Switching the laser off a moment after switching it on goes out at once. Held back by
    /// [`SWITCH_RETRY`] as every switch was, a brace or a petting just after the laser came on
    /// was left with `robotd` following the dot. Asking for the same thing again, not taken, still
    /// waits.
    #[test]
    fn a_changed_mind_is_asked_at_once_a_refusal_after_the_wait() {
        let t0 = Instant::now();
        let ms = Duration::from_millis;
        assert!(ask_laser(None, true, t0), "the first ask");
        let asked = Some((true, t0));
        assert!(
            ask_laser(asked, false, t0 + ms(20)),
            "off at once, just after on"
        );
        assert!(!ask_laser(asked, true, t0 + ms(1000)), "on again waits");
        assert!(
            ask_laser(asked, true, t0 + SWITCH_RETRY + ms(1)),
            "and is asked after it"
        );
    }

    /// The marker is per boot and per `robotd`: the same pair is remembered; a new boot, or a
    /// `robotd` restarted since (an update), stands up again; and a machine that cannot say which
    /// boot it is on stands up every time rather than never.
    #[test]
    fn standing_up_is_remembered_per_robotd() {
        let dir = std::env::temp_dir().join(format!("autod-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let marker = dir.join("started");
        assert!(!stood_up_on(&marker, Some("a"), 100), "no marker yet");
        std::fs::write(&marker, instance("a", 100)).unwrap();
        assert!(stood_up_on(&marker, Some("a"), 100));
        assert!(stood_up_on(&marker, Some("a"), 101), "rounding slack");
        assert!(
            !stood_up_on(&marker, Some("a"), 640),
            "robotd restarted: stands up again"
        );
        assert!(
            !stood_up_on(&marker, Some("b"), 100),
            "a new boot stands up again"
        );
        assert!(!stood_up_on(&marker, None, 100));
        std::fs::write(&marker, "a\n").unwrap();
        assert!(
            !stood_up_on(&marker, Some("a"), 100),
            "a marker from before robotd was in it matches nothing"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// The labels the loop publishes, sorted into the three things the brain does about them.
    /// `held` is "no policy drove this tick" — the policy is off — and the brain must not treat it
    /// as busy-and-coming-back, or it would wait to drive a robot somebody switched off.
    #[test]
    fn policy_labels_sort_into_drive_wait_and_off() {
        for label in ["walk", "stand"] {
            assert!(standing(label) && !off(label), "{label}");
        }
        for label in ["held", "homing", "limp_fall", "limp_pose"] {
            assert!(off(label) && !standing(label), "{label}");
        }
        for label in ["ground_pick", "rise", "roulade", "roulade:unwind", "sit"] {
            assert!(!off(label) && !standing(label), "{label}");
        }
        // Seated is neither busy nor off: the nap runs there, and it must be able to stand back up.
        // The twin caught this one — reading `sit` as busy left a napping duck seated for good.
        assert!(seated("sit") && !seated("rise") && !seated("walk"));
    }

    /// The brain's fetch is asked for once, stopped until it has stopped, and never mistaken for
    /// somebody else's while `robot.state` catches up.
    #[test]
    fn whose_fetch_it_is() {
        let t0 = Instant::now();
        let at = |ms| t0 + Duration::from_millis(ms);
        let mut f = FetchHold::default();
        assert_eq!(f.ask(false, false, t0), None, "nothing to stop");
        assert!(f.theirs(true, t0), "one nobody here asked for");
        assert!(!f.theirs(false, t0));

        assert_eq!(f.ask(true, false, at(20)), Some(true));
        assert_eq!(f.ask(true, false, at(40)), None, "once");
        assert!(!f.theirs(true, at(60)));
        // Let go of before `robot.state` showed it: the stop goes out all the same.
        assert_eq!(f.ask(false, false, at(80)), Some(false));
        assert!(!f.theirs(true, at(100)), "it shows up late, still ours");
        assert_eq!(f.ask(false, true, at(120)), None);
        assert_eq!(f.ask(false, true, at(700)), Some(false), "not taken: again");
        assert!(!f.theirs(false, at(800)));
        assert_eq!(f.ask(false, false, at(820)), None);
        assert!(f.theirs(true, at(900)), "the next one is somebody's");
    }
}
