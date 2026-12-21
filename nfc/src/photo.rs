//! What the photo tag does: the robot poses, counts down with its flashlight, takes a picture and
//! sits with its beak open.
//!
//! An e-ink display touched to the reader starts it ([`crate::eink`] says how one is recognised),
//! and so does a tag holding the text [`TAG`], the way a mode tag holds its mode's name. Either
//! runs this sequence, start to end, while the reader waits:
//!
//! 1. A quack, so the person holding the tag knows it was read.
//! 2. Still: laser tracking off (it would walk the robot to a dot) and `robot.stop`. A robot
//!    standing stays standing and a seated one stays seated, which the robot's `robot.state` policy
//!    says. A robot whose policy is not driving (`held`: limp, or stood up by `robot.init`
//!    alone) is started with `robot.enable`, the pad's Start, so the tag works with no pad around;
//!    the sequence waits up to [`START_WITHIN`] for it to stand. A robot in the middle of a skill
//!    has [`FREE_WITHIN`] to finish it; one still busy after that (a rest) is left alone and the
//!    touch ends there.
//!
//!    `nfcd` has the robot to itself from the touch to the end (`robot.reserve`): the duck on its
//!    own drops what it was doing and stands aside, and takes back over after.
//! 3. The head lifts: `robot.look` at a point ahead and above ([`LOOK_UP`], or [`LOOK_UP_SEATED`]
//!    higher still, the seated robot being lower than the face it looks at), and the joints it answers
//!    resent through `robot.head` for as long as the pose must hold, which keeps the idle
//!    look-around from taking the head back after its two seconds.
//! 4. [`COUNTDOWN`] of flashlight blinks at [`BLINK`] brightness, each shorter than the last
//!    ([`blinks`]), then the flash at [`FLASH_AT`] with a quack, a frame from `mediad`, the light
//!    off. Dim on purpose: the light points at the eyes of the person posing, and one LED does
//!    not light a scene anyway.
//! 5. The frame is saved as a JPEG named for the local time, in the photo directory
//!    (`/var/lib/robot/photos` on a robot).
//! 6. [`BEFORE_SIT`] later a standing robot sits; once seated, it opens its beak a little
//!    ([`TAKE_OPEN`]): enough for the display, and no more. A roller refuses to sit, and opens
//!    its beak standing, with no wait for a seat.
//! 7. It waits up to [`EINK_WITHIN`] for an e-ink display in its beak — the reader asked on the
//!    beak's antenna alone — and closes the beak on it.
//! 8. It writes the photo to the display ([`crate::eink`]), a step at a time ([`write`]), rolling
//!    its head side to side in small quick moves with a short quack now and then the whole time:
//!    while the picture goes over and while the display redraws. It gives up after
//!    [`WRITE_WITHIN`]. With no photo to write, it only rolls its head for
//!    [`KEEP`].
//! 9. It lowers its head, opens its beak to let the display go with a little [`LET_GO`] retch —
//!    or a [`LET_GO_FAILED`] when the write failed — closes it [`DROP`] later, and brings its head
//!    back up to the centre. No display in time, and it just closes its beak.
//!
//! **The idle look-around is kept off from the first look to the end.** It starts after two
//! seconds without a `robot.head`, and it is what yawns: a yawn opens the beak, and a glance moves
//! it. So the head is resent every [`HOLD_EVERY`] through every wait, the sitting and the waiting
//! for the display included, which is the only thing that keeps the look-around away.
//!
//! The camera is `mediad`'s local frame socket, the one its console snapshot reads: a raw frame and
//! the angle the camera is mounted at, turned upright here. A robot without a camera running still
//! sits and opens its beak — the pose is half of what the person was promised — and the journal
//! says why there is no picture.
//!
//! **Asked for from a phone (`photo.take`), it is steps 1 to 5 and no more** ([`on_ask`]): the
//! pose, the countdown, the picture, kept — then the head back to the centre, the robot left
//! standing or seated as it was. Sitting and opening the beak are for the display, and a person
//! with a phone in their hand has no display to give it; a duck that sat down after every photo
//! asked from the app would have to be stood up again for the next one.

use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::time::Duration;

use duck_ipc_proto as proto;

use crate::eink;
use crate::ndef::Record;

/// What the tag is written with.
pub const TAG: &str = "take_photo";

/// "Tag read": the same quack a pairing or mode tag gets.
pub const HEARD: proto::SoundTag = crate::pairing::HEARD;

/// From the first blink to the picture.
pub const COUNTDOWN: Duration = Duration::from_secs(5);

/// The countdown's blinks, and the flash, as shares of the flashlight's full brightness.
pub const BLINK: f64 = 0.03;
pub const FLASH_AT: f64 = 0.20;

/// The shutter: a quack as the flash goes on, so the person posing hears the picture taken.
pub const SHUTTER: proto::SoundTag = proto::SoundTag::Chirp;

/// Where the robot looks to let the display fall: down, just ahead of its feet.
pub const LOOK_DOWN: proto::LookParams = proto::LookParams {
    x: 0.4,
    y: 0.0,
    z: -0.4,
    neck_pitch: 0.0,
};

/// How long the robot waits, beak open, for a display in it.
pub const EINK_WITHIN: Duration = Duration::from_secs(60);
/// How often the beak's antenna is asked meanwhile.
const EINK_POLL: Duration = Duration::from_millis(300);
/// The display held in the closed beak, rolling, when there is no photo to write to it.
pub const KEEP: Duration = Duration::from_secs(5);
/// The most a write may take, the redraw included: about 55 s on the bench (2026-11-16).
pub const WRITE_WITHIN: Duration = Duration::from_secs(90);
/// How far the head rolls each side while it holds the display, radians (about 8°).
const ROLL: f64 = 0.14;
/// One roll left and back right.
const ROLL_PERIOD: Duration = Duration::from_millis(500);
/// The quack now and then as the head rolls: the short mouth-trigger one.
pub const ROLL_QUACK: proto::SoundTag = proto::SoundTag::Chirp;
/// One quack every this many sides the head reaches: four over [`KEEP`] rather than twenty. Odd,
/// so they alternate left and right.
const QUACK_EVERY_SIDES: u32 = 5;
/// The sound as the beak lets the display go: a tiny cute retch.
const LET_GO: proto::SoundTag = proto::SoundTag::Bwep;
/// The sound as the beak lets go of a display the photo did not reach: a low tock.
const LET_GO_FAILED: proto::SoundTag = proto::SoundTag::Peck;
/// After the beak starts opening wide, before [`LET_GO`]: for the beak's motor to stop.
const LET_GO_AFTER: Duration = Duration::from_millis(300);
/// How far the beak opens for the display to go in: a share of wide open.
pub const TAKE_OPEN: f64 = 0.35;
/// How often the rolling head is sent: smooth enough at a 500 ms period.
pub const ROLL_STEP: Duration = Duration::from_millis(50);
/// Head down and beak open, for the display to fall, before the beak closes again.
pub const DROP: Duration = Duration::from_millis(1200);
/// After the picture, before the robot sits.
pub const BEFORE_SIT: Duration = Duration::from_secs(1);
/// The head brought back to the centre at the end, before it is let go: sent rather than left to
/// the look-around, which would wait two seconds and then fade in slowly.
const BACK_UP: Duration = Duration::from_millis(800);
/// For the head to go down before the beak opens.
const LOWER: Duration = Duration::from_millis(800);

/// Where a standing robot looks for the picture, trunk frame: a metre ahead and 0.75 m up.
pub const LOOK_UP: proto::LookParams = proto::LookParams {
    x: 1.0,
    y: 0.0,
    z: 0.75,
    neck_pitch: 0.0,
};

/// Where a seated robot looks: higher than [`LOOK_UP`], for the same face from lower down.
pub const LOOK_UP_SEATED: proto::LookParams = proto::LookParams {
    x: 1.0,
    y: 0.0,
    z: 0.95,
    neck_pitch: 0.0,
};

/// A seated robot standing up: `sitstand_rise_s` is 1 s by default, and the policy settles after.
const RISE: Duration = Duration::from_millis(1500);
/// How long a started robot has to come up standing: from limp it ramps torque on and goes to its
/// home pose first.
pub const START_WITHIN: Duration = Duration::from_secs(8);
/// How long a skill under way when the tag is touched has to finish: a ground pick takes a few
/// seconds.
pub const FREE_WITHIN: Duration = Duration::from_secs(8);
/// How often its policy is read meanwhile.
const START_POLL: Duration = Duration::from_millis(250);
/// After `robot.stop`, for the walk to wind down before the pose.
const STILL: Duration = Duration::from_millis(500);
/// For the head to reach the pose before the countdown starts.
const LIFT: Duration = Duration::from_millis(600);
/// How long the light is on before the frame is taken, for the exposure to follow it.
const FLASH: Duration = Duration::from_millis(250);
/// Sitting down: `sitstand_ramp_s` is 2 s by default.
const SIT: Duration = Duration::from_secs(2);
/// The head is resent at least this often while the pose holds; the idle look-around starts after
/// two seconds without one.
const HOLD_EVERY: Duration = Duration::from_millis(400);

/// The first blink's period; the next ones shrink by [`SHRINK`] until shorter than [`FASTEST`].
const SLOWEST: f64 = 1.0;
const SHRINK: f64 = 0.8;
const FASTEST: f64 = 0.06;

/// Whether one of these records is the photo tag. The whole record, surrounding whitespace aside,
/// the same rule as [`crate::ndef::asks_to_pair`].
pub fn in_records(records: &[Record]) -> bool {
    records.iter().any(|r| r.value().trim() == TAG)
}

/// The blink periods of the countdown: a second apart at first, faster and faster, adding up to
/// `total`. Each period is the light on for half of it and off for the other half.
pub fn blinks(total: Duration) -> Vec<Duration> {
    let mut periods = Vec::new();
    let mut p = SLOWEST;
    while p >= FASTEST {
        periods.push(p);
        p *= SHRINK;
    }
    let scale = total.as_secs_f64() / periods.iter().sum::<f64>();
    periods
        .into_iter()
        .map(|p| Duration::from_secs_f64(p * scale))
        .collect()
}

/// The rest of the robot, as far as the photo tag is concerned.
pub trait Driver {
    fn sound(&mut self, tag: proto::SoundTag) -> Result<(), String>;
    /// `robot.laserTrack`.
    fn laser_track(&mut self, active: bool) -> Result<proto::LaserTrackResult, String>;
    /// `robot.stop`.
    fn stop(&mut self) -> Result<proto::IntentResult, String>;
    /// The `policy` of one `robot.state` frame: `walk`, `stand`, `sit`, `rise`, `held`, ...
    fn policy(&mut self) -> Result<String, String>;
    /// `robot.enable` on: the pad's Start.
    fn start(&mut self) -> Result<proto::IntentResult, String>;
    /// `robot.do sit_toggle`, which sits a standing robot (and stands a seated one).
    fn sit_toggle(&mut self) -> Result<proto::IntentResult, String>;
    /// `robot.look`.
    fn look(&mut self, at: proto::LookParams) -> Result<proto::LookResult, String>;
    /// `robot.head`, a notification.
    fn head(&mut self, head: proto::HeadParams) -> Result<(), String>;
    /// `robot.flashlight`, white, at `brightness` of full; 0 switches it off.
    fn flashlight(&mut self, brightness: f64) -> Result<proto::IntentResult, String>;
    /// `robot.mouth`, a notification. It holds until the next one.
    fn mouth(&mut self, open: f64) -> Result<(), String>;
    /// A frame from the camera, upright, as a JPEG.
    fn capture(&mut self) -> Result<Vec<u8>, String>;
    /// Whether an e-ink display is in the beak: the reader asked on the beak's antenna alone.
    fn eink_in_beak(&mut self) -> Result<bool, String>;
    /// Keep the picture; where it went.
    fn save(&mut self, jpeg: &[u8]) -> Result<PathBuf, String>;
    /// Start writing `jpeg` to the display in the beak, just found there — and, until
    /// [`Driver::eink_end`], keep the head rolling around `head` with a quack now and then
    /// ([`Roll`], every [`ROLL_STEP`]) on its own, whatever a step is doing.
    fn eink_begin(&mut self, jpeg: &[u8], head: proto::HeadParams) -> Result<(), String>;
    /// The write is over: stop rolling the head, and let go of the display.
    fn eink_end(&mut self);
    /// One step of that write — an exchange with the display, unless it is not yet time for the
    /// next: where the write is, and how long until it has something to do.
    fn eink_step(&mut self) -> Result<(eink::Progress, Duration), String>;
    /// Wait. A method so a test can run the sequence without waiting through it.
    fn sleep(&mut self, d: Duration);
    /// Time since any fixed point, which moves on with [`Driver::sleep`] and with the work
    /// between: what paces the head while the display is written.
    fn now(&mut self) -> Duration;
}

/// How a touch ended, for the journal and the tests.
#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The picture is saved: from a tag, and the robot sat down with its beak open.
    Taken(PathBuf),
    /// The pose ran, there is no picture, and why.
    NoPhoto(String),
    /// The robot was busy with something else, or did not come up standing once started: its
    /// policy then.
    NotStanding(String),
    /// `robotd` could not be asked, or refused a step the sequence needs.
    Failed(String),
}

/// Whether a sequence would go ahead with the robot in `policy`: standing, seated, rising, or not
/// driving and so started first. Anything else — a skill, a ground pick, a rest — is the robot
/// busy, left alone. What `photo.take` asks before it answers, so a phone hears the refusal.
pub fn may_start(policy: &str) -> bool {
    matches!(
        policy,
        "walk" | "stand" | "sit" | "rise" | "held" | "homing"
    )
}

/// The touch of a display or a photo tag: the whole sequence, display included.
pub fn on_touch(robot: &mut dyn Driver) -> Outcome {
    let Shot {
        seated,
        head,
        outcome,
        photo,
    } = match pose_and_shoot(robot) {
        Ok(shot) => shot,
        Err(outcome) => return outcome,
    };

    // Sit, then the beak wide open. The head is held throughout, so the look-around stays off.
    // Not stopping when it will not sit: the display is taken standing just as well.
    hold(robot, head, BEFORE_SIT);
    if !seated {
        // A roller refuses to sit, and is given the display standing — no wait for a seat.
        match asked("robot.do sit_toggle", robot.sit_toggle()) {
            Ok(()) => hold(robot, head, SIT),
            Err(why) => tracing::warn!(%why, "not sitting down — waiting for the e-ink standing"),
        }
    }
    if let Err(why) = robot.mouth(TAKE_OPEN) {
        return Outcome::Failed(format!("robot.mouth: {why}"));
    }

    // The display in the beak.
    let mut waited = Duration::ZERO;
    let came = loop {
        match robot.eink_in_beak() {
            Ok(true) => break true,
            Ok(false) => {}
            Err(why) => tracing::info!(%why, "the beak's antenna did not answer"),
        }
        if waited >= EINK_WITHIN {
            break false;
        }
        hold(robot, head, EINK_POLL);
        waited += EINK_POLL;
    };
    if !came {
        tracing::warn!("no e-ink in the beak — closing it");
        let _ = robot.mouth(0.0);
        hold(robot, proto::HeadParams::default(), BACK_UP);
        return outcome;
    }
    tracing::warn!("e-ink in the beak");
    let _ = robot.mouth(0.0);
    let let_go = match &photo {
        Some(jpeg) => match write(robot, head, jpeg) {
            Ok(took) => {
                tracing::warn!(?took, "the photo is on the e-ink");
                LET_GO
            }
            Err(why) => {
                tracing::error!(%why, "the photo is not on the e-ink");
                LET_GO_FAILED
            }
        },
        None => {
            wiggle(robot, head, KEEP);
            LET_GO
        }
    };

    // Head down, beak open: the display falls. Then the beak closes and the head comes straight
    // back up to the centre, before it is let go.
    let down = match robot.look(LOOK_DOWN) {
        Ok(r) => r.head,
        Err(why) => return Outcome::Failed(format!("robot.look: {why}")),
    };
    hold(robot, down, LOWER);
    let _ = robot.mouth(1.0);
    // The beak's motor first, then the sound: started together, the motor drowns most of it.
    hold(robot, down, LET_GO_AFTER);
    match robot.sound(let_go) {
        Ok(()) => tracing::warn!(sound = let_go.as_str(), "letting the e-ink go"),
        Err(why) => tracing::warn!(%why, sound = let_go.as_str(), "letting the e-ink go, silently"),
    }
    hold(robot, down, DROP - LET_GO_AFTER);
    let _ = robot.mouth(0.0);
    hold(robot, proto::HeadParams::default(), BACK_UP);
    outcome
}

/// `photo.take`: the pose, the countdown and the picture, kept — no sitting, no beak, no display.
/// The head goes back to the centre, and the robot stays standing or seated as it was.
pub fn on_ask(robot: &mut dyn Driver) -> Outcome {
    let shot = match pose_and_shoot(robot) {
        Ok(shot) => shot,
        Err(outcome) => return outcome,
    };
    hold(robot, proto::HeadParams::default(), BACK_UP);
    shot.outcome
}

/// What the pose and the picture leave for what comes after: how the robot is, where its head is
/// held, how the picture went, and the picture, saved or not.
struct Shot {
    seated: bool,
    head: proto::HeadParams,
    outcome: Outcome,
    photo: Option<Vec<u8>>,
}

/// Steps 1 to 5, which a tag and an ask share. `Err` is how the sequence ended early.
fn pose_and_shoot(robot: &mut dyn Driver) -> Result<Shot, Outcome> {
    if let Err(why) = robot.sound(HEARD) {
        tracing::info!(%why, "the robot would not quack for the tag");
    }

    // Standing, still. Laser tracking off first: it walks the robot to the dot.
    match robot.laser_track(false) {
        Ok(r) if r.accepted => {}
        Ok(r) => tracing::info!(reason = ?r.reason, "laser tracking not switched off"),
        Err(why) => tracing::info!(%why, "laser tracking not switched off"),
    }
    if let Err(why) = asked("robot.stop", robot.stop()) {
        return Err(Outcome::Failed(why));
    }
    let mut policy = match robot.policy() {
        Ok(p) => p,
        Err(why) => return Err(Outcome::Failed(format!("robot.state: {why}"))),
    };
    // Reserved, the robot starts nothing new; what it was in the middle of ends first.
    let mut waited = Duration::ZERO;
    while !may_start(&policy) && waited < FREE_WITHIN {
        robot.sleep(START_POLL);
        waited += START_POLL;
        policy = match robot.policy() {
            Ok(p) => p,
            Err(why) => return Err(Outcome::Failed(format!("robot.state: {why}"))),
        };
    }
    if matches!(policy.as_str(), "held" | "homing") {
        if let Err(why) = asked("robot.enable", robot.start()) {
            return Err(Outcome::Failed(why));
        }
        let mut waited = Duration::ZERO;
        while !matches!(policy.as_str(), "walk" | "stand") && waited < START_WITHIN {
            robot.sleep(START_POLL);
            waited += START_POLL;
            policy = match robot.policy() {
                Ok(p) => p,
                Err(why) => return Err(Outcome::Failed(format!("robot.state: {why}"))),
            };
        }
    }
    let seated = match policy.as_str() {
        "walk" | "stand" => false,
        "sit" => true,
        "rise" => {
            robot.sleep(RISE);
            false
        }
        _ => return Err(Outcome::NotStanding(policy)),
    };
    robot.sleep(STILL);

    // The head up, held through the countdown.
    let head = match robot.look(if seated { LOOK_UP_SEATED } else { LOOK_UP }) {
        Ok(r) => r.head,
        Err(why) => return Err(Outcome::Failed(format!("robot.look: {why}"))),
    };
    hold(robot, head, LIFT);
    for period in blinks(COUNTDOWN) {
        for brightness in [BLINK, 0.0] {
            if let Err(why) = asked("robot.flashlight", robot.flashlight(brightness)) {
                // A board without a light still takes the picture, only without the countdown.
                tracing::info!(%why, "no flashlight for the countdown");
            }
            hold(robot, head, period / 2);
        }
    }
    let _ = robot.flashlight(FLASH_AT);
    if let Err(why) = robot.sound(SHUTTER) {
        tracing::info!(%why, "no shutter quack");
    }
    hold(robot, head, FLASH);
    let shot = robot.capture();
    let _ = robot.flashlight(0.0);

    // An unsaved photo is still written to the display; no photo, and there is nothing to write.
    let (outcome, photo) = match shot {
        Ok(jpeg) => match robot.save(&jpeg) {
            Ok(path) => (Outcome::Taken(path), Some(jpeg)),
            Err(why) => (Outcome::NoPhoto(why), Some(jpeg)),
        },
        Err(why) => (Outcome::NoPhoto(why), None),
    };
    Ok(Shot {
        seated,
        head,
        outcome,
        photo,
    })
}

/// The head rolling side to side around a pose, [`ROLL`] each way every [`ROLL_PERIOD`], with a
/// [`ROLL_QUACK`] every [`QUACK_EVERY_SIDES`] sides it reaches. Pure, so `nfcd` can run it on a
/// thread of its own while the display is written ([`Driver::eink_begin`]).
#[derive(Debug, Default)]
pub struct Roll {
    sides: u32,
}

impl Roll {
    /// The head `t` into the roll around `head`, and whether a quack is due now.
    pub fn at(&mut self, head: proto::HeadParams, t: Duration) -> (proto::HeadParams, bool) {
        let turns = t.as_secs_f64() / ROLL_PERIOD.as_secs_f64();
        // A side is reached at a quarter turn, then every half turn.
        let side = (2.0 * turns + 0.5).floor() as u32;
        let mut quack = false;
        if side > self.sides {
            self.sides = side;
            quack = (side - 1).is_multiple_of(QUACK_EVERY_SIDES);
        }
        let pose = proto::HeadParams {
            head_roll: head.head_roll + ROLL * (std::f64::consts::TAU * turns).sin(),
            ..head
        };
        (pose, quack)
    }
}

/// Roll the head around `head` for `d`, then settle it back on `head`. Sent every [`ROLL_STEP`],
/// so the look-around stays off too.
fn wiggle(robot: &mut dyn Driver, head: proto::HeadParams, d: Duration) {
    let mut roll = Roll::default();
    let mut t = Duration::ZERO;
    while t < d {
        let (rolled, quack) = roll.at(head, t);
        if quack && let Err(why) = robot.sound(ROLL_QUACK) {
            tracing::info!(%why, "robot.sound");
        }
        if let Err(why) = robot.head(rolled) {
            tracing::info!(%why, "robot.head");
        }
        let step = (d - t).min(ROLL_STEP);
        robot.sleep(step);
        t += step;
    }
    if let Err(why) = robot.head(head) {
        tracing::info!(%why, "robot.head");
    }
}

/// Between two steps of the write when the display has nothing to do yet: the head is the
/// driver's meanwhile, so this only sets how soon the next step is tried.
const WRITE_STEP: Duration = Duration::from_millis(100);

/// Write `jpeg` to the display in the beak, the head rolling around `head` to the end of the
/// redraw — by the driver, which does it on its own ([`Driver::eink_begin`]): one exchange with
/// the display can take seconds, and the roll must not stop for it. How long it took, or why it
/// failed.
fn write(robot: &mut dyn Driver, head: proto::HeadParams, jpeg: &[u8]) -> Result<Duration, String> {
    robot.eink_begin(jpeg, head)?;
    let start = robot.now();
    let result = loop {
        let idle = match robot.eink_step() {
            Ok((eink::Progress::Done, _)) => break Ok(robot.now() - start),
            Ok((_, idle)) => idle,
            Err(why) => break Err(why),
        };
        if robot.now() - start >= WRITE_WITHIN {
            break Err(format!("not done after {WRITE_WITHIN:?}"));
        }
        let wait = idle.min(WRITE_STEP);
        if !wait.is_zero() {
            robot.sleep(wait);
        }
    };
    robot.eink_end();
    if let Err(why) = robot.head(head) {
        tracing::info!(%why, "robot.head");
    }
    result
}

/// Resend the head for `d`, often enough that the idle look-around never starts.
fn hold(robot: &mut dyn Driver, head: proto::HeadParams, mut d: Duration) {
    loop {
        if let Err(why) = robot.head(head) {
            tracing::info!(%why, "robot.head");
        }
        let step = d.min(HOLD_EVERY);
        robot.sleep(step);
        d -= step;
        if d.is_zero() {
            return;
        }
    }
}

fn asked(what: &str, answer: Result<proto::IntentResult, String>) -> Result<(), String> {
    match answer {
        Err(e) => Err(format!("{what}: {e}")),
        Ok(r) if r.accepted => Ok(()),
        Ok(r) => Err(format!(
            "{what} refused: {}",
            r.reason.unwrap_or_else(|| "no reason given".into())
        )),
    }
}

// ── the camera ───────────────────────────────────────────────────────────────

/// One frame from `mediad`'s local frame socket, as an upright JPEG.
///
/// The same exchange as `mediad`'s console snapshot — the version handshake, then `media.frame`,
/// whose answer is a header line followed by that many bytes of UYVY — on a blocking socket, since
/// this daemon has no runtime to put an async one on.
pub fn capture(socket: &Path, within: Duration) -> Result<Vec<u8>, String> {
    let fail = |e: std::io::Error| format!("{}: {e}", socket.display());
    let mut stream = UnixStream::connect(socket).map_err(fail)?;
    stream.set_read_timeout(Some(within)).map_err(fail)?;
    let mut reader = BufReader::new(stream.try_clone().map_err(fail)?);

    let hello = proto::Request::call(
        proto::Id::Number(1),
        &proto::Call::Hello(proto::HelloParams {
            api_version: proto::API_VERSION,
            // Unnamed: `mediad` keeps no record of who asked, and a name is not sent at all.
            client: None,
        }),
    );
    send(&mut stream, &hello).map_err(fail)?;
    let hello: proto::HelloResult = answer(&mut reader, 1)?;
    if hello.api_version != proto::API_VERSION {
        // Logged and served, never refused: `media.frame` has not changed shape across versions.
        tracing::info!(
            ours = proto::API_VERSION,
            theirs = hello.api_version,
            "mediad speaks another API version"
        );
    }
    let frame = proto::Request {
        jsonrpc: "2.0".into(),
        id: Some(proto::Id::Number(2)),
        method: proto::method::MEDIA_FRAME.into(),
        params: None,
    };
    send(&mut stream, &frame).map_err(fail)?;
    let header: proto::MediaFrameHeader = answer(&mut reader, 2)?;
    if !header.valid_uyvy() {
        return Err("the camera sent a frame of impossible size".into());
    }
    let mut pixels = vec![0; header.bytes];
    reader.read_exact(&mut pixels).map_err(fail)?;
    jpeg(&header, &pixels)
}

fn send(stream: &mut UnixStream, request: &proto::Request) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(request).map_err(std::io::Error::other)?;
    line.push(b'\n');
    stream.write_all(&line)
}

fn answer<T: for<'de> serde::Deserialize<'de>>(
    reader: &mut impl BufRead,
    id: u64,
) -> Result<T, String> {
    let mut line = Vec::new();
    // Bounded: a header is a few hundred bytes, and pixels must never be read as a line.
    reader
        .take(4097)
        .read_until(b'\n', &mut line)
        .map_err(|e| format!("camera: {e}"))?;
    if line.len() > 4096 || !line.ends_with(b"\n") {
        return Err("camera: answer too long, or cut short".into());
    }
    let response: proto::Response =
        serde_json::from_slice(&line).map_err(|e| format!("camera: unparsable answer: {e}"))?;
    if response.id != Some(proto::Id::Number(id)) {
        return Err("camera: answer to another request".into());
    }
    if let Some(error) = response.error {
        return Err(format!("camera: {}", error.message));
    }
    response
        .result_as()
        .map_err(|e| format!("camera: unexpected answer: {e}"))
}

/// JPEG quality: a keepsake, not a stream frame.
const QUALITY: u8 = 90;

/// Upright, full size, as a JPEG. Turned here because a file has nowhere to carry the mount angle
/// the header names — the reason `mediad`'s PNG snapshot turns it too.
pub fn jpeg(header: &proto::MediaFrameHeader, pixels: &[u8]) -> Result<Vec<u8>, String> {
    let turn = uyvy::Turn::from_degrees(header.rotate)
        .ok_or_else(|| format!("camera mounted at {}°, not a quarter turn", header.rotate))?;
    let mut rgb = Vec::new();
    let (width, height) = uyvy::rgb_from_uyvy(
        pixels,
        header.width as usize,
        header.height as usize,
        header.width.max(header.height) as usize,
        turn,
        &mut rgb,
    );
    let mut out = Vec::new();
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, QUALITY)
        .encode(
            &rgb,
            width as u32,
            height as u32,
            image::ExtendedColorType::Rgb8,
        )
        .map_err(|e| format!("encoding the photo: {e}"))?;
    Ok(out)
}

// ── where it is kept ─────────────────────────────────────────────────────────

/// Write the picture as `<dir>/<name>.jpg`, through a temporary file so a photo directory never
/// holds half a picture. A second photo in the same second gets `-2`, `-3`, ...
pub fn save(dir: &Path, name: &str, jpeg: &[u8]) -> Result<PathBuf, String> {
    let fail = |e: std::io::Error| format!("{}: {e}", dir.display());
    std::fs::create_dir_all(dir).map_err(fail)?;
    let path = (1..)
        .map(|n| match n {
            1 => dir.join(format!("{name}.jpg")),
            n => dir.join(format!("{name}-{n}.jpg")),
        })
        .find(|p| !p.exists())
        .expect("an unbounded range has a free name");
    let partial = path.with_extension("jpg.partial");
    std::fs::write(&partial, jpeg).map_err(fail)?;
    std::fs::rename(&partial, &path).map_err(fail)?;
    Ok(path)
}

/// The local time as a file name: `2026-11-11_14-03-27`. Local because the person looking for the
/// picture knows when they took it on their own clock.
pub fn local_name(at: std::time::SystemTime) -> String {
    let secs = at
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs()) as libc::time_t;
    // SAFETY: `localtime_r` writes only into the `tm` it is given, which is zeroed and lives on
    // this stack for the call; `secs` is a valid `time_t` it only reads.
    let tm = unsafe {
        let mut tm: libc::tm = std::mem::zeroed();
        if libc::localtime_r(&secs, &mut tm).is_null() {
            return format!("{secs}");
        }
        tm
    };
    format!(
        "{:04}-{:02}-{:02}_{:02}-{:02}-{:02}",
        tm.tm_year + 1900,
        tm.tm_mon + 1,
        tm.tm_mday,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake {
        policy: String,
        /// How many more times the policy is read before a skill under way is over.
        busy_for: usize,
        /// What the policy becomes once `robot.enable` is asked; `None` stays where it was.
        started: Option<String>,
        camera: Result<Vec<u8>, String>,
        no_light: bool,
        calls: Vec<String>,
        slept: Duration,
        /// The longest the head went without being resent.
        head_gap: Duration,
        since_head: Duration,
        /// From the first `look` to the end, when the head must be held.
        holding: bool,
        /// After how many asks a display is in the beak; `None` never.
        eink_after: Option<usize>,
        asked_beak: usize,
        sit_refused: Option<String>,
        /// The height of every `robot.look`.
        looks: Vec<f64>,
        /// The roll of every `robot.head`.
        rolls: Vec<f64>,
        /// Every sound, in order.
        sounds: Vec<proto::SoundTag>,
        /// The clock: every sleep, and every exchange with the display.
        clock: Duration,
        /// The write: steps taken, when the next may ask, and the step it fails at, if any.
        steps: usize,
        next_ask: Duration,
        write_fails_at: Option<usize>,
        /// The head the driver rolls around while the display is written, from `eink_begin` to
        /// `eink_end`.
        rolling: Option<proto::HeadParams>,
        rolled_for: Duration,
        ended: bool,
    }

    /// The bench's write: 116 packets of ~30 ms, then a redraw asked about every 500 ms for 20 s.
    const PACKETS: usize = 116;
    const PACKET_TAKES: Duration = Duration::from_millis(30);
    const ASKS: usize = 40;

    impl Default for Fake {
        fn default() -> Self {
            Self {
                policy: "stand".into(),
                busy_for: 0,
                started: Some("stand".into()),
                camera: Ok(b"jpeg".to_vec()),
                no_light: false,
                calls: Vec::new(),
                slept: Duration::ZERO,
                head_gap: Duration::ZERO,
                since_head: Duration::ZERO,
                holding: false,
                eink_after: Some(3),
                asked_beak: 0,
                sit_refused: None,
                looks: Vec::new(),
                rolls: Vec::new(),
                sounds: Vec::new(),
                clock: Duration::ZERO,
                steps: 0,
                next_ask: Duration::ZERO,
                write_fails_at: None,
                rolling: None,
                rolled_for: Duration::ZERO,
                ended: false,
            }
        }
    }

    impl Fake {
        fn pass(&mut self, d: Duration) {
            self.clock += d;
            if self.rolling.is_some() {
                // The driver's own roll sends the head meanwhile.
                self.rolled_for += d;
                self.since_head = Duration::ZERO;
                return;
            }
            if !self.holding {
                return;
            }
            self.since_head += d;
            self.head_gap = self.head_gap.max(self.since_head);
        }
    }

    impl Driver for Fake {
        fn sound(&mut self, tag: proto::SoundTag) -> Result<(), String> {
            self.calls.push("quack".into());
            self.sounds.push(tag);
            Ok(())
        }
        fn laser_track(&mut self, active: bool) -> Result<proto::LaserTrackResult, String> {
            self.calls
                .push(format!("laser {}", if active { "on" } else { "off" }));
            Ok(proto::LaserTrackResult::default())
        }
        fn stop(&mut self) -> Result<proto::IntentResult, String> {
            self.calls.push("stop".into());
            Ok(proto::IntentResult::accepted())
        }
        fn policy(&mut self) -> Result<String, String> {
            if self.busy_for > 0 {
                self.busy_for -= 1;
                return Ok("ground_pick".into());
            }
            Ok(self.policy.clone())
        }
        fn start(&mut self) -> Result<proto::IntentResult, String> {
            self.calls.push("start".into());
            if let Some(p) = &self.started {
                self.policy = p.clone();
            }
            Ok(proto::IntentResult::accepted())
        }
        fn sit_toggle(&mut self) -> Result<proto::IntentResult, String> {
            self.calls.push("sit".into());
            Ok(match &self.sit_refused {
                Some(why) => proto::IntentResult::refused(why.clone()),
                None => proto::IntentResult::accepted(),
            })
        }
        fn look(&mut self, at: proto::LookParams) -> Result<proto::LookResult, String> {
            self.calls.push("look".into());
            self.looks.push(at.z);
            self.holding = true;
            Ok(proto::LookResult {
                head: proto::HeadParams::default(),
                clamped: false,
            })
        }
        fn head(&mut self, head: proto::HeadParams) -> Result<(), String> {
            self.calls.push("head".into());
            self.rolls.push(head.head_roll);
            self.since_head = Duration::ZERO;
            Ok(())
        }
        fn flashlight(&mut self, brightness: f64) -> Result<proto::IntentResult, String> {
            self.calls.push(format!("light {brightness}"));
            Ok(if self.no_light {
                proto::IntentResult::refused("this board has no flashlight")
            } else {
                proto::IntentResult::accepted()
            })
        }
        fn mouth(&mut self, open: f64) -> Result<(), String> {
            self.calls.push(format!("mouth {open}"));
            Ok(())
        }
        fn capture(&mut self) -> Result<Vec<u8>, String> {
            self.calls.push("capture".into());
            self.camera.clone()
        }
        fn eink_in_beak(&mut self) -> Result<bool, String> {
            self.asked_beak += 1;
            let there = self.eink_after.is_some_and(|n| self.asked_beak > n);
            if there {
                self.calls.push("eink".into());
            }
            Ok(there)
        }
        fn save(&mut self, _: &[u8]) -> Result<PathBuf, String> {
            self.calls.push("save".into());
            Ok("/photos/now.jpg".into())
        }
        fn eink_begin(&mut self, jpeg: &[u8], head: proto::HeadParams) -> Result<(), String> {
            assert_eq!(jpeg, b"jpeg");
            self.calls.push("write".into());
            self.rolling = Some(head);
            Ok(())
        }
        fn eink_end(&mut self) {
            self.rolling = None;
            self.ended = true;
        }
        fn eink_step(&mut self) -> Result<(eink::Progress, Duration), String> {
            if self.write_fails_at == Some(self.steps) {
                return Err("the display stopped answering".into());
            }
            if self.steps < PACKETS {
                self.steps += 1;
                self.pass(PACKET_TAKES);
                return Ok((eink::Progress::Writing { sent: 0 }, Duration::ZERO));
            }
            if self.clock < self.next_ask {
                return Ok((eink::Progress::Refreshing, self.next_ask - self.clock));
            }
            self.steps += 1;
            if self.steps > PACKETS + ASKS {
                return Ok((eink::Progress::Done, Duration::ZERO));
            }
            self.next_ask = self.clock + Duration::from_millis(500);
            Ok((eink::Progress::Refreshing, Duration::from_millis(500)))
        }
        fn sleep(&mut self, d: Duration) {
            self.slept += d;
            self.pass(d);
        }
        fn now(&mut self) -> Duration {
            self.clock
        }
    }

    /// The calls with the countdown's blinks and the head resends folded away.
    fn shape(calls: &[String]) -> Vec<String> {
        let capture = calls.iter().position(|c| c == "capture").unwrap_or(0);
        let mut out: Vec<String> = Vec::new();
        for (i, c) in calls.iter().enumerate() {
            if c == "head" {
                continue;
            }
            // The quacks of the roll, one run.
            if c == "quack" && out.last().is_some_and(|l| l == "quack" || l == "quacks") {
                *out.last_mut().unwrap() = "quacks".into();
                continue;
            }
            // Every light switch before the flash, the last one ahead of the capture, is a blink.
            let last_on = calls[..capture]
                .iter()
                .rposition(|c| c.starts_with("light"));
            if c.starts_with("light") && Some(i) < last_on {
                if out.last().map(String::as_str) != Some("blinks") {
                    out.push("blinks".into());
                }
                continue;
            }
            out.push(c.clone());
        }
        out
    }

    #[test]
    fn the_tag_is_its_text_alone() {
        let r = |s: &str| Record::Text(s.into());
        assert!(in_records(&[r("take_photo")]));
        assert!(in_records(&[r(" take_photo\n")]));
        assert!(!in_records(&[r("take_photo please")]));
        assert!(!in_records(&[r("walk_mode")]));
    }

    #[test]
    fn a_standing_robot_poses_counts_down_shoots_and_sits_with_its_beak_open() {
        let mut robot = Fake::default();
        assert_eq!(
            on_touch(&mut robot),
            Outcome::Taken("/photos/now.jpg".into())
        );
        assert_eq!(
            shape(&robot.calls),
            [
                "quack",
                "laser off",
                "stop",
                "look",
                "blinks",
                "light 0.2",
                "quack",
                "capture",
                "light 0",
                "save",
                "sit",
                "mouth 0.35",
                "eink",
                "mouth 0",
                "write",
                "look",
                "mouth 1",
                "quack",
                "mouth 0"
            ]
        );
    }

    /// `photo.take`: the same pose and picture, then nothing the display needs — no sitting, no
    /// beak, no antenna asked.
    #[test]
    fn asked_from_a_phone_it_shoots_and_stays_as_it_was() {
        let mut robot = Fake::default();
        assert_eq!(on_ask(&mut robot), Outcome::Taken("/photos/now.jpg".into()));
        assert_eq!(
            shape(&robot.calls),
            [
                "quack",
                "laser off",
                "stop",
                "look",
                "blinks",
                "light 0.2",
                "quack",
                "capture",
                "light 0",
                "save",
            ]
        );
        assert_eq!(robot.asked_beak, 0);
        // The head is let go at the centre rather than left looking up.
        assert_eq!(robot.calls.last().unwrap(), "head");
        assert!(robot.head_gap <= HOLD_EVERY, "{:?}", robot.head_gap);
    }

    #[test]
    fn asked_from_a_phone_a_busy_robot_is_left_alone() {
        let mut robot = Fake {
            policy: "skill".into(),
            ..Fake::default()
        };
        assert_eq!(on_ask(&mut robot), Outcome::NotStanding("skill".into()));
        assert!(!may_start("skill"));
        for policy in ["walk", "stand", "sit", "rise", "held", "homing"] {
            assert!(may_start(policy), "{policy}");
        }
    }

    #[test]
    fn a_seated_robot_stays_seated_and_looks_higher() {
        let mut robot = Fake {
            policy: "sit".into(),
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        assert!(!robot.calls.contains(&"sit".to_string()));
        assert_eq!(robot.looks[0], LOOK_UP_SEATED.z);
        let mut standing = Fake::default();
        on_touch(&mut standing);
        assert_eq!(standing.looks[0], LOOK_UP.z);
    }

    /// No pad needed: a robot whose policy is not driving is started, as Start would.
    #[test]
    fn a_robot_not_driving_is_started_first() {
        let mut robot = Fake {
            policy: "held".into(),
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        assert_eq!(
            &shape(&robot.calls)[..5],
            ["quack", "laser off", "stop", "start", "look"]
        );
    }

    #[test]
    fn a_robot_that_does_not_come_up_is_left_there() {
        let mut robot = Fake {
            policy: "held".into(),
            started: None,
            ..Fake::default()
        };
        assert_eq!(on_touch(&mut robot), Outcome::NotStanding("held".into()));
        assert_eq!(robot.calls, ["quack", "laser off", "stop", "start"]);
        assert!(robot.slept >= START_WITHIN);
    }

    /// Touched in the middle of a ground pick: the photo waits for its end, and is taken.
    #[test]
    fn a_skill_under_way_is_waited_for() {
        let mut robot = Fake {
            busy_for: 8,
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
    }

    #[test]
    fn a_robot_that_stays_busy_is_left_alone() {
        let mut robot = Fake {
            policy: "skill".into(),
            ..Fake::default()
        };
        assert_eq!(on_touch(&mut robot), Outcome::NotStanding("skill".into()));
        assert_eq!(robot.calls, ["quack", "laser off", "stop"]);
    }

    /// The pose is half the promise: no camera still ends seated with the beak open.
    #[test]
    fn no_camera_still_sits_and_opens_the_beak() {
        let mut robot = Fake {
            camera: Err("no such socket".into()),
            ..Fake::default()
        };
        assert_eq!(
            on_touch(&mut robot),
            Outcome::NoPhoto("no such socket".into())
        );
        assert!(!robot.calls.contains(&"save".to_string()));
        assert_eq!(shape(&robot.calls).last().unwrap(), "mouth 0");
        assert_eq!(robot.calls.last().unwrap(), "head");
    }

    #[test]
    fn no_flashlight_still_takes_the_picture() {
        let mut robot = Fake {
            no_light: true,
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
    }

    /// Never two seconds without a head from the first look to the end, or the idle look-around
    /// takes it back — and yawns, opening the beak on the display.
    #[test]
    fn the_head_is_held_to_the_end() {
        let mut robot = Fake::default();
        on_touch(&mut robot);
        assert!(robot.calls.iter().filter(|c| *c == "head").count() > 10);
        assert!(robot.head_gap <= HOLD_EVERY, "{:?}", robot.head_gap);
    }

    /// The display held in the beak: the head rolls both ways, never past [`ROLL`], and ends level.
    #[test]
    fn with_no_photo_the_head_rolls_while_it_holds_the_display() {
        let mut robot = Fake {
            camera: Err("no camera".into()),
            ..Fake::default()
        };
        on_touch(&mut robot);
        assert!(!robot.calls.contains(&"write".to_string()));
        let max = robot.rolls.iter().cloned().fold(f64::MIN, f64::max);
        let min = robot.rolls.iter().cloned().fold(f64::MAX, f64::min);
        assert!((ROLL * 0.9..=ROLL).contains(&max), "{max}");
        assert!((-ROLL..=-ROLL * 0.9).contains(&min), "{min}");
        assert_eq!(*robot.rolls.last().unwrap(), 0.0);
        // A few quacks, besides the first quack, the shutter's and the retch.
        let quacks = robot.calls.iter().filter(|c| *c == "quack").count() - 3;
        assert_eq!(quacks, 4);
        // No display, no rolling.
        let mut robot = Fake {
            eink_after: None,
            camera: Err("no camera".into()),
            ..Fake::default()
        };
        on_touch(&mut robot);
        assert!(robot.rolls.iter().all(|r| *r == 0.0));
    }

    /// The photo goes onto the display, the driver rolling the head the whole time — from the
    /// first packet to the end of the redraw — around the pose the head was held in, and the beak
    /// lets it go with the retch.
    #[test]
    fn the_photo_is_written_to_the_display_in_the_beak() {
        let mut robot = Fake::default();
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        assert_eq!(robot.steps, PACKETS + ASKS + 1, "written to the end");
        assert!(robot.ended, "the roll stopped");
        // 116 packets of 30 ms and 20 s of redraw, all of it rolled through.
        assert!(
            robot.rolled_for >= Duration::from_secs(23),
            "{:?}",
            robot.rolled_for
        );
        assert_eq!(*robot.sounds.last().unwrap(), LET_GO);
        assert!(robot.head_gap <= HOLD_EVERY, "{:?}", robot.head_gap);
    }

    /// Four quacks in five seconds of roll, alternating sides, and the head never past [`ROLL`].
    #[test]
    fn the_roll_quacks_now_and_then() {
        let mut roll = Roll::default();
        let head = proto::HeadParams::default();
        let mut quacks = 0;
        let mut t = Duration::ZERO;
        while t < Duration::from_secs(5) {
            let (pose, quack) = roll.at(head, t);
            assert!(pose.head_roll.abs() <= ROLL);
            quacks += usize::from(quack);
            t += ROLL_STEP;
        }
        assert_eq!(quacks, 4);
    }

    #[test]
    fn a_failed_write_still_lets_the_display_go_with_a_tock() {
        let mut robot = Fake {
            write_fails_at: Some(50),
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        assert!(robot.ended, "the roll stopped");
        assert_eq!(*robot.sounds.last().unwrap(), LET_GO_FAILED);
        let shape = shape(&robot.calls);
        assert_eq!(
            &shape[shape.len() - 4..],
            ["look", "mouth 1", "quack", "mouth 0"]
        );
    }

    /// On the robot the sit was refused, and the sequence stopped with the beak open and the
    /// display never waited for. A refused sit now waits for it standing.
    #[test]
    fn a_refused_sit_still_takes_the_display() {
        let mut robot = Fake {
            sit_refused: Some("no skill named \"sit\"".into()),
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        assert!(robot.calls.contains(&"eink".to_string()));
        assert_eq!(shape(&robot.calls).last().unwrap(), "mouth 0");
        assert_eq!(robot.calls.last().unwrap(), "head");
    }

    /// No display in the beak: it waits, then closes its beak, the head held all along.
    #[test]
    fn no_display_closes_the_beak_after_the_wait() {
        let mut robot = Fake {
            eink_after: None,
            ..Fake::default()
        };
        assert!(matches!(on_touch(&mut robot), Outcome::Taken(_)));
        let shape = shape(&robot.calls);
        assert_eq!(&shape[shape.len() - 3..], ["sit", "mouth 0.35", "mouth 0"]);
        assert!(robot.slept >= EINK_WITHIN);
        assert!(robot.head_gap <= HOLD_EVERY, "{:?}", robot.head_gap);
    }

    /// Dim, so it does not hurt: the blinks at 3 %, the flash at 20 %.
    #[test]
    fn the_light_is_dim() {
        let mut robot = Fake::default();
        on_touch(&mut robot);
        let lit: Vec<&str> = robot
            .calls
            .iter()
            .filter(|c| c.starts_with("light") && *c != "light 0")
            .map(String::as_str)
            .collect();
        let (flash, blinks) = lit.split_last().unwrap();
        assert_eq!(*flash, "light 0.2");
        assert!(
            blinks.len() > 8 && blinks.iter().all(|c| *c == "light 0.03"),
            "{blinks:?}"
        );
    }

    #[test]
    fn the_countdown_speeds_up_and_lasts_five_seconds() {
        let b = blinks(COUNTDOWN);
        assert!(b.len() >= 8, "{b:?}");
        assert!(b.windows(2).all(|w| w[1] < w[0]), "{b:?}");
        let total: Duration = b.iter().sum();
        assert!(
            total.abs_diff(COUNTDOWN) < Duration::from_millis(5),
            "{total:?}"
        );
        assert!(
            b[0] > Duration::from_millis(800) && *b.last().unwrap() < Duration::from_millis(80)
        );
    }

    #[test]
    fn a_photo_is_never_overwritten() {
        let dir = std::env::temp_dir().join(format!("nfc-photo-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let a = save(&dir, "2026-11-11_14-03-27", b"one").unwrap();
        let b = save(&dir, "2026-11-11_14-03-27", b"two").unwrap();
        assert_eq!(a.file_name().unwrap(), "2026-11-11_14-03-27.jpg");
        assert_eq!(b.file_name().unwrap(), "2026-11-11_14-03-27-2.jpg");
        assert_eq!(std::fs::read(&a).unwrap(), b"one");
        assert_eq!(std::fs::read(&b).unwrap(), b"two");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_name_is_a_date_and_a_time() {
        let name = local_name(std::time::SystemTime::now());
        assert_eq!(name.len(), "2026-11-11_14-03-27".len(), "{name}");
        assert_eq!(&name[10..11], "_");
    }

    #[test]
    fn a_frame_comes_out_upright_and_as_a_jpeg() {
        let header = proto::MediaFrameHeader {
            width: 8,
            height: 4,
            format: "UYVY".into(),
            bytes: 8 * 4 * 2,
            captured_at_unix_us: 0,
            rotate: 90,
        };
        let jpeg = jpeg(&header, &vec![128; header.bytes]).unwrap();
        assert_eq!(&jpeg[..2], [0xFF, 0xD8]);
    }
}
