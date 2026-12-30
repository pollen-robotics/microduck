//! The behaviour: a randomised state machine on an energy model.
//!
//! Ported from the runtime's `autonomous.rs` (`docs/design/autonomous.md` §4), minus Held,
//! Startle and Preen, and with Wander walking to goal points in the odometry frame rather than
//! holding random headings. Chasing a laser dot and playing with the ball are `robotd`'s to drive
//! (`laser.rs`, `soccer.rs`); here is only when the duck feels like it, and when it has had enough. **Pure decision-making**: it never touches a socket. Every tick it
//! takes a [`World`] and returns a [`Step`] of targets and one-shot events, and `main.rs` turns
//! those into intents. That is what lets the soak test below run ten minutes of duck in a
//! millisecond.
//!
//! The goal is believability. It should spend most of its time *not* walking, and never move in
//! straight mechanical lines.
//!
//! **Head pitch is "positive = look up"** here, the runtime's v1.5 convention. The alpha's
//! `+head_pitch` looks down, and `main.rs` flips it on the way out.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use crate::attention::{self, Attention, Focus, Sighting};
use crate::circle::Circle;
use crate::ducks::{self, Ducks, Event as DuckEvent};
use crate::hand_attention::Barrel;
use crate::hand_attention::{HandAttention, HandFocus, HandSighting, Pose};
use crate::map::{self, Grid, Se2};
use crate::obstacle::{FRESH_S, Footing, LOOK_S, Obstacle, REACT_M, STALE_S, STOP_M, Ways};
use crate::personality::{Colour, Form, Personality, factor};
use crate::shot;
use kinematics::hand::Hand;
use kinematics::head::HeadFk;
use kinematics::offer::{self, Event as OfferEvent, Jaw};

/// What the microphone heard this tick, already cleared of the duck's own voice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Heard {
    /// A sharp transient: a clap, a bang.
    Noise,
    /// Someone talking to the duck.
    Voice,
}

/// A voice-bank tag, as `robot.sound` names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sound {
    Chirp,
    Coo,
    /// The little retch of letting go of what the beak held.
    Bwep,
    /// The rising question: something is being held out.
    Inquire,
    /// The sharp honk: the shock of having looked at the circle.
    Alarm,
}

/// Laser tracking, as `robot.state` reports it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Laser {
    /// Tracking is switched on.
    pub on: bool,
    /// A dot is being followed (seen, or remembered for `[laser] memory_ms`).
    pub dot: bool,
}

/// Autonomous soccer, as `robot.state` reports it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Ball {
    /// Autonomous soccer is switched on.
    pub on: bool,
    /// A ball is being played with (seen, or remembered).
    pub seen: bool,
    /// Kicks started since autonomous soccer was switched on.
    pub kicks: u32,
}

/// `robot.fetch`, as `robot.state` reports it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Fetch {
    /// A fetch is under way.
    pub running: bool,
    /// It is turning or walking now, so an edge ahead matters.
    pub moving: bool,
    /// It ended with the object in the beak, as the robot measured it.
    pub held: bool,
}

/// A small object on the floor, from `robot.state.object`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thing {
    /// Where it is, odometry frame.
    pub xy: [f64; 2],
    pub seen: bool,
    pub clipped: bool,
    /// Looks that went into it since the estimator locked on, and the last one's score.
    pub looks: u32,
    pub score: f32,
    /// How long it is for its width, and its length in metres, once a look gave it a shape.
    pub shape: Option<(f64, f64)>,
    /// Its colour, once the looks agree on one.
    pub colour: Option<Colour>,
}

/// What `mapd` says about where the robot is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MapFix {
    /// No map: `mapd` is not running, not mapping, or not answering. The brain walks on odometry
    /// alone, as it did before there was a map.
    Off,
    /// The map does not know where the robot is: it was carried, fell, has just booted, or what
    /// it sees stopped matching.
    Lost,
    /// The map is checking the robot is where it was (`sat`: it stood up from a sit, which a
    /// carry while seated would look like too; `bumped`): it searches nearby, and a stop or two
    /// settles it. One survey, then life as usual — a duck that sat by itself must not spend a
    /// minute and a half looking around as if it had been carried off.
    Unsure,
    /// Where the odometry frame sits in the map (see [`map::offset`]).
    Known(Se2),
}

/// What taking an object from a hand needs ([`kinematics::offer`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OfferInput {
    /// The nearest thing in front of the beak, from the head ToF.
    pub hand: Option<Hand>,
    /// The jaw's measured angle, and what it is commanded to, radians.
    pub jaw_rad: Option<f64>,
    pub jaw_target_rad: Option<f64>,
    pub jaw_ma: Option<f64>,
}

/// What a hand holds out, as the picture shows it: its colour, and how long it is for its width.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Held {
    pub colour: Option<Colour>,
    pub long: Option<f64>,
}

/// Everything the brain reads, once a tick.
#[derive(Debug, Clone)]
pub struct World {
    /// Something else owns the robot right now: a skill or a sit transition is running, or the
    /// robot is down. The brain holds still and its clock stops.
    pub busy: bool,
    pub petting: bool,
    pub heard: Option<Heard>,
    /// A ground-pick policy is loaded.
    pub can_ground_pick: bool,
    /// A sit/stand policy is loaded, so naps are possible.
    pub can_sit_stand: bool,
    /// The robot is seated.
    pub sitting: bool,
    /// What the head ToF says is ahead. `None` when there is no ToF at all, and the duck then
    /// never walks: freshness can never be met.
    pub obstacle: Option<Obstacle>,
    /// Which ways round it are open.
    pub ways: Ways,
    /// How fast the trunk turns (rad/s), in its own frame: x ahead, y left, z up.
    pub gyro: [f64; 3],
    /// How hard the camera works to see (ms of shutter times gain): how dark it is.
    pub camera_ms: Option<f64>,
    /// The floor around its feet ([`crate::obstacle::Footing`]).
    pub footing: Footing,
    /// Odometry `[x, y, yaw]`, for the novelty grid and wander headings.
    pub pose: [f64; 3],
    pub laser: Laser,
    pub ball: Ball,
    pub map: MapFix,
    /// This robot can be asked to fetch (API 80).
    pub can_fetch: bool,
    pub fetch: Fetch,
    pub object: Option<Thing>,
    /// What a hand coming to the beak holds, seen lately; looked for while [`Step::eyeing`].
    pub held: Option<Held>,
    /// The beak is measured shut further than anything held would let it.
    pub jaw_empty: bool,
    pub offer: OfferInput,
    /// Other ducks heard over Bluetooth this tick (`robot.state`'s `ducks`).
    pub ducks: Vec<ducks::Heard>,
    /// `robotd`'s chorale is up, and how far into the piece this duck is singing, in beats
    /// (negative in the count-in; `None` while waiting for company or a beat).
    pub chorale_on: bool,
    pub chorale_beats: Option<f64>,
    /// The wall clock, seconds since the epoch: how long since it last met a duck.
    pub unix: u64,
}

/// One tick's output. Targets are smoothed by `robotd` (and by `head_alpha`); events are edges.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    /// `[vx, vy, vyaw]`, m/s and rad/s.
    pub cmd: [f64; 3],
    /// `[neck_pitch, head_pitch, head_yaw, head_roll]`, radians, head pitch positive up.
    pub head: [f64; 4],
    /// The per-tick EMA rate this head target wants (see `robot.head`'s `alpha`).
    pub head_alpha: f64,
    /// Body pose `[z, pitch, roll]`, meaningful while `body_active`.
    pub body: [f64; 3],
    pub body_active: bool,
    /// Mouth opening, 0..1.
    pub mouth: f64,
    pub sound: Option<Sound>,
    pub ground_pick: bool,
    /// `robot.do sit_toggle`: sit down when standing, stand up when seated.
    pub sit_toggle: bool,
    /// `robot.do play_dead`: over backwards, and up again by itself.
    pub play_dead: bool,
    /// The wheee ride plays while this is held (zoomies).
    pub wheee: bool,
    /// Something is in the beak: its voice comes out round it.
    pub muffled: bool,
    /// `mouth` goes out even though a skill is running: the gentle put-down opening the beak at
    /// the bottom of its own ground pick. Nothing else is sent while busy.
    pub mouth_in_skill: bool,
    /// Laser tracking should be switched on: a level, which `main.rs` holds `robotd` to.
    pub laser: bool,
    /// Autonomous soccer should be switched on: a level, likewise.
    pub soccer: bool,
    /// A fetch of the brain's own should be running: a level. False again ends it.
    pub fetch: bool,
    /// The camera should look for small objects on the floor, the head left alone.
    pub look_for_objects: bool,
    /// A hand is coming to the beak: look at what it holds ([`World::held`]).
    pub eyeing: bool,
    /// Take a picture of what it is looking at, for this reason (`photo.snap`).
    pub photo: Option<&'static str>,
    /// Play this emotion, which lasts that many seconds: `robotd` has the head and beak meanwhile.
    pub emotion: Option<(&'static str, f64)>,
    /// The flashlight, this bright (0 to 1), or off.
    pub light: Option<f64>,
    /// `robotd` is driving — a dot, the ball or a fetch — so the legs and the head are not the brain's:
    /// `cmd` and `head` are zero, and `main.rs` sends them as zero, which `robotd` reads as nobody
    /// asking.
    pub hands_off: bool,
    /// Wants `robotd`'s chorale on (`robot.chorale`): singing with the ducks around.
    pub chorale: bool,
}

/// What the obstacle gate did to a walking command, one tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Gate {
    /// Fresh data, nothing close: as asked.
    Clear,
    /// The path was seen a while ago: half speed.
    Aging,
    /// The path is unseen: no advancing at all.
    Unseen,
    /// Something within `REACT_M`: slowed and steering away.
    Reacting,
    /// Something within `STOP_M`: stopped, turning away.
    Stopped,
}

/// One wander bout, for the line logged when it ends. Its job is to say *why* a duck did not get
/// far: a duck that sat at its start because the ToF never saw the path reads very differently
/// here from one that kept turning back.
#[derive(Debug, Clone, Copy, Default)]
struct Bout {
    start: [f64; 3],
    goal: [f64; 2],
    reached: bool,
    /// Metres walked by odometry — against the net displacement, how much the duck strayed off
    /// the straight line — and metres the commands asked for, which against the walked metres is
    /// how well the gait tracks the twist.
    path_m: f64,
    asked_m: f64,
    /// The closest it has been to the goal, and when (bout time) it last got meaningfully closer.
    best_left_m: f64,
    progress_at: f64,
    /// Seconds the duck wanted to walk and the gate said: as asked / half speed / not at all /
    /// slowed for something close.
    clear_s: f64,
    aging_s: f64,
    unseen_s: f64,
    reacting_s: f64,
    stopped: bool,
}

impl Bout {
    fn starting(pose: [f64; 3], goal: [f64; 2]) -> Self {
        Self {
            start: pose,
            goal,
            best_left_m: (goal[0] - pose[0]).hypot(goal[1] - pose[1]),
            ..Self::default()
        }
    }

    fn count(&mut self, gate: Gate, dt: f64) {
        match gate {
            Gate::Clear => self.clear_s += dt,
            Gate::Aging => self.aging_s += dt,
            Gate::Unseen => self.unseen_s += dt,
            Gate::Reacting => self.reacting_s += dt,
            Gate::Stopped => self.stopped = true,
        }
    }

    fn log(&self, pose: [f64; 3]) {
        let goal_m = (self.goal[0] - self.start[0]).hypot(self.goal[1] - self.start[1]);
        tracing::info!(
            covered_m = format!(
                "{:.2}",
                (pose[0] - self.start[0]).hypot(pose[1] - self.start[1])
            ),
            goal_m = format!("{goal_m:.2}"),
            left_m = format!(
                "{:.2}",
                (self.goal[0] - pose[0]).hypot(self.goal[1] - pose[1])
            ),
            reached = self.reached,
            path_m = format!("{:.2}", self.path_m),
            asked_m = format!("{:.2}", self.asked_m),
            clear_s = format!("{:.1}", self.clear_s),
            aging_s = format!("{:.1}", self.aging_s),
            unseen_s = format!("{:.1}", self.unseen_s),
            reacting_s = format!("{:.1}", self.reacting_s),
            stopped = self.stopped,
            "wander bout over"
        );
    }
}

/// Where on somebody it looks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Spot {
    Face,
    Feet,
    /// Off to wherever an idle head goes, for a moment.
    Away,
}

/// A straight step clear of an edge.
#[derive(Debug, Clone, Copy)]
struct StepAway {
    back: bool,
    from: [f64; 3],
    far: f64,
    since: f64,
}

/// Going round something in the way of a walk.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Round {
    /// Standing, looking left and right, since then.
    Look(f64),
    /// Walking to a point beside it, odometry frame, since then.
    Leg([f64; 2], f64),
}

/// Default (calm) head smoothing. Soft, so stepwise glance targets round off into animal motion.
const CALM_HEAD_ALPHA: f64 = 0.15;

/// Mouth-open animation length for one quack.
const QUACK_ANIM_S: f64 = 0.45;

/// Wander goals: how far away they are picked, metres. Far enough that a bout crosses a room
/// rather than shuffling, near enough that odometry — believed perfect until there is SLAM — has
/// not drifted much by the time the duck gets there.
const GOAL_DISTANCES: [f64; 3] = [1.0, 2.0, 3.0];
/// Directions tried per goal pick.
const GOAL_DIRECTIONS: usize = 16;
/// A goal this close is reached.
const GOAL_REACHED_M: f64 = 0.25;
/// A bout gives up on its goal after this long without getting `GOAL_PROGRESS_M` closer — a timer
/// from the distance and the commanded speed ended bouts short, because the gait does not walk
/// as fast as it is asked to, and by a margin that differs between the twin and a robot.
const GOAL_PATIENCE_S: f64 = 8.0;
const GOAL_PROGRESS_M: f64 = 0.1;
/// Even making progress, a bout ends after this: a goal it is still crawling toward is a duck
/// that should stop and look around anyway.
const BOUT_MAX_S: f64 = 90.0;
/// Inside this, the duck slows toward the goal instead of overshooting it.
const GOAL_SLOW_M: f64 = 0.4;
/// Where an obstacle stopped the duck is remembered this long (s, behaviour clock), and a goal
/// whose path passes within `BLOCKED_M` of it is not picked again — or the next goal is the same
/// wall from the same side.
const BLOCKED_S: f64 = 300.0;
const BLOCKED_M: f64 = 0.4;
/// Where a drop stopped the duck is remembered this long (s, behaviour clock). Within
/// `EDGE_NEAR_M` of such a spot the duck takes no step within `EDGE_FACING_RAD` of it, or
/// `EDGE_CORNER_RAD` in a corner: the ToF only sees ahead, and a turn in place drifts.
const EDGE_S: f64 = 60.0;
const EDGE_NEAR_M: f64 = 0.45;
/// Off next to such a spot, the laser comes back only this far from it, or it flaps at the edge
/// of `EDGE_NEAR_M` while the duck wanders along a ledge.
const LASER_EDGE_CLEAR_M: f64 = 0.6;
const EDGE_FACING_RAD: f64 = 1.3;
/// Stopped by a drop, the duck goes back this far along the way it came, the one floor it knows is
/// there, instead of turning about at the edge: every turn on the spot drifts.
const BACK_OFF_M: f64 = 0.55;
const BACK_OFF_ARRIVE_M: f64 = 0.12;
const BACK_OFF_MAX_S: f64 = 12.0;
/// Something in the way of a walk is walked round, this many times a walk: it stops, looks left and
/// right ([`LOOK_S`]), and takes the open way nearest to where it was going.
const ROUNDS: u32 = 4;
/// How far a way has to be open to be taken, how far along it goes at most before it heads for its
/// goal again, and how far short of what ends it.
const ROUND_OPEN_M: f64 = 0.45;
const ROUND_LEG_M: f64 = 0.7;
const ROUND_SHORT_M: f64 = 0.15;
const ROUND_LEG_S: f64 = 8.0;
/// The head's sweep.
const ROUND_YAW: f64 = 0.95;
/// Ways out tried in a row before it stands where it is, and for how long.
const BACK_OFF_TRIES: u32 = 4;
const NO_WAY_OUT_S: f64 = 15.0;
/// The way it came, a point every `TRAIL_STEP_M`, `TRAIL_M` of it. A jump past `TRAIL_JUMP_M` is not
/// walking.
const TRAIL_STEP_M: f64 = 0.05;
const TRAIL_M: f64 = 3.0;
const TRAIL_JUMP_M: f64 = 0.3;
const EDGE_CORNER_RAD: f64 = 1.0;
/// No turn on the spot with the floor's end this close to the trunk: on the robot one drifts
/// 3 cm/s, 5 cm as a rule and 24 at worst. A straight step clears it, by `STEP_SPARE_M` more and
/// `STEP_AWAY_M` at most.
const TURN_CLEAR_M: f64 = 0.32;
/// With no such step, one turn toward the way out still starts with this much.
const TURN_TIGHT_M: f64 = 0.25;
const STEP_SPARE_M: f64 = 0.06;
const STEP_AWAY_M: f64 = 0.35;
const STEP_AWAY_MAX_S: f64 = 4.0;
const STEP_BACK_VX: f64 = 0.22;
const STEP_BACK_START_VX: f64 = 0.3;
/// Steps clear in a row before it gives up on them.
const STEP_TRIES: u32 = 6;
/// Floor behind is known only where it walked this many seconds of walking ago, within this much of
/// straight back.
const TROD_S: f64 = 20.0;
const TROD_WIDE_M: f64 = 0.07;
/// With nothing known behind and an edge in front, it steps back blind ([`Brain::step_away`]) as
/// far as a tight turn needs, within these, and not again within [`BLIND_AGAIN_M`] of where it did.
const BLIND_BACK_M: f64 = 0.10;
const BLIND_MAX_M: f64 = 0.20;
const BLIND_AGAIN_M: f64 = 0.30;
/// The look down before a turn: the head's pitch, and how near the last one still counts.
const LOOK_DOWN: f64 = -0.55;
const LOOKED_DOWN_M: f64 = 0.12;
const CALL_EVERY_S: f64 = 60.0;

/// How a song is going, in [`State::Sing`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct SingPhase {
    /// Asked to sit.
    sat: bool,
    /// The chorale has sung a part: the song has started.
    heard: bool,
    /// The song is over, or never came: chorale off, standing up.
    done: bool,
    /// Asked to stand.
    stood: bool,
    /// It started the song, rather than joined one.
    own: bool,
    /// The furthest beat sung: a smaller one is the next piece, and this one is over.
    last_beats: f64,
    /// Seconds without a beat since one was sung.
    quiet_s: f64,
}

/// How being fooled is going, in [`State::Fooled`].
#[derive(Debug, Clone, Copy, Default)]
struct Ring {
    /// Where the ring was: odometry `[x, y]` and trunk-frame height.
    xy: [f64; 2],
    z: f64,
    honked: bool,
    /// The tragedy has been asked for.
    mourned: bool,
    /// When it last asked to stand up.
    up_at: Option<f64>,
    /// Which way it looks not to see it, in [`State::Innocent`]: 1 left, -1 right.
    away: f64,
    /// How many of [`INNOCENT_SOUNDS`] it has made.
    said: usize,
}

/// A finger gun aimed at it, in [`State::Shot`].
#[derive(Debug, Clone, Copy, Default)]
struct Shot {
    /// Which hand, and where: odometry `[x, y]` and trunk-frame height.
    id: u32,
    xy: [f64; 2],
    z: f64,
    /// When it was hit, and when it went over, in seconds into the state.
    hit_at: Option<f64>,
    over_at: Option<f64>,
    /// How many of [`shot::DYING_SOUNDS`] it has made.
    said: usize,
}

/// What can stir a feeling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Trigger {
    /// Met somebody, after a while alone.
    Hello,
    /// Whoever was with it has gone.
    Left,
    /// Somebody is there and does nothing with it.
    Ignored,
    /// Spoken to by somebody already close.
    Spoken,
    /// Turned down what a hand held out.
    Refused,
    Pushed,
    /// A duck it has never met.
    DuckNew,
    /// A duck it has met before, not a friend yet.
    DuckKnown,
    /// A friend arrived.
    Friend,
    /// A friend around is coming closer.
    FriendNear,
    /// A friend that had been around has gone.
    FriendLeft,
    /// Smelled an object.
    Smelled,
    /// Smelled an object of the colour or shape it loves.
    Loved,
    /// An object it cannot stand turned up close.
    Disliked,
    /// Gave somebody what it carried.
    Gave,
    /// The hand that petted it has gone.
    Petted,
    /// It asked for more petting and the hand did not come back.
    PetCut,
    /// A long petting, over.
    PettedLong,
    /// Done with the ball, happily; or it got away.
    BallDone,
    BallGone,
    /// A song with other ducks, over.
    Sang,
}

/// The odds that a trigger stirs something, how long before it can again (s), and what it stirs,
/// by weight: the duck's temper, all in one place.
type Feeling = (Trigger, f64, f64, &'static [(&'static str, f64)]);
const FEELINGS: [Feeling; 21] = [
    (
        Trigger::Sang,
        0.7,
        60.0,
        &[("laugh", 2.0), ("excited", 1.0), ("yes", 1.0)],
    ),
    (
        Trigger::DuckNew,
        0.9,
        30.0,
        &[("curious", 3.0), ("mmh", 1.0)],
    ),
    (
        Trigger::DuckKnown,
        0.8,
        60.0,
        &[("yes", 2.0), ("mmh", 1.0), ("curious", 1.0)],
    ),
    (
        Trigger::Friend,
        1.0,
        120.0,
        &[("excited", 3.0), ("laugh", 2.0), ("yes_fast", 1.0)],
    ),
    (
        Trigger::FriendNear,
        0.7,
        120.0,
        &[("yes_fast", 2.0), ("excited", 1.0)],
    ),
    (Trigger::FriendLeft, 0.8, 300.0, &[("sad", 1.0)]),
    (
        Trigger::Hello,
        0.7,
        60.0,
        &[("excited", 2.0), ("yes_fast", 1.0)],
    ),
    (Trigger::Left, 0.7, 300.0, &[("sad", 1.0)]),
    (
        Trigger::Ignored,
        1.0,
        180.0,
        &[("impatient", 3.0), ("mock", 1.0)],
    ),
    (
        Trigger::Spoken,
        0.5,
        20.0,
        &[("yes", 2.0), ("mmh", 2.0), ("curious", 2.0), ("laugh", 1.0)],
    ),
    (Trigger::Refused, 1.0, 0.0, &[("no", 1.0)]),
    (
        Trigger::Pushed,
        1.0,
        3.0,
        &[("angry", 2.0), ("defiant", 2.0), ("mock", 1.0)],
    ),
    (
        Trigger::Smelled,
        0.6,
        30.0,
        &[("curious", 3.0), ("mmh", 3.0), ("no", 1.0)],
    ),
    (
        Trigger::Gave,
        0.6,
        30.0,
        &[("excited", 1.0), ("laugh", 1.0), ("yes", 1.0)],
    ),
    (Trigger::Petted, 0.3, 60.0, &[("mmh", 2.0), ("laugh", 1.0)]),
    (
        Trigger::PetCut,
        0.8,
        30.0,
        &[("impatient", 2.0), ("sad", 1.0), ("mmh", 1.0)],
    ),
    (
        Trigger::PettedLong,
        0.8,
        60.0,
        &[("mmh", 2.0), ("laugh", 2.0), ("yes", 1.0)],
    ),
    (
        Trigger::Loved,
        0.9,
        20.0,
        &[("excited", 3.0), ("laugh", 1.0), ("yes_fast", 1.0)],
    ),
    (
        Trigger::Disliked,
        0.8,
        60.0,
        &[("no", 3.0), ("defiant", 1.0), ("mock", 1.0)],
    ),
    (
        Trigger::BallDone,
        0.8,
        30.0,
        &[("excited", 2.0), ("laugh", 1.0)],
    ),
    (
        Trigger::BallGone,
        0.8,
        30.0,
        &[("impatient", 1.0), ("sad", 1.0), ("mmh", 1.0)],
    ),
];
/// Petting. The hand counts as gone this long after the last touch the mic heard: the mic hears
/// a stroking hand in bouts, with gaps of up to 2 s between strokes.
const PET_LINGER_S: f64 = 2.5;
/// Petted for less than this, it asks for more when the hand goes...
const PET_SHORT_S: f64 = 6.0;
/// ...for this long, before giving up, and out loud once it has been asking this long.
const PET_ASK_S: f64 = 4.0;
const PET_ASK_QUIET_S: f64 = 0.8;
/// A petting this long is a long one: fully melted, and satisfied after.
const PET_LONG_S: f64 = 20.0;
/// Petted again within this of the last touch, it starts with the excited wiggle.
const PET_AGAIN_S: f64 = 45.0;

/// The circle game: it looked at the ring, so it lost. The shock this long, beak wide open; then
/// `devastated`, which sits it down, and a sulk on the floor before it gets up.
const FOOLED_SHOCK_S: f64 = 1.1;
const DEVASTATED_S: f64 = 8.5;
const FOOLED_SULK_S: f64 = 3.0;
/// Not fooled again for this long after getting up.
const FOOLED_AGAIN_S: f64 = 15.0;
/// It saw the ring coming, and makes a show of not seeing it: frozen until the whip away, a peek
/// back from here to where it is nearly caught, away again, and then the laugh.
const INNOCENT_WHIP_S: f64 = 0.45;
const INNOCENT_PEEK_S: f64 = 3.4;
const INNOCENT_CAUGHT_S: f64 = 4.6;
const INNOCENT_S: f64 = 6.4;
/// How far round and up it looks.
const INNOCENT_YAW: f64 = 1.5;
const INNOCENT_UP: f64 = 0.4;
/// Whistling, as near as a duck gets, and the squawk of nearly looking.
const INNOCENT_SOUNDS: [(f64, Sound); 4] = [
    (1.1, Sound::Coo),
    (2.3, Sound::Coo),
    (INNOCENT_CAUGHT_S, Sound::Bwep),
    (5.4, Sound::Coo),
];
/// Then, from the end of the laugh, it plays again after this much.
const INNOCENT_AGAIN_S: f64 = 5.0;
const INNOCENT_LAUGH_S: f64 = 3.3;
/// Asked to stand and still seated after this long, it asks again.
const FOOLED_UP_AGAIN_S: f64 = 4.0;

/// Shot, it goes over backwards only with this much floor known around it and none of it ending
/// within [`LEDGE_M`] of an edge seen in the last [`LEDGE_S`], and not in the first moments after
/// it was put somewhere: it does not see behind it, and that might be a table. Otherwise it dies
/// sitting down.
const FALL_ROOM_M: f64 = 0.35;
const LEDGE_M: f64 = 2.5;
const LEDGE_S: f64 = 600.0;
const SET_DOWN_S: f64 = 20.0;
/// `robotd` takes no longer than this to throw it over; still standing after, it was refused.
const GO_OVER_S: f64 = 1.5;
/// Not shot again for this long after getting up, nor held up again after a gun that never fired.
const SHOT_AGAIN_S: f64 = 12.0;
const SPARED_AGAIN_S: f64 = 3.0;

/// How long each lasts (s), as `robotd/emotions/` has them.
const EMOTION_S: [(&str, f64); 12] = [
    ("angry", 2.5),
    ("curious", 2.9),
    ("defiant", 2.1),
    ("excited", 3.3),
    ("impatient", 2.5),
    ("laugh", 2.9),
    ("mmh", 1.9),
    ("mock", 2.5),
    ("no", 1.7),
    ("sad", 7.5),
    ("yes", 1.4),
    ("yes_fast", 1.4),
];
/// Feelings come this far apart at least, a push and a refusal aside: those answer somebody.
const FEEL_GAP_S: f64 = 10.0;
/// Company counts as a visit past this, gone after this long out of sight, and ignoring the duck
/// after this long with nothing said or done.
const VISIT_S: f64 = 20.0;
const LEFT_S: f64 = 12.0;
const IGNORED_S: f64 = 75.0;

/// A push, while it stands still: the trunk turns at this rate (rad/s). Standing about it stays
/// under 0.9, whatever the head does. Told from a lift by waiting a moment: a lift goes on.
const PUSH_RAD_S: f64 = 1.5;
const PUSH_STILL_S: f64 = 1.5;
const PUSH_WAIT_S: f64 = 0.6;
/// A second one this soon, and it goes somewhere else.
const PUSH_AGAIN_S: f64 = 40.0;

/// Pushed from further round than this (rad off the nose), it looks over its shoulder, more often than
/// not, before it says what it thinks: this far round, for this long.
const PUSH_BEHIND_RAD: f64 = 1.9;
const LOOK_BACK_CHANCE: f64 = 0.65;
const LOOK_BACK_RAD: f64 = 2.1;
const LOOK_BACK_S: f64 = 1.8;

/// A hand's offer turned down now and then, and any offer left alone for a while after.
const REFUSE_CHANCE: f64 = 0.15;
/// Singing together. A duck close on the radio is this strong, dBm — a rough nearness: a room's
/// walls and bodies move it as much as distance does, to be measured with real ducks.
const SING_NEAR_DBM: i16 = -65;
/// Its own song: not before this long after starting, then at most this often (seconds, shorter for
/// a sociable duck), only with a duck seen with the camera this recently, and with these odds once
/// a minute while all that holds.
const SING_FIRST_S: f64 = 300.0;
const SING_GAP_S: f64 = 1200.0;
const SING_SEEN_S: f64 = 30.0;
const SING_ROLL_S: f64 = 60.0;
const SING_CHANCE: f64 = 0.3;
/// Joining another's: at most this long after its last song, seconds.
const SING_AGAIN_S: f64 = 180.0;
/// Up for a song and nobody singing after this long, seconds, it gives up; and a song lasts this
/// long at most, whatever the chorale does.
const SING_WAIT_S: f64 = 30.0;
const SING_MAX_S: f64 = 300.0;
/// Not getting anywhere. While it walks forward on its own, the odometry's progress against what it
/// asked for, over [`STUCK_WINDOW_S`] — after the first [`STUCK_START_S`] of a walk, while the gait
/// gets going: under [`STUCK_RATIO`] of at least [`STUCK_ASKED_M`] asked is a duck pushing against
/// something the ToF did not see (a table leg, a wall at a slant). Under [`SLOW_RATIO`] is said, for
/// tuning: in the simulator a free walk at full speed covers 0.5–0.6 of what it asks.
const STUCK_MIN_VX: f64 = 0.05;
const STUCK_START_S: f64 = 1.0;
const STUCK_WINDOW_S: f64 = 2.5;
const STUCK_ASKED_M: f64 = 0.10;
const STUCK_RATIO: f64 = 0.3;
const SLOW_RATIO: f64 = 0.45;
/// It then backs this far, the floor behind allowing, and turns away by this much (rad); stuck
/// again within [`STUCK_AGAIN_S`], it turns further.
const STUCK_BACK_M: f64 = 0.20;
const STUCK_TURN_RAD: (f64, f64) = (1.6, 2.6);
const STUCK_AGAIN_S: f64 = 30.0;

/// A sit that has not happened after this long, seconds, is sung standing.
const SING_SIT_S: f64 = 3.0;

/// News of another duck it was too busy to answer is let go after this long, seconds — a duck
/// arriving after the longer one, which covers standing up from a nap.
const DUCK_NEWS_S: f64 = 10.0;
const DUCK_MET_NEWS_S: f64 = 60.0;
/// A duck seen clearly: in view this long, seconds, found by this many looks of it in that time
/// (of about 12, tracking at 4 Hz), and in a look this recent.
const DUCK_SEEN_S: f64 = 3.0;
const DUCK_SEEN_LOOKS: u32 = 8;
const DUCK_SEEN_FRESH_S: f64 = 0.5;
/// And greeted by sight at most this often, seconds.
const DUCK_SEEN_AGAIN_S: f64 = 120.0;
/// How long it looks round for a duck it heard and did not greet with a feeling.
const DUCK_LOOK_S: f64 = 4.0;
/// At most one photo of its own this often, seconds, for a duck of middling curiosity.
const PHOTO_GAP_S: f64 = 600.0;
/// None in its first minutes: what it sees first is where it was switched on.
const PHOTO_FIRST_S: f64 = 180.0;
/// Of the moments worth one, the share it takes a photo of.
const PHOTO_CHANCE: f64 = 0.6;
/// Its head on the thing: this long after it caught its eye.
const PHOTO_FRAME_S: f64 = 1.2;
/// How long after that it waits to be standing still before letting the moment go.
const PHOTO_WAIT_S: f64 = 4.0;
/// What the hand held, seen longer ago than this, is not what is at the beak now.
const HELD_SEEN_S: f64 = 4.0;
/// One it cannot stand turning up this close gets a "no".
const DISLIKE_M: f64 = 1.0;
const REFUSE_EVERY_S: f64 = 120.0;
const REFUSED_S: f64 = 12.0;
/// Something held out no further than this from a wall the map knows is the wall: one it stopped at
/// read as an offer, ten times in ten minutes of simulated room (2026-12-16). Only the map tells them
/// apart: remembering what the sensor saw while the duck moved made a wall of the giving hand. The
/// depth sensor sits this far ahead of the trunk.
const OFFER_WALL_M: f64 = 0.06;
const SENSOR_AHEAD_M: f64 = 0.08;

/// On the way to smell something it may stop this far off and shine its light on it.
const INSPECT_CHANCE: f64 = 0.35;
const INSPECT_M: f64 = 0.42;
const INSPECT_S: f64 = 4.0;
const INSPECT_LIGHT_S: f64 = 0.5;
const INSPECT_LIGHT: f64 = 0.6;

/// In the dark it lights its way, low. Dark is the camera working this hard (ms) for this long, and
/// light again is under the second: a dark room reads 310 to 390, a dim one 80, a lit one 10, and the
/// dark one 160 and more with this light on (robot, 2026-12-16). Brighter, its own light would read as
/// the dim room's. At 180 for 6 s it lit up in a home in the evening that was not that dark (Antoine,
/// 17 Dec): the threshold sits just under the dark room now, and wants longer.
pub const NIGHT_LIGHT: f64 = 0.1;
const DARK_MS: f64 = 290.0;
const DAY_MS: f64 = 60.0;
const DARK_FOR_S: f64 = 15.0;
/// What the camera reads goes in the journal this often, for the next time this is tuned.
const LIGHT_TOLD_S: f64 = 300.0;
/// Dark again this soon after the light went off, it was its own light it saw, off something close: the
/// next time it wants to be surer, this many times longer each time, up to the second.
const RELIT_S: f64 = 20.0;
const SURER: f64 = 4.0;
const SUREST_S: f64 = 300.0;

/// Whether it is dark, from [`World::camera_ms`].
struct Night {
    dark: bool,
    /// Since when the reading says otherwise.
    since: Option<f64>,
    off_at: f64,
    sure_s: f64,
    told_at: f64,
}

impl Night {
    fn new() -> Self {
        Self {
            dark: false,
            since: None,
            off_at: f64::NEG_INFINITY,
            sure_s: DARK_FOR_S,
            told_at: f64::NEG_INFINITY,
        }
    }

    fn step(&mut self, now: f64, camera_ms: Option<f64>) {
        let Some(ms) = camera_ms else { return };
        if now - self.told_at >= LIGHT_TOLD_S {
            self.told_at = now;
            tracing::info!(camera_ms = ms as u32, dark = self.dark, "how dark it is");
        }
        let (otherwise, for_s) = if self.dark {
            (ms < DAY_MS, self.sure_s)
        } else {
            (ms > DARK_MS, DARK_FOR_S)
        };
        if !otherwise {
            self.since = None;
            return;
        }
        if now - *self.since.get_or_insert(now) < for_s {
            return;
        }
        self.since = None;
        self.dark = !self.dark;
        if !self.dark {
            self.off_at = now;
            tracing::info!(camera_ms = ms as u32, "light enough — flashlight off");
            return;
        }
        self.sure_s = if now - self.off_at < RELIT_S {
            (self.sure_s * SURER).min(SUREST_S)
        } else {
            DARK_FOR_S
        };
        tracing::info!(camera_ms = ms as u32, "it is dark — lighting its way");
    }
}

/// Called: a voice after this much quiet, by somebody not already there. It looks for them, turning
/// part way round between looks, and goes over.
const CALL_QUIET_BEFORE_S: f64 = 3.0;
const CALLED_S: f64 = 25.0;
const CALLED_AGAIN_S: f64 = 20.0;
const CALLED_LOOKS: u32 = 3;
const CALLED_SURVEY_S: f64 = 3.0;

/// Breathing, standing about: in, out, and a rest, longer when tired. The neck rises and the head
/// tips back as much, so the camera keeps its aim; the rest keeps it still for the motion detector.
const BREATH_IN_S: f64 = 0.9;
const BREATH_OUT_S: f64 = 1.2;
const BREATH_REST_S: (f64, f64) = (1.0, 2.6);
const BREATH_NECK_RAD: f64 = 0.08;
const BREATH_Z_M: f64 = 0.006;

/// The slowest forward command the gait actually walks at, m/s. Below it the walking policy
/// stands still with its label still saying `walk` — measured on the twin: legs at rest under
/// ~0.12 m/s, and a gait that would not *start* from a standstill at 0.14. Everything that scales
/// the walking speed down (aging ToF data, closing on an obstacle, arriving at a goal) used to land
/// there, which is a duck that stops for no visible reason and gives up on its goal.
const MIN_WALK_VX: f64 = 0.15;
/// A walk starts with this long at full speed, which is what gets the gait going.
const START_KICK_S: f64 = 0.6;

/// Novelty grid cell size (metres). Coarse on purpose: "have I hung around this half-metre
/// patch" is the right granularity for boredom.
const CELL_M: f64 = 0.5;

/// How long a ground pick may go unacknowledged before the brain decides it was refused.
/// `robotd` takes it up on the next tick, and the state stream says so a tick later, so a pick
/// that was going to run is visibly busy well inside this.
const PICK_ACK_S: f64 = 1.5;
/// Standing still this long before it bends: straight out of a walk, a robot tipped over.
const PICK_STILL_S: f64 = 1.0;

/// Below this energy the duck stops chasing the dot (laser tracking off) and rests; above
/// `LASER_RESTED_E` it plays again. The gap is what keeps it from flicking on and off.
const LASER_TIRED_E: f64 = 0.2;
const LASER_RESTED_E: f64 = 0.45;
/// A chase ends once no dot has been followed for this long: whoever held the laser stopped.
const LASER_LOST_S: f64 = 2.0;
/// After a chase that ended at an edge the laser stays off this long, so a dot held past the edge
/// does not walk the duck straight back to it.
const LASER_EDGE_S: f64 = 30.0;
/// After taking the legs back at an edge, `robot.state` can still say the laser is on with a dot
/// for a few frames, until `robotd` has the switch-off. That is the same stop, not a new one: it
/// is not taken again for this long, or every tick of it would add a hard stop and the duck,
/// "boxed in", would spin on the spot at the edge.
const EDGE_STOP_HOLD_S: f64 = 1.5;

/// Ball play needs this much energy to start, and ends below `BALL_TIRED_E`.
const BALL_MIN_E: f64 = 0.35;
const BALL_TIRED_E: f64 = 0.2;
/// How long to look for a ball before deciding there is none around.
const BALL_SEARCH_S: f64 = 26.0;
/// A ball not seen for this long, once found, has rolled away for good — or been picked up.
const BALL_LOST_S: f64 = 15.0;
/// After a search that found nothing, how long before looking again; doubled for every miss in
/// a row, up to `BALL_RETRY_MAX_S`. A room with no ball in it stops costing a spin every minute.
const BALL_RETRY_S: f64 = 180.0;
const BALL_RETRY_MAX_S: f64 = 1800.0;
/// Seconds of play that make the duck fully bored of the ball. Boredom shortens the next game and
/// makes one less likely; it wears off over `BALL_FORGET_S`.
const BALL_BORED_S: f64 = 300.0;
const BALL_FORGET_S: f64 = 1200.0;

/// A survey: standing still with the head sweeping side to side, so the map gets a wide view of
/// this place (`mapping-design.md` §2: the map grows only where the robot stops and looks).
const SURVEY_S: (f64, f64) = (4.0, 6.0);
const SURVEY_YAW: f64 = 0.9;
/// Lost, the duck stays put and surveys — turning a little between surveys — rather than walking
/// off and making the search harder. For this long at most: a map that never recognises the place
/// is not a reason to stop living, and stops made while lost still become an island the map can
/// join later.
const LOST_PATIENCE_S: f64 = 90.0;
/// Goals keep this far from a wall the map knows, along the whole path.
const MAP_WALL_M: f64 = 0.15;
/// How far around a goal counts towards "what is there to discover", and how much that weighs
/// against the novelty grid's dwell.
const DISCOVER_M: f64 = 0.5;
const DISCOVER_WEIGHT: f64 = 1.0;

/// Walking backwards, by odometry: forward speed below this (m/s, smoothed over `BACK_TAU`). The
/// brain never asks for it — the head ToF looks ahead only, and nothing sees behind — so backing up
/// is something else moving the robot: autonomous soccer lining up a kick, or the gait stepping to
/// keep its balance under a body pose.
const BACK_V: f64 = -0.04;
const BACK_TAU: f64 = 0.4;
/// Backing up with a wall the map knows (or a spot where the ToF stopped the duck) this close
/// behind is stopped at once: whatever was moving the robot is ended, and it steps away.
const REAR_M: f64 = 0.35;
/// No body pose that leans the robot (Stretch, Dance) with a wall this close behind.
const REAR_POSE_M: f64 = 0.40;
/// How long the step away from a wall behind lasts.
const BRACE_S: f64 = 1.0;
/// The walking policy drifts backwards when it turns in place. With a wall this close behind, a
/// turn creeps forward instead of pivoting, when the way ahead is clear.
const CREEP_REAR_M: f64 = 0.45;
/// Attention (`attention.rs`): someone this far off the nose, while the duck stands about, gets
/// the body turned to them, at this rate, until they are within `FACE_DONE_RAD`.
const FACE_RAD: f64 = 0.9;
const FACE_DONE_RAD: f64 = 0.25;
const FACE_RATE: f64 = 0.7;
/// Gives up on turning toward somebody after this long: they moved, or the odometry slipped.
const FACE_S: f64 = 4.0;
/// A voice turns the duck toward a person last seen within this long, wherever they are now.
const PERSON_MEMORY_S: f64 = 60.0;
/// A person is greeted with a chirp when one is seen after nobody was for this long: meeting
/// somebody, not finding them again after a glance away.
const HELLO_ABSENT_S: f64 = 120.0;
/// Standing about is held this long at most while somebody holds the duck's attention.
const ENGAGED_MAX_S: f64 = 30.0;

/// Company, the first drive: how long somebody must be around to fill it, and how long alone
/// empties it again.
const COMPANY_FILL_S: f64 = 20.0;
const COMPANY_FADE_S: f64 = 600.0;
/// Somebody seen this recently is company — if they are within `COMPANY_NEAR_M`. Somebody across
/// the room is not company yet: they neither fill it nor let it fade, and are worth going over to.
const COMPANY_SEEN_S: f64 = 2.0;
const COMPANY_NEAR_M: f64 = 1.5;
/// Below this the duck is lonely: it calls out now and then, and wanders more — looking for
/// somebody.
const LONELY: f64 = 0.3;
/// A lonely duck's calls are this far apart, seconds, and never within this long of seeing a
/// person.
const CALL_GAP_S: (f64, f64) = (40.0, 90.0);
const CALL_QUIET_S: f64 = 30.0;
/// Below this much company, a person looked at for `APPROACH_LOOK_S` gets walked to.
const APPROACH_SEEK: f64 = 0.7;
const APPROACH_LOOK_S: f64 = 1.5;
/// Only people this far, metres: nearer is already company, farther is a guess.
const APPROACH_MIN_M: f64 = 0.8;
const APPROACH_MAX_M: f64 = 3.5;
/// Arrived: this close to their feet, trunk to foot — or their legs this close ahead of the beak
/// (`REACT_M`) with them within `APPROACH_LEGS_M`.
const APPROACH_ARRIVE_M: f64 = 0.5;
const APPROACH_LEGS_M: f64 = 0.9;
/// Out of sight this long, the approach is given up; it is capped at `APPROACH_MAX_S`, and the
/// next one waits `APPROACH_COOL_S`.
const APPROACH_LOST_S: f64 = 3.0;
const APPROACH_MAX_S: f64 = 25.0;
const APPROACH_COOL_S: f64 = 60.0;
/// Too tired to go over to anybody.
const APPROACH_MIN_E: f64 = 0.25;
/// Called by open hands, it walks to the hands themselves, not to the person: the beak stops this
/// short of them. Hands are placed by how big they look, so what the ToF sees ahead is taken for
/// them up to this much nearer than they were placed; anything nearer still is in the way.
const HANDS_SHORT_M: f64 = 0.13;
const HANDS_SLACK_M: f64 = 0.25;
/// Lost from sight this near the beak they are under it: arrived.
const HANDS_UNDER_M: f64 = 0.35;
/// It stays with them at least this long.
const HANDS_STAY_S: f64 = 8.0;
/// Another duck is gone over to out of curiosity, whatever the company: one found by at least
/// `VISIT_HITS` looks (the duck detector sees ducks that are not there, a look or two at a time),
/// from `VISIT_MIN_M` away, up to `VISIT_ARRIVE_M` from it, and not again for `VISIT_COOL_S`.
const VISIT_HITS: u32 = 5;
const VISIT_MIN_M: f64 = 0.6;
const VISIT_ARRIVE_M: f64 = 0.45;
const VISIT_COOL_S: f64 = 120.0;
/// Standing about, it goes after somebody it watched move this recently, whatever the company, and
/// leaves this long between two goes.
const FOLLOW_MOVING_S: f64 = 4.0;
const FOLLOW_COOL_S: f64 = 30.0;
/// Going over starts only to somebody in a look this recent: a remembered one would be given up at
/// once, and cost the wait before the next go.
const APPROACH_FRESH_S: f64 = 1.5;
/// A walk stops to watch somebody new or moving, and not again for this long.
const WATCH_COOL_S: f64 = 20.0;

/// Fetching. Never sooner than this after the last one ended (Antoine, 16 Dec 2026), and not in the
/// first minute.
const FETCH_EVERY_S: f64 = 30.0;
const FETCH_FIRST_S: f64 = 60.0;
const FETCH_MIN_E: f64 = 0.35;
/// An object is believed after this many looks, at this score.
const FETCH_LOOKS: u32 = 6;
const FETCH_SCORE: f32 = 0.6;
/// What fits the beak across, and is not longer than a pen: the grasp got a big one 7 times in 10
/// (16 Dec 2026).
const FETCH_WIDTH_MAX_M: f64 = 0.06;
const FETCH_LENGTH_M: (f64, f64) = (0.01, 0.20);
/// Half out of the picture, or with no shape yet, it is looked at for this long before deciding;
/// the same one not again for a while.
const PEER_S: f64 = 3.0;
const PEER_AGAIN_S: f64 = 20.0;
/// Where a fetch failed, or where the duck put something down, is left alone this long.
const FETCH_AVOID_S: f64 = 180.0;
const FETCH_AVOID_M: f64 = 0.3;
/// Smelling an object: this often, nothing twice within `SNIFF_AGAIN_S`, from no further than this.
const SNIFF_EVERY_S: f64 = 20.0;
const SNIFF_AGAIN_S: f64 = 180.0;
const SNIFF_MAX_M: f64 = 1.5;
const SNIFF_MIN_E: f64 = 0.2;
/// Something in the way on the way there: it waits this long for it to go before giving up.
const SNIFF_WAIT_S: f64 = 2.5;
/// Trunk to object on arrival: the ground pick's beak comes down about 0.13 m ahead (measured).
const SNIFF_ARRIVE_M: f64 = 0.17;
const SNIFF_WALK_S: f64 = 15.0;
/// What it smelled makes it sneeze this often.
const SNIFF_SNEEZE: f64 = 0.25;
/// An object that turns up where the duck had been looking for this long was put or thrown there:
/// gone to see this often, while it is still news.
const APPEAR_WATCH_S: f64 = 1.2;
const APPEAR_CHANCE: f64 = 0.85;
const APPEAR_NEWS_S: f64 = 10.0;
/// One seen this recently is no news, nor is what the duck itself just put down.
const APPEAR_KNOWN_S: f64 = 60.0;
const APPEAR_LOOKS: u32 = 3;
/// Well inside the picture, left and right, and how far the head may have nodded meanwhile.
const APPEAR_YAW_RAD: f64 = 0.45;
const APPEAR_PITCH_RAD: f64 = 0.3;
/// The laser and the twist are given this long to go quiet before the fetch is asked for; a
/// fetch not running this long after the state was entered was refused.
const FETCH_SETTLE_S: f64 = 0.4;
const FETCH_ACK_S: f64 = 4.0;
/// Looking for somebody to bring it to, once it is held.
const CARRY_LOOK_S: f64 = 5.0;
/// Seen this recently, a person is walked to; three goes at most. Looking for a way round ([`LOOK_S`])
/// and turning away are both looking away from them.
const CARRY_SEEN_S: f64 = 5.0;
const CARRY_GOES: u32 = 3;
/// With nobody around it is carried this far, or this long, then put down.
const CARRY_M: (f64, f64) = (0.8, 1.8);
const CARRY_S: f64 = 25.0;
/// Whatever happens, it is put down after this.
const CARRY_MAX_S: f64 = 60.0;
/// A commanded-shut beak that reads empty for this long lost what it held.
const JAW_EMPTY_S: f64 = 1.0;
/// Giving it: looking up at their face with it, then the head down, the beak open, and up again.
const GIVE_SHOW_S: f64 = 1.8;
const DROP_LOWER_S: f64 = 0.8;
/// The odds of putting it down gently, with a ground pick, rather than dropping it: for what it
/// loves, what it is about to smell, somebody's feet, and anything else.
const GENTLE_LOVED: f64 = 0.9;
const GENTLE_SMELL: f64 = 0.7;
const GENTLE_GIVE: f64 = 0.5;
const GENTLE_ELSE: f64 = 0.2;
/// Into the ground pick when the beak opens: the head is down at the floor by then (the pick
/// takes 4 s a cycle and stops at 0.7 of one).
const GENTLE_OPEN_S: f64 = 1.5;
const DROP_OPEN_S: f64 = 1.2;
const DROP_BWEP_S: f64 = 0.3;
const GIVE_PROUD_S: f64 = 2.8;
const DROP_LOOK_S: f64 = 1.2;
/// The head for letting go (pitch positive up).
const DROP_HEAD: [f64; 4] = [0.0, -0.7, 0.0, 0.0];
/// Another duck's face above the trunk: level with its own.
const DUCK_FACE_Z_M: f64 = 0.12;
/// A person's face above the trunk, metres, until one was seen whole, and what is believed.
const FACE_Z_M: f64 = 1.4;
const FACE_Z_RANGE_M: (f64, f64) = (0.4, 1.7);
const FACE_BELOW_TOP_M: f64 = 0.12;
/// Watching somebody, it looks up no steeper than this, which keeps their body in the picture.
const WATCH_UP_TAN: f64 = 1.3;
/// Looking up at somebody and not seeing them for this long, it looks where it last saw them.
const WATCH_LOST_S: f64 = 1.5;

/// A jaw commanded to or below this is the beak shut (the closed end of its travel is -5°), and
/// where it settles after `JAW_SETTLE_S` is what a grab is judged against.
const JAW_SHUT_TARGET_RAD: f64 = -4.5 * std::f64::consts::PI / 180.0;
const JAW_SETTLE_S: f64 = 0.6;
/// An offer not settled by then is given up on; the offer's own time-out is 8 s an opening.
const OFFERED_MAX_S: f64 = 20.0;
/// Running off with a gift: this far, after turning its back on the giver for at most that long.
const RUN_M: (f64, f64) = (2.5, 4.0);
/// Not every gift: the rest are put down there and smelled, or carried to somebody.
const RUN_CHANCE: f64 = 0.3;
/// A wall on the way turns it by about this; that many of them, and it puts it down.
const RUN_SWERVE_RAD: f64 = 1.2;
const RUN_SWERVES: u32 = 8;
const RUN_TURN_MAX_S: f64 = 3.0;
const RUN_MAX_S: f64 = 23.0;
/// Less than this far, that long after turning, is stuck: it is put down there.
const RUN_STALL_M: f64 = 0.3;
const RUN_STALL_S: f64 = 4.0;

/// What the beak carries.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Holding {
    since: f64,
    from: [f64; 2],
    /// How far it is carried with nobody around.
    carry_m: f64,
    /// Times it set off toward somebody.
    goes: u32,
    /// How long the beak has been shut on nothing.
    empty_s: f64,
    /// Taken from a hand: run off with, not brought to anybody.
    gift: bool,
    /// Its colour or shape is one it loves.
    loved: bool,
}

/// Wrap an angle to (-π, π].
pub fn wrap_angle(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// xorshift64. Good enough for behaviour randomness, no crate needed.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed | 1)
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    /// Uniform in [0, 1).
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
    /// Uniform in [-a, a].
    fn sym(&mut self, a: f64) -> f64 {
        self.range(-a, a)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Stand still, head mostly neutral with tiny slow drifts.
    Chill,
    /// Stand still, actively glance in random directions.
    LookAround,
    /// Walk to a goal point in the odometry frame, picked toward space not yet visited.
    Wander,
    /// Rotate in place, usually to pick a new direction.
    TurnInPlace,
    /// A short burst of full-speed scampering with jerky heading changes. Only entered with
    /// fresh, clear ToF data ahead.
    Zoomies,
    /// Crane the head up, lean back, yawn, coo, then a head shake.
    Stretch,
    /// A quick full-body shiver, shaking the feathers back into place.
    Ruffle,
    /// A body-pose groove on the standing gait, the head grooving along.
    Dance,
    /// Inhale, hitch, a violent CHOO with a chirp, ring-down, dazed look around.
    Sneeze,
    /// Run the ground-pick policy and wait for it to finish.
    GroundPick,
    /// Walking up to an object to smell it; the ground pick does the smelling.
    Sniff,
    /// Plays an emotion ([`FEELINGS`]), standing.
    Emote,
    /// Pushed from behind: looks over its shoulder.
    LookBack,
    /// Looked at the circle somebody made with their fingers: shocked, then devastated, sat down.
    Fooled,
    /// A finger gun is aimed at it: frozen, then shot, staggering, and over backwards.
    Shot,
    /// Saw the circle coming: looks elsewhere, as if there were nothing to see.
    Innocent,
    /// Shines its flashlight on an object, now and then, on the way to smell it.
    Inspect,
    /// Something is held out to the beak: stands still, beak open, and takes it.
    Offered,
    /// Running off with what it was given.
    RunOff,
    /// Going back the way it came, from an edge that stopped it.
    BackOff,
    /// Sit, and either doze (head sinking, snapping back awake, dream twitches) or relax seated.
    /// Ends by standing up, usually into a Stretch.
    Nap,
    /// Being petted: melt into the hand, an excited wiggle, or a sleepy melt that can end in a
    /// nap. Exits a moment after the hand leaves.
    Petted,
    /// Chasing a laser dot. `robotd` drives the head and legs; the brain stands aside, quacks,
    /// and gets tired faster than walking.
    Laser,
    /// Playing with the ball: autonomous soccer on, `robotd` driving. Ends when there is no ball
    /// around, when it got away, or when the duck has had enough.
    BallPlay,
    /// Stand still and sweep the head side to side: a wide look at this place, for the map.
    Survey,
    /// Backing into a wall: everything stopped, body pose off, and a short step forward if the way
    /// ahead is clear.
    Brace,
    /// Walking over to a person, to stop at their feet and look up at them.
    Approach,
    /// Picking a small object up off the floor: `robot.fetch`, `robotd` driving.
    Fetch,
    /// Something in the beak: standing, looking for somebody to bring it to.
    Carry,
    /// Putting it down — at somebody's feet with a look up at their face and a quack, or
    /// wherever it got to with nobody around.
    PutDown,
    /// Singing with the ducks around: sat down, `robotd`'s chorale on for one piece, then up.
    Sing,
}

pub struct Brain {
    rng: Rng,
    /// Who this duck is: shifts the odds and intervals below. The default is the brain as written.
    persona: Personality,
    /// The ducks it has met, and who is around.
    ducks: Ducks,
    /// What happened with them that it has not answered yet, and when.
    duck_news: Vec<(DuckEvent, f64)>,
    /// Singing together: the chorale wanted on now, when the next song may start (its own; joining
    /// waits only for [`SING_AGAIN_S`] after the last), when it last rolled for one, and how the
    /// song is going.
    sing_on: bool,
    sing_after: f64,
    sing_joined_after: f64,
    sing_rolled: f64,
    sing: SingPhase,
    /// Walking forward: what was asked and what the odometry says was walked, tick by tick
    /// (`[clock, asked m, walked m]`), since when, and a turn away still to make after backing off.
    progress: VecDeque<[f64; 3]>,
    walking_since: f64,
    /// Where this walk started: backing off goes no further back than that, the ground it knows.
    walk_from: [f64; 2],
    stuck_turn: Option<f64>,
    /// The last time it found itself stuck, and how many times running; a slow stretch last said.
    stuck_at: f64,
    stuck_runs: u32,
    slow_said: f64,
    /// When a duck was last seen clearly ([`Brain::greet_seen_duck`]): what starts a song.
    duck_clear_at: f64,
    /// The duck in view: its track, since when, and its looks then.
    duck_watch: Option<(u32, f64, u32)>,
    /// No greeting by sight before this.
    duck_greeted_after: f64,
    state: State,
    /// Time in the current state (s).
    t_state: f64,
    /// The current state ends when `t_state` reaches this.
    state_dur: f64,
    /// Countdown to the next intra-state retarget (a head glance, a heading change).
    retarget_in: f64,
    /// Persistent targets, re-rolled on retargets so motion is piecewise smooth.
    cmd: [f64; 3],
    head: [f64; 4],
    /// TurnInPlace direction and rate (rad/s, signed).
    turn_rate: f64,
    /// Countdown to the next spontaneous quack (s).
    next_quack_in: f64,
    /// Time since the current quack started; past `QUACK_ANIM_S` means idle.
    quack_t: f64,
    /// Quacks left in the current burst, and the countdown to the next one.
    quacks_left: u32,
    burst_gap_in: f64,
    /// GroundPick: the request went out; and whether the robot has been seen busy with it since.
    pick_pending: bool,
    pick_seen_busy: bool,
    /// Walking speed cap (m/s) and turning cap (rad/s): the pad's.
    max_speed: f64,
    max_turn: f64,
    /// Wander: base forward speed and current yaw command.
    wander_vx: f64,
    /// How long the current stretch of walking forward has lasted, for the start kick.
    walking_s: f64,
    wander_wz: f64,
    /// Where this bout is going, in the odometry frame. Odometry is believed perfect: there is no
    /// SLAM yet, and a goal a few metres off is reached before drift matters.
    goal: Option<[f64; 2]>,
    /// Where obstacles stopped the duck, `(point, clock)`, so goals avoid them.
    blocked: Vec<([f64; 2], f64)>,
    /// Where drops stopped the duck, `(point, clock)`, in odometry's frame.
    edges: Vec<([f64; 2], f64)>,
    /// What this bout did, for the line logged when it ends.
    bout: Bout,
    /// Wander glances: true while a brief side glance is held, and the countdown to toggling.
    glancing: bool,
    glance_in: f64,
    /// Nap: doze vs seated-relax flavour, the sit/stand requests sent, the doze droop phase
    /// (below zero is an awake pause between sinks).
    nap_doze: bool,
    nap_sit_sent: bool,
    nap_stand_sent: bool,
    /// A dot woke the duck: once standing, it chases rather than stretches.
    nap_woken: bool,
    droop: f64,
    /// Dream twitches, the sneeze's CHOO latch.
    twitch_in: f64,
    twitch_t: f64,
    sneeze_fired: bool,
    /// Energy, 0..1. Zoomies and walking burn it, chilling and naps restore it, and it shapes the
    /// transition weights, the walking speed and how chatty the duck is — so behaviours arrive in
    /// believable rhythms (a playful burst, a tired lull, a nap, refreshed) rather than uniform
    /// dice rolls.
    energy: f64,
    /// Frustration: each avoidance hard stop adds one, decaying over ~12 s. Three while hot means
    /// boxed in, and the duck breaks out.
    stop_heat: f64,
    /// Answering a voice: the pending reply countdown (≤ 0 is none), its cooldown, and the
    /// listening pose's deadline on the behaviour clock.
    reply_in: f64,
    reply_cool: f64,
    perk_until: f64,
    /// Petted: flavour (0 melt, 1 wiggle, 2 sleepy), when the hand was last felt, next coo.
    pet_flavor: u8,
    pet_last_felt: f64,
    pet_coo_in: f64,
    /// Seconds of hand felt in this petting, and whether it is asking for more.
    pet_felt_s: f64,
    pet_asking: bool,
    /// Monotonic behaviour clock: the sum of non-busy dt.
    clock: f64,
    /// Novelty grid: dwell seconds per `CELL_M` cell (odometry frame), decayed over ~15 min.
    visits: std::collections::HashMap<(i32, i32), f32>,
    last_pose: [f64; 3],
    decay_tick: u64,
    /// Too tired for the laser: tracking stays off until energy is back above `LASER_RESTED_E`.
    laser_tired: bool,
    /// The laser stays off until then: a chase ended at an edge.
    laser_edge_until: f64,
    /// When the brain last took the legs back at an edge (behaviour clock).
    edge_stopped_at: f64,
    /// Near an edge that stopped the duck: the laser stays off until `LASER_EDGE_CLEAR_M` away.
    laser_near_edge: bool,
    /// Laser: when (state time) a dot was last followed.
    laser_seen_at: f64,
    /// Ball: 0..1, how much of the ball the duck has had lately.
    ball_boredom: f64,
    /// Ball: no new game before this, on the behaviour clock.
    ball_next_try: f64,
    /// Ball: searches in a row that found nothing.
    ball_misses: u32,
    /// This game: when (state time) the ball was last seen, the kick counter it started from, how
    /// many kicks will do, and how long it may last.
    ball_seen_at: Option<f64>,
    ball_kicks_from: Option<u32>,
    ball_kick_goal: u32,
    ball_play_s: f64,
    /// The brain's frame: the map's once `mapd` has had a fix this session, odometry's until then.
    /// `offset` carries odometry into it (identity in odometry's). The novelty grid, goals and
    /// where the way was shut are all kept in it, so they line up with the map and outlive a
    /// reboot with it.
    in_map: bool,
    offset: Se2,
    /// What `mapd` said this tick.
    fix: MapFix,
    /// When (behaviour clock) the map last went lost, while it is.
    lost_since: Option<f64>,
    /// The map's grid, the newest `main.rs` fetched; read in the brain's frame once `in_map`.
    grid: Option<std::sync::Arc<Grid>>,
    /// Visits saved from an earlier boot, in the map's frame, waiting for the first fix.
    saved_visits: Vec<((i32, i32), f32)>,
    /// The wander bout just ended at its goal: survey there.
    survey_next: bool,
    /// Forward speed by odometry, smoothed (m/s, negative is backwards), from the pose of the last
    /// tick the brain saw; and whether this stretch of backing up has been logged.
    back_prev: Option<[f64; 3]>,
    back_v: f64,
    backing_logged: bool,
    /// Last tick's body pose was active — for the log line that says why the duck backed up.
    was_posing: bool,
    /// What the duck is looking at (`attention.rs`), and the head's geometry to look at it with.
    attention: Attention,
    /// Which hand in view to watch, and open hands calling ([`crate::hand_attention`]).
    hands: HandAttention,
    hand_focus: Option<HandFocus>,
    /// The circle game, in [`State::Fooled`], and no more of it before when.
    ring: Ring,
    fooled_after: f64,
    /// What it learned of the game, and whether that is news for the file.
    circle: Circle,
    circle_dirty: bool,
    /// The finger gun, in [`State::Shot`], and no more of it before when.
    shot: Shot,
    shot_after: f64,
    /// Where it last saw the floor end, and when; and when it was last put down.
    ledge: Option<([f64; 2], f64)>,
    set_down_at: f64,
    fk: HeadFk,
    focus: Option<Focus>,
    /// Turning the body toward somebody: the heading to reach (odometry) and until when.
    face: Option<(f64, f64)>,
    /// Where a person was last seen (odometry) and when, for turning to a voice.
    last_person: Option<([f64; 2], f64)>,
    /// When a person was last in any look, whether the next person looked at gets a hello, and
    /// how long standing about has been held for somebody.
    person_seen_at: f64,
    /// When a person within `COMPANY_NEAR_M` was last in a look, and when a duck was.
    person_near_at: f64,
    duck_seen_at: f64,
    /// Where a duck was last looked at, odometry, and when.
    last_duck: Option<([f64; 2], f64)>,
    /// The focus last seen moving, and when; and when the next follow may start.
    moved: Option<(u32, f64)>,
    follow_after: f64,
    /// What is being walked up to and smelled, what was smelled lately, and when the next may be.
    sniff_at: Option<[f64; 2]>,
    sniffed: Vec<([f64; 2], f64)>,
    sniff_next: f64,
    smelling: bool,
    /// What it is going to smell is a thing it loves.
    smelling_loved: bool,
    /// A hand is near the beak and an offer could follow: the camera looks at what it holds.
    eyeing: bool,
    /// When it may take its next photo, by the brain's clock.
    photo_next: f64,
    /// A photo it means to take: why, when its head should be on it, and when to give up.
    photo_due: Option<(&'static str, f64, f64)>,
    /// The open beak waits for a thing it loves.
    offered_loved: bool,
    /// What the hand held out holds, when the camera saw it, by the brain's clock.
    held_seen: Option<(Held, f64)>,
    /// Where the camera pointed while it looked for objects and the duck stood still: clock,
    /// bearing and head pitch. Cleared by a step.
    gazes: VecDeque<(f64, f64, f64)>,
    /// The objects seen in the last `APPEAR_KNOWN_S`, where and when last, and one that turned up
    /// out of nowhere, worth going to until then.
    things: Vec<([f64; 2], f64)>,
    appeared: Option<([f64; 2], f64)>,
    hello_due: bool,
    engaged_s: f64,
    /// No stopping a walk to watch somebody before this.
    watch_after: f64,
    /// What the approach under way is going to: "person" or "duck".
    approach_what: &'static str,
    /// Company, 0..1: full after somebody's attention, empty after a long while alone.
    company: f64,
    /// A lonely duck's next call, seconds; and how many it has made (for the tests and the log).
    call_in: f64,
    calls: u32,
    /// The person the focus has stayed on, and since when (behaviour clock).
    looked_at: Option<(u32, f64)>,
    /// Approach: where the person is (odometry) and when the focus last put them there; the
    /// closest it got and when; no new approach before `approach_after`.
    approach_to: Option<([f64; 2], f64)>,
    approach_best: (f64, f64),
    approach_after: f64,
    /// Fetch: whether it has been seen running, what it went for, no new one before `fetch_next`,
    /// and failures in a row.
    fetch_ran: bool,
    fetch_for: Option<[f64; 2]>,
    fetch_next: f64,
    fetch_misses: u32,
    /// Places objects are left alone, `(point, clock)`, odometry frame.
    fetch_avoid: Vec<([f64; 2], f64)>,
    /// The object last logged, so each is said once.
    thing_logged: Option<[f64; 2]>,
    holding: Option<Holding>,
    /// Taking what a hand holds out, on the brain's clock (`epoch + clock`).
    offer: offer::Machine,
    epoch: Instant,
    /// The jaw shut on nothing, once measured (no offer is taken before), and for how long it has
    /// been commanded shut.
    jaw_closed: Option<f64>,
    jaw_shut_s: f64,
    /// The head as last sent, kept still from the first sight of an offer.
    head_sent: [f64; 4],
    /// The way off with a gift, from where, how far, and since when it is running.
    run_heading: f64,
    run_from: [f64; 2],
    run_m: f64,
    run_since: Option<f64>,
    /// When it last began to turn, and the walls it has turned from.
    run_turn_at: f64,
    run_swerves: u32,
    /// It smells what it puts down.
    give_smell: bool,
    /// Where it walked, odometry, oldest first, and when; and the point of it BackOff goes to.
    trail: VecDeque<([f64; 2], f64)>,
    back_to: Option<[f64; 2]>,
    /// A straight step clear of an edge, before any turn there.
    step: Option<StepAway>,
    /// Looking down at the floor before a turn: since when, and where it last did.
    look_down: Option<f64>,
    looked_down: Option<[f64; 2]>,
    step_tries: u32,
    /// Seconds spent on foot: the trail ages by it, not by the clock — floor walked a minute
    /// ago is still there if the duck has stood since.
    on_foot_s: f64,
    /// Where it last backed off blind, never twice near the same spot.
    blind_at: Option<[f64; 2]>,
    /// When it last called for somebody to lift it off a spot with no way out.
    called_at: f64,
    /// The emotion to ask for, what comes after it, and when each trigger last stirred one.
    emote: Option<(&'static str, f64)>,
    emote_next: Option<State>,
    felt: Vec<(Trigger, f64)>,
    felt_at: f64,
    seated: bool,
    /// Off in most tests: a feeling puts off what they wait for.
    feels: bool,
    /// Time with somebody, this visit; and when they last did something with it.
    visit_s: f64,
    contact_at: f64,
    /// Standing still for this long; pushed, when, and when before that.
    still_s: f64,
    pushed: Option<f64>,
    /// The side it was pushed from, +left of the nose; and what it does after it has looked there.
    pushed_side: f64,
    pushed_next: Option<State>,
    pushed_before: f64,
    refused_at: f64,
    /// When it last said that what is in front of the beak is a wall.
    wall_said_at: f64,
    /// It will look closer at what it goes to smell.
    inspect: bool,
    night: Night,
    /// Somebody called: until when it looks for them, how many looks are left, and the last voice.
    called_until: f64,
    called_after: f64,
    called_looks: u32,
    voice_at: f64,
    quiet_s: f64,
    /// Where in a breath it is (s), and how long this one's rest is.
    breath: f64,
    /// Where on a person it looks, until when, and how far it cocks its head.
    look_spot: Spot,
    look_until: f64,
    look_cock: f64,
    /// Going round something: how, how many are left this walk, and when it last was.
    round: Option<Round>,
    rounds_left: u32,
    round_at: f64,
    ways: Ways,
    /// Ways out tried without getting there, and until when it stands still after the last.
    back_tries: u32,
    no_way_until: f64,
    /// The object it is having, or last had, a better look at, and since when.
    peer: Option<([f64; 2], f64)>,
    /// How long something has been in the way of a sniff.
    sniff_wait_s: f64,
    /// How far it has run with a gift.
    ran_m: f64,
    /// PutDown: whose feet, and which of its moments have passed.
    give_to: Option<[f64; 2]>,
    /// Who it is for is a duck: its face is level, not up.
    give_duck: bool,
    give_said: bool,
    give_bwep: bool,
    /// This put-down lowers it to the floor with a ground pick, the beak opening at the bottom,
    /// rather than dropping it from standing height.
    drop_gently: bool,
    /// The gentle drop's pick: 0 not asked, 1 asked at `drop_pick_t`, 2 ran (busy seen).
    drop_pick: u8,
    drop_pick_t: f64,
    /// Seconds of the pick so far, and when (PutDown's clock) the robot was ours again.
    drop_busy_s: f64,
    drop_back_t: Option<f64>,
    give_quacked: bool,
    /// How high above the trunk the last person's face is.
    face_z: f64,
    /// The trunk's height above the floor, standing.
    trunk_m: f64,
}

/// A person or another duck: who the duck engages with, as opposed to what merely moved.
/// How far to back off when stuck: only over the ground this walk just crossed (`came`, metres) —
/// nothing sees behind — and only as far as the floor allows, no edge within turning room of where
/// it ends up. None: not at all.
fn stuck_back_m(footing: &Footing, came: f64) -> Option<f64> {
    [STUCK_BACK_M, 0.15, 0.10]
        .into_iter()
        .find(|d| *d <= came + 0.02 && footing.clearance([-d, 0.0]) >= TURN_CLEAR_M)
}

fn somebody(f: &Focus) -> bool {
    matches!(f.label.as_str(), "person" | "duck")
}

impl Brain {
    pub fn new(max_speed: f64, max_turn: f64, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let next_quack_in = rng.range(4.0, 12.0);
        Self {
            rng,
            persona: Personality::default(),
            ducks: Ducks::default(),
            duck_news: Vec::new(),
            duck_watch: None,
            duck_clear_at: f64::NEG_INFINITY,
            progress: VecDeque::new(),
            walking_since: f64::NEG_INFINITY,
            walk_from: [0.0; 2],
            stuck_turn: None,
            stuck_at: f64::NEG_INFINITY,
            stuck_runs: 0,
            slow_said: f64::NEG_INFINITY,
            sing_on: false,
            sing_after: SING_FIRST_S,
            sing_joined_after: 0.0,
            sing_rolled: f64::NEG_INFINITY,
            sing: SingPhase::default(),
            duck_greeted_after: 0.0,
            state: State::Chill,
            t_state: 0.0,
            state_dur: 3.0,
            retarget_in: 0.0,
            cmd: [0.0; 3],
            head: [0.0; 4],
            turn_rate: 0.0,
            next_quack_in,
            quack_t: QUACK_ANIM_S + 1.0,
            quacks_left: 0,
            burst_gap_in: 0.0,
            pick_pending: false,
            pick_seen_busy: false,
            max_speed: max_speed.max(0.0),
            max_turn: max_turn.max(0.0),
            wander_vx: 0.0,
            walking_s: 0.0,
            wander_wz: 0.0,
            goal: None,
            blocked: Vec::new(),
            edges: Vec::new(),
            bout: Bout::default(),
            glancing: false,
            glance_in: 0.0,
            nap_doze: false,
            nap_sit_sent: false,
            nap_stand_sent: false,
            nap_woken: false,
            droop: 0.0,
            twitch_in: 8.0,
            twitch_t: 1.0,
            sneeze_fired: false,
            energy: 0.8,
            stop_heat: 0.0,
            reply_in: -1.0,
            reply_cool: 0.0,
            perk_until: -1.0,
            pet_flavor: 0,
            pet_last_felt: -100.0,
            pet_coo_in: 0.0,
            pet_felt_s: 0.0,
            pet_asking: false,
            clock: 0.0,
            visits: std::collections::HashMap::new(),
            last_pose: [0.0; 3],
            decay_tick: 0,
            laser_tired: false,
            laser_edge_until: 0.0,
            edge_stopped_at: f64::NEG_INFINITY,
            laser_near_edge: false,
            laser_seen_at: 0.0,
            ball_boredom: 0.0,
            // Not in the first minute: a duck just switched on looks around first.
            ball_next_try: 60.0,
            ball_misses: 0,
            ball_seen_at: None,
            ball_kicks_from: None,
            ball_kick_goal: 0,
            ball_play_s: 0.0,
            in_map: false,
            offset: map::IDENTITY,
            fix: MapFix::Off,
            lost_since: None,
            grid: None,
            saved_visits: Vec::new(),
            survey_next: false,
            back_prev: None,
            back_v: 0.0,
            backing_logged: false,
            was_posing: false,
            attention: Attention::default(),
            hands: HandAttention::default(),
            hand_focus: None,
            ring: Ring::default(),
            fooled_after: 0.0,
            circle: Circle::default(),
            circle_dirty: false,
            shot: Shot::default(),
            shot_after: 0.0,
            ledge: None,
            set_down_at: 0.0,
            fk: HeadFk::alpha(),
            focus: None,
            face: None,
            last_person: None,
            person_seen_at: f64::NEG_INFINITY,
            person_near_at: f64::NEG_INFINITY,
            duck_seen_at: f64::NEG_INFINITY,
            last_duck: None,
            moved: None,
            follow_after: 0.0,
            sniff_at: None,
            sniffed: Vec::new(),
            sniff_next: FETCH_FIRST_S,
            smelling: false,
            smelling_loved: false,
            eyeing: false,
            offered_loved: false,
            photo_next: PHOTO_FIRST_S,
            photo_due: None,
            held_seen: None,
            gazes: VecDeque::new(),
            things: Vec::new(),
            appeared: None,
            watch_after: 0.0,
            approach_what: "person",
            hello_due: false,
            engaged_s: 0.0,
            company: 0.5,
            call_in: CALL_GAP_S.0,
            calls: 0,
            looked_at: None,
            approach_to: None,
            approach_best: (f64::MAX, 0.0),
            approach_after: 0.0,
            fetch_ran: false,
            fetch_for: None,
            fetch_next: FETCH_FIRST_S,
            fetch_misses: 0,
            fetch_avoid: Vec::new(),
            thing_logged: None,
            holding: None,
            offer: offer::Machine::new(offer::Config::default(), 0.0),
            epoch: Instant::now(),
            jaw_closed: None,
            jaw_shut_s: 0.0,
            head_sent: [0.0; 4],
            run_heading: 0.0,
            run_from: [0.0; 2],
            run_m: 0.0,
            run_since: None,
            run_turn_at: 0.0,
            run_swerves: 0,
            give_smell: false,
            trail: VecDeque::new(),
            back_to: None,
            step: None,
            look_down: None,
            looked_down: None,
            step_tries: 0,
            on_foot_s: 0.0,
            blind_at: None,
            called_at: f64::NEG_INFINITY,
            emote: None,
            emote_next: None,
            felt: Vec::new(),
            felt_at: f64::NEG_INFINITY,
            seated: false,
            feels: !cfg!(test),
            visit_s: 0.0,
            contact_at: 0.0,
            still_s: 0.0,
            pushed: None,
            pushed_side: 0.0,
            pushed_next: None,
            pushed_before: f64::NEG_INFINITY,
            refused_at: f64::NEG_INFINITY,
            wall_said_at: f64::NEG_INFINITY,
            inspect: false,
            night: Night::new(),
            called_until: f64::NEG_INFINITY,
            called_after: f64::NEG_INFINITY,
            called_looks: 0,
            voice_at: f64::NEG_INFINITY,
            quiet_s: 0.0,
            breath: 0.0,
            look_spot: Spot::Face,
            look_until: 0.0,
            look_cock: 0.0,
            round: None,
            rounds_left: ROUNDS,
            round_at: f64::NEG_INFINITY,
            ways: Ways::default(),
            back_tries: 0,
            no_way_until: f64::NEG_INFINITY,
            peer: None,
            sniff_wait_s: 0.0,
            ran_m: 0.0,
            give_to: None,
            give_duck: false,
            give_said: false,
            give_bwep: false,
            drop_gently: false,
            drop_pick: 0,
            drop_pick_t: 0.0,
            drop_busy_s: 0.0,
            drop_back_t: None,
            give_quacked: false,
            face_z: FACE_Z_M,
            trunk_m: kinematics::Model::alpha().trunk_height_m(),
        }
    }

    /// A look's hands, placed by `main.rs` (`hand_attention::place`).
    pub fn see_hands(&mut self, hands: &[HandSighting]) {
        self.hands.observe(hands, self.clock, self.last_pose);
    }

    /// A look's sightings, placed by `main.rs` (`attention::place`).
    pub fn see(&mut self, sightings: &[Sighting]) {
        if sightings.iter().any(|s| s.label == "person") {
            if self.clock - self.person_seen_at >= HELLO_ABSENT_S {
                self.hello_due = true;
            }
            self.person_seen_at = self.clock;
            let [x, y, _] = self.last_pose;
            if sightings
                .iter()
                .any(|s| s.label == "person" && (s.xy[0] - x).hypot(s.xy[1] - y) <= COMPANY_NEAR_M)
            {
                self.person_near_at = self.clock;
            }
        }
        if sightings.iter().any(|s| s.label == "duck") {
            self.duck_seen_at = self.clock;
        }
        self.attention
            .observe(sightings, self.clock, self.last_pose);
    }

    /// A turn's forward speed: zero, except with a wall close behind and clear floor ahead, where
    /// the slowest walk keeps the policy's backward drift off the wall.
    fn creep(&mut self, obstacle: &Option<Obstacle>, dt: f64) -> f64 {
        let clear = obstacle.is_some_and(|o| o.age_s <= FRESH_S && o.ahead_m > REACT_M);
        if clear && self.wall_behind(CREEP_REAR_M) {
            self.walkable(MIN_WALK_VX.min(self.max_speed), dt)
        } else {
            0.0
        }
    }

    /// Bearings, off the nose, of the drops that stopped the duck lately and are still close.
    fn edges_near(&self) -> Vec<f64> {
        self.edges_within(EDGE_NEAR_M)
    }

    fn edges_within(&self, radius: f64) -> Vec<f64> {
        let [x, y, yaw] = self.last_pose;
        let bearing = |(p, at): &([f64; 2], f64)| {
            let (dx, dy) = (p[0] - x, p[1] - y);
            (self.clock - at <= EDGE_S && dx.hypot(dy) < radius)
                .then(|| wrap_angle(dy.atan2(dx) - yaw))
        };
        let mut near: Vec<f64> = self.edges.iter().filter_map(bearing).collect();
        near.sort_by(f64::total_cmp);
        near
    }

    /// Laser and soccer walk the duck from `robotd`, around the gate, so a drop ahead is caught
    /// here: the gate remembers the edge and turns away, and leaving the state hands the legs back.
    /// Soccer also steps sideways and back, where the ToF does not look, so a game that has come
    /// back near an edge ends too. A drop counts however long ago the path ahead was looked at:
    /// the model keeps only fresh hits, and robotd walks on where the gate would wait.
    fn stop_at_edge(&mut self, obstacle: &Option<Obstacle>) {
        let was = self.state;
        let near = self.edges_near();
        if let Some(o) = obstacle.filter(|o| o.drop_m < STOP_M) {
            tracing::info!(state = ?was, "an edge ahead — taking the legs back");
            self.apply_obstacle_gate(0.0, 0.0, &Some(Obstacle { age_s: 0.0, ..o }));
        } else if matches!(was, State::Laser | State::BallPlay | State::Fetch) && !near.is_empty() {
            tracing::info!(state = ?was, "back near an edge — taking the legs back");
            if !self.leave_edge() {
                self.enter(State::LookAround);
            }
        } else {
            return;
        }
        self.edge_stopped_at = self.clock;
        if was == State::BallPlay {
            self.ball_next_try = self.clock + BALL_RETRY_S;
        } else if was != State::Fetch {
            self.laser_edge_until = self.clock + LASER_EDGE_S;
        }
    }

    /// A step `bearing` off the nose is a step toward a drop that stopped the duck.
    fn toward_edge(&self, bearing: f64) -> bool {
        let near = self.edges_near();
        // Half the widest gap between them, less a margin, is all there is to keep off each.
        let gap = widest_gap(&near).map_or(0.0, |(gap, _)| gap);
        let keep_off = (gap / 2.0 - 0.25).clamp(EDGE_CORNER_RAD, EDGE_FACING_RAD);
        near.iter()
            .any(|b| wrap_angle(b - bearing).abs() < keep_off)
    }

    fn lay_trail(&mut self) {
        let [x, y, _] = self.last_pose;
        let step = self
            .trail
            .back()
            .map_or(f64::INFINITY, |(p, _)| (p[0] - x).hypot(p[1] - y));
        if step < TRAIL_STEP_M {
            return;
        }
        if step > TRAIL_JUMP_M {
            self.trail.clear();
        }
        self.trail.push_back(([x, y], self.on_foot_s));
        if self.trail.len() as f64 > TRAIL_M / TRAIL_STEP_M {
            self.trail.pop_front();
        }
    }

    /// Away from an edge: back the way it came, or with no such way, out through the middle of the
    /// widest gap between the edges around it. False with neither, or after `BACK_OFF_TRIES` that
    /// led to another edge: it then stays where it is for a while, as turning there drifts.
    fn leave_edge(&mut self) -> bool {
        if self.clock < self.no_way_until {
            return false;
        }
        let [x, y, yaw] = self.last_pose;
        let open = |p: &[f64; 2]| {
            let (dx, dy) = (p[0] - x, p[1] - y);
            dx.hypot(dy) >= BACK_OFF_M && !self.toward_edge(wrap_angle(dy.atan2(dx) - yaw))
        };
        let back = self.trail.iter().rev().map(|(p, _)| *p).find(open);
        let to = back.or_else(|| {
            let (_, mid) = widest_gap(&self.edges_near())?;
            let a = yaw + mid;
            (!self.toward_edge(mid)).then(|| [x + BACK_OFF_M * a.cos(), y + BACK_OFF_M * a.sin()])
        });
        self.back_tries += 1;
        let Some(to) = to.filter(|_| self.back_tries <= BACK_OFF_TRIES) else {
            tracing::info!(
                tries = self.back_tries,
                "no way out from this edge — staying put"
            );
            self.back_tries = 0;
            self.no_way_until = self.clock + NO_WAY_OUT_S;
            return false;
        };
        self.back_to = Some(to);
        if back.is_some() {
            tracing::info!("going back the way it came");
        } else {
            tracing::info!("going out between the edges");
        }
        self.enter(State::BackOff);
        true
    }

    /// One tick of going round something in the way (an edge is the gate's), for a walk whose goal is `bearing` off the nose.
    /// True while it has the legs; false, and the walk goes on as ever: nothing in the way, or no way
    /// round it, and then the gate turns the duck away.
    fn go_round(&mut self, dt: f64, world: &World, bearing: f64) -> bool {
        let blocked = world
            .obstacle
            .is_some_and(|o| o.age_s <= STALE_S && o.ahead_m < STOP_M && o.drop_m >= STOP_M);
        let [x, y, yaw] = self.last_pose;
        match self.round {
            None => {
                if blocked && bearing.abs() > 0.7 {
                    // Its goal is not that way: it only has to turn.
                    self.head = [0.0, -0.05, 0.5 * bearing.signum(), 0.0];
                    self.cmd = [0.0, 0.0, 0.9 * self.max_turn * bearing.signum()];
                    return true;
                }
                if !blocked || self.rounds_left == 0 {
                    return false;
                }
                self.rounds_left -= 1;
                self.round = Some(Round::Look(self.clock));
                self.cmd = [0.0; 3];
            }
            Some(Round::Look(since)) => {
                self.cmd = [0.0; 3];
                let t = self.clock - since;
                // To the side its goal is on, then across.
                let side = if bearing < 0.0 { -1.0 } else { 1.0 };
                let yaw_to = if t < 0.35 * LOOK_S { side } else { -side };
                self.head = [0.0, -0.1, ROUND_YAW * yaw_to, 0.0];
                if t < LOOK_S {
                    self.round_at = self.clock;
                    return true;
                }
                let way = world
                    .ways
                    .iter()
                    .filter_map(|(a, gap)| Some((a, gap?)))
                    .filter(|(a, gap)| *gap >= ROUND_OPEN_M && !self.toward_edge(*a))
                    .min_by(|(a, _), (b, _)| {
                        let off = |a: &f64| wrap_angle(a - bearing).abs() + 0.3 * a.abs();
                        off(a).total_cmp(&off(b))
                    });
                let Some((a, gap)) = way else {
                    tracing::info!("no way round it");
                    self.round = None;
                    self.rounds_left = 0;
                    return false;
                };
                tracing::info!(
                    way = format_args!("{a:.1}"),
                    open_m = format_args!("{gap:.2}"),
                    goal = format_args!("{bearing:.1}"),
                    "going round it"
                );
                let d = crate::obstacle::BEAK_M + (gap - ROUND_SHORT_M).min(ROUND_LEG_M);
                let to = [x + d * (yaw + a).cos(), y + d * (yaw + a).sin()];
                self.round = Some(Round::Leg(to, self.clock));
            }
            Some(Round::Leg(to, since)) => {
                let (dx, dy) = (to[0] - x, to[1] - y);
                let off = wrap_angle(dy.atan2(dx) - yaw);
                if dx.hypot(dy) < BACK_OFF_ARRIVE_M + 0.05 || self.clock - since > ROUND_LEG_S {
                    self.round = None;
                    return false;
                }
                self.head = [0.0, -0.05, (0.8 * off).clamp(-0.5, 0.5), 0.0];
                // What stopped it is still ahead until it has turned all the way.
                if off.abs() > 0.4 || blocked && off.abs() > 0.12 {
                    self.cmd = [0.0, 0.0, 0.9 * self.max_turn * off.signum()];
                } else if blocked {
                    self.round = None;
                    return self.go_round(dt, world, bearing);
                } else {
                    let was = self.state;
                    let wz = (1.5 * off).clamp(-0.6, 0.6);
                    let (vx, wz, _) =
                        self.apply_obstacle_gate(0.8 * self.max_speed, wz, &world.obstacle);
                    if self.state == was {
                        self.cmd = [self.walkable(vx, dt), 0.0, wz];
                    } else {
                        self.cmd = [0.0, 0.0, wz];
                    }
                }
            }
        }
        self.round_at = self.clock;
        true
    }

    /// One tick of going back: one turn, then straight to that point, stopped only by what the ToF
    /// sees now.
    fn back_off(&mut self, dt: f64, world: &World) {
        let [x, y, yaw] = self.last_pose;
        if let Some(s) = self.step {
            let gone = (x - s.from[0]).hypot(y - s.from[1]);
            if gone >= s.far || self.clock - s.since > STEP_AWAY_MAX_S {
                tracing::info!(gone_m = format_args!("{gone:.2}"), "stepped clear");
                self.step = None;
                if let Some(turn) = self.stuck_turn.take() {
                    self.turn_by(turn);
                    return;
                }
                // It is still coming to a stop.
                self.backing_logged = true;
                self.cmd = [0.0; 3];
                return;
            }
            self.head = [0.0, LOOK_DOWN / 2.0, 0.0, 0.0];
            let wz = (1.5 * wrap_angle(s.from[2] - yaw)).clamp(-0.3, 0.3);
            if s.back {
                let start = self.clock - s.since < START_KICK_S;
                let vx = if start {
                    STEP_BACK_START_VX
                } else {
                    STEP_BACK_VX
                };
                self.cmd = [-vx, 0.0, wz];
            } else {
                let (vx, wz, _) =
                    self.apply_obstacle_gate(0.6 * self.max_speed, wz, &world.obstacle);
                if self.state == State::BackOff && self.step.is_some() {
                    self.cmd = [self.kicked(vx, dt), 0.0, wz];
                }
            }
            return;
        }
        let to = self.back_to.unwrap_or([x, y]);
        let (dx, dy) = (to[0] - x, to[1] - y);
        if dx.hypot(dy) <= BACK_OFF_ARRIVE_M {
            self.step_tries = 0;
            self.back_tries = 0;
            self.cmd = [0.0; 3];
            self.t_state = self.state_dur;
            return;
        }
        let off = wrap_angle(dy.atan2(dx) - yaw);
        self.head = [0.0, -0.05, (0.6 * off).clamp(-0.4, 0.4), 0.0];
        if off.abs() > 0.6 {
            self.cmd = [0.0, 0.0, 0.9 * self.max_turn * off.signum()];
            return;
        }
        let wz = (1.5 * off).clamp(-0.6, 0.6);
        let (vx, wz, _) = self.apply_obstacle_gate(0.7 * self.max_speed, wz, &world.obstacle);
        if self.state != State::BackOff {
            return;
        }
        self.cmd = [self.kicked(vx, dt), 0.0, wz];
    }

    /// Walking forward on its own and not getting anywhere: back off and turn away. See
    /// [`STUCK_RATIO`].
    fn mind_progress(&mut self, dt: f64, world: &World) {
        let walking = self.cmd[0] >= STUCK_MIN_VX
            && !world.busy
            && !world.sitting
            && matches!(
                self.state,
                State::Wander | State::Sniff | State::Carry | State::RunOff | State::Zoomies
            );
        if !walking {
            self.progress.clear();
            self.walking_since = f64::NEG_INFINITY;
            return;
        }
        if self.walking_since == f64::NEG_INFINITY {
            self.walking_since = self.clock;
            self.walk_from = [world.pose[0], world.pose[1]];
        }
        if self.clock - self.walking_since < STUCK_START_S {
            return;
        }
        let [x, y, yaw] = self.last_pose;
        let (dx, dy) = (world.pose[0] - x, world.pose[1] - y);
        // A jump is the odometry being reset or the duck being carried, not a step.
        let walked = (dx * yaw.cos() + dy * yaw.sin()).clamp(-0.05, 0.05);
        self.progress
            .push_back([self.clock, self.cmd[0] * dt, walked]);
        while self
            .progress
            .front()
            .is_some_and(|p| self.clock - p[0] > STUCK_WINDOW_S)
        {
            self.progress.pop_front();
        }
        if self.clock - self.walking_since < STUCK_START_S + STUCK_WINDOW_S {
            return;
        }
        let asked: f64 = self.progress.iter().map(|p| p[1]).sum();
        let walked: f64 = self.progress.iter().map(|p| p[2]).sum();
        if asked < STUCK_ASKED_M {
            return;
        }
        let ratio = walked / asked;
        if ratio >= STUCK_RATIO {
            if ratio < SLOW_RATIO && self.clock - self.slow_said > 5.0 {
                self.slow_said = self.clock;
                tracing::info!(
                    ratio = format_args!("{ratio:.2}"),
                    asked_m = format_args!("{asked:.2}"),
                    walked_m = format_args!("{walked:.2}"),
                    "walking slower than asked"
                );
            }
            return;
        }
        self.stuck_runs = if self.clock - self.stuck_at < STUCK_AGAIN_S {
            self.stuck_runs + 1
        } else {
            1
        };
        self.stuck_at = self.clock;
        let side = if self.rng.chance(0.5) { 1.0 } else { -1.0 };
        let turn = if self.stuck_runs > 1 {
            std::f64::consts::PI * side
        } else {
            self.rng.range(STUCK_TURN_RAD.0, STUCK_TURN_RAD.1) * side
        };
        let came = (world.pose[0] - self.walk_from[0]).hypot(world.pose[1] - self.walk_from[1]);
        let far = stuck_back_m(&world.footing, came);
        tracing::info!(
            ratio = format_args!("{ratio:.2}"),
            asked_m = format_args!("{asked:.2}"),
            walked_m = format_args!("{walked:.2}"),
            back_m = format_args!("{:.2}", far.unwrap_or(0.0)),
            turn_deg = format_args!("{:.0}", turn.to_degrees()),
            times = self.stuck_runs,
            "not getting anywhere — backing off and turning away"
        );
        self.progress.clear();
        self.walking_since = f64::NEG_INFINITY;
        match far {
            Some(far) => {
                self.back_to = None;
                self.enter(State::BackOff);
                self.step = Some(StepAway {
                    back: true,
                    from: world.pose,
                    far,
                    since: self.clock,
                });
                self.stuck_turn = Some(turn);
            }
            None => self.turn_by(turn),
        }
    }

    /// A turn on the spot by `rad`, left positive.
    fn turn_by(&mut self, rad: f64) {
        self.enter(State::TurnInPlace);
        let rate = 0.9 * self.max_turn;
        self.turn_rate = rate * rad.signum();
        self.state_dur = (rad.abs() / rate.max(1e-3)).clamp(0.8, 4.0);
    }

    /// An edge too close to turn by is remembered like one that stopped it.
    fn note_edge(&mut self, footing: &Footing) {
        let from = |v: &[f64; 2]| v[0].hypot(v[1]);
        if !footing.edges.is_empty() {
            self.ledge = Some(([self.last_pose[0], self.last_pose[1]], self.clock));
        }
        if footing.clearance([0.0; 2]) >= TURN_CLEAR_M {
            return;
        }
        let Some(v) = footing
            .edges
            .iter()
            .min_by(|a, b| from(a).total_cmp(&from(b)))
        else {
            return;
        };
        let [x, y, yaw] = self.last_pose;
        let (s, c) = yaw.sin_cos();
        let p = [x + c * v[0] - s * v[1], y + s * v[0] + c * v[1]];
        let now = self.clock;
        self.edges.retain(|(e, at)| {
            now - at <= EDGE_S && (e[0] - p[0]).hypot(e[1] - p[1]) > TRAIL_STEP_M
        });
        self.edges.push((p, now));
    }

    /// The last word on a turn on the spot, which drifts: none with an edge close by, and none
    /// where the floor around the feet was not seen, until it has looked down. True while it looks.
    fn mind_the_turn(&mut self, dt: f64, world: &World, sound: &mut Option<Sound>) -> bool {
        let turning = self.cmd[0].abs() < 0.05 && self.cmd[2].abs() > 0.05;
        if !turning || world.sitting || world.obstacle.is_none() {
            self.look_down = None;
            return false;
        }
        let [x, y, _] = self.last_pose;
        let looked = self
            .looked_down
            .is_some_and(|p| (p[0] - x).hypot(p[1] - y) < LOOKED_DOWN_M);
        let edge_m = world.footing.clearance([0.0; 2]);
        let near = edge_m < TURN_CLEAR_M;
        if near {
            let on_foot = matches!(
                self.state,
                State::BackOff
                    | State::TurnInPlace
                    | State::Wander
                    | State::Approach
                    | State::Sniff
                    | State::RunOff
                    | State::Zoomies
                    | State::Carry
            );
            let side = self.cmd[2];
            self.cmd = [0.0; 3];
            if !on_foot {
                // Standing about: the head turns, the feet stay.
                self.face = None;
                self.look_down = None;
                return false;
            }
            let sure = world.footing.seen || looked || self.offer.guards_beak();
            if sure && self.clock >= self.no_way_until && self.step_away(world) {
                self.look_down = None;
                return false;
            }
            // Where it stepped back blind, as far as a tight turn needs: the turn it stepped for.
            let stepped_blind = self
                .blind_at
                .is_some_and(|p| (p[0] - x).hypot(p[1] - y) < BLIND_AGAIN_M);
            if sure && edge_m >= TURN_TIGHT_M && (self.state == State::BackOff || stepped_blind) {
                // No step helps, as along an edge, and there is room for most turns: this one
                // leads away.
                self.cmd[2] = side;
                self.look_down = None;
                return false;
            }
            if sure || self.clock < self.no_way_until {
                if self.clock >= self.no_way_until {
                    tracing::warn!(
                        "an edge too close to turn, and no floor to step to — staying put"
                    );
                    self.no_way_until = self.clock + NO_WAY_OUT_S;
                    if self.clock - self.called_at > CALL_EVERY_S {
                        self.called_at = self.clock;
                        self.start_quack_burst();
                        *sound = Some(Sound::Chirp);
                    }
                }
                self.look_down = None;
                self.enter(State::LookAround);
                return false;
            }
            self.cmd[2] = side;
        } else if world.footing.seen || looked || self.offer.guards_beak() {
            self.look_down = None;
            return false;
        }
        let side = self.cmd[2].signum();
        self.cmd = [0.0; 3];
        let since = *self.look_down.get_or_insert_with(|| {
            tracing::info!("looking at the floor before turning");
            self.clock
        });
        let t = self.clock - since;
        let yaw = if t < 0.4 * LOOK_S { side } else { -side };
        self.head = [0.0, LOOK_DOWN, ROUND_YAW * yaw, 0.0];
        // What it was doing waits.
        self.t_state -= dt;
        if t >= LOOK_S {
            self.looked_down = Some([x, y]);
            self.look_down = None;
        }
        true
    }

    /// Clear of an edge without turning: straight back over floor it has just walked, or straight
    /// ahead over floor it sees. False when neither gets it further from the edge.
    fn step_away(&mut self, world: &World) -> bool {
        let f = &world.footing;
        let here = f.clearance([0.0; 2]);
        let mut back = if self.wall_behind(STEP_AWAY_M) {
            0.0
        } else {
            self.trodden_behind()
        };
        // Set down facing an edge, or there so long the way it came is forgotten: nothing known
        // behind, and the edge in front is certain. One step back blind, once per spot, as far as
        // a tight turn needs and no further — a ledge behind it that it never saw is the risk taken.
        let [x, y, _] = self.last_pose;
        let facing = f
            .edges
            .iter()
            .min_by(|a, b| a[0].hypot(a[1]).total_cmp(&b[0].hypot(b[1])))
            .is_some_and(|e| e[1].atan2(e[0]).abs() < EDGE_FACING_RAD);
        let blind = back < BLIND_BACK_M
            && facing
            && !self.wall_behind(BLIND_BACK_M)
            && self
                .blind_at
                .is_none_or(|p| (p[0] - x).hypot(p[1] - y) > BLIND_AGAIN_M);
        if blind {
            let need = ((TURN_TIGHT_M + 0.03 - here) / 0.05).ceil() * 0.05;
            back = need.clamp(BLIND_BACK_M, BLIND_MAX_M);
        }
        let ahead = world
            .obstacle
            .filter(|o| o.age_s <= FRESH_S && !self.toward_edge(0.0))
            .map_or(0.0, |o| {
                (f.ahead_m - crate::obstacle::BEAK_M).min(o.ahead_m - STOP_M)
            });
        let mut best: Option<(bool, f64, f64)> = None;
        for (is_back, most) in [(true, back), (false, ahead)] {
            let mut d = 0.10;
            while d <= most.min(STEP_AWAY_M) + 1e-9 {
                let c = f.clearance([if is_back { -d } else { d }, 0.0]);
                let c = c.min(TURN_CLEAR_M + STEP_SPARE_M);
                if c > here + 0.04 && best.is_none_or(|(_, _, b)| c > b + 1e-9) {
                    best = Some((is_back, d, c));
                }
                d += 0.05;
            }
        }
        let Some((is_back, far, clear)) = best.filter(|_| self.step_tries < STEP_TRIES) else {
            self.step_tries = 0;
            return false;
        };
        self.step_tries += 1;
        let blind = blind && is_back && far > self.trodden_behind();
        if blind {
            self.blind_at = Some([x, y]);
        }
        tracing::info!(
            back = is_back,
            blind,
            far_m = format_args!("{far:.2}"),
            edge_m = format_args!("{here:.2}"),
            then_m = format_args!("{clear:.2}"),
            "an edge too close to turn — stepping clear first"
        );
        if self.state != State::BackOff {
            self.back_to = None;
            self.enter(State::BackOff);
        }
        self.step = Some(StepAway {
            back: is_back,
            from: self.last_pose,
            far,
            since: self.clock,
        });
        true
    }

    /// How far straight behind it the floor is known: it walked there at most [`TROD_S`] of
    /// walking ago. Nothing sees behind.
    fn trodden_behind(&self) -> f64 {
        let [x, y, yaw] = self.last_pose;
        let (s, c) = yaw.sin_cos();
        let lately: Vec<[f64; 2]> = self
            .trail
            .iter()
            .filter(|(_, at)| self.on_foot_s - at <= TROD_S)
            .map(|(p, _)| (p[0] - x, p[1] - y))
            .map(|(dx, dy)| [c * dx + s * dy, -s * dx + c * dy])
            .collect();
        let mut far = 0.0;
        while far < STEP_AWAY_M {
            let next = far + TRAIL_STEP_M;
            if !lately
                .iter()
                .any(|p| (p[0] + next).abs() <= TRAIL_STEP_M && p[1].abs() <= TROD_WIDE_M)
            {
                break;
            }
            far = next;
        }
        far
    }

    /// A wall the map knows, or a spot where the ToF stopped the duck, within `d` behind it. Never
    /// without the map's grid: nothing else knows what is behind.
    fn wall_behind(&self, d: f64) -> bool {
        let Some(grid) = self.grid.as_ref().filter(|g| self.in_map && g.has_floor()) else {
            return false;
        };
        let [x, y, yaw] = self.here();
        let (s, c) = yaw.sin_cos();
        let mut r = 0.10;
        while r <= d + 1e-9 {
            let p = [x - r * c, y - r * s];
            if grid.wall_near(p, 0.08)
                || self
                    .blocked
                    .iter()
                    .any(|(b, _)| (b[0] - p[0]).hypot(b[1] - p[1]) < 0.15)
            {
                return true;
            }
            r += 0.05;
        }
        false
    }

    /// The newest grid from `mapd`.
    pub fn set_grid(&mut self, grid: std::sync::Arc<Grid>) {
        self.grid = Some(grid);
    }

    /// The novelty grid, for keeping across a reboot — only once it is in the map's frame, since
    /// odometry's frame means nothing after a restart.
    pub fn visits_in_map(&self) -> Option<Vec<((i32, i32), f32)>> {
        self.in_map
            .then(|| self.visits.iter().map(|(k, v)| (*k, *v)).collect())
    }

    /// Visits kept from before, in the map's frame. Merged at the first fix this session.
    pub fn restore_visits(&mut self, visits: Vec<((i32, i32), f32)>) {
        if self.in_map {
            self.merge_visits(visits);
        } else {
            self.saved_visits = visits;
        }
    }

    fn merge_visits(&mut self, visits: Vec<((i32, i32), f32)>) {
        for (cell, w) in visits {
            let slot = self.visits.entry(cell).or_insert(0.0);
            *slot = slot.max(w);
        }
    }

    /// The robot's pose in the brain's frame.
    fn here(&self) -> [f64; 3] {
        map::apply_pose(self.offset, self.last_pose)
    }

    /// Lost, and still patient about it: survey in place rather than walk.
    fn lost_mode(&self) -> bool {
        self.lost_since
            .is_some_and(|since| self.clock - since < LOST_PATIENCE_S)
    }

    /// Take this tick's map fix. The first fix moves everything kept in odometry's frame into the
    /// map's; later ones follow the map's corrections.
    fn take_fix(&mut self, fix: MapFix) {
        match fix {
            MapFix::Known(t) => {
                if !self.in_map {
                    let carry = |p: [f64; 2]| map::apply(t, p);
                    let old = std::mem::take(&mut self.visits);
                    for ((i, j), w) in old {
                        let c =
                            carry([(f64::from(i) + 0.5) * CELL_M, (f64::from(j) + 0.5) * CELL_M]);
                        let slot = self.visits.entry(Self::cell_of(c[0], c[1])).or_insert(0.0);
                        *slot = slot.max(w);
                    }
                    for (p, _) in &mut self.blocked {
                        *p = carry(*p);
                    }
                    if let Some(goal) = self.goal.as_mut() {
                        *goal = carry(*goal);
                    }
                    self.bout.start = map::apply_pose(t, self.bout.start);
                    self.bout.goal = carry(self.bout.goal);
                    let saved = std::mem::take(&mut self.saved_visits);
                    self.merge_visits(saved);
                    self.in_map = true;
                    tracing::info!("the map knows where the duck is — exploring in its frame");
                } else if self.lost_since.is_some() {
                    tracing::info!("found in the map again");
                }
                self.offset = t;
                self.lost_since = None;
            }
            MapFix::Lost => {
                if self.lost_since.is_none() {
                    tracing::info!("lost in the map — surveying where it stands");
                    self.lost_since = Some(self.clock);
                }
            }
            MapFix::Unsure => {
                if self.fix != MapFix::Unsure {
                    tracing::info!("the map is checking where the duck is — one survey");
                    self.survey_next = true;
                }
                self.lost_since = None;
            }
            // Gone away: carry on with the last offset, as if lost forever but without waiting.
            MapFix::Off => self.lost_since = None,
        }
        self.fix = fix;
    }

    #[cfg(test)]
    pub fn state(&self) -> State {
        self.state
    }

    /// Back to a fresh Chill with every latch cleared, after the pad has been driving. The
    /// novelty grid and the energy survive: those are memories, not session state.
    /// Who this duck is, from here on.
    pub fn set_personality(&mut self, persona: Personality) {
        self.persona = persona;
    }

    pub fn reset(&mut self) {
        self.enter(State::Chill);
        // Whoever had the robot, or the fall, had the beak too.
        self.holding = None;
        self.offer.cancel();
        // Carried or fallen meanwhile: the way it came leads nowhere.
        self.trail.clear();
        self.pick_pending = false;
        self.pick_seen_busy = false;
        self.nap_sit_sent = false;
        self.nap_stand_sent = false;
        self.droop = 0.0;
        self.reply_in = -1.0;
        self.perk_until = -1.0;
        self.attention.reset();
        self.hands.reset();
        self.hand_focus = None;
        self.focus = None;
        self.face = None;
        self.engaged_s = 0.0;
        self.back_prev = None;
        self.back_v = 0.0;
    }

    /// In somebody's hands. Where odometry then puts it says nothing of where they set it down, so
    /// the edges, the way it came and the walk under way are over.
    pub fn picked_up(&mut self) {
        self.edges.clear();
        self.ledge = None;
        self.set_down_at = self.clock;
        self.trail.clear();
        self.blind_at = None;
        self.back_to = None;
        self.looked_down = None;
        self.look_down = None;
        self.pushed = None;
        self.still_s = 0.0;
        self.back_tries = 0;
        self.no_way_until = f64::NEG_INFINITY;
        if matches!(
            self.state,
            State::BackOff | State::Wander | State::Approach | State::Sniff | State::RunOff
        ) {
            self.enter(State::LookAround);
        }
    }

    /// Advance by `dt` seconds.
    pub fn step(&mut self, dt: f64, world: &World) -> Step {
        // Who is around is kept whatever the duck is doing; it answers once it is free.
        let news = self.ducks.step(self.clock, world.unix, &world.ducks);
        for event in &news {
            // Said when heard, not when answered: a duck asleep or busy still knows.
            match *event {
                DuckEvent::Met {
                    id, first: true, ..
                } => {
                    tracing::info!(duck = format_args!("{id:04x}"), "a duck it has never met")
                }
                DuckEvent::Met {
                    id, friend: true, ..
                } => {
                    tracing::info!(duck = format_args!("{id:04x}"), "a friend is here")
                }
                DuckEvent::Met { id, .. } => {
                    tracing::info!(duck = format_args!("{id:04x}"), "a duck it has met before")
                }
                DuckEvent::Nearing { id } => {
                    tracing::info!(duck = format_args!("{id:04x}"), "a friend coming closer")
                }
                DuckEvent::Left { id, friend } => {
                    tracing::info!(duck = format_args!("{id:04x}"), friend, "a duck has gone")
                }
            }
        }
        self.duck_news
            .extend(news.into_iter().map(|e| (e, self.clock)));
        let mut sound: Option<Sound> = None;
        let mut ground_pick = false;
        let mut sit_toggle = false;
        let mut play_dead = false;
        let mut head_alpha = CALM_HEAD_ALPHA;
        // Extra mouth opening beyond the quack envelope (a yawn, the sneeze's inhale),
        // merged with the quack in the output.
        let mut mouth_extra = 0.0f64;
        let mut body = [0.0f64; 3];
        let mut body_active = false;
        let two_pi = std::f64::consts::TAU;

        // The quack's animation clock always runs: a quack may straddle a state change.
        self.quack_t += dt;

        if world.busy {
            // A skill moving the robot is not walking backwards; the speed restarts after it,
            // from zero rather than from whatever the skill's last ticks left in it.
            self.back_prev = None;
            self.back_v = 0.0;
            self.pushed = None;
            self.still_s = 0.0;
            // Somebody else is driving — our own ground pick included. Freeze, neutral.
            if self.pick_pending {
                self.pick_seen_busy = true;
            }
            // A gentle put-down's pick: the beak opens once the head is down at the floor, and
            // stays open while the pick comes back up.
            let mut gentle_open = false;
            if self.state == State::PutDown && self.drop_gently && self.drop_pick >= 1 {
                self.drop_pick = 2;
                self.drop_busy_s += dt;
                if self.drop_busy_s >= GENTLE_OPEN_S {
                    if self.holding.is_some() {
                        tracing::info!("let go at the floor");
                        self.let_go_here();
                    }
                    gentle_open = true;
                }
            }
            // Most of a fetch is busy — footsteps, the grasp — and the edges are still ours.
            if self.state == State::Fetch {
                self.last_pose = world.pose;
                self.fetch_ran |= world.fetch.running;
                if world.fetch.moving {
                    self.stop_at_edge(&world.obstacle);
                }
            }
            return Step {
                cmd: [0.0; 3],
                head: [0.0; 4],
                head_alpha: CALM_HEAD_ALPHA,
                body: [0.0; 3],
                body_active: false,
                mouth: if gentle_open { 1.0 } else { self.mouth_now() },
                mouth_in_skill: gentle_open,
                sound: None,
                ground_pick: false,
                sit_toggle: false,
                play_dead: false,
                wheee: false,
                muffled: self.holding.is_some(),
                // Held as they are: a skill running is no reason to switch the camera's work.
                laser: self.wants_laser(),
                soccer: self.state == State::BallPlay,
                fetch: self.state == State::Fetch && self.fetch_ran,
                look_for_objects: false,
                eyeing: false,
                photo: None,
                emotion: None,
                light: self.night.dark.then_some(NIGHT_LIGHT),
                hands_off: self.state == State::Fetch,
                chorale: self.sing_on,
            };
        }

        self.answer_ducks(world, &mut sound);
        self.maybe_sing(world);

        // Seated without having asked to be: someone sat the robot down from the pad and walked
        // away. Adopt it as a nap, so the brain stands it back up eventually instead of animating
        // a seated duck forever as if it were standing.
        if world.sitting && !matches!(self.state, State::Nap | State::Sing | State::Fooled) {
            self.enter(State::Nap);
            self.nap_sit_sent = true;
        }

        self.seated = world.sitting;
        self.t_state += dt;
        self.retarget_in -= dt;
        self.clock += dt;
        self.stop_heat = (self.stop_heat - dt / 12.0).max(0.0);

        // Energy: motion burns, rest restores. Continuous wandering drains a fresh duck in about
        // a minute and a half; a nap refills most of it.
        let de = match self.state {
            State::Zoomies | State::RunOff => -dt / 25.0,
            State::Wander | State::Approach | State::Sniff => -dt / 110.0,
            State::TurnInPlace => -dt / 70.0,
            State::Nap => dt / 40.0,
            State::Petted => dt / 60.0,
            State::Dance => -dt / 45.0,
            State::Chill => dt / 120.0,
            // Chasing is running: twice the cost of a walk, so a long laser session ends in a nap.
            State::Laser => -dt / 50.0,
            State::BallPlay | State::Fetch => -dt / 70.0,
            _ => dt / 240.0,
        };
        // An energetic duck tires slowly and recovers fast; a low-key one the other way round.
        let de = if de < 0.0 {
            de * factor(1.0 - self.persona.energetic, 1.6)
        } else {
            de * factor(self.persona.energetic, 1.4)
        };
        self.energy = (self.energy + de).clamp(0.05, 1.0);
        if self.energy < LASER_TIRED_E {
            self.laser_tired = true;
        } else if self.energy > LASER_RESTED_E {
            self.laser_tired = false;
        }
        // Boredom of the ball wears off while not playing.
        if self.state != State::BallPlay {
            self.ball_boredom = (self.ball_boredom - dt / BALL_FORGET_S).max(0.0);
        }

        // Novelty grid: dwell time in the current cell, capped so old haunts are not infinitely
        // repulsive, and decayed slowly so places become fresh again.
        if self.state == State::Wander {
            self.bout.path_m +=
                (world.pose[0] - self.last_pose[0]).hypot(world.pose[1] - self.last_pose[1]);
            self.bout.asked_m += self.cmd[0] * dt;
        }
        // Seated is not walking: sitting down and standing up shift the trunk back and forth, and
        // that drift, carried into the first standing ticks, read as backing into a wall — a brace
        // in place of the wake-up stretch. So the speed is not measured while seated, and restarts
        // from zero on standing, as after a skill.
        if world.sitting {
            self.back_prev = None;
            self.back_v = 0.0;
        } else {
            if let Some(prev) = self.back_prev {
                let (dx, dy) = (world.pose[0] - prev[0], world.pose[1] - prev[1]);
                let forward = (dx * world.pose[2].cos() + dy * world.pose[2].sin()) / dt.max(1e-3);
                self.back_v += (dt / BACK_TAU).min(1.0) * (forward - self.back_v);
            }
            self.back_prev = Some(world.pose);
        }
        self.mind_progress(dt, world);
        if self.cmd.iter().any(|v| v.abs() > 0.01) {
            self.on_foot_s += dt;
        }
        self.last_pose = world.pose;
        self.lay_trail();
        self.take_fix(world.map);
        self.ways = world.ways;
        self.note_edge(&world.footing);
        if !self.edges_near().is_empty() {
            self.laser_near_edge = true;
        } else if self.edges_within(LASER_EDGE_CLEAR_M).is_empty() {
            self.laser_near_edge = false;
        }
        // Backing up: said once per stretch, with what was moving the robot, and stopped at once
        // with a wall behind.
        // Never while seated (the speed is held at zero above): without that, the nap and brace
        // checks traded the state every tick (#601).
        let backing = self.back_v < BACK_V && self.step.is_none();
        if backing && !self.backing_logged {
            self.backing_logged = true;
            tracing::warn!(
                state = ?self.state,
                speed = format!("{:.2}", self.back_v),
                asked = ?self.cmd,
                body_pose = self.was_posing,
                ball = world.ball.on,
                "walking backwards"
            );
        } else if self.back_v > BACK_V / 2.0 {
            self.backing_logged = false;
        }
        // A fetch steps back on purpose to line up, and a push is not the duck's walking.
        let its_own = !matches!(
            self.state,
            State::Brace | State::Fetch | State::Emote | State::Fooled | State::Shot
        ) && self.pushed.is_none();
        if backing && its_own && self.wall_behind(REAR_M) {
            tracing::warn!(state = ?self.state, "backing into a wall — stopping, stepping away");
            self.enter(State::Brace);
        }
        // Not while lost: where the robot is in the map is exactly what is not known.
        if !matches!(self.fix, MapFix::Lost | MapFix::Unsure) {
            let [x, y, _] = self.here();
            let w = self.visits.entry(Self::cell_of(x, y)).or_insert(0.0);
            *w = (*w + dt as f32).min(60.0);
        }
        // Lost while walking: stop and look instead. Not on the way to somebody with an object:
        // they are in view, which takes no map.
        // Nor on the way to hands held out to it, for the same reason.
        let bringing = self.state == State::Approach
            && (self.holding.is_some() || self.approach_what == "hands");
        if self.lost_mode()
            && !bringing
            && matches!(self.state, State::Wander | State::Zoomies | State::Approach)
        {
            // Carrying, it looks for somebody instead: heads are not where a survey looks.
            self.enter(if self.holding.is_some() {
                State::Carry
            } else {
                State::Survey
            });
        }
        self.decay_tick += 1;
        if self.decay_tick.is_multiple_of(1500) {
            self.visits.retain(|_, w| {
                *w *= 0.97;
                *w > 0.05
            });
        }

        // Spontaneous quacks, whatever it is doing — ducks do not wait politely. Each is a burst:
        // usually one, sometimes two to four in quick succession.
        self.next_quack_in -= dt;
        if self.next_quack_in <= 0.0 {
            // Energetic ducks are chattier; tired ones pipe down.
            self.next_quack_in = self.rng.range(6.0, 20.0)
                * (1.8 - self.energy)
                * factor(1.0 - self.persona.expressive, 2.0);
            self.start_quack_burst();
            sound = Some(Sound::Chirp);
        } else if self.quacks_left > 0 {
            self.burst_gap_in -= dt;
            if self.burst_gap_in <= 0.0 {
                self.quacks_left -= 1;
                self.quack_t = 0.0;
                self.burst_gap_in = self.rng.range(0.30, 0.45);
                sound = Some(Sound::Chirp);
            }
        }

        // Sounds. A voice gets an attentive perk and a quacked answer after a beat. A noise only
        // stirs a dozing duck — the runtime's noise startle went with the rest of Startle.
        self.reply_cool -= dt;
        let dozing = self.state == State::Nap && self.nap_doze;
        if world.heard == Some(Heard::Voice) {
            self.quiet_s = self.clock - self.voice_at;
            self.voice_at = self.clock;
            self.contact_at = self.clock;
        }
        match world.heard {
            Some(Heard::Noise) if dozing => {
                // Stirred, not woken: the head pops up for a beat, then the doze resumes.
                self.droop = -0.6;
                self.twitch_t = 0.0;
            }
            Some(Heard::Voice)
                if self.reply_cool <= 0.0 && self.state != State::Petted && !dozing =>
            {
                // Listen first, answer after a polite beat.
                self.reply_in = self.rng.range(0.35, 0.8);
                self.reply_cool = 4.0;
                self.perk_until = self.clock + 1.4;
                self.hear_a_call();
                self.turn_to_voice();
            }
            _ => {}
        }
        if self.reply_in > 0.0 {
            self.reply_in -= dt;
            if self.reply_in <= 0.0 {
                self.reply_in = -1.0;
                let called = self.called();
                if called || !self.idle() || !self.feel(Trigger::Spoken, None) {
                    tracing::info!("answering");
                    self.start_quack_burst();
                    sound = Some(Sound::Chirp);
                }
            }
        }

        // Petting, the best interrupt there is. A nap handles its own (a hand must not end a
        // seated nap).
        // Nor does one end a fetch or a delivery.
        if world.petting
            && self.holding.is_none()
            && !matches!(
                self.state,
                // The giving hand may brush the head.
                State::Petted
                    | State::Nap
                    | State::Fetch
                    | State::PutDown
                    | State::Offered
                    // The show goes on: `robotd` has the head and beak.
                    | State::Fooled
                    | State::Shot
            )
        {
            // Flavour by mood: tired → sleepy melt; fresh → often an excited wiggle; petted again
            // soon after the last time → straight into the wiggle, "more!".
            let again = self.clock - self.pet_last_felt < PET_AGAIN_S;
            self.pet_flavor = if self.energy < 0.4 {
                2
            } else if again || self.energy > 0.65 && self.rng.chance(0.5) {
                1
            } else {
                0
            };
            self.pet_felt_s = 0.0;
            self.pet_asking = false;
            tracing::info!(flavor = self.pet_flavor, again, "being petted");
            // `robotd` coos by itself when petting starts, so the first coo here waits a while
            // rather than doubling it.
            self.pet_coo_in = 3.0;
            self.enter(State::Petted);
        }

        // A dot on the floor is the second-best interrupt: whatever the duck was doing, it goes —
        // a survey too, which stands still like the other standing states. Not from a pick, a
        // petting, the ball or a brace — the laser is off for those anyway — nor from a nap, which
        // wakes up for a dot on its own; and a dot still remembered from before is not a reason
        // to jump.
        if world.laser.dot
            && self.wants_laser()
            && matches!(
                self.state,
                State::Chill
                    | State::LookAround
                    | State::Wander
                    | State::Approach
                    | State::TurnInPlace
                    | State::Zoomies
                    | State::Stretch
                    | State::Ruffle
                    | State::Dance
                    | State::Sneeze
                    | State::Survey
            )
        {
            tracing::info!(energy = self.energy, "a dot! chasing it");
            // The map's check of where the duck is, cut short, is still owed: after the chase.
            if self.state == State::Survey && self.fix == MapFix::Unsure {
                self.survey_next = true;
            }
            self.enter(State::Laser);
            self.start_quack_burst();
            sound = Some(Sound::Chirp);
        }

        // The laser drives whenever robotd has it on with a dot and the duck's own twist is zero:
        // in a game the brain is playing, and for the moment between the brain switching it off
        // and robotd saying so. Not a seated duck: it does not walk. One stop per edge, though
        // (`EDGE_STOP_HOLD_S`), outside a game the brain itself is playing.
        let in_game = matches!(self.state, State::Laser | State::BallPlay);
        if in_game
            || (self.state == State::Fetch && world.fetch.moving)
            || (world.laser.on
                && world.laser.dot
                && !world.sitting
                && self.clock - self.edge_stopped_at >= EDGE_STOP_HOLD_S)
        {
            self.stop_at_edge(&world.obstacle);
        }

        self.attend(dt, world.unix, &mut sound);
        self.keep_company(dt, world, &mut sound);
        self.notice_object(world);
        self.maybe_fetch(world);
        self.maybe_sniff(world);
        let offered = self.take_offer(dt, world, &mut sound);
        self.night.step(self.clock, world.camera_ms);
        self.mind_pushes(dt, world);
        self.mind_company(dt, world);
        self.shift_gaze();
        self.hold(dt, world);

        match self.state {
            State::Chill => {
                self.cmd = [0.0; 3];
                // A barely-open breathing mouth reads as alive at rest.
                mouth_extra = (0.03 + 0.03 * (two_pi * 0.45 * self.t_state).sin()).max(0.0);
                if self.retarget_in <= 0.0 {
                    self.retarget_in = self.rng.range(1.2, 3.0);
                    // Even at rest the head keeps living: lazy but visible drifts, with the
                    // occasional head cock.
                    self.head = [
                        self.rng.sym(0.10),
                        self.rng.sym(0.20),
                        self.rng.sym(0.40),
                        if self.rng.chance(0.30) {
                            self.rng.sym(0.25)
                        } else {
                            0.0
                        },
                    ];
                }
            }
            State::LookAround => {
                self.cmd = [0.0; 3];
                if let Some(p) = self.peering() {
                    let [x, y, yaw] = self.last_pose;
                    let off = wrap_angle((p[1] - y).atan2(p[0] - x) - yaw);
                    if off.abs() > 0.5 && !self.toward_edge(0.0) {
                        self.cmd[2] = 0.7 * self.max_turn * off.signum();
                    }
                }
                if self.retarget_in <= 0.0 {
                    self.retarget_in = self.rng.range(0.7, 1.8);
                    // Big cartoonish glances: whip the head around, dip or crane it, and cock it
                    // sideways more often than not.
                    self.head = [
                        self.rng.sym(0.15),
                        self.rng.range(-0.55, 0.30),
                        self.rng.sym(1.1),
                        if self.rng.chance(0.60) {
                            self.rng.sym(0.50)
                        } else {
                            0.0
                        },
                    ];
                }
            }
            State::Wander => {
                if self.retarget_in <= 0.0 {
                    self.retarget_in = self.rng.range(1.2, 3.0);
                    // Tired ducks amble; fresh ones trot.
                    let pep = (0.65 + 0.35 * self.energy) * factor(self.persona.energetic, 1.25);
                    self.wander_vx = (self.rng.range(0.6 * self.max_speed, self.max_speed) * pep)
                        .min(self.max_speed);
                }
                let goal = match self.goal {
                    Some(goal) => goal,
                    None => {
                        let goal = self.pick_goal();
                        self.goal = Some(goal);
                        goal
                    }
                };
                let here = self.here();
                let (dx, dy) = (goal[0] - here[0], goal[1] - here[1]);
                let distance = dx.hypot(dy);
                if distance < self.bout.best_left_m - GOAL_PROGRESS_M {
                    self.bout.best_left_m = distance;
                    self.bout.progress_at = self.t_state;
                }
                if distance < GOAL_REACHED_M {
                    self.bout.reached = true;
                    self.survey_next = self.fix != MapFix::Off;
                    // The bout is over; the transition below picks what comes next.
                    self.t_state = self.state_dur;
                } else if self.t_state - self.bout.progress_at > GOAL_PATIENCE_S {
                    tracing::info!(left_m = distance, "no closer to the goal — giving up on it");
                    self.t_state = self.state_dur;
                }
                let heading_delta = wrap_angle(dy.atan2(dx) - here[2]);
                if !self.bout.reached && self.go_round(dt, world, heading_delta) {
                    if self.round.is_some() {
                        self.bout.progress_at = self.t_state;
                    }
                } else {
                    if self.toward_edge(heading_delta) {
                        tracing::info!(
                            left_m = distance,
                            "the goal is by an edge — giving up on it"
                        );
                        self.t_state = self.state_dur;
                    }
                    let pivoting = heading_delta.abs() > 0.7 || self.toward_edge(0.0);
                    self.wander_wz = if pivoting {
                        // Far off the goal's bearing, or facing an edge: pivot first, walk after.
                        // Crawling the turn at the walking yaw clamp wasted seconds at the start of
                        // every bout.
                        0.9 * self.max_turn * heading_delta.signum()
                    } else {
                        (1.2 * heading_delta).clamp(-0.6, 0.6)
                    };
                    // Rubbernecking, but brief: short side glances that snap back to looking into
                    // the turn, so the head-mounted ToF keeps re-observing the walking corridor.
                    self.glance_in -= dt;
                    if self.glance_in <= 0.0 {
                        self.glancing = !self.glancing;
                        if self.glancing {
                            self.glance_in = self.rng.range(0.4, 0.8);
                            self.head = [
                                0.0,
                                self.rng.range(-0.25, 0.10),
                                self.rng.sym(0.9),
                                if self.rng.chance(0.3) {
                                    self.rng.sym(0.30)
                                } else {
                                    0.0
                                },
                            ];
                        } else {
                            self.glance_in = self.rng.range(1.5, 3.5);
                            self.head = [
                                0.0,
                                self.rng.range(-0.15, 0.05),
                                (0.9 * self.wander_wz).clamp(-0.5, 0.5),
                                0.0,
                            ];
                        }
                    }
                    // Slow into the goal rather than overshoot it and circle back.
                    let approach = (distance / GOAL_SLOW_M).clamp(0.3, 1.0);
                    let base_vx = if pivoting {
                        self.creep(&world.obstacle, dt)
                    } else {
                        self.wander_vx * approach
                    };
                    let (vx, wz, gate) =
                        self.apply_obstacle_gate(base_vx, self.wander_wz, &world.obstacle);
                    if base_vx > 0.0 {
                        self.bout.count(gate, dt);
                    }
                    let vx = self.walkable(vx, dt);
                    self.cmd = [vx, 0.0, wz];
                }
            }
            State::Emote => {
                self.cmd = [0.0; 3];
                self.head = [0.0; 4];
                if self.t_state >= self.state_dur - dt {
                    let next = self.emote_next.take().unwrap_or(State::LookAround);
                    self.enter(next);
                }
            }
            State::Fooled => {
                sound = None;
                self.fooled(world, &mut sound, &mut sit_toggle);
                if self.t_state < FOOLED_SHOCK_S {
                    mouth_extra = 1.0;
                    head_alpha = 0.5;
                }
            }
            State::Shot => {
                sound = None;
                if let Some(f) = self.shot(world, &mut sound, &mut play_dead) {
                    self.head = f.head;
                    head_alpha = f.alpha;
                    body = f.body;
                    body_active = true;
                    mouth_extra = f.mouth;
                }
            }
            State::Innocent => {
                sound = None;
                self.innocent(&mut body, &mut head_alpha, &mut sound);
                body_active = self.state == State::Innocent;
                if body_active && self.t_state < INNOCENT_WHIP_S {
                    mouth_extra = 0.6;
                }
            }
            State::Inspect => self.inspect(&mut head_alpha),
            State::LookBack => {
                self.cmd = [0.0; 3];
                // Round fast, level, then a small cock: who was that?
                let cock = if self.t_state > 0.8 { 0.25 } else { 0.0 };
                self.head = [0.0, 0.15, LOOK_BACK_RAD.copysign(self.pushed_side), cock];
                head_alpha = 0.22;
                if self.t_state >= self.state_dur - dt {
                    let next = self.pushed_next.take();
                    if !self.feel(Trigger::Pushed, next) {
                        self.enter(next.unwrap_or(State::LookAround));
                    }
                }
            }
            State::Approach => self.approach(dt, world, &mut sound),
            State::Sniff => self.sniff(dt, world),
            State::Offered => {
                self.cmd = [0.0; 3];
                if self.t_state > OFFERED_MAX_S {
                    self.offer.cancel();
                }
                if !self.offer.engaged() {
                    self.enter(State::LookAround);
                }
            }
            State::RunOff => self.run_off(dt, world),
            State::BackOff => self.back_off(dt, world),
            State::TurnInPlace => {
                let vx = self.creep(&world.obstacle, dt);
                self.cmd = [vx, 0.0, self.turn_rate];
                // Lead the turn with the whole head, as if it cannot wait to see what is there.
                let side = self.turn_rate.signum();
                self.head = [0.0, 0.10, 0.7 * side, 0.15 * side];
            }
            State::Zoomies => {
                // Excited scamper: full speed, quick jerky heading changes, head low and locked
                // forward as if chasing something.
                if self.retarget_in <= 0.0 {
                    self.retarget_in = self.rng.range(0.5, 1.1);
                    let target = self.pick_heading(1.0);
                    let delta = wrap_angle(target - self.here()[2]);
                    self.wander_wz = (delta + self.rng.sym(0.3)).clamp(-0.7, 0.7);
                    self.head = [
                        0.0,
                        self.rng.range(-0.10, 0.10),
                        (0.5 * self.wander_wz).clamp(-0.35, 0.35),
                        self.rng.sym(0.15),
                    ];
                }
                let (vx, wz, _) =
                    self.apply_obstacle_gate(self.max_speed, self.wander_wz, &world.obstacle);
                let vx = self.walkable(vx, dt);
                self.cmd = [vx, 0.0, wz];
                if self.state == State::Zoomies && self.toward_edge(0.0) {
                    self.t_state = self.state_dur;
                }
            }
            State::Stretch => {
                // Rise → climax (full extension, yawning, one contented coo) → release → a quick
                // head shake to gather itself before moving on.
                self.cmd = [0.0; 3];
                let t = self.t_state;
                let rise_end = 1.4;
                let release_start = self.state_dur - 2.2;
                let shake_start = self.state_dur - 1.2;
                let env = if t < release_start {
                    (t / rise_end).min(1.0)
                } else {
                    (1.0 - (t - release_start)).clamp(0.0, 1.0)
                };
                let climax = rise_end + 0.2;
                if t - dt < climax && t >= climax {
                    sound = Some(Sound::Coo);
                }
                // z barely registers physically, so the stretch is sold with the angles: a hard
                // lean back plus a slow roll sway.
                body = [
                    env * 0.010,
                    env * -0.20,
                    env * 0.10 * (two_pi * 0.35 * t).sin(),
                ];
                body_active = t < self.state_dur;
                if t < shake_start {
                    self.head = [
                        env * 0.30,
                        env * 0.70,
                        env * 0.12 * (two_pi * 0.3 * t).sin(),
                        env * 0.15 * (two_pi * 0.25 * t + 1.0).sin(),
                    ];
                } else {
                    // Gather-up shake, cat-after-a-yawn style: fast decaying whips with the head
                    // dipped. The rate is cranked so the 3.5 Hz whip arrives at full amplitude.
                    head_alpha = 0.8;
                    let ts = t - shake_start;
                    let decay = (1.0 - ts / 1.2).clamp(0.0, 1.0);
                    self.head = [
                        -0.10 * decay,
                        -0.30 * decay,
                        0.55 * decay * (two_pi * 3.5 * ts).sin(),
                        0.20 * decay * (two_pi * 3.5 * ts + 1.2).sin(),
                    ];
                }
                mouth_extra = ((t - 0.8) / 0.6).clamp(0.0, 1.0) * env * 0.5;
            }
            State::Ruffle => {
                // A ~4.5 Hz whole-body shiver: body roll plus a counter-phased head wag, head
                // dipped. Silent — it is grooming, not talking. Near-direct rate: the point is a
                // fast blur of a shake.
                self.cmd = [0.0; 3];
                head_alpha = 0.85;
                let t = self.t_state;
                let env = (t / 0.15).min(1.0) * ((self.state_dur - t) / 0.4).clamp(0.0, 1.0);
                let w = two_pi * 4.5 * t;
                body = [-0.005 * env, 0.0, 0.13 * env * w.sin()];
                body_active = t < self.state_dur;
                self.head = [
                    -0.08 * env,
                    -0.15 * env,
                    0.45 * env * (w + 0.9).sin(),
                    0.25 * env * (w + 2.2).sin(),
                ];
            }
            State::Dance => {
                self.cmd = [0.0; 3];
                let t = self.t_state;
                // Fade in over 0.5 s and out over the last second, so the body pose is back at
                // neutral before the mode ends.
                let env = (t / 0.5).min(1.0) * ((self.state_dur - t) / 1.0).clamp(0.0, 1.0);
                body = [
                    env * (-0.006 + 0.010 * (two_pi * 1.1 * t).sin()),
                    env * 0.07 * (two_pi * 0.55 * t).sin(),
                    env * 0.12 * (two_pi * 1.1 * t + 1.0).sin(),
                ];
                body_active = t < self.state_dur;
                // The head grooves along, hard — half the dance is the head.
                head_alpha = 0.30;
                self.head = [
                    0.0,
                    env * 0.18 * (two_pi * 0.55 * t).sin(),
                    env * 0.35 * (two_pi * 0.55 * t + 0.7).sin(),
                    env * 0.45 * (two_pi * 1.1 * t + 1.0).sin(),
                ];
            }
            State::Sneeze => {
                self.cmd = [0.0; 3];
                let t = self.t_state;
                if t < 0.75 {
                    // The inhale: head cranes up and back, mouth opening.
                    let r = (t / 0.75).powf(1.4);
                    self.head = [0.15 * r, 0.55 * r, 0.0, 0.0];
                    mouth_extra = 0.4 * r;
                } else if t < 0.85 {
                    // The hitch, frozen at the top.
                    head_alpha = 0.1;
                    mouth_extra = 0.45;
                } else {
                    if !self.sneeze_fired {
                        self.sneeze_fired = true;
                        self.quack_t = 0.0;
                        sound = Some(Sound::Chirp);
                    }
                    let ts = t - 0.85;
                    if ts < 0.5 {
                        // CHOO: a violent head-down whip with a ring-down wobble.
                        head_alpha = 0.9;
                        let ring = (two_pi * 5.0 * ts).sin() * (1.0 - ts / 0.5);
                        self.head = [-0.10, -0.65 * (1.0 - ts / 0.5), 0.25 * ring, 0.20 * ring];
                        mouth_extra = (0.5 - ts).max(0.0);
                    } else {
                        // Dazed: a slow "...what was that" look around.
                        head_alpha = 0.12;
                        let td = ts - 0.5;
                        self.head = [0.0, 0.05, 0.5 * (two_pi * 0.35 * td).sin(), 0.0];
                    }
                }
            }
            State::Nap => {
                self.cmd = [0.0; 3];
                let t = self.t_state;
                if !self.nap_sit_sent {
                    self.nap_sit_sent = true;
                    sit_toggle = true;
                } else if t > 1.5 && !world.sitting && !self.nap_stand_sent {
                    // The sit never engaged (refused robot-side, or the stand-up already
                    // happened under us): give up on the nap.
                    self.enter(State::Chill);
                } else if world.laser.dot && world.sitting && !self.nap_stand_sent {
                    // A dot! Up at once — no stretch, no yawn — and after it. Laser tracking is
                    // on through a nap for exactly this, unless the duck is napping off a chase
                    // (`laser_tired`), which no dot interrupts.
                    tracing::info!(energy = self.energy, "a dot — waking up to chase it");
                    self.nap_woken = true;
                    self.nap_stand_sent = true;
                    self.state_dur = t;
                    self.head = [0.0; 4];
                    sit_toggle = true;
                    self.start_quack_burst();
                    sound = Some(Sound::Chirp);
                } else if world.sitting
                    && !self.nap_stand_sent
                    && !self.night.dark
                    && self.friend_waiting()
                {
                    // A friend arrived: up to say hello, which it does once standing.
                    tracing::info!("a friend — waking up to say hello");
                    self.nap_woken = true;
                    self.nap_stand_sent = true;
                    self.state_dur = t;
                    self.head = [0.0; 4];
                    sit_toggle = true;
                    sound = Some(Sound::Chirp);
                } else if t < self.state_dur {
                    if t < 2.0 {
                        // Settling into the sit.
                        self.head = [0.0; 4];
                    } else if world.petting {
                        // A hand! Rise into it and coo softly, without ending the nap.
                        head_alpha = 0.2;
                        self.head = [
                            0.05,
                            0.35 + 0.06 * (two_pi * 0.5 * t).sin(),
                            0.0,
                            0.15 * (two_pi * 0.3 * t).sin(),
                        ];
                        mouth_extra = (0.08 + 0.05 * (two_pi * 0.8 * t).sin()).max(0.0);
                        self.pet_coo_in -= dt;
                        if self.pet_coo_in <= 0.0 {
                            self.pet_coo_in = self.rng.range(4.0, 7.0);
                            sound = Some(Sound::Coo);
                        }
                    } else if self.nap_doze {
                        // The head sinks with accelerating droop, snaps back up ("I'm awake!"),
                        // holds a beat, sinks again.
                        self.droop += dt / 5.0;
                        if self.droop >= 1.0 {
                            self.droop = self.rng.range(-0.5, -0.1);
                        }
                        let sink = self.droop.max(0.0).powf(1.6);
                        self.head = [
                            -0.10 * sink,
                            -0.55 * sink,
                            0.06 * (two_pi * 0.11 * t).sin(),
                            0.20 * sink,
                        ];
                        // Dream twitches, occasionally with a muffled half-quack. People watching
                        // a sleeping duck wait for exactly this.
                        self.twitch_in -= dt;
                        if self.twitch_in <= 0.0 {
                            self.twitch_in = self.rng.range(6.0, 14.0);
                            self.twitch_t = 0.0;
                            if self.rng.chance(0.3) {
                                self.quack_t = 0.0;
                                sound = Some(Sound::Chirp);
                            }
                        }
                        self.twitch_t += dt;
                        if self.twitch_t < 0.35 {
                            let tw =
                                (two_pi * 9.0 * self.twitch_t).sin() * (1.0 - self.twitch_t / 0.35);
                            self.head[2] += 0.12 * tw;
                            self.head[3] += 0.10 * tw;
                            head_alpha = 0.5;
                        }
                    } else {
                        // Seated relax: a soft slow look-around, the spontaneous quacks still
                        // running.
                        if self.retarget_in <= 0.0 {
                            self.retarget_in = self.rng.range(1.6, 3.2);
                            self.head = [
                                self.rng.sym(0.10),
                                self.rng.range(-0.15, 0.35),
                                self.rng.sym(0.8),
                                if self.rng.chance(0.4) {
                                    self.rng.sym(0.35)
                                } else {
                                    0.0
                                },
                            ];
                        }
                    }
                } else if !self.nap_stand_sent {
                    self.nap_stand_sent = true;
                    self.head = [0.0; 4];
                    sit_toggle = true;
                } else if !world.sitting && self.nap_woken {
                    // Woken by a dot: straight after it, or looking for it if it has gone.
                    let next = if world.laser.dot && self.wants_laser_standing() {
                        State::Laser
                    } else {
                        State::LookAround
                    };
                    self.enter(next);
                } else if !world.sitting {
                    // Back on two feet: usually a big wake-up stretch.
                    let next = if self.rng.chance(0.65) {
                        State::Stretch
                    } else {
                        State::LookAround
                    };
                    self.enter(next);
                } else if t > self.state_dur + 5.0 {
                    // Still seated long after asking to stand: the request was refused. Ask
                    // again rather than sit here forever.
                    self.nap_stand_sent = false;
                    self.t_state = self.state_dur;
                }
            }
            State::Petted => {
                // Body pose carries the sway, the head does the nuzzling, coos punctuate.
                self.cmd = [0.0; 3];
                let t = self.t_state;
                if world.petting {
                    self.pet_last_felt = self.clock;
                    self.pet_felt_s += dt;
                    if self.pet_asking {
                        // It asked, and the hand came back: a happy chirp.
                        self.pet_asking = false;
                        tracing::info!(felt_s = self.pet_felt_s, "petted some more");
                        sound = Some(Sound::Chirp);
                        self.pet_coo_in = self.rng.range(3.0, 5.0);
                    }
                }
                let linger = self.clock - self.pet_last_felt;
                // Stopped too soon, and not drowsy: it asks for more for a few seconds — which
                // also carries it over the gaps between strokes the mic hears as the hand gone.
                let ask = self.pet_flavor != 2
                    && self.pet_felt_s < PET_SHORT_S
                    && linger > PET_LINGER_S
                    && linger <= PET_LINGER_S + PET_ASK_S;
                if ask {
                    // Silent at first: the gaps between strokes last about 1.5 s, and a question
                    // and a chirp at each one would be a chatter.
                    if !self.pet_asking && linger > PET_LINGER_S + PET_ASK_QUIET_S {
                        self.pet_asking = true;
                        tracing::info!(felt_s = self.pet_felt_s, "asking for more petting");
                        sound = Some(Sound::Inquire);
                    }
                    // Stretched up towards where the hand was, head cocked, a little bob.
                    head_alpha = 0.25;
                    self.head = [
                        0.14,
                        0.70 + 0.05 * (two_pi * 1.2 * t).sin(),
                        0.15 * (two_pi * 0.4 * t).sin(),
                        0.25,
                    ];
                    body = [0.004, 0.0, 0.0];
                    body_active = true;
                } else if linger > PET_LINGER_S {
                    // The hand is gone for good: exit befitting the mood.
                    let r = self.rng.unit();
                    let how = if self.pet_asking {
                        Trigger::PetCut
                    } else if self.pet_felt_s >= PET_LONG_S {
                        Trigger::PettedLong
                    } else {
                        Trigger::Petted
                    };
                    tracing::info!(
                        felt_s = self.pet_felt_s,
                        asked = self.pet_asking,
                        "petting over"
                    );
                    self.pet_asking = false;
                    if self.pet_flavor != 2 && self.feel(how, None) {
                    } else if self.pet_flavor == 2
                        && world.can_sit_stand
                        && !world.sitting
                        && r < 0.6
                    {
                        tracing::info!("petted to sleep");
                        self.enter(State::Nap);
                        self.nap_doze = true;
                    } else if r < 0.40 {
                        self.enter(State::Ruffle)
                    } else if r < 0.55 {
                        self.enter(State::Stretch)
                    } else if r < 0.85 {
                        self.enter(State::LookAround)
                    } else {
                        self.enter(State::Chill)
                    }
                } else if !world.petting {
                    // Linger: head up, searching. "Where did the hand go?"
                    head_alpha = 0.3;
                    self.head = [0.10, 0.55, 0.25 * (two_pi * 0.8 * t).sin(), 0.0];
                    body_active = true;
                } else {
                    body_active = true;
                    let env = (t / 0.6).min(1.0);
                    // How far into contentment: 0 at the first touch, 1 after a long petting.
                    let deep = (self.pet_felt_s / PET_LONG_S).min(1.0);
                    self.pet_coo_in -= dt;
                    match self.pet_flavor {
                        1 => {
                            // Excited wiggle, the tail-wag equivalent: fast body-roll wag, bouncy
                            // head, happy chirps.
                            head_alpha = 0.35;
                            let w = (two_pi * 1.6 * t).sin();
                            self.head = [
                                0.05,
                                env * (0.35 + 0.06 * w),
                                env * 0.20 * (two_pi * 0.8 * t).sin(),
                                env * 0.35 * w,
                            ];
                            body = [-0.004 * env, 0.0, 0.12 * env * w];
                            mouth_extra = (0.18 + 0.08 * (two_pi * 1.2 * t).sin()).max(0.0);
                            if self.pet_coo_in <= 0.0 {
                                self.pet_coo_in = self.rng.range(3.0, 5.0) * (1.0 - 0.4 * deep);
                                self.start_quack_burst();
                                sound = Some(Sound::Chirp);
                            }
                        }
                        2 => {
                            // Sleepy melt: leans into the hand, then comfort slowly wins and the
                            // head drifts down over ~25 s.
                            head_alpha = 0.12;
                            let sink = (t / 25.0).min(1.0);
                            self.head = [
                                0.08 * env,
                                env * (0.45 * (1.0 - sink) - 0.35 * sink)
                                    + 0.05 * (two_pi * 0.35 * t).sin(),
                                0.10 * (two_pi * 0.20 * t).sin(),
                                env * (0.15 + 0.20 * sink),
                            ];
                            body = [-0.010 * env, 0.0, 0.06 * env * (two_pi * 0.30 * t).sin()];
                            mouth_extra = (0.08 + 0.05 * (two_pi * 0.8 * t).sin()).max(0.0);
                            if self.pet_coo_in <= 0.0 {
                                self.pet_coo_in = self.rng.range(6.0, 9.0);
                                sound = Some(Sound::Coo);
                            }
                        }
                        _ => {
                            // Melt-in: a slow lean into the hand, nuzzling, contented breathing.
                            head_alpha = 0.2;
                            // Leans further into the hand the longer it lasts.
                            let lean = 0.45 + 0.12 * deep + 0.08 * (two_pi * 0.5 * t).sin();
                            self.head = [
                                env * 0.12 * (two_pi * 0.4 * t).sin(),
                                env * lean,
                                env * 0.15 * (two_pi * 0.22 * t).sin(),
                                env * 0.30 * (two_pi * 0.30 * t).sin(),
                            ];
                            body = [
                                env * (-0.006 + 0.005 * (two_pi * 0.35 * t).sin()),
                                0.0,
                                env * 0.10 * (two_pi * 0.40 * t).sin(),
                            ];
                            mouth_extra = (0.12 + 0.07 * (two_pi * 1.0 * t).sin()).max(0.0);
                            if self.pet_coo_in <= 0.0 {
                                // Coos come closer together as it melts.
                                self.pet_coo_in = self.rng.range(3.5, 6.0) * (1.0 - 0.4 * deep);
                                sound = Some(Sound::Coo);
                            }
                        }
                    }
                }
            }
            State::Brace => {
                self.head = [0.0; 4];
                // Forward only onto floor the ToF has just seen clear; otherwise stand.
                let clear = world
                    .obstacle
                    .is_some_and(|o| o.age_s <= FRESH_S && o.ahead_m > REACT_M);
                let vx = if clear {
                    self.walkable(MIN_WALK_VX.min(self.max_speed), dt)
                } else {
                    0.0
                };
                self.cmd = [vx, 0.0, 0.0];
            }
            State::Survey => {
                self.cmd = [0.0; 3];
                // One slow sweep, left then right then back, over the survey: the ToF's 45° wedge
                // swept across ~150°, the head level so its rows stay on the floor and the walls.
                let phase = std::f64::consts::TAU * self.t_state / self.state_dur;
                self.head = [0.0, -0.05, SURVEY_YAW * phase.sin(), 0.0];
                mouth_extra = 0.0;
            }
            State::Laser => {
                self.cmd = [0.0; 3];
                self.head = [0.0; 4];
                if world.laser.dot {
                    self.laser_seen_at = self.t_state;
                }
                if self.laser_tired {
                    tracing::info!(energy = self.energy, "too tired to chase — resting");
                    let can_nap = world.can_sit_stand && !world.sitting;
                    self.enter(if can_nap { State::Nap } else { State::Chill });
                } else if self.t_state - self.laser_seen_at > LASER_LOST_S {
                    // Gone: look around for where it went.
                    self.enter(State::LookAround);
                }
            }
            State::BallPlay => {
                self.cmd = [0.0; 3];
                self.head = [0.0; 4];
                if world.ball.on && self.ball_kicks_from.is_none() {
                    self.ball_kicks_from = Some(world.ball.kicks);
                }
                if world.ball.seen {
                    if self.ball_seen_at.is_none() {
                        tracing::info!("found the ball");
                        self.ball_misses = 0;
                        self.start_quack_burst();
                        sound = Some(Sound::Chirp);
                    }
                    self.ball_seen_at = Some(self.t_state);
                }
                let kicks = world
                    .ball
                    .kicks
                    .saturating_sub(self.ball_kicks_from.unwrap_or(world.ball.kicks));
                match self.ball_seen_at {
                    None => {
                        self.ball_boredom = (self.ball_boredom + 0.5 * dt / BALL_BORED_S).min(1.0);
                        if self.t_state > BALL_SEARCH_S {
                            self.ball_misses += 1;
                            let wait = (BALL_RETRY_S * f64::from(1u32 << self.ball_misses.min(5))
                                / 2.0)
                                .min(BALL_RETRY_MAX_S);
                            tracing::info!(
                                misses = self.ball_misses,
                                retry_s = wait,
                                "no ball around — maybe later"
                            );
                            self.ball_next_try = self.clock + wait;
                            self.enter(State::LookAround);
                        }
                    }
                    Some(seen_at) => {
                        self.ball_boredom = (self.ball_boredom + dt / BALL_BORED_S).min(1.0);
                        let done = if self.t_state - seen_at > BALL_LOST_S {
                            Some("the ball got away")
                        } else if kicks >= self.ball_kick_goal {
                            Some("enough kicks")
                        } else if self.t_state > self.ball_play_s {
                            Some("bored of the ball")
                        } else if self.energy < BALL_TIRED_E {
                            Some("too tired to play")
                        } else {
                            None
                        };
                        if let Some(why) = done {
                            let rest = self.rng.range(240.0, 480.0) * (1.0 + self.ball_boredom);
                            tracing::info!(
                                why,
                                kicks,
                                boredom = self.ball_boredom,
                                retry_s = rest,
                                "done with the ball"
                            );
                            self.ball_next_try = self.clock + rest;
                            let gone = why == "the ball got away";
                            let what = if gone {
                                Trigger::BallGone
                            } else {
                                Trigger::BallDone
                            };
                            if why == "too tired to play" || !self.feel(what, None) {
                                self.start_quack_burst();
                                sound = Some(Sound::Chirp);
                                self.enter(State::Ruffle);
                            }
                        }
                    }
                }
            }
            State::Fetch => {
                self.cmd = [0.0; 3];
                self.head = [0.0; 4];
                self.fetch_ran |= world.fetch.running;
                if world.fetch.running {
                } else if self.fetch_ran && world.fetch.held {
                    self.start_carrying(false, false);
                } else if self.fetch_ran {
                    // Shakes it off.
                    self.enter(State::Ruffle);
                } else if self.t_state > FETCH_ACK_S {
                    tracing::info!("the fetch did not start");
                    self.enter(State::LookAround);
                }
            }
            State::Carry => {
                self.cmd = [0.0; 3];
                // Up, where faces are, sweeping; and the body round to whoever was there last.
                self.head = [0.0, 0.15, 0.9 * (two_pi * self.t_state / 4.0).sin(), 0.0];
                let [x, y, yaw] = self.last_pose;
                let off = self
                    .last_person
                    .filter(|(_, at)| self.clock - at < PERSON_MEMORY_S)
                    .map(|(p, _)| wrap_angle((p[1] - y).atan2(p[0] - x) - yaw));
                if self.somebody_in_view().is_some() && self.t_state > 0.5 {
                    self.carry_on();
                } else if let Some(off) = off.filter(|o| o.abs() > FACE_DONE_RAD) {
                    self.cmd = [0.0, 0.0, off.signum() * FACE_RATE.min(self.max_turn)];
                    self.head = [0.0, 0.15, (0.6 * off).clamp(-0.6, 0.6), 0.0];
                }
            }
            State::PutDown => self.put_down(
                world.can_ground_pick,
                &mut head_alpha,
                &mut sound,
                &mut ground_pick,
            ),
            State::Sing => self.singing(dt, world, &mut sit_toggle),
            State::GroundPick => {
                self.cmd = [0.0; 3];
                self.head = [0.0; 4];
                if !self.pick_pending {
                    if self.t_state < PICK_STILL_S {
                        // The walk's last step comes to rest first.
                    } else if world.can_ground_pick {
                        self.pick_pending = true;
                        self.pick_seen_busy = false;
                        ground_pick = true;
                    } else {
                        self.enter(State::Chill);
                    }
                } else if self.pick_seen_busy {
                    // The pick ran and the robot is ours again: a happy quack and move on.
                    self.pick_pending = false;
                    let sneeze = self.smelling && self.rng.chance(SNIFF_SNEEZE);
                    if sneeze {
                        self.enter(State::Sneeze);
                    } else if self.smelling
                        && self.smelling_loved
                        && self.feel(Trigger::Loved, None)
                    {
                        tracing::info!("it loves that one");
                    } else if self.smelling && self.feel(Trigger::Smelled, None) {
                    } else {
                        self.start_quack_burst();
                        sound = Some(Sound::Chirp);
                        self.enter(State::Chill);
                    }
                } else if self.t_state > PICK_STILL_S + PICK_ACK_S {
                    // Never went busy: the robot refused it. Move on quietly.
                    self.pick_pending = false;
                    self.enter(State::Chill);
                }
            }
        }

        // Listening: while a reply is brewing (or just delivered), hold an attentive head-up pose.
        if matches!(self.state, State::Chill | State::LookAround) && self.clock < self.perk_until {
            self.head = [0.05, 0.35, 0.0, 0.0];
            head_alpha = 0.3;
        }

        // Turning to somebody: on the spot, only while standing about.
        if let Some((yaw, until)) = self.face {
            let off = wrap_angle(yaw - world.pose[2]);
            if !matches!(self.state, State::Chill | State::LookAround)
                || world.sitting
                || off.abs() < FACE_DONE_RAD
                || self.clock > until
            {
                self.face = None;
            } else {
                self.cmd = [0.0, 0.0, off.signum() * FACE_RATE.min(self.max_turn)];
            }
        }

        // Somebody holds the duck's attention: standing about goes on, so it keeps looking.
        let engaged = self.focus.as_ref().is_some_and(somebody)
            && matches!(self.state, State::Chill | State::LookAround);
        self.engaged_s = if engaged { self.engaged_s + dt } else { 0.0 };
        if engaged
            && self.holding.is_none()
            && self.engaged_s < ENGAGED_MAX_S * factor(self.persona.sociable, 2.0)
            && self.t_state >= self.state_dur - dt
        {
            self.state_dur = self.t_state + 1.0;
        }

        // The current state's time is up (GroundPick and Nap manage their own exits).
        if self.t_state >= self.state_dur
            && !matches!(
                self.state,
                State::GroundPick
                    | State::Nap
                    | State::Laser
                    | State::BallPlay
                    | State::Fetch
                    | State::PutDown
            )
            && self.holding.is_some()
        {
            self.carry_on();
        } else if self.t_state >= self.state_dur
            && !matches!(
                self.state,
                State::GroundPick
                    | State::Nap
                    | State::Laser
                    | State::BallPlay
                    | State::Fetch
                    | State::PutDown
            )
        {
            let can_zoom = !self.toward_edge(0.0)
                && world
                    .obstacle
                    .is_some_and(|o| o.age_s <= FRESH_S && o.ahead_m > 1.2);
            let can_nap = world.can_sit_stand && !world.sitting;
            let can_ball = self.clock >= self.ball_next_try
                && self.energy > BALL_MIN_E
                && self.edges_near().is_empty();
            let next = if self.called() && self.called_looks > 0 {
                // Nobody in sight yet: the next look, or the turn to it.
                self.look_for_caller();
                self.state
            } else if std::mem::take(&mut self.survey_next) {
                State::Survey
            } else if self.lost_mode() {
                // Lost: survey, turn a little, survey again — never walk off.
                if self.state == State::Survey {
                    State::TurnInPlace
                } else {
                    State::Survey
                }
            } else {
                self.pick_next_state(can_zoom, can_nap, can_ball)
            };
            // Next to an edge it goes clear of it before anything on its feet: ended walks and
            // turns there, one after another, are how it drifted over.
            let on_foot = matches!(
                next,
                State::Wander | State::TurnInPlace | State::Zoomies | State::Dance
            );
            if !on_foot || self.edges_near().is_empty() {
                // `look_for_caller` is in it already, with its own length.
                if self.t_state > 0.0 {
                    self.enter(next);
                }
            } else if !self.leave_edge() {
                self.enter(State::LookAround);
            }
        }

        let looking_down = self.mind_the_turn(dt, world, &mut sound);

        let breath = self.breathe(dt);
        let at_rest = matches!(self.state, State::Chill | State::LookAround)
            && self.cmd == [0.0; 3]
            && !looking_down
            && !world.sitting;
        if at_rest {
            body = [BREATH_Z_M * breath, 0.0, 0.0];
            body_active = true;
        }

        self.was_posing = body_active;
        // Standing about, it keeps an eye on the floor in case somebody throws it something.
        let watching =
            self.could_sniff(world) && matches!(self.state, State::Chill | State::LookAround);
        let look_for_objects = watching
            || self.could_fetch(world)
            || self.state == State::Sniff
            || self.could_sniff(world) && self.clock >= self.sniff_next;
        // The beak and the sensor are in the head: turning it takes both off the hand.
        let head = if self.offer.guards_beak() {
            self.head_sent
        } else if looking_down {
            self.head
        } else {
            self.gaze(self.head, &mut head_alpha)
        };
        self.log_gaze(watching, head);
        // The neck up and the head back as much: the camera stays on what it looks at.
        let head = if at_rest && !self.offer.guards_beak() {
            let up = BREATH_NECK_RAD * breath;
            [head[0] + up, head[1] - up, head[2], head[3]]
        } else {
            head
        };
        self.head_sent = head;
        Step {
            cmd: self.cmd,
            head: self.head_out(head),
            head_alpha,
            body,
            body_active,
            mouth: if let Some(open) = offered {
                open
            } else if self.letting_go() {
                1.0
            } else if self.beak_shut() || self.state == State::Sing {
                0.0
            } else {
                mouth_extra.max(self.mouth_now()).clamp(0.0, 1.0)
            },
            // Singing, the beak and the voice are the chorale's.
            sound: if self.state == State::Sing {
                None
            } else {
                sound
            },
            ground_pick,
            sit_toggle,
            play_dead,
            wheee: self.state == State::Zoomies
                || self.state == State::RunOff && self.run_since.is_some(),
            muffled: self.holding.is_some(),
            mouth_in_skill: false,
            laser: self.wants_laser(),
            soccer: self.state == State::BallPlay,
            // Asked for only once nothing else is driving: the laser on, a body pose or a twist
            // still landing would abort it at once.
            fetch: self.state == State::Fetch
                && (self.fetch_ran
                    || (self.t_state >= FETCH_SETTLE_S && !world.laser.on && !world.ball.on)),
            look_for_objects,
            eyeing: self.eyeing,
            photo: self.photo_now(world),
            emotion: self.emote.take(),
            light: if self.state == State::Inspect
                && (INSPECT_LIGHT_S..self.state_dur - 0.2).contains(&self.t_state)
            {
                Some(INSPECT_LIGHT)
            } else {
                // It sleeps in the dark.
                (self.night.dark && self.state != State::Nap).then_some(NIGHT_LIGHT)
            },
            hands_off: matches!(self.state, State::Laser | State::BallPlay | State::Fetch),
            chorale: self.sing_on,
        }
    }

    /// In the mood for an object, should one be there: what the camera looks for them on.
    fn could_fetch(&self, world: &World) -> bool {
        world.can_fetch
            && !world.sitting
            && self.holding.is_none()
            && self.clock >= self.fetch_next
            && self.energy > FETCH_MIN_E
            && matches!(
                self.state,
                State::Chill | State::LookAround | State::Wander | State::TurnInPlace
            )
    }

    /// Where the object is that it is having a better look at.
    fn peering(&self) -> Option<[f64; 2]> {
        self.peer
            .filter(|(_, at)| self.state == State::LookAround && self.clock - at < PEER_S)
            .map(|(p, _)| p)
    }

    /// A small object in sight, in a good place: go and get it.
    fn maybe_fetch(&mut self, world: &World) {
        let Some(o) = world.object.filter(|o| o.seen && o.looks >= FETCH_LOOKS) else {
            return;
        };
        let loved = self.taste(&o) >= 1.0;
        // A thing it loves is fetched as soon as the floor allows, however little it plays.
        let early = if loved {
            self.fetch_every() - FETCH_EVERY_S
        } else {
            0.0
        };
        self.fetch_next -= early;
        let can = self.could_fetch(world);
        self.fetch_next += early;
        if !can {
            return;
        }
        let now = self.clock;
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        self.fetch_avoid.retain(|(_, at)| now - at <= FETCH_AVOID_S);
        let [x, y, yaw] = self.last_pose;
        let bearing = wrap_angle((o.xy[1] - y).atan2(o.xy[0] - x) - yaw);
        let no = if self.taste(&o) <= -1.0 {
            Some("not a thing it likes")
        } else if o.clipped {
            Some("half out of the picture")
        } else if o.score < FETCH_SCORE {
            Some("not sure it is one")
        } else if self.just_appeared(o.xy).is_none()
            && self
                .fetch_avoid
                .iter()
                .any(|(p, _)| far(*p, o.xy) < FETCH_AVOID_M)
        {
            Some("left alone here")
        } else if !self.edges_near().is_empty()
            || self.edges.iter().any(|(p, _)| far(*p, o.xy) < EDGE_NEAR_M)
        {
            Some("next to an edge")
        } else {
            match o.shape {
                None => Some("no shape yet"),
                Some((long, m))
                    if !(FETCH_LENGTH_M.0..=FETCH_LENGTH_M.1).contains(&m)
                        || m / long.max(1.0) > FETCH_WIDTH_MAX_M =>
                {
                    Some("not the right size")
                }
                Some(_) => None,
            }
        };
        // Each object said once, taken or not: how often the detector sees things is worth
        // knowing from a journal.
        if no.is_none() || self.thing_logged.is_none_or(|p| far(p, o.xy) > 0.15) {
            self.thing_logged = Some(o.xy);
            tracing::info!(
                dist_m = format_args!("{:.2}", far([x, y], o.xy)),
                bearing = format_args!("{bearing:.2}"),
                score = format_args!("{:.2}", o.score),
                shape = ?o.shape,
                colour = o.colour.map(Colour::name),
                not_taken = no,
                "an object on the floor"
            );
        }
        if no.is_none() {
            self.peer = None;
            self.fetch_for = Some(o.xy);
            self.enter(State::Fetch);
        } else if matches!(no, Some("half out of the picture" | "no shape yet"))
            && self
                .peer
                .is_none_or(|(p, at)| far(p, o.xy) >= FETCH_AVOID_M || now - at >= PEER_AGAIN_S)
            && !self.toward_edge(bearing)
        {
            tracing::info!("having a better look at it");
            self.peer = Some((o.xy, now));
            self.enter(State::LookAround);
            self.state_dur = PEER_S;
        }
    }

    /// An object that was not there a moment ago, on floor the camera was on all along: somebody
    /// put it there, or threw it. One the head merely turned onto is no news.
    fn notice_object(&mut self, world: &World) {
        let now = self.clock;
        self.appeared = self.appeared.filter(|(_, until)| now < *until);
        let Some(o) = world.object.filter(|o| o.seen) else {
            return;
        };
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        self.things.retain(|(_, at)| now - at <= APPEAR_KNOWN_S);
        if let Some(t) = self
            .things
            .iter_mut()
            .find(|(p, _)| far(*p, o.xy) < FETCH_AVOID_M)
        {
            *t = (o.xy, now);
            return;
        }
        if o.looks < APPEAR_LOOKS {
            return;
        }
        self.things.push((o.xy, now));
        let [x, y, _] = self.last_pose;
        let bearing = (o.xy[1] - y).atan2(o.xy[0] - x);
        let pitch = self.gazes.back().map_or(0.0, |g| g.2);
        let watched = self
            .gazes
            .front()
            .is_some_and(|(t, ..)| now - t >= APPEAR_WATCH_S)
            && self.gazes.iter().all(|(_, yaw, p)| {
                wrap_angle(bearing - yaw).abs() < APPEAR_YAW_RAD
                    && (p - pitch).abs() < APPEAR_PITCH_RAD
            });
        if watched && far([x, y], o.xy) <= SNIFF_MAX_M && self.rng.chance(APPEAR_CHANCE) {
            tracing::info!(
                dist_m = format_args!("{:.2}", far([x, y], o.xy)),
                "something just landed there — going to see"
            );
            self.want_photo("something that landed in front of it");
            self.appeared = Some((o.xy, now + APPEAR_NEWS_S));
        }
    }

    fn just_appeared(&self, xy: [f64; 2]) -> Option<[f64; 2]> {
        self.appeared
            .map(|(p, _)| p)
            .filter(|p| (p[0] - xy[0]).hypot(p[1] - xy[1]) < FETCH_AVOID_M)
    }

    /// Standing about or walking with nothing better to do than see what an object smells of.
    fn could_sniff(&self, world: &World) -> bool {
        world.can_ground_pick
            && !world.sitting
            && self.holding.is_none()
            && self.energy > SNIFF_MIN_E
            && matches!(
                self.state,
                State::Chill | State::LookAround | State::Wander | State::TurnInPlace
            )
    }

    /// An object in sight that was not fetched: walk up and smell it, now and then.
    fn maybe_sniff(&mut self, world: &World) {
        let Some(o) = world.object.filter(|o| o.seen && o.score >= FETCH_SCORE) else {
            return;
        };
        if self.peering().is_some() {
            return;
        }
        let news = self.just_appeared(o.xy).is_some();
        let now = self.clock;
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        let again_s = SNIFF_AGAIN_S / factor(self.persona.curious, 2.0);
        self.sniffed.retain(|(_, at)| now - at <= again_s);
        let [x, y, yaw] = self.last_pose;
        let bearing = wrap_angle((o.xy[1] - y).atan2(o.xy[0] - x) - yaw);
        let known = self
            .sniffed
            .iter()
            .chain(&self.fetch_avoid)
            .any(|(p, _)| far(*p, o.xy) < FETCH_AVOID_M);
        let taste = self.taste(&o);
        // What it cannot stand it keeps away from, and says so when one turns up close.
        if taste <= -1.0 {
            if news && far([x, y], o.xy) < DISLIKE_M && self.could_sniff(world) {
                tracing::info!(colour = o.colour.map(Colour::name), "not that, thank you");
                self.appeared = None;
                self.feel(Trigger::Disliked, Some(State::TurnInPlace));
            }
            return;
        }
        // What it loves it goes back to: smelled a while ago is reason enough.
        let loved = taste >= 1.0;
        let lately = self
            .sniffed
            .iter()
            .any(|(p, at)| far(*p, o.xy) < FETCH_AVOID_M && now - at < SNIFF_EVERY_S);
        let waits = if loved {
            lately
        } else {
            known || now < self.sniff_next
        };
        if !self.could_sniff(world)
            || far([x, y], o.xy) > SNIFF_MAX_M
            || self.toward_edge(bearing)
            || self.edges.iter().any(|(p, _)| far(*p, o.xy) < EDGE_NEAR_M)
            || !news && (waits || o.looks < FETCH_LOOKS)
        {
            return;
        }
        self.smelling_loved = loved;
        // A fetch waits for a few more looks: one that may come is not sniffed away.
        if o.looks < FETCH_LOOKS && self.could_fetch(world) {
            return;
        }
        tracing::info!(
            dist_m = format_args!("{:.2}", far([x, y], o.xy)),
            news,
            "what does it smell of?"
        );
        if taste >= 1.0 {
            self.want_photo("a thing in its favourite colour");
        }
        self.appeared = None;
        self.sniff_at = Some(o.xy);
        self.inspect = self
            .rng
            .chance((INSPECT_CHANCE * factor(self.persona.curious, 2.0)).min(0.9));
        self.sniff_wait_s = 0.0;
        self.enter(State::Sniff);
    }

    /// One tick of walking up to what it will smell.
    fn sniff(&mut self, dt: f64, world: &World) {
        let Some(mut at) = self.sniff_at else {
            self.enter(State::LookAround);
            return;
        };
        if let Some(o) = world.object.filter(|o| o.seen)
            && (o.xy[0] - at[0]).hypot(o.xy[1] - at[1]) < FETCH_AVOID_M
        {
            at = o.xy;
            self.sniff_at = Some(at);
        }
        let [x, y, yaw] = self.last_pose;
        let (dx, dy) = (at[0] - x, at[1] - y);
        let dist = dx.hypot(dy);
        let bearing = wrap_angle(dy.atan2(dx) - yaw);
        self.sniff_next = self.clock + SNIFF_EVERY_S / factor(self.persona.curious, 2.0);
        let stopped = world
            .obstacle
            .is_some_and(|o| o.age_s <= FRESH_S && o.ahead_m < STOP_M && o.drop_m > o.ahead_m);
        // A big one stops the beak before the trunk is that close: that is there too.
        if dist <= SNIFF_ARRIVE_M || stopped && dist < SNIFF_ARRIVE_M + STOP_M + 0.1 {
            self.cmd = [0.0; 3];
            self.sniffed.push((at, self.clock));
            self.enter(State::GroundPick);
            self.smelling = true;
            return;
        }
        if self.toward_edge(bearing) || self.t_state >= self.state_dur - dt {
            tracing::info!(
                dist_m = format_args!("{dist:.2}"),
                "did not get to smell it"
            );
            self.sniffed.push((at, self.clock));
            self.cmd = [0.0; 3];
            self.enter(State::LookAround);
            return;
        }
        if stopped && bearing.abs() <= 0.4 && self.sniff_wait_s < SNIFF_WAIT_S {
            // A hand, a foot, a stray return: mostly gone in a second or two.
            self.sniff_wait_s += dt;
            self.cmd = [0.0; 3];
            return;
        }
        if self.inspect && dist < INSPECT_M && bearing.abs() < 0.4 {
            tracing::info!("a closer look, with the light");
            self.inspect = false;
            self.cmd = [0.0; 3];
            self.enter(State::Inspect);
            return;
        }
        let pivoting = bearing.abs() > 0.4;
        let (vx, wz) = if pivoting {
            (
                self.creep(&world.obstacle, dt),
                0.7 * self.max_turn * bearing.signum(),
            )
        } else {
            (
                self.max_speed * (dist / 0.6).clamp(0.4, 0.8),
                (1.5 * bearing).clamp(-0.6, 0.6),
            )
        };
        // Nose down at it, which also keeps it and the floor in the sensor's view.
        self.head = [0.0, -0.25, (0.8 * bearing).clamp(-0.5, 0.5), 0.0];
        let (vx, wz, _) = self.apply_obstacle_gate(vx, wz, &world.obstacle);
        if self.state != State::Sniff {
            return;
        }
        let vx = self.walkable(vx, dt);
        self.cmd = [vx, 0.0, wz];
    }

    /// Remember where the camera points while the duck stands still and looks for objects.
    fn log_gaze(&mut self, looking: bool, head: [f64; 4]) {
        if !looking || self.cmd != [0.0; 3] {
            self.gazes.clear();
            return;
        }
        let yaw = self.last_pose[2] + head[2];
        self.gazes.push_back((self.clock, yaw, head[0] + head[1]));
        while self
            .gazes
            .get(1)
            .is_some_and(|(t, ..)| self.clock - t >= APPEAR_WATCH_S)
        {
            self.gazes.pop_front();
        }
    }

    /// Something is in its beak.
    pub fn carries(&self) -> bool {
        self.holding.is_some()
    }

    /// A fetch somebody else started is over. One that ended with something in the beak is
    /// carried on with: a quack would drop it.
    pub fn fetched_elsewhere(&mut self, held: bool) {
        self.fetch_next = self.fetch_next.max(self.clock + self.fetch_every());
        if held {
            self.start_carrying(false, false);
        }
    }

    /// `loved`: a gift it loves, which it always runs off with — keep-away is as delighted as a
    /// full beak can be.
    fn start_carrying(&mut self, gift: bool, loved: bool) {
        if !gift {
            self.fetch_misses = 0;
        }
        self.fetch_next = self.clock + self.fetch_every();
        let runs = gift
            && (loved
                || self
                    .rng
                    .chance((RUN_CHANCE * factor(self.persona.playful, 2.0)).min(0.8)));
        // Not run off with, half of them go to somebody, as what it fetched does.
        let gift = runs || gift && self.rng.chance(0.5);
        self.holding = Some(Holding {
            since: self.clock,
            from: [self.last_pose[0], self.last_pose[1]],
            carry_m: self.rng.range(CARRY_M.0, CARRY_M.1),
            goes: 0,
            empty_s: 0.0,
            gift,
            loved,
        });
        if runs {
            tracing::info!("took it — running off with it");
            self.enter(State::RunOff);
        } else {
            tracing::info!(keeps = gift, "got it");
            self.enter(State::Carry);
        }
    }

    /// The fetch ended with nothing: later, and not there.
    fn fetch_missed(&mut self) {
        self.fetch_misses += 1;
        self.fetch_next = self.clock + self.fetch_every();
        if let Some(at) = self.fetch_for.take() {
            self.fetch_avoid.push((at, self.clock));
        }
        tracing::info!(misses = self.fetch_misses, "did not get it");
    }

    /// Something held out to the beak, one tick: the mouth it wants while it is at it. Only
    /// standing about, or surveying, which a lost duck does for a long time.
    fn take_offer(&mut self, dt: f64, world: &World, sound: &mut Option<Sound>) -> Option<f64> {
        let o = world.offer;
        let shut = !self.offer.engaged()
            && !self.beak_shut()
            && o.jaw_target_rad.is_some_and(|t| t <= JAW_SHUT_TARGET_RAD);
        self.jaw_shut_s = if shut { self.jaw_shut_s + dt } else { 0.0 };
        if let Some(angle) = o.jaw_rad.filter(|_| self.jaw_shut_s >= JAW_SETTLE_S) {
            if self.jaw_closed.is_none() {
                tracing::info!(
                    deg = format_args!("{:.1}", angle.to_degrees()),
                    "beak measured shut — taking what a hand holds out"
                );
            }
            let closed = self.jaw_closed.map_or(angle, |c| c + 0.05 * (angle - c));
            self.jaw_closed = Some(closed);
            self.offer.set_closed(closed);
        }
        let near = o
            .hand
            .filter(|h| h.range_m <= offer::Config::default().offer_m);
        let a_wall = !self.offer.engaged() && near.is_some_and(|h| self.wall_at_beak(h.range_m));
        if a_wall && self.clock - self.wall_said_at > 60.0 {
            self.wall_said_at = self.clock;
            tracing::info!("a wall in front of the beak, not an offer");
        }
        let accepting = self.jaw_closed.is_some()
            && !a_wall
            && self.clock - self.refused_at > REFUSED_S
            && !world.sitting
            && !self.beak_shut()
            && matches!(
                self.state,
                State::Chill | State::LookAround | State::Survey | State::Offered
            );
        let jaw = o.jaw_rad.map(|angle_rad| Jaw {
            angle_rad,
            current_ma: o.jaw_ma,
        });
        // A hand within the tracker's reach, while an offer could be taken: look at what it holds.
        self.eyeing = accepting && o.hand.is_some() && !self.offer.holding();
        if let Some(held) = world.held.filter(|_| self.eyeing) {
            self.held_seen = Some((held, self.clock));
        }
        if !self.eyeing && !self.offer.engaged() {
            self.held_seen = None;
        }
        let now = self.epoch + Duration::from_secs_f64(self.clock);
        let step = self.offer.step(now, o.hand, jaw, accepting);
        let taste = match step.event {
            Some(OfferEvent::Opened) => self.offered_taste(),
            _ => None,
        };
        let hates = taste.is_some_and(|t| t <= -1.0);
        let loves = taste.is_some_and(|t| t >= 1.0);
        // Its shape alone tilts the odds: none for one it likes, three times for one it does not.
        let refuse_chance = match taste {
            Some(t) if t > 0.0 => 0.0,
            Some(t) if t < 0.0 => (REFUSE_CHANCE * 3.0).min(0.6),
            _ => REFUSE_CHANCE,
        };
        match step.event {
            Some(OfferEvent::Opened)
                if hates
                    && (self.feel(Trigger::Disliked, Some(State::TurnInPlace)) || {
                        // Turned down all the same, without a word.
                        self.enter(State::TurnInPlace);
                        true
                    })
                    || !loves
                        && (self.clock - self.refused_at > REFUSE_EVERY_S
                            && self.rng.chance(refuse_chance))
                        && self.feel(Trigger::Refused, Some(State::TurnInPlace)) =>
            {
                tracing::info!(
                    colour = self.held_seen.and_then(|(h, _)| h.colour).map(Colour::name),
                    hates,
                    "not that one, thank you"
                );
                self.refused_at = self.clock;
                self.offer =
                    offer::Machine::new(offer::Config::default(), self.jaw_closed.unwrap_or(0.0));
                return None;
            }
            Some(OfferEvent::Opened) => {
                tracing::info!(
                    range_m = o.hand.map(|h| h.range_m),
                    colour = self.held_seen.and_then(|(h, _)| h.colour).map(Colour::name),
                    loves,
                    "something held out — beak open"
                );
                self.offered_loved = loves;
                self.enter(State::Offered);
                *sound = Some(if loves { Sound::Chirp } else { Sound::Inquire });
            }
            Some(OfferEvent::Grabbed) => {
                // From here it is carried like anything else. A fresh machine, so the hand that
                // gave it does not get it back.
                self.offer =
                    offer::Machine::new(offer::Config::default(), self.jaw_closed.unwrap_or(0.0));
                *sound = Some(Sound::Chirp);
                let loved = std::mem::take(&mut self.offered_loved);
                if loved {
                    tracing::info!("it loves that one");
                }
                self.start_carrying(true, loved);
                return Some(0.0);
            }
            Some(e) => tracing::info!(what = e.describe(), "offer"),
            None => {}
        }
        self.offer.engaged().then_some(step.mouth)
    }

    /// Whether the map has a wall this far in front of the beak.
    fn wall_at_beak(&self, range_m: f64) -> bool {
        let Some(grid) = self.grid.as_ref().filter(|_| self.in_map) else {
            return false;
        };
        let [x, y, yaw] = self.here();
        let (s, c) = (yaw + self.head_sent[2]).sin_cos();
        let d = SENSOR_AHEAD_M + range_m;
        grid.wall_near([x + d * c, y + d * s], OFFER_WALL_M)
    }

    /// One tick of running off with a gift: its back to the giver first, then straight ahead.
    fn run_off(&mut self, dt: f64, world: &World) {
        let [x, y, yaw] = self.last_pose;
        let off = wrap_angle(self.run_heading - yaw);
        let Some(since) = self.run_since else {
            if off.abs() < 0.4 || self.t_state - self.run_turn_at >= RUN_TURN_MAX_S {
                if off.abs() >= 0.4 {
                    self.run_heading = yaw;
                }
                if self.run_swerves == 0 {
                    self.ran_m = 0.0;
                }
                self.run_since = Some(self.t_state);
                self.run_from = [x, y];
            }
            let side = off.signum();
            self.cmd = [
                self.creep(&world.obstacle, dt),
                0.0,
                0.9 * self.max_turn * side,
            ];
            self.head = [0.0, 0.1, 0.6 * side, 0.15 * side];
            return;
        };
        let leg_m = (x - self.run_from[0]).hypot(y - self.run_from[1]);
        let ran_m = self.ran_m + leg_m;
        let ran_s = self.t_state - since;
        if ran_m >= self.run_m
            || self.t_state >= RUN_MAX_S
            || ran_s >= RUN_STALL_S && leg_m < RUN_STALL_M
            || self.toward_edge(off)
        {
            tracing::info!(
                ran_m = format_args!("{ran_m:.2}"),
                ran_s = format_args!("{ran_s:.1}"),
                "far enough with it"
            );
            self.cmd = [0.0; 3];
            self.enter_put_down(None);
            return;
        }
        // A wall: round it, and on.
        if let Some(o) = world.obstacle
            && o.age_s <= STALE_S
            && o.ahead_m < STOP_M
            && o.drop_m > o.ahead_m
            && self.run_swerves < RUN_SWERVES
        {
            self.run_swerves += 1;
            self.ran_m = ran_m;
            self.run_heading = yaw + o.away * RUN_SWERVE_RAD;
            self.run_since = None;
            self.run_turn_at = self.t_state;
            self.cmd = [0.0, 0.0, 0.9 * self.max_turn * o.away];
            return;
        }
        let wz = (1.2 * off).clamp(-0.6, 0.6);
        let (vx, wz, _) = self.apply_obstacle_gate(self.max_speed, wz, &world.obstacle);
        // An edge stopped it, or too many walls: it gets away from there, then puts it down.
        if self.state != State::RunOff {
            return;
        }
        self.head = [0.0, -0.05, (0.5 * wz).clamp(-0.35, 0.35), 0.0];
        self.cmd = [self.walkable(vx, dt), 0.0, wz];
    }

    /// What the beak carries, one tick: lost on the way, or far enough with nobody around.
    fn hold(&mut self, dt: f64, world: &World) {
        let Some(h) = self.holding.as_mut() else {
            return;
        };
        let letting_go = self.state == State::PutDown;
        // What a hand gave may be thinner than anything a fetch picks up.
        let empty = match (h.gift, world.offer.jaw_rad, self.jaw_closed) {
            (true, Some(jaw), Some(closed)) => {
                jaw <= closed + offer::Config::default().hold_margin_rad / 2.0
            }
            (true, ..) => false,
            _ => world.jaw_empty,
        };
        h.empty_s = if empty && !letting_go {
            h.empty_s + dt
        } else {
            0.0
        };
        let h = *h;
        let carried_s = self.clock - h.since;
        let [x, y, _] = self.last_pose;
        let carried_m = (x - h.from[0]).hypot(y - h.from[1]);
        if h.empty_s >= JAW_EMPTY_S {
            tracing::info!(
                carried_m = format_args!("{carried_m:.2}"),
                carried_s = format_args!("{carried_s:.0}"),
                "lost it on the way"
            );
            self.holding = None;
            if matches!(
                self.state,
                State::Carry | State::Approach | State::Wander | State::RunOff | State::BackOff
            ) {
                self.enter(State::LookAround);
            }
        } else if self.state == State::Wander && (carried_m >= h.carry_m || carried_s >= CARRY_S) {
            self.enter_put_down(None);
        }
    }

    /// Where a person or a duck is, seen in a look this very moment or near enough, and whether
    /// it is a duck. Both there, the person gets it.
    fn somebody_in_view(&self) -> Option<([f64; 2], bool)> {
        let now = |last: Option<([f64; 2], f64)>, seen: f64| {
            last.filter(|(_, at)| self.clock - at.min(seen) < CARRY_SEEN_S)
                .map(|(p, _)| p)
        };
        now(self.last_person, self.person_seen_at)
            .map(|p| (p, false))
            .or_else(|| now(self.last_duck, self.duck_seen_at).map(|p| (p, true)))
    }

    /// What to do next with something in the beak: to somebody in view, else off with it.
    fn carry_on(&mut self) {
        let Some(h) = self.holding else {
            return;
        };
        let carried_s = self.clock - h.since;
        let [x, y, yaw] = self.last_pose;
        let somebody = self.somebody_in_view();
        // Cut short on its way off, it has run far enough.
        if h.gift || carried_s >= CARRY_MAX_S {
            self.enter_put_down(None);
            return;
        }
        if let Some((p, duck)) = somebody {
            let (dx, dy) = (p[0] - x, p[1] - y);
            let arrive_m = if duck {
                VISIT_ARRIVE_M
            } else {
                APPROACH_ARRIVE_M
            };
            if dx.hypot(dy) <= arrive_m {
                self.give_duck = duck;
                self.enter_put_down(Some(p));
                return;
            }
            if h.goes < CARRY_GOES && !self.toward_edge(wrap_angle(dy.atan2(dx) - yaw)) {
                self.holding = Some(Holding {
                    goes: h.goes + 1,
                    ..h
                });
                tracing::info!(
                    dist_m = format_args!("{:.1}", dx.hypot(dy)),
                    "bringing it over"
                );
                self.enter(State::Approach);
                self.approach_what = if duck { "duck" } else { "person" };
                self.approach_to = Some((p, self.clock));
                return;
            }
            // Stopped on the way every time, or an edge in between: they can come and get it.
            self.give_duck = duck;
            self.enter_put_down(Some(p));
            return;
        }
        if carried_s >= CARRY_S {
            self.enter_put_down(None);
        } else if self.lost_mode() {
            self.enter(State::Carry);
        } else {
            self.enter(State::Wander);
        }
    }

    fn enter_put_down(&mut self, to: Option<[f64; 2]>) {
        self.give_to = to;
        self.give_smell = self.holding.is_some_and(|h| h.gift);
        // Gently, all the way down, for what it loves, for what it is about to smell, and often
        // for somebody's feet, where it should land where it is put; else a drop from standing.
        let loved = self.holding.is_some_and(|h| h.loved);
        let odds = if loved {
            GENTLE_LOVED
        } else if self.give_smell {
            GENTLE_SMELL
        } else if to.is_some() {
            GENTLE_GIVE
        } else {
            GENTLE_ELSE
        };
        self.drop_gently = self.rng.chance(odds);
        tracing::info!(
            to_somebody = to.is_some(),
            gently = self.drop_gently,
            loved,
            "putting it down"
        );
        self.enter(State::PutDown);
    }

    /// When the beak opens, on PutDown's clock.
    fn drop_at(&self) -> f64 {
        DROP_LOWER_S
            + if self.give_to.is_some() {
                GIVE_SHOW_S
            } else {
                0.0
            }
    }

    fn letting_go(&self) -> bool {
        if self.state != State::PutDown {
            return false;
        }
        if self.drop_gently {
            // Open at the floor, until the pick is over and the robot ours again.
            return self.drop_pick == 2
                && self.drop_busy_s >= GENTLE_OPEN_S
                && self.drop_back_t.is_none();
        }
        let t = self.t_state - self.drop_at();
        (0.0..DROP_OPEN_S).contains(&t)
    }

    /// The beak is not for talking: a quack, a yawn or a breath would drop what is in it, or
    /// spoil the fetch's check that something is.
    fn beak_shut(&self) -> bool {
        self.holding.is_some() || self.state == State::Fetch
    }

    /// The head joints that look up at the face of whoever is at `xy`, cocked to one side.
    fn look_up_at(&self, xy: [f64; 2], cock: f64) -> [f64; 4] {
        let z = if self.give_duck {
            DUCK_FACE_Z_M
        } else {
            self.face_z
        };
        let at = attention::in_trunk(xy, z, self.last_pose);
        let g = self.fk.look_at(at, 0.0).joints;
        [0.0, -g[1], g[2], cock]
    }

    /// One tick of putting it down. For somebody: up at their face and a quack with the beak shut
    /// on it — look what I have — then down at their feet, and up again, quacking.
    fn put_down(
        &mut self,
        can_pick: bool,
        head_alpha: &mut f64,
        sound: &mut Option<Sound>,
        ground_pick: &mut bool,
    ) {
        self.cmd = [0.0; 3];
        *head_alpha = 0.2;
        let t = self.t_state;
        let (open, to) = (self.drop_at(), self.give_to);
        let shut = open + DROP_OPEN_S;
        if t < open - DROP_LOWER_S {
            if let Some(xy) = to {
                self.head = self.look_up_at(xy, 0.2);
            }
            if t >= 0.7 && !std::mem::replace(&mut self.give_said, true) {
                *sound = Some(Sound::Chirp);
            }
            return;
        }
        if self.drop_gently {
            match self.drop_pick {
                0 if !can_pick => {
                    tracing::info!("no ground pick to put it down with: dropping it");
                    self.drop_gently = false;
                    self.t_state = open - DROP_LOWER_S;
                    return;
                }
                0 => {
                    // The walk's last step comes to rest first, as for a smell.
                    self.head = [0.0; 4];
                    if t >= (open - DROP_LOWER_S).max(PICK_STILL_S) {
                        tracing::info!("putting it down gently");
                        *ground_pick = true;
                        self.drop_pick = 1;
                        self.drop_pick_t = t;
                    }
                    return;
                }
                1 => {
                    // Asked, and the robot has not taken it up yet.
                    self.head = [0.0; 4];
                    if t - self.drop_pick_t > PICK_ACK_S {
                        tracing::info!("the ground pick did not run: dropping it");
                        self.drop_gently = false;
                        // The drop's own timing from its start: lower, open, shut.
                        self.t_state = open - DROP_LOWER_S;
                    }
                    return;
                }
                _ => {
                    // The pick ran, and let go at the floor (in the busy branch).
                    let back = *self.drop_back_t.get_or_insert(t);
                    if self.holding.is_some() {
                        self.let_go_here();
                    }
                    if !std::mem::replace(&mut self.give_bwep, true) {
                        *sound = Some(Sound::Bwep);
                    }
                    // Nosed it on the way down: that was the smell.
                    if std::mem::take(&mut self.give_smell) && self.feel(Trigger::Smelled, None) {
                        return;
                    }
                    self.after_drop(t - back, false, head_alpha, sound);
                    return;
                }
            }
        }
        if t < shut {
            self.head = DROP_HEAD;
            if t >= open && self.holding.is_some() {
                self.let_go_here();
            }
            if t >= open + DROP_BWEP_S && !std::mem::replace(&mut self.give_bwep, true) {
                *sound = Some(Sound::Bwep);
            }
            return;
        }
        self.after_drop(t - shut, can_pick, head_alpha, sound);
    }

    /// What is in the beak is on the floor here now.
    fn let_go_here(&mut self) {
        if self.holding.take().is_some() {
            let [x, y, _] = self.last_pose;
            self.fetch_avoid.push(([x, y], self.clock));
            self.things.push(([x, y], self.clock));
        }
    }

    /// After the beak let go, `since` seconds ago: a look at it, or a proud look up at whoever
    /// it was for.
    fn after_drop(
        &mut self,
        since: f64,
        can_smell: bool,
        head_alpha: &mut f64,
        sound: &mut Option<Sound>,
    ) {
        *head_alpha = 0.2;
        let Some(xy) = self.give_to else {
            // A look at it, then on with life.
            self.head = [0.0, -0.4, 0.0, 0.25];
            if since >= DROP_LOOK_S {
                if std::mem::take(&mut self.give_smell) && can_smell {
                    self.enter(State::GroundPick);
                    self.smelling = true;
                } else {
                    self.enter(State::Chill);
                }
            }
            return;
        };
        self.head = self.look_up_at(xy, -0.25);
        if since >= 0.8 && !std::mem::replace(&mut self.give_quacked, true) {
            self.start_quack_burst();
            self.quacks_left = 1;
            *sound = Some(Sound::Chirp);
        }
        if since >= GIVE_PROUD_S {
            self.company = (self.company + 0.3).min(1.0);
            if !self.feel(Trigger::Gave, None) {
                self.enter(State::Chill);
            }
        }
    }

    /// Laser tracking is on whenever the duck could chase: not too tired, not being petted (a dot
    /// would walk it out from under the hand), and not playing with the ball, which `robotd` would
    /// not run beside it anyway. On through a nap, so a dot can wake it — unless the nap is the
    /// rest after a chase, which `laser_tired` already keeps the laser off for. Off through a
    /// brace, which ends a chase as it ends a ball game: left on, `robotd` would keep following
    /// the dot on the brace's zero twist and centred head, and the turning that drifted the duck
    /// backwards would carry on into the wall. Off next to an edge that stopped the duck: a chase
    /// walks past the gate.
    fn wants_laser(&self) -> bool {
        self.wants_laser_standing()
            && !matches!(
                self.state,
                State::Petted
                    | State::Shot
                    | State::BallPlay
                    | State::GroundPick
                    | State::Brace
                    | State::Fetch
                    | State::PutDown
                    | State::Offered
            )
            // A chase with something in the beak would be a walk nobody asked for.
            && self.holding.is_none()
    }

    /// Whether a duck now standing up would chase: `wants_laser` without the state it is leaving.
    fn wants_laser_standing(&self) -> bool {
        !self.laser_tired
            && self.clock >= self.laser_edge_until
            && !self.laser_near_edge
            && self.edges_near().is_empty()
    }

    /// What to look at this tick, and what seeing it does: a hello for somebody new, the body
    /// turned toward a person far off the nose.
    fn attend(&mut self, dt: f64, unix: u64, sound: &mut Option<Sound>) {
        self.hand_focus = self.hands.step(dt, self.clock, self.last_pose);
        if self.hand_focus.as_ref().is_some_and(|h| h.calling) {
            self.called_by_hands(sound);
        }
        self.mind_the_ring(unix);
        self.mind_the_gun();
        self.focus = self.attention.step(dt, self.clock, self.last_pose);
        let Some(f) = self.focus.clone() else {
            self.looked_at = None;
            self.duck_watch = None;
            return;
        };
        if f.label == "person" {
            self.last_person = Some((f.xy, self.clock));
            // Only from a look that had the whole of them: cut by the picture, they read short.
            if let Some(top) = f.top {
                self.face_z = (top - FACE_BELOW_TOP_M).clamp(FACE_Z_RANGE_M.0, FACE_Z_RANGE_M.1);
            }
        }
        if f.label == "duck" {
            self.last_duck = Some((f.xy, self.clock));
        }
        if somebody(&f) && f.moving {
            self.moved = Some((f.id, self.clock));
        }
        if !somebody(&f) {
            self.looked_at = None;
        } else if self.looked_at.is_none_or(|(id, _)| id != f.id) {
            self.looked_at = Some((f.id, self.clock));
        }
        self.greet_seen_duck(&f, sound);
        self.maybe_approach(&f);
        // Somebody new, or walking past: a walk stops to watch them.
        if somebody(&f)
            && (f.new || f.moving)
            && self.state == State::Wander
            && self.clock >= self.watch_after
        {
            tracing::info!(what = %f.label, moving = f.moving, "stopping to watch");
            self.watch_after = self.clock + WATCH_COOL_S;
            self.enter(State::LookAround);
            if f.label == "duck" {
                self.want_photo("another duck");
            }
        }
        if f.new {
            tracing::info!(
                what = %f.label,
                dist_m = format_args!("{:.1}", f.dist_m),
                bearing = format_args!("{:.2}", f.bearing),
                "attention: looking at something new"
            );
            let free = matches!(
                self.state,
                State::Chill | State::LookAround | State::Wander | State::TurnInPlace
            );
            if f.label == "duck" && free {
                self.want_photo("another duck");
            }
            if f.label == "person" && free && std::mem::take(&mut self.hello_due) {
                tracing::info!("hello");
                self.want_photo("somebody it had not seen in a while");
                if !self.feel(Trigger::Hello, None) {
                    self.quack_t = 0.0;
                    self.quacks_left = 0;
                    *sound = Some(Sound::Chirp);
                }
            }
        }
        if somebody(&f)
            && f.bearing.abs() > FACE_RAD
            && self.face.is_none()
            && matches!(self.state, State::Chill | State::LookAround)
        {
            self.face = Some((self.last_pose[2] + f.bearing, self.clock + FACE_S));
        }
    }

    /// Somebody looked at for a moment is walked over to: a person while the duck wants company,
    /// another duck out of curiosity.
    fn maybe_approach(&mut self, f: &Focus) {
        let duck = f.label == "duck";
        // With something in the beak, `carry_on` says where to.
        if self.holding.is_some() {
            return;
        }
        // Somebody on the move is followed, however content the duck is. Only from standing: its
        // own walking makes a still thing look as if it moved.
        let follow = somebody(f)
            && matches!(self.state, State::Chill | State::LookAround)
            && self.clock >= self.follow_after
            && self
                .moved
                .is_some_and(|(id, at)| id == f.id && self.clock - at < FOLLOW_MOVING_S);
        let called = !duck && self.called();
        let wanted = follow
            || called
            || self.clock >= self.approach_after
                && if duck {
                    f.hits >= VISIT_HITS
                } else {
                    f.label == "person"
                        && self.company
                            < (APPROACH_SEEK * factor(self.persona.sociable, 1.3)).min(0.95)
                };
        let seen_at = if duck {
            self.duck_seen_at
        } else {
            self.person_seen_at
        };
        let min_m = if duck { VISIT_MIN_M } else { APPROACH_MIN_M };
        let free = matches!(
            self.state,
            State::Chill | State::LookAround | State::Wander | State::TurnInPlace
        ) || called && self.state == State::Survey;
        let looked = called
            || self
                .looked_at
                .is_some_and(|(id, since)| id == f.id && self.clock - since >= APPROACH_LOOK_S);
        if !wanted
            || !free
            || !looked
            || self.energy < APPROACH_MIN_E && !called
            || self.clock - seen_at > APPROACH_FRESH_S
            || !(min_m..=APPROACH_MAX_M).contains(&f.dist_m)
            || self.toward_edge(f.bearing)
        {
            return;
        }
        if called {
            self.called_until = f64::NEG_INFINITY;
            self.called_after = self.clock + CALLED_AGAIN_S;
        }
        tracing::info!(
            dist_m = format_args!("{:.1}", f.dist_m),
            bearing = format_args!("{:.2}", f.bearing),
            company = format_args!("{:.2}", self.company),
            "{}",
            if follow {
                "following them"
            } else if duck {
                "going over to see the duck"
            } else {
                "going over to say hello"
            }
        );
        self.enter(State::Approach);
        self.approach_what = if duck { "duck" } else { "person" };
        self.approach_to = Some((f.xy, self.clock));
    }

    /// The company drive, one tick: filled while somebody is around, emptied by time alone; a
    /// lonely duck calls out now and then.
    fn keep_company(&mut self, dt: f64, world: &World, sound: &mut Option<Sound>) {
        // Somebody around, looked at or not: attention looks away on purpose, company does not.
        let with = self.clock - self.person_near_at < COMPANY_SEEN_S;
        let alone = self.clock - self.person_seen_at >= COMPANY_SEEN_S;
        self.company = if with {
            self.company + dt / COMPANY_FILL_S
        } else if alone {
            self.company - dt / COMPANY_FADE_S * factor(self.persona.sociable, 2.0)
        } else {
            self.company
        }
        .clamp(0.0, 1.0);
        let can_call = self.company < self.lonely()
            && self.clock - self.person_seen_at > CALL_QUIET_S
            && !world.sitting
            && matches!(self.state, State::Chill | State::LookAround | State::Wander);
        if !can_call {
            return;
        }
        self.call_in -= dt;
        if self.call_in <= 0.0 {
            self.call_in = self.rng.range(CALL_GAP_S.0, CALL_GAP_S.1) * (0.6 + self.company)
                / factor(self.persona.sociable, 2.0);
            self.calls += 1;
            tracing::info!(
                company = format_args!("{:.2}", self.company),
                "lonely — calling out"
            );
            // Head up and a burst of two or three: a call, not a mutter.
            self.start_quack_burst();
            self.quacks_left = self.quacks_left.max(2);
            self.perk_until = self.clock + 1.5;
            *sound = Some(Sound::Chirp);
        }
    }

    /// One tick of walking over to somebody: toward where they were last seen, head low so the
    /// ToF keeps watching the floor, and done at their feet.
    fn approach(&mut self, dt: f64, world: &World, sound: &mut Option<Sound>) {
        let what = self.approach_what;
        if what == "hands" {
            self.go_to_hands(dt, world, sound);
            return;
        }
        let duck = what == "duck";
        let arrive_m = if duck {
            VISIT_ARRIVE_M
        } else {
            APPROACH_ARRIVE_M
        };
        if let Some(f) = self.focus.as_ref().filter(|f| f.label == what) {
            self.approach_to = Some((f.xy, self.clock));
        }
        let Some((xy, _)) = self.approach_to else {
            self.enter(State::LookAround);
            return;
        };
        let [x, y, yaw] = self.last_pose;
        let (dx, dy) = (xy[0] - x, xy[1] - y);
        let dist = dx.hypot(dy);
        let bearing = wrap_angle(dy.atan2(dx) - yaw);
        if dist < self.approach_best.0 - GOAL_PROGRESS_M {
            self.approach_best = (dist, self.t_state);
        }
        let near = dist < APPROACH_LEGS_M && bearing.abs() < 0.5;
        let legs = near
            && world
                .obstacle
                .is_some_and(|o| o.age_s <= FRESH_S && o.ahead_m < REACT_M && o.drop_m > o.ahead_m);
        // At somebody's feet the camera frames only legs and the detector stops seeing a person:
        // out of sight that close is arrived, not gone.
        let seen_at = if duck {
            self.duck_seen_at
        } else {
            self.person_seen_at
        };
        // Looking for a way round is looking away from them.
        let lost = self.clock - seen_at.max(self.round_at) > APPROACH_LOST_S;
        // The last time a person was in a look: attention remembers a track well past that, and
        // walking to a memory for eight seconds is chasing nobody.
        let gave_up = if lost {
            Some("lost sight of them")
        } else if self.toward_edge(bearing) {
            Some("they are past an edge")
        } else if self.t_state - self.approach_best.1 > GOAL_PATIENCE_S {
            Some("no closer")
        } else if self.t_state >= self.state_dur - dt {
            Some("took too long")
        } else {
            None
        };
        self.approach_after = self.clock
            + if duck {
                VISIT_COOL_S / factor(self.persona.curious, 2.0)
            } else {
                APPROACH_COOL_S / factor(self.persona.sociable, 2.0)
            };
        self.follow_after = self.clock + FOLLOW_COOL_S;
        if dist <= arrive_m || legs || (lost && near) {
            tracing::info!(
                dist_m = format_args!("{dist:.2}"),
                legs,
                lost,
                "{}",
                if duck {
                    "here — saying hello to the duck"
                } else {
                    "here — looking up at them"
                }
            );
            self.cmd = [0.0; 3];
            if self.holding.is_some() {
                self.give_duck = duck;
                self.enter_put_down(Some(xy));
                return;
            }
            if duck {
                self.company = (self.company + 0.1).min(1.0);
                self.start_quack_burst();
                *sound = Some(Sound::Chirp);
            } else {
                self.company = (self.company + 0.3).min(1.0);
                *sound = Some(Sound::Coo);
            }
            self.enter(State::Chill);
            return;
        }
        if gave_up.is_none_or(|why| why == "no closer") && self.go_round(dt, world, bearing) {
            if self.round.is_some() {
                self.approach_best.1 = self.t_state;
            }
            return;
        }
        if let Some(why) = gave_up {
            tracing::info!(
                why,
                dist_m = format_args!("{dist:.2}"),
                "giving up going over"
            );
            self.cmd = [0.0; 3];
            self.enter(State::LookAround);
            return;
        }
        let pivoting = bearing.abs() > 0.7;
        let wz = if pivoting {
            0.9 * self.max_turn * bearing.signum()
        } else {
            (1.2 * bearing).clamp(-0.6, 0.6)
        };
        // Keen but not a charge, and slowing into the last half metre.
        let slow = ((dist - arrive_m) / 0.5).clamp(0.3, 1.0);
        let base_vx = if pivoting {
            self.creep(&world.obstacle, dt)
        } else {
            0.8 * self.max_speed * slow
        };
        // Eyes on them, but low: the head carries the ToF, which must see the floor ahead.
        self.head = [0.0, -0.1, (0.8 * bearing).clamp(-0.6, 0.6), 0.0];
        let (vx, wz, _) = self.apply_obstacle_gate(base_vx, wz, &world.obstacle);
        if self.state != State::Approach {
            // The gate stopped the walk and turned away.
            return;
        }
        let vx = self.walkable(vx, dt);
        self.cmd = [vx, 0.0, wz];
    }

    /// A trigger: by its odds it stirs an emotion, played standing, with `next` after it. False when
    /// nothing comes of it, and whatever the duck does without feelings goes on.
    fn feel(&mut self, what: Trigger, next: Option<State>) -> bool {
        let Some((_, odds, again_s, stirs)) = FEELINGS.iter().find(|f| f.0 == what) else {
            return false;
        };
        let answers = matches!(what, Trigger::Pushed | Trigger::Refused);
        let lately = self
            .felt
            .iter()
            .any(|(t, at)| *t == what && self.clock - at < *again_s);
        // An emotion has the beak: not with something in it.
        if !self.feels
            || self.seated
            || self.holding.is_some()
            || lately
            || !answers
                && self.clock - self.felt_at < FEEL_GAP_S / factor(self.persona.expressive, 1.5)
            || !self
                .rng
                .chance((odds * factor(self.persona.expressive, 1.6)).min(1.0))
        {
            return false;
        }
        // A sweet duck leans to the warm ones, a grumpy one to the cross ones.
        let weight = |name: &str, w: f64| {
            w * match name {
                "excited" | "laugh" | "yes" | "yes_fast" | "mmh" => factor(self.persona.sweet, 2.5),
                "angry" | "defiant" | "mock" | "impatient" | "no" => {
                    factor(1.0 - self.persona.sweet, 2.5)
                }
                _ => 1.0,
            }
        };
        let total: f64 = stirs.iter().map(|(n, w)| weight(n, *w)).sum();
        let mut x = self.rng.unit() * total;
        let mut name = stirs[0].0;
        for (n, w) in *stirs {
            name = n;
            let w = weight(n, *w);
            if x < w {
                break;
            }
            x -= w;
        }
        let secs = EMOTION_S
            .iter()
            .find(|(n, _)| *n == name)
            .map_or(2.5, |(_, s)| *s);
        tracing::info!(trigger = ?what, emotion = name, "feeling");
        self.felt.retain(|(t, _)| *t != what);
        self.felt.push((what, self.clock));
        self.felt_at = self.clock;
        self.enter(State::Emote);
        self.state_dur = secs + 0.4;
        self.emote = Some((name, secs));
        self.emote_next = next;
        // One sound at a time, and the emotion has its own.
        self.next_quack_in = self.next_quack_in.max(secs + 2.0);
        self.quacks_left = 0;
        self.reply_in = -1.0;
        true
    }

    /// Standing about with nothing of its own going on.
    fn idle(&self) -> bool {
        matches!(
            self.state,
            State::Chill | State::LookAround | State::Survey | State::TurnInPlace
        )
    }

    /// Pushed while standing still: told from a lift a moment later, and answered.
    fn mind_pushes(&mut self, dt: f64, world: &World) {
        let still = matches!(self.state, State::Chill | State::LookAround | State::Survey)
            && self.cmd == [0.0; 3]
            && !world.petting
            && !world.sitting;
        self.still_s = if still { self.still_s + dt } else { 0.0 };
        let rate = world.gyro.iter().map(|v| v * v).sum::<f64>().sqrt();
        if world.petting {
            self.pushed = None;
        } else if self.pushed.is_none() && self.still_s > PUSH_STILL_S && rate > PUSH_RAD_S {
            // Pushed at the body, it tips away from the push.
            let [wx, wy, _] = world.gyro;
            self.pushed_side = wx.atan2(-wy);
            tracing::info!(
                rad_s = format_args!("{rate:.1}"),
                from = format_args!("{:.1}", self.pushed_side),
                "pushed?"
            );
            self.pushed = Some(self.clock);
        }
        if let Some(at) = self.pushed
            && self.clock - at >= PUSH_WAIT_S
        {
            self.pushed = None;
            if self.state == State::Emote {
                return;
            }
            let again = self.clock - self.pushed_before < PUSH_AGAIN_S;
            self.pushed_before = self.clock;
            self.contact_at = self.clock;
            self.pushed_next = again.then_some(State::Wander);
            if self.pushed_side.abs() > PUSH_BEHIND_RAD
                && self.holding.is_none()
                && self.rng.chance(LOOK_BACK_CHANCE)
            {
                tracing::info!("who was that? looking back");
                self.enter(State::LookBack);
            } else {
                self.feel(Trigger::Pushed, self.pushed_next);
            }
        }
    }

    /// Whoever was here has gone, or is here and does nothing with it.
    fn mind_company(&mut self, dt: f64, world: &World) {
        if world.petting || world.offer.hand.is_some() || self.holding.is_some() {
            self.contact_at = self.clock;
        }
        let unseen_s = self.clock - self.person_seen_at;
        if self.clock - self.person_near_at < COMPANY_SEEN_S {
            if self.visit_s == 0.0 {
                self.contact_at = self.clock;
            }
            self.visit_s += dt;
        }
        if unseen_s > LEFT_S && self.visit_s > 0.0 {
            let visit = self.visit_s > VISIT_S;
            self.visit_s = 0.0;
            if visit && unseen_s < 2.0 * LEFT_S && self.idle() {
                self.feel(Trigger::Left, None);
            }
        } else if self.visit_s > IGNORED_S
            && self.clock - self.contact_at > IGNORED_S
            && self.idle()
            && self.focus.as_ref().is_some_and(|f| f.label == "person")
        {
            self.contact_at = self.clock;
            self.feel(Trigger::Ignored, None);
        }
    }

    /// Spoken to after a quiet moment, by somebody who is not close already: it goes to them, and
    /// looks for them first when it does not see them. True when it is a call.
    fn hear_a_call(&mut self) -> bool {
        let quiet = self.quiet_s >= CALL_QUIET_BEFORE_S;
        let there = self.clock - self.person_near_at < COMPANY_SEEN_S
            && self
                .focus
                .as_ref()
                .is_some_and(|f| f.label == "person" && f.dist_m < APPROACH_MIN_M);
        let free = matches!(
            self.state,
            State::Chill
                | State::LookAround
                | State::Wander
                | State::TurnInPlace
                | State::Survey
                | State::Stretch
                | State::Ruffle
                | State::Dance
        );
        if !quiet || there || !free || self.seated || self.holding.is_some() {
            return false;
        }
        if self.clock < self.called_after {
            return false;
        }
        self.called_until = self.clock + CALLED_S;
        self.called_looks = CALLED_LOOKS;
        let seen = self.clock - self.person_seen_at < APPROACH_FRESH_S;
        tracing::info!(seen, "called — going to whoever it is");
        if seen {
            self.enter(State::LookAround);
        } else if self
            .last_person
            .is_none_or(|(_, at)| self.clock - at > PERSON_MEMORY_S)
        {
            self.look_for_caller();
        } else {
            // Where they last were; `turn_to_voice` turns it there.
            self.enter(State::LookAround);
            self.state_dur = CALLED_SURVEY_S;
        }
        true
    }

    /// Open hands held out to it: come here. It goes to the hands, whoever they belong to, seen or
    /// not.
    fn called_by_hands(&mut self, sound: &mut Option<Sound>) {
        let Some(xy) = self
            .hand_focus
            .as_ref()
            .and_then(|h| self.hands.held_out(h.xy, self.clock))
        else {
            return;
        };
        let [x, y, yaw] = self.last_pose;
        let (dx, dy) = (xy[0] - x, xy[1] - y);
        let gap = dx.hypot(dy) - crate::obstacle::BEAK_M;
        let why_not = if self.seated {
            Some("seated")
        } else if self.holding.is_some() {
            Some("its beak is full")
        } else if gap <= HANDS_SHORT_M + 0.1 {
            Some("already there")
        } else if self.toward_edge(wrap_angle(dy.atan2(dx) - yaw)) {
            Some("they are past an edge")
        } else if !matches!(
            self.state,
            State::Chill
                | State::LookAround
                | State::Wander
                | State::TurnInPlace
                | State::Survey
                | State::Approach
        ) {
            Some("busy")
        } else {
            None
        };
        if let Some(why) = why_not {
            tracing::info!(why, state = ?self.state, "open hands, but it is not going over");
            return;
        }
        tracing::info!(gap_m = format_args!("{gap:.2}"), "open hands — going over");
        // Somebody is calling it: it has been answered, by voice or not.
        self.called_until = f64::NEG_INFINITY;
        self.called_after = self.clock + CALLED_AGAIN_S;
        self.enter(State::Approach);
        self.approach_what = "hands";
        self.approach_to = Some((xy, self.clock));
        *sound = Some(Sound::Chirp);
    }

    /// One tick of walking up to the hands held out to it, to just short of them.
    fn go_to_hands(&mut self, dt: f64, world: &World, sound: &mut Option<Sound>) {
        let Some((was, _)) = self.approach_to else {
            self.enter(State::LookAround);
            return;
        };
        if let Some(xy) = self.hands.held_out(was, self.clock) {
            self.approach_to = Some((xy, self.clock));
        }
        let (xy, seen_at) = self.approach_to.unwrap_or((was, 0.0));
        let [x, y, yaw] = self.last_pose;
        let (dx, dy) = (xy[0] - x, xy[1] - y);
        let gap = dx.hypot(dy) - crate::obstacle::BEAK_M;
        let bearing = wrap_angle(dy.atan2(dx) - yaw);
        if gap < self.approach_best.0 - GOAL_PROGRESS_M {
            self.approach_best = (gap, self.t_state);
        }
        // What is ahead is the hands, or whoever is behind them, and no reason to slow or turn; an
        // edge always is.
        let obstacle = world.obstacle.map(|o| {
            let hands =
                o.drop_m > o.ahead_m && bearing.abs() < 0.6 && o.ahead_m > gap - HANDS_SLACK_M;
            (o, hands)
        });
        let touching = obstacle
            .is_some_and(|(o, hands)| hands && o.age_s <= FRESH_S && o.ahead_m < HANDS_SHORT_M);
        let lost = self.clock - seen_at.max(self.round_at) > APPROACH_LOST_S;
        self.approach_after = self.clock + APPROACH_COOL_S / factor(self.persona.sociable, 2.0);
        self.follow_after = self.clock + FOLLOW_COOL_S;
        if gap <= HANDS_SHORT_M || touching || lost && gap < HANDS_UNDER_M {
            tracing::info!(
                gap_m = format_args!("{gap:.2}"),
                touching,
                lost,
                "here — at the hands"
            );
            self.cmd = [0.0; 3];
            self.company = (self.company + 0.3).min(1.0);
            *sound = Some(Sound::Coo);
            self.enter(State::Chill);
            self.state_dur = self.state_dur.max(HANDS_STAY_S);
            return;
        }
        let gave_up = if lost {
            Some("the hands are gone")
        } else if self.toward_edge(bearing) {
            Some("they are past an edge")
        } else if self.t_state - self.approach_best.1 > GOAL_PATIENCE_S {
            Some("no closer")
        } else if self.t_state >= self.state_dur - dt {
            Some("took too long")
        } else {
            None
        };
        let ahead = obstacle.map(|(o, hands)| Obstacle {
            ahead_m: if hands { o.drop_m } else { o.ahead_m },
            ..o
        });
        let in_the_way = obstacle.is_some_and(|(_, hands)| !hands) || self.round.is_some();
        if in_the_way
            && gave_up.is_none_or(|why| why == "no closer")
            && self.go_round(dt, world, bearing)
        {
            if self.round.is_some() {
                self.approach_best.1 = self.t_state;
            }
            return;
        }
        if let Some(why) = gave_up {
            tracing::info!(
                why,
                gap_m = format_args!("{gap:.2}"),
                "giving up on the hands"
            );
            self.cmd = [0.0; 3];
            self.enter(State::LookAround);
            return;
        }
        let pivoting = bearing.abs() > 0.7;
        let (vx, wz) = if pivoting {
            (
                self.creep(&ahead, dt),
                0.9 * self.max_turn * bearing.signum(),
            )
        } else {
            let slow = ((gap - HANDS_SHORT_M) / 0.4).clamp(0.3, 1.0);
            (
                0.8 * self.max_speed * slow,
                (1.2 * bearing).clamp(-0.6, 0.6),
            )
        };
        // Eyes on them, but low: the head carries the ToF, which must see the floor ahead.
        self.head = [0.0, -0.1, (0.8 * bearing).clamp(-0.6, 0.6), 0.0];
        let (vx, wz, _) = self.apply_obstacle_gate(vx, wz, &ahead);
        if self.state != State::Approach {
            return;
        }
        let vx = self.walkable(vx, dt);
        self.cmd = [vx, 0.0, wz];
    }

    /// The circle game: somebody made a ring with their fingers, and it looked. Not from the middle
    /// of a job, nor seated or with the beak full; a ring it is too busy for is a joke that failed.
    /// The more it has played, the more often it sees it coming and looks away.
    fn mind_the_ring(&mut self, unix: u64) {
        let Some((xy, z)) = self.hands.fooled() else {
            return;
        };
        if !self.playful() || self.clock < self.fooled_after {
            tracing::info!(state = ?self.state, "a finger circle, but it is not falling for it");
            return;
        }
        let chance = self.circle.chance(self.persona.cunning);
        let wise = self.rng.chance(chance);
        self.circle.play(unix);
        self.circle_dirty = true;
        let [x, y, yaw] = self.last_pose;
        let bearing = wrap_angle((xy[1] - y).atan2(xy[0] - x) - yaw);
        self.ring = Ring {
            xy,
            z,
            away: -1f64.copysign(bearing),
            ..Ring::default()
        };
        let lessons = self.circle.lessons;
        let chance = format!("{chance:.2}");
        if wise {
            tracing::info!(lessons, chance, "a circle? what circle? — looking away");
            self.enter(State::Innocent);
            self.fooled_after = self.clock + INNOCENT_S + INNOCENT_LAUGH_S + INNOCENT_AGAIN_S;
        } else {
            tracing::info!(lessons, chance, "looked at the circle — fooled!");
            self.enter(State::Fooled);
            self.felt_at = self.clock;
        }
        // Somebody is playing with it, and the show has its own sounds.
        self.contact_at = self.clock;
        self.quacks_left = 0;
        self.reply_in = -1.0;
        self.called_until = f64::NEG_INFINITY;
    }

    /// Free to be played with by hand: not in the middle of a job, nor seated or with the beak full.
    fn playful(&self) -> bool {
        self.feels
            && !self.seated
            && self.holding.is_none()
            && matches!(
                self.state,
                State::Chill
                    | State::LookAround
                    | State::Wander
                    | State::TurnInPlace
                    | State::Survey
                    | State::Approach
            )
    }

    /// The finger gun: somebody aims one at it, and it freezes. What happens next is up to them.
    fn mind_the_gun(&mut self) {
        let Some((id, xy, z)) = self.hands.held_up() else {
            return;
        };
        if self.state == State::Shot {
            // The hand lost and found again, or the other one: the same hold-up.
            if self.shot.hit_at.is_none() {
                self.shot.id = id;
            }
            return;
        }
        if !self.playful() || self.clock < self.shot_after {
            tracing::info!(state = ?self.state, "a finger gun, but it is not playing");
            return;
        }
        tracing::info!("a finger gun! hands up");
        self.shot = Shot {
            id,
            xy,
            z,
            ..Shot::default()
        };
        self.enter(State::Shot);
        self.contact_at = self.clock;
        self.felt_at = self.clock;
        self.quacks_left = 0;
        self.reply_in = -1.0;
        self.called_until = f64::NEG_INFINITY;
    }

    /// Why it had better not go over backwards here, if so.
    fn no_room_to_fall(&self, world: &World) -> Option<&'static str> {
        let [x, y, _] = self.last_pose;
        if world.obstacle.is_none() {
            Some("it cannot see the floor")
        } else if self.clock - self.set_down_at < SET_DOWN_S {
            Some("it was just put down here")
        } else if !world.footing.edges.is_empty()
            || self.ledge.is_some_and(|(e, at)| {
                self.clock - at < LEDGE_S && (e[0] - x).hypot(e[1] - y) < LEDGE_M
            })
        {
            Some("the floor ends near here")
        } else if self.wall_behind(FALL_ROOM_M) {
            Some("a wall behind")
        } else {
            None
        }
    }

    /// Looking down the barrel, then shot: hit, staggering left and right, sinking, all right after
    /// all, one last look — and over backwards, where `robotd` has it ([`shot::dead`]). Where that
    /// is not safe it dies the way it does when fooled, sitting down. A gun put away again is a
    /// duck let off.
    fn shot(
        &mut self,
        world: &World,
        sound: &mut Option<Sound>,
        play_dead: &mut bool,
    ) -> Option<shot::Frame> {
        self.cmd = [0.0; 3];
        self.next_quack_in = self.next_quack_in.max(4.0);
        self.quacks_left = 0;
        self.reply_in = -1.0;
        let t = self.t_state;
        let at_gun = |s: &Shot, pose| {
            let g = self
                .fk
                .look_at(attention::in_trunk(s.xy, s.z, pose), 0.0)
                .joints;
            [0.0, -g[1], g[2], 0.0]
        };
        let Some(hit_at) = self.shot.hit_at else {
            let mut barrel = self.hands.barrel(self.shot.id, self.clock);
            if barrel == Barrel::Gone
                && let Some(id) = self.hands.another_gun(self.clock)
            {
                self.shot.id = id;
                barrel = self.hands.barrel(id, self.clock);
            }
            match barrel {
                Barrel::Aimed(xy, z) => {
                    (self.shot.xy, self.shot.z) = (xy, z);
                    if t >= shot::NERVE_S {
                        tracing::info!("nobody fired — its nerves did");
                        self.shot.hit_at = Some(t);
                    }
                }
                Barrel::Fired if t >= shot::FREEZE_S => {
                    tracing::info!("bang! shot");
                    self.shot.hit_at = Some(t);
                }
                Barrel::Fired => {}
                Barrel::Gone => {
                    tracing::info!("the gun is gone — phew");
                    *sound = Some(Sound::Coo);
                    self.shot_after = self.clock + SPARED_AGAIN_S;
                    self.enter(State::LookAround);
                    return None;
                }
            }
            return Some(shot::aimed(t, at_gun(&self.shot, self.last_pose)));
        };
        let into = t - hit_at;
        if into < shot::DYING_S {
            if let Some(&(at, what)) = shot::DYING_SOUNDS.get(self.shot.said)
                && into >= at
            {
                self.shot.said += 1;
                *sound = Some(what);
            }
            return Some(shot::dying(into, at_gun(&self.shot, self.last_pose)));
        }
        self.shot_after = self.clock + SHOT_AGAIN_S;
        let no_room = match self.shot.over_at {
            None => self.no_room_to_fall(world),
            // `busy` stops the clock the moment it goes over: this much later it never did.
            Some(at) if t - at > GO_OVER_S => Some("it would not go over"),
            Some(_) => return None,
        };
        if let Some(why) = no_room {
            tracing::info!(why, "dying sitting down instead");
            self.enter(State::Fooled);
            self.t_state = FOOLED_SHOCK_S;
            self.ring = Ring {
                honked: true,
                ..Ring::default()
            };
            return None;
        }
        tracing::info!("over backwards");
        self.shot.over_at = Some(t);
        self.head = [0.0; 4];
        *play_dead = true;
        None
    }

    /// Back on its feet from playing dead, and very pleased with itself.
    pub fn risen(&mut self) {
        let name = if self.persona.sweet >= 0.5 {
            "excited"
        } else {
            "laugh"
        };
        tracing::info!(name, "back from the dead");
        self.shot_after = self.clock + SHOT_AGAIN_S;
        self.play(name);
    }

    /// Play the emotion `name` as a state of its own, and nothing else meanwhile.
    fn play(&mut self, name: &'static str) {
        let secs = EMOTION_S
            .iter()
            .find(|(n, _)| *n == name)
            .map_or(2.5, |(_, s)| *s);
        self.enter(State::Emote);
        self.state_dur = secs + 0.4;
        self.emote = Some((name, secs));
        self.emote_next = None;
        self.felt_at = self.clock;
        self.next_quack_in = self.next_quack_in.max(secs + 2.0);
    }

    /// Fooled: a jump of the head with the beak wide open and one loud honk, then the tragedy
    /// (`devastated`, which sits it down), a sulk, and up again.
    fn fooled(&mut self, world: &World, sound: &mut Option<Sound>, sit_toggle: &mut bool) {
        self.cmd = [0.0; 3];
        self.next_quack_in = self.next_quack_in.max(4.0);
        self.quacks_left = 0;
        self.reply_in = -1.0;
        let t = self.t_state;
        if t < FOOLED_SHOCK_S {
            if !std::mem::replace(&mut self.ring.honked, true) {
                *sound = Some(Sound::Alarm);
            }
            // Staring at the ring, thrown back from it.
            let Ring { xy, z, .. } = self.ring;
            let g = self
                .fk
                .look_at(attention::in_trunk(xy, z, self.last_pose), 0.0)
                .joints;
            self.head = [0.0, -g[1] + 0.2, g[2], 0.0];
            return;
        }
        if !std::mem::replace(&mut self.ring.mourned, true) {
            self.emote = Some(("devastated", DEVASTATED_S));
            self.head = [0.0; 4];
            return;
        }
        let over = FOOLED_SHOCK_S + DEVASTATED_S;
        // Head hanging.
        self.head = [0.0, -0.45, 0.0, 0.0];
        if t < over + FOOLED_SULK_S && (world.sitting || t < over) {
            return;
        }
        if !world.sitting {
            self.fooled_after = self.clock + FOOLED_AGAIN_S;
            self.enter(State::LookAround);
        } else if self
            .ring
            .up_at
            .is_none_or(|at| self.clock - at > FOOLED_UP_AGAIN_S)
        {
            tracing::info!("over it — standing up");
            self.ring.up_at = Some(self.clock);
            *sit_toggle = true;
        }
    }

    /// It saw the ring coming, and hams it up: frozen at the sight of it, the head whipped round
    /// the other way with the body leaning after it, whistling at the ceiling, a sneaky peek back,
    /// away again with a squawk — and then it turns round and laughs at whoever tried.
    fn innocent(&mut self, body: &mut [f64; 3], alpha: &mut f64, sound: &mut Option<Sound>) {
        self.cmd = [0.0; 3];
        self.next_quack_in = self.next_quack_in.max(2.0);
        let t = self.t_state;
        let Ring { xy, z, away, .. } = self.ring;
        let g = self
            .fk
            .look_at(attention::in_trunk(xy, z, self.last_pose), 0.0)
            .joints;
        let at_ring = [0.0, -g[1], g[2], 0.0];
        // Eases the lean in and out: the feet stay where they are.
        let lean = ((t - INNOCENT_WHIP_S) / 0.4).clamp(0.0, 1.0)
            * ((INNOCENT_S - t) / 0.6).clamp(0.0, 1.0);
        let peeking = (INNOCENT_PEEK_S..INNOCENT_CAUGHT_S).contains(&t);
        if t < INNOCENT_WHIP_S {
            // Uh-oh.
            self.head = at_ring;
            self.head[1] += 0.15;
            *alpha = 0.5;
        } else if peeking {
            // Slowly back, not all the way to the ring, the head low and cocked.
            let u = (t - INNOCENT_PEEK_S) / (INNOCENT_CAUGHT_S - INNOCENT_PEEK_S);
            let from = away * INNOCENT_YAW;
            let to = 0.7 * at_ring[2] + 0.3 * away * 0.6;
            self.head = [0.0, -0.05, from + (to - from) * u, 0.3 * away];
            *alpha = 0.2;
        } else {
            // Nothing to see here: swaying to its own tune, eyes on the ceiling.
            let sway = (std::f64::consts::TAU * 0.8 * t).sin();
            self.head = [
                0.0,
                INNOCENT_UP + 0.10 * sway,
                away * (INNOCENT_YAW + 0.15 * sway),
                0.3 * sway,
            ];
            let whip = t < INNOCENT_WHIP_S + 0.5 || (0.0..0.5).contains(&(t - INNOCENT_CAUGHT_S));
            *alpha = if whip { 0.5 } else { 0.2 };
        }
        let swing = if peeking {
            0.0
        } else {
            0.05 * (std::f64::consts::TAU * 0.8 * t).sin()
        };
        *body = [0.0, -0.06 * lean, lean * (swing - 0.08 * away)];
        if let Some(&(at, what)) = INNOCENT_SOUNDS.get(self.ring.said)
            && t >= at
        {
            self.ring.said += 1;
            *sound = Some(what);
        }
        if t >= self.state_dur {
            // Got you.
            let name = if self.persona.sweet >= 0.5 {
                "laugh"
            } else {
                "mock"
            };
            self.play(name);
        }
    }

    /// What it learned of the circle game, for the file, when it has just played.
    pub fn circle_news(&mut self) -> Option<Circle> {
        std::mem::take(&mut self.circle_dirty).then(|| self.circle.clone())
    }

    pub fn restore_circle(&mut self, circle: Circle) {
        self.circle = circle;
    }

    /// The hand to look at instead of the person it belongs to: only standing about, where the
    /// head is free to follow it. Not a ring it has just been shown: it is pretending, or sulking.
    fn watched_hand(&self) -> Option<&HandFocus> {
        self.hand_focus.as_ref().filter(|h| {
            matches!(self.state, State::Chill | State::LookAround)
                && !(h.pose == Pose::Circle && self.clock < self.fooled_after)
                && !(matches!(h.pose, Pose::Gun | Pose::Bang) && self.clock < self.shot_after)
        })
    }

    /// Called, and not there yet.
    fn called(&self) -> bool {
        self.clock < self.called_until
    }

    /// The next look for whoever called: a sweep of the head, then a turn to the rest of the room.
    fn look_for_caller(&mut self) {
        if self.state == State::Survey {
            self.enter(State::TurnInPlace);
            self.turn_rate = self.max_turn * 0.9 * self.turn_rate.signum();
            self.state_dur = 2.0 / self.turn_rate.abs().max(0.3);
        } else {
            self.called_looks -= 1;
            self.enter(State::Survey);
            self.state_dur = CALLED_SURVEY_S;
        }
    }

    /// Where on somebody it looks next: their face, mostly; their feet; off, for a moment. And its
    /// head cocked, now and then.
    fn shift_gaze(&mut self) {
        let standing = matches!(self.state, State::Chill | State::LookAround);
        let person = self
            .focus
            .as_ref()
            .is_some_and(|f| f.label == "person" && !f.moving && f.unseen_s < WATCH_LOST_S);
        if !standing || !person || self.called() {
            self.look_spot = Spot::Face;
            self.look_cock = 0.0;
            self.look_until = self.clock + 1.5;
            return;
        }
        if self.clock < self.look_until {
            return;
        }
        let x = self.rng.unit();
        let (spot, secs) = if self.look_spot != Spot::Face || x < 0.35 {
            (Spot::Face, self.rng.range(2.0, 4.5))
        } else if x < 0.70 {
            (Spot::Feet, self.rng.range(0.8, 1.6))
        } else {
            (Spot::Away, self.rng.range(0.6, 1.4))
        };
        self.look_spot = spot;
        self.look_until = self.clock + secs;
        self.look_cock = if spot == Spot::Face && self.rng.chance(0.4) {
            self.rng.range(0.15, 0.35) * if self.rng.chance(0.5) { 1.0 } else { -1.0 }
        } else {
            0.0
        };
    }

    /// One tick of shining its light on what it came to smell, the head going round it a little.
    fn inspect(&mut self, head_alpha: &mut f64) {
        self.cmd = [0.0; 3];
        let Some(at) = self.sniff_at else {
            self.enter(State::LookAround);
            return;
        };
        let t = self.t_state;
        let g = self
            .fk
            .look_at(attention::in_trunk(at, -self.trunk_m, self.last_pose), 0.0)
            .joints;
        let round = std::f64::consts::TAU * 0.4 * t;
        let cock = if t > 0.5 * self.state_dur { 0.3 } else { -0.2 };
        self.head = [
            0.0,
            -g[1] + 0.05 * round.cos(),
            g[2] + 0.10 * round.sin(),
            cock,
        ];
        *head_alpha = 0.12;
        if t >= self.state_dur - 0.05 {
            self.sniff_wait_s = 0.0;
            self.enter(State::Sniff);
        }
    }

    /// How far into a breath: 0 at rest, 1 full. The body does the rest.
    fn breathe(&mut self, dt: f64) -> f64 {
        let rest = BREATH_REST_S.1 + (BREATH_REST_S.0 - BREATH_REST_S.1) * self.energy;
        self.breath += dt;
        if self.breath > BREATH_IN_S + BREATH_OUT_S + rest {
            self.breath = 0.0;
        }
        let ease = |x: f64| 0.5 - 0.5 * (std::f64::consts::PI * x.clamp(0.0, 1.0)).cos();
        if self.breath < BREATH_IN_S {
            ease(self.breath / BREATH_IN_S)
        } else {
            1.0 - ease((self.breath - BREATH_IN_S) / BREATH_OUT_S)
        }
    }

    /// A voice: turn toward the person last seen, if one was seen lately and is not already in
    /// front. A walk stops for it — being talked to beats wandering.
    fn turn_to_voice(&mut self) {
        let Some((xy, at)) = self.last_person else {
            return;
        };
        if self.clock - at > PERSON_MEMORY_S {
            return;
        }
        let [x, y, yaw] = self.last_pose;
        let bearing = wrap_angle((xy[1] - y).atan2(xy[0] - x) - yaw);
        if bearing.abs() < FACE_DONE_RAD {
            return;
        }
        if self.state == State::Wander {
            self.enter(State::LookAround);
        }
        if matches!(self.state, State::Chill | State::LookAround) {
            tracing::info!(
                bearing = format_args!("{bearing:.2}"),
                "a voice — turning to whoever spoke"
            );
            self.face = Some((yaw + bearing, self.clock + FACE_S));
        }
    }

    /// How high to look at it, trunk frame. A person, in the face: the middle of their box is their
    /// legs when that is all the picture holds, and looking there never shows the rest. Not on a
    /// walk, which needs the floor in view.
    fn watch_z(&self, f: &Focus) -> f64 {
        if f.label != "person" || self.state == State::Wander || f.unseen_s > WATCH_LOST_S {
            return f.z;
        }
        if self.look_spot == Spot::Feet {
            return 0.04 - self.trunk_m;
        }
        self.face_z
            .min(DUCK_FACE_Z_M + WATCH_UP_TAN * f.dist_m)
            .max(f.z)
    }

    /// The head, pulled toward the focus as much as the state allows: all of it while standing
    /// about, some of it on a walk (only ahead — the walk needs its eyes), a little in a dance,
    /// none where the head is a gesture or `robotd`'s.
    fn gaze(&self, head: [f64; 4], alpha: &mut f64) -> [f64; 4] {
        if let Some(p) = self.peering() {
            let g = self
                .fk
                .look_at(attention::in_trunk(p, -self.trunk_m, self.last_pose), 0.0)
                .joints;
            *alpha = alpha.max(0.1);
            return [0.0, -g[1], g[2], 0.0];
        }
        if matches!(self.round, Some(Round::Look(_))) {
            *alpha = alpha.max(0.12);
            return head;
        }
        // A hand reaching out is watched over the person it belongs to. Calmer than a glance at
        // motion: the aim already glides between hands, and the head eases on top of that.
        if let Some(h) = self.watched_hand() {
            let neck = head[0];
            let g = self
                .fk
                .look_at(attention::in_trunk(h.xy, h.z, self.last_pose), neck)
                .joints;
            *alpha = alpha.max(0.12);
            return [neck, -g[1], g[2], self.look_cock];
        }
        let Some(f) = &self.focus else {
            return head;
        };
        let w = match self.state {
            State::Chill | State::LookAround if self.look_spot == Spot::Away => 0.35,
            State::Chill | State::LookAround => 1.0,
            State::Wander if f.bearing.abs() < 0.8 => 0.6,
            State::TurnInPlace => 0.5,
            State::Dance => 0.4,
            _ => 0.0,
        } * (f.interest / 0.5).min(1.0);
        if w <= 0.0 {
            return head;
        }
        // The brain's pitch is "positive = up", the joints' is down.
        let neck = head[0];
        let g = self
            .fk
            .look_at(
                attention::in_trunk(f.xy, self.watch_z(f), self.last_pose),
                neck,
            )
            .joints;
        let look = [neck, -g[1], g[2], self.look_cock];
        // Something moved: the head snaps to it, as an animal's does. Everything else is a calm turn,
        // settling in about a fifth of a second — the place it turns to is updated a few times a
        // second, and a faster head shows every update as a twitch.
        // Somebody walking past is followed faster than somebody standing is looked at.
        *alpha = alpha.max(if f.label == attention::MOTION {
            0.35
        } else if f.moving {
            0.2
        } else {
            0.1
        });
        std::array::from_fn(|i| head[i] + w * (look[i] - head[i]))
    }

    /// The head target with its animation overlays: each quack throws the head up with the open
    /// mouth, and walking gets a duck-like rhythmic bob.
    fn head_out(&self, head: [f64; 4]) -> [f64; 4] {
        let mut h = head;
        h[1] += 0.35 * self.mouth_now();
        if matches!(self.state, State::Wander | State::Zoomies) && self.cmd[0] > 0.02 {
            h[1] += 0.12 * (std::f64::consts::TAU * 2.2 * self.t_state).sin();
        }
        h
    }

    fn cell_of(x: f64, y: f64) -> (i32, i32) {
        ((x / CELL_M).floor() as i32, (y / CELL_M).floor() as i32)
    }

    fn visit_at(&self, x: f64, y: f64) -> f32 {
        self.visits
            .get(&Self::cell_of(x, y))
            .copied()
            .unwrap_or(0.0)
    }

    /// A world heading biased toward the least-visited space: candidate headings within
    /// ±`spread` of the current yaw, scored by dwell time along a short ray (near cells weigh
    /// more), with jitter so ties break randomly. Fresh space scores zero and wins.
    fn pick_heading(&mut self, spread: f64) -> f64 {
        let [x, y, yaw] = self.here();
        let mut best = (f64::MAX, yaw);
        for k in 0..9 {
            let h = yaw + spread * (k as f64 - 4.0) / 4.0;
            let mut score = 0.0f64;
            for d in [0.7, 1.5, 2.5] {
                let w = self.visit_at(x + d * h.cos(), y + d * h.sin());
                score += w as f64 * (1.7 - 0.4 * d);
            }
            score += self.rng.range(0.0, 0.5);
            if score < best.0 {
                best = (score, h);
            }
        }
        best.1
    }

    /// A goal for the next wander bout, in the brain's frame: the candidate point (in
    /// `GOAL_DIRECTIONS` directions at `GOAL_DISTANCES`) whose straight path crosses the least
    /// visited ground, keeps clear of where obstacles stopped the duck, and is far rather than
    /// near — with a small cost for turning, and jitter so ties break randomly. With the map's
    /// grid, a path that passes a known wall is shut too, and a goal with unseen floor around it
    /// is worth more: the duck goes where there is something to discover.
    fn pick_goal(&mut self) -> [f64; 2] {
        let [x, y, yaw] = self.here();
        let grid = self.grid.clone().filter(|g| self.in_map && g.has_floor());
        let now = self.clock;
        self.blocked.retain(|(_, at)| now - at <= BLOCKED_S);
        let offset = self.rng.range(0.0, std::f64::consts::TAU);
        let mut best = (f64::MAX, [x + yaw.cos(), y + yaw.sin()]);
        for k in 0..GOAL_DIRECTIONS {
            let heading = offset + std::f64::consts::TAU * k as f64 / GOAL_DIRECTIONS as f64;
            let (s, c) = heading.sin_cos();
            // Next to an edge, or something just seen there.
            let off = wrap_angle(heading - yaw);
            let edge = self.toward_edge(off) || self.ways.at(off).is_some_and(|g| g < ROUND_OPEN_M);
            for d in GOAL_DISTANCES {
                // Dwell along the path, sampled every quarter metre: the duck walks the whole of
                // it, so the whole of it is what is new or not.
                let steps = (d / 0.25) as usize;
                let mut dwell = 0.0f64;
                let mut shut = edge;
                for i in 1..=steps {
                    let r = d * i as f64 / steps as f64;
                    let (px, py) = (x + r * c, y + r * s);
                    dwell += f64::from(self.visit_at(px, py));
                    shut |= self
                        .blocked
                        .iter()
                        .any(|(b, _)| (b[0] - px).hypot(b[1] - py) < BLOCKED_M);
                    shut |= grid
                        .as_ref()
                        .is_some_and(|g| g.wall_near([px, py], MAP_WALL_M));
                }
                let end = [x + d * c, y + d * s];
                let discover = grid
                    .as_ref()
                    .map_or(0.0, |g| g.unknown_near(end, DISCOVER_M));
                let turn = wrap_angle(heading - yaw).abs() / std::f64::consts::PI;
                let score = dwell / steps as f64 + if shut { 100.0 } else { 0.0 } - 0.5 * d
                    + 0.6 * turn
                    - DISCOVER_WEIGHT * discover
                    + self.rng.range(0.0, 0.5);
                if score < best.0 {
                    best = (score, [x + d * c, y + d * s]);
                }
            }
        }
        best.1
    }

    /// A forward command the gait will act on: zero, or at least `MIN_WALK_VX`, and full speed for
    /// the first `START_KICK_S` of a walk. Always zero toward an edge that stopped the duck.
    fn walkable(&mut self, vx: f64, dt: f64) -> f64 {
        let vx = if self.toward_edge(0.0) { 0.0 } else { vx };
        self.kicked(vx, dt)
    }

    /// [`Self::walkable`], whatever edges are remembered.
    fn kicked(&mut self, vx: f64, dt: f64) -> f64 {
        // `self.cmd` is still last tick's here. Whatever stopped the walk — a pivot, a gate, or a
        // whole other state — the next forward command is a start, and gets the kick.
        if vx <= 0.01 || self.cmd[0] <= 0.01 {
            self.walking_s = 0.0;
        }
        if vx <= 0.01 {
            return 0.0;
        }
        self.walking_s += dt;
        if self.walking_s < START_KICK_S {
            self.max_speed
        } else {
            vx.max(MIN_WALK_VX.min(self.max_speed))
        }
    }

    /// The freshness/steer/stop gate on a walking command, and what it did. On a hard stop it
    /// also switches to TurnInPlace, away from the obstacle, so callers use the returned command
    /// as is.
    fn apply_obstacle_gate(
        &mut self,
        mut vx: f64,
        wz: f64,
        obstacle: &Option<Obstacle>,
    ) -> (f64, f64, Gate) {
        match obstacle.filter(|o| o.age_s <= STALE_S) {
            None => {
                // The walking direction is unobserved (never seen, too old, or we turned since):
                // do not advance, but KEEP TURNING. Turning in place is collision-safe, and
                // zeroing the turn too froze the duck mid-pivot until the next forward frame.
                (0.0, wz, Gate::Unseen)
            }
            Some(o) => {
                let aging = o.age_s > FRESH_S;
                if aging {
                    vx *= 0.5;
                }
                let mut away = o.away;
                if o.ahead_m < STOP_M {
                    // `drop`: the nearest thing ahead is an edge, not a wall — what a long run
                    // counts (`scripts/autod-soak`).
                    tracing::info!(
                        ahead_m = o.ahead_m,
                        drop = o.drop_m <= o.ahead_m,
                        "obstacle ahead — turning away"
                    );
                    let side: f64 = self.edges_near().iter().map(|b| b.sin()).sum();
                    if side.abs() > 0.2 {
                        away = -side.signum();
                    }
                    if o.drop_m < STOP_M {
                        // Just past the beak, in odometry's frame: the map's corrections must not
                        // move an edge the duck is standing at.
                        let [x, y, yaw] = self.last_pose;
                        let reach = crate::obstacle::BEAK_M + o.drop_m;
                        let now = self.clock;
                        self.edges.retain(|(_, at)| now - at <= EDGE_S);
                        self.edges
                            .push(([x + reach * yaw.cos(), y + reach * yaw.sin()], now));
                    }
                    if self.state == State::Wander {
                        // Remember where the way was shut, so the next goal is not behind the same
                        // wall. Just past the beak, along the heading the duck was walking.
                        let [x, y, yaw] = self.here();
                        let reach = crate::obstacle::BEAK_M + o.ahead_m + 0.1;
                        self.blocked
                            .push(([x + reach * yaw.cos(), y + reach * yaw.sin()], self.clock));
                    }
                    if o.drop_m < STOP_M {
                        if !self.leave_edge() {
                            self.enter(State::LookAround);
                        }
                        return (0.0, 0.0, Gate::Stopped);
                    }
                    self.enter(State::TurnInPlace);
                    self.turn_rate = self.turn_rate.abs() * away;
                    // Three hard stops while the heat is up means boxed in: an annoyed quack
                    // burst and a decisive spin-out instead of more polite nudging.
                    self.stop_heat += 1.0;
                    if self.stop_heat >= 3.0 {
                        self.stop_heat = 0.0;
                        tracing::info!("boxed in — breaking out");
                        self.start_quack_burst();
                        self.burst_gap_in = 0.0;
                        self.quacks_left = self.quacks_left.max(2);
                        self.turn_rate = self.max_turn * away;
                        self.state_dur = self.state_dur.max(1.8);
                    }
                    (0.0, self.turn_rate, Gate::Stopped)
                } else if o.ahead_m < REACT_M {
                    let closeness = ((REACT_M - o.ahead_m) / (REACT_M - STOP_M)).clamp(0.0, 1.0);
                    (
                        vx * (1.0 - 0.8 * closeness),
                        // Turning on the spot hits nothing, and steering away could cancel it, down to
                        // a turn too small for the gait, which then stands there.
                        if vx > 0.0 {
                            wz + away * 0.6 * closeness
                        } else {
                            wz
                        },
                        Gate::Reacting,
                    )
                } else if aging {
                    (vx, wz, Gate::Aging)
                } else {
                    (vx, wz, Gate::Clear)
                }
            }
        }
    }

    /// Start a quack burst; the first quack is the caller's to emit. One quack 45% of the time,
    /// two 30%, three 18%, four 7%.
    fn start_quack_burst(&mut self) {
        let r = self.rng.unit();
        let count: u32 = if r < 0.45 {
            1
        } else if r < 0.75 {
            2
        } else if r < 0.93 {
            3
        } else {
            4
        };
        self.quack_t = 0.0;
        self.quacks_left = count - 1;
        self.burst_gap_in = self.rng.range(0.30, 0.45);
    }

    /// The quack's mouth: a half-sine over `QUACK_ANIM_S`.
    fn mouth_now(&self) -> f64 {
        if !self.beak_shut() && self.quack_t < QUACK_ANIM_S {
            (std::f64::consts::PI * self.quack_t / QUACK_ANIM_S).sin()
        } else {
            0.0
        }
    }

    fn enter(&mut self, next: State) {
        if self.state == State::Wander {
            self.bout.log(self.here());
        }
        if self.state == State::Fetch && next != State::Carry {
            self.fetch_missed();
        }
        if next != State::BackOff {
            self.stuck_turn = None;
        }
        self.state = next;
        if next != State::Sing {
            self.sing_on = false;
        }
        self.round = None;
        self.step = None;
        self.rounds_left = ROUNDS;
        self.t_state = 0.0;
        self.retarget_in = 0.0;
        if next != State::GroundPick {
            self.pick_pending = false;
            self.smelling = false;
        }
        self.state_dur = match next {
            State::Chill => self.rng.range(3.0, 7.0),
            State::LookAround => self.rng.range(3.5, 7.0),
            State::Wander => {
                // Start "glancing" with an expired timer, so the first tick flips to the
                // forward-looking pose at once.
                self.glancing = true;
                self.glance_in = 0.0;
                let goal = self.pick_goal();
                self.goal = Some(goal);
                self.bout = Bout::starting(self.here(), goal);
                // Ends on arrival, or when it stops getting closer (see `GOAL_PATIENCE_S`).
                BOUT_MAX_S
            }
            State::TurnInPlace => {
                // Near the policy's top yaw rate: snappy turns read better than slow ones.
                // Usually aimed at the least-visited direction; sometimes a spin on a whim.
                let rate = self.rng.range(0.8, 1.0) * self.max_turn;
                self.turn_rate = rate * if self.rng.chance(0.5) { 1.0 } else { -1.0 };
                let mut dur = self.rng.range(0.8, 2.0);
                if self.rng.chance(0.7) {
                    let target = self.pick_heading(std::f64::consts::PI);
                    let delta = wrap_angle(target - self.here()[2]);
                    if delta.abs() > 0.3 {
                        self.turn_rate = rate * delta.signum();
                        dur = (delta.abs() / rate.max(1e-3)).clamp(0.5, 2.2);
                    }
                }
                dur
            }
            State::Zoomies => {
                self.energy = (self.energy - 0.08).max(0.05);
                let dur = self.rng.range(2.5, 5.0);
                // The wheee ride is the zoomies' soundtrack, and a quack would cut it off (one
                // sound at a time), so quacks wait.
                self.next_quack_in = self.next_quack_in.max(dur + 1.0);
                dur
            }
            State::Stretch => self.rng.range(5.5, 6.5),
            State::Ruffle => self.rng.range(1.4, 2.0),
            State::Dance => {
                // It kicks off with an excited chirp.
                self.next_quack_in = self.next_quack_in.min(0.5);
                self.rng.range(5.0, 8.0)
            }
            State::Sneeze => {
                self.sneeze_fired = false;
                self.rng.range(2.6, 3.2)
            }
            // Petted exits when the hand leaves; the cap is a safety net for a stuck flag.
            State::Petted => 90.0,
            State::Nap => {
                self.nap_doze = self.rng.chance(0.55);
                self.nap_sit_sent = false;
                self.nap_stand_sent = false;
                self.nap_woken = false;
                self.droop = -0.3;
                let dur = if self.nap_doze {
                    self.rng.range(20.0, 40.0)
                } else {
                    self.rng.range(12.0, 25.0)
                } * factor(1.0 - self.persona.energetic, 1.5);
                // Dozing ducks do not quack; the relaxed flavour keeps them.
                if self.nap_doze {
                    self.next_quack_in = self.next_quack_in.max(dur + 2.0);
                }
                dur
            }
            State::BackOff => BACK_OFF_MAX_S,
            State::Emote => 3.0,
            State::Inspect => INSPECT_S,
            State::LookBack => LOOK_BACK_S,
            // Ends by standing up; the cap is for a robot that will not.
            State::Fooled => 60.0,
            State::Innocent => INNOCENT_S,
            // Ends by itself, whichever way it goes.
            State::Shot => 60.0,
            // Effectively "until the pick completes".
            State::GroundPick => 60.0,
            State::Sniff => SNIFF_WALK_S,
            State::Offered => {
                self.next_quack_in = self.next_quack_in.max(OFFERED_MAX_S);
                self.quacks_left = 0;
                self.reply_in = -1.0;
                OFFERED_MAX_S + 1.0
            }
            State::RunOff => {
                self.run_heading = self.last_pose[2] + std::f64::consts::PI + self.rng.sym(0.5);
                self.run_since = None;
                self.run_turn_at = 0.0;
                self.run_swerves = 0;
                self.run_m = self.rng.range(RUN_M.0, RUN_M.1);
                // The wheee is its soundtrack; a quack would cut it.
                self.next_quack_in = self.next_quack_in.max(RUN_TURN_MAX_S + RUN_MAX_S + 3.0);
                RUN_TURN_MAX_S + RUN_MAX_S
            }
            // Both end by themselves (see `step`); the cap is a safety net.
            State::Laser => {
                self.laser_seen_at = 0.0;
                600.0
            }
            State::Survey => self.rng.range(SURVEY_S.0, SURVEY_S.1),
            State::Brace => BRACE_S,
            State::Approach => {
                self.approach_best = (f64::MAX, 0.0);
                self.glancing = false;
                APPROACH_MAX_S
            }
            State::Fetch => {
                self.fetch_ran = false;
                // `robotd` ends it; the brain's clock barely runs meanwhile.
                600.0
            }
            State::Carry => CARRY_LOOK_S,
            State::Sing => SING_MAX_S + 30.0,
            State::PutDown => {
                self.give_said = false;
                self.give_bwep = false;
                self.give_quacked = false;
                self.drop_pick = 0;
                self.drop_busy_s = 0.0;
                self.drop_back_t = None;
                // Its own quacks only.
                self.next_quack_in = self.next_quack_in.max(10.0);
                self.quacks_left = 0;
                600.0
            }
            State::BallPlay => {
                self.ball_seen_at = None;
                self.ball_kicks_from = None;
                self.ball_kick_goal = self.rng.range(3.0, 9.0) as u32;
                self.ball_play_s = self.rng.range(60.0, 180.0)
                    * (1.0 - 0.7 * self.ball_boredom)
                    * factor(self.persona.playful, 1.5);
                self.ball_play_s + BALL_SEARCH_S + BALL_LOST_S
            }
        };
        tracing::info!(state = ?next, dur_s = self.state_dur, energy = self.energy, "→");
    }

    /// The next state, conditioned on where we are coming from. Wander chains into turns, more
    /// wandering or zoomies so exploration reads as purposeful; picks and stretches only start
    /// from standing, never mid-stride.
    /// A duck seen clearly — the same one in view for [`DUCK_SEEN_S`], found by most looks of it,
    /// and in the latest — is greeted as one heard arriving would be: by who is around on the
    /// radio, the nearest, since the camera cannot tell ducks apart. None on the air is a duck it
    /// does not know. The duck detector sees ducks that are not there a look or two at a time, which
    /// is what the window is for.
    fn greet_seen_duck(&mut self, f: &Focus, sound: &mut Option<Sound>) {
        if f.label != "duck" {
            self.duck_watch = None;
            return;
        }
        let (since, hits0) = match self.duck_watch {
            Some((id, since, hits0)) if id == f.id => (since, hits0),
            _ => {
                self.duck_watch = Some((f.id, self.clock, f.hits));
                return;
            }
        };
        let free = matches!(
            self.state,
            State::Chill | State::LookAround | State::Wander | State::TurnInPlace | State::Survey
        );
        if self.clock - since < DUCK_SEEN_S
            || f.hits.saturating_sub(hits0) < DUCK_SEEN_LOOKS
            || self.clock - self.duck_seen_at > DUCK_SEEN_FRESH_S
        {
            return;
        }
        self.duck_clear_at = self.clock;
        if self.clock < self.duck_greeted_after || !free {
            return;
        }
        self.duck_greeted_after = self.clock + DUCK_SEEN_AGAIN_S;
        let near = self.ducks.nearest();
        let trigger = match near {
            Some((_, known)) if known.friend() => Trigger::Friend,
            Some((_, known)) if known.met > 1 => Trigger::DuckKnown,
            _ => Trigger::DuckNew,
        };
        tracing::info!(
            duck = near
                .map(|(id, _)| format!("{id:04x}"))
                .unwrap_or_else(|| "none on the air".into()),
            ?trigger,
            "a duck seen clearly"
        );
        // Greeted by sight: no second hello when the radio's news comes round.
        if let Some((id, _)) = near {
            self.duck_news
                .retain(|(e, _)| !matches!(e, DuckEvent::Met { id: met, .. } if *met == id));
        }
        if !self.feel(trigger, None) {
            *sound = Some(Sound::Chirp);
        } else if trigger == Trigger::Friend {
            self.start_quack_burst();
        }
    }

    /// Now and then, with a duck close by, a song together. **Joining**: a duck close on the radio
    /// that would sing (`DuckAround::willing`) is joined, without needing to be seen. **Starting**:
    /// rarely — a duck seen clearly with the camera lately and one close on the radio, at most every
    /// [`SING_GAP_S`], on a roll once a minute. The duck that starts puts a willing beacon on the
    /// air, which is what the others join; `robotd`'s chorale does the rest.
    fn maybe_sing(&mut self, world: &World) {
        let free = !world.busy
            && !world.sitting
            && self.holding.is_none()
            && !self.night.dark
            && matches!(
                self.state,
                State::Chill
                    | State::LookAround
                    | State::Wander
                    | State::TurnInPlace
                    | State::Survey
            );
        if !free {
            return;
        }
        let near = |h: &ducks::Heard| h.rssi.is_some_and(|r| r >= SING_NEAR_DBM);
        if let Some(h) = world.ducks.iter().find(|h| h.willing && near(h)) {
            if self.clock >= self.sing_joined_after {
                tracing::info!(
                    duck = format_args!("{:04x}", h.id),
                    rssi = h.rssi,
                    "a duck close by wants to sing — joining"
                );
                self.start_singing(false);
            }
            return;
        }
        if self.clock < self.sing_after
            || self.clock - self.sing_rolled < SING_ROLL_S
            || self.clock - self.duck_clear_at > SING_SEEN_S
            || !world.ducks.iter().any(near)
        {
            return;
        }
        self.sing_rolled = self.clock;
        if !self
            .rng
            .chance((SING_CHANCE * factor(self.persona.sociable, 1.5)).min(0.9))
        {
            return;
        }
        tracing::info!("singing with the duck close by");
        self.start_singing(true);
    }

    fn start_singing(&mut self, own: bool) {
        self.enter(State::Sing);
        self.state_dur = SING_MAX_S + 30.0;
        self.sing = SingPhase {
            own,
            last_beats: f64::NEG_INFINITY,
            ..SingPhase::default()
        };
    }

    /// One tick of a song: sit, the chorale on until one piece is sung (or nobody sings), then up.
    fn singing(&mut self, dt: f64, world: &World, sit_toggle: &mut bool) {
        self.cmd = [0.0; 3];
        self.head = [0.0; 4];
        let t = self.t_state;
        let mut ph = self.sing;
        if !ph.sat {
            ph.sat = true;
            *sit_toggle = world.can_sit_stand;
        }
        if !ph.done {
            match world.chorale_beats {
                Some(b) if b >= 0.0 => {
                    if ph.heard && b + 1.0 < ph.last_beats {
                        tracing::info!("the song is over");
                        ph.done = true;
                    }
                    ph.heard = true;
                    ph.last_beats = ph.last_beats.max(b);
                    ph.quiet_s = 0.0;
                }
                _ if ph.heard => {
                    ph.quiet_s += dt;
                    // A piece's next count-in, or the others gone: either way, this one is over.
                    if ph.quiet_s > 2.0 || !world.chorale_on {
                        tracing::info!("the song is over");
                        ph.done = true;
                    }
                }
                _ if t > SING_WAIT_S => {
                    tracing::info!("nobody sang — standing up");
                    ph.done = true;
                }
                _ => {}
            }
            if t > SING_MAX_S {
                ph.done = true;
            }
        }
        self.sing_on = (world.sitting || t > SING_SIT_S || !world.can_sit_stand) && !ph.done;
        if ph.done {
            if world.sitting && !ph.stood {
                ph.stood = true;
                *sit_toggle = true;
            } else if !world.sitting {
                self.sing_joined_after = self.clock + SING_AGAIN_S;
                if ph.own || ph.heard {
                    self.sing_after = self
                        .sing_after
                        .max(self.clock + SING_GAP_S / factor(self.persona.sociable, 1.5));
                }
                self.sing = ph;
                if !(ph.heard && self.feel(Trigger::Sang, Some(State::LookAround))) {
                    self.enter(State::LookAround);
                }
                return;
            }
        }
        self.sing = ph;
    }

    /// A friend arrived and has not been greeted yet.
    fn friend_waiting(&self) -> bool {
        self.duck_news
            .iter()
            .any(|(e, _)| matches!(e, DuckEvent::Met { friend: true, .. }))
    }

    /// The ducks it has met, for the file: restored at start, saved now and then.
    pub fn known_ducks(&mut self) -> Option<std::collections::BTreeMap<u16, ducks::Known>> {
        self.ducks.take_dirty().then(|| self.ducks.known().clone())
    }

    pub fn restore_ducks(&mut self, known: std::collections::BTreeMap<u16, ducks::Known>) {
        self.ducks = Ducks::new(known);
    }

    /// Answer what happened with the other ducks, once free to: a stranger gets a curious look
    /// round, one met before a nod, a friend a delighted hello, a friend walking over some
    /// anticipation, and a friend leaving a sigh. News it was too busy for goes stale.
    fn answer_ducks(&mut self, world: &World, sound: &mut Option<Sound>) {
        let now = self.clock;
        // A duck arriving is worth waiting for the duck to be free — or awake; the rest is of the
        // moment.
        self.duck_news.retain(|(event, at)| {
            now - at
                < match event {
                    DuckEvent::Met { .. } => DUCK_MET_NEWS_S,
                    _ => DUCK_NEWS_S,
                }
        });
        let free = !world.busy
            && !world.sitting
            && matches!(
                self.state,
                State::Chill
                    | State::LookAround
                    | State::Wander
                    | State::TurnInPlace
                    | State::Survey
            );
        if !free || self.duck_news.is_empty() {
            return;
        }
        let (event, _) = self.duck_news.remove(0);
        let (trigger, greets) = match event {
            DuckEvent::Met { first: true, .. } => (Trigger::DuckNew, true),
            DuckEvent::Met { friend: true, .. } => (Trigger::Friend, true),
            DuckEvent::Met { .. } => (Trigger::DuckKnown, true),
            DuckEvent::Nearing { .. } => (Trigger::FriendNear, true),
            DuckEvent::Left { friend: false, .. } => return,
            DuckEvent::Left { .. } => (Trigger::FriendLeft, false),
        };
        // A greeting looks round for the duck it heard; it cannot tell from where.
        if !self.feel(trigger, greets.then_some(State::Survey)) && greets {
            *sound = Some(Sound::Chirp);
            self.enter(State::Survey);
            self.state_dur = DUCK_LOOK_S;
        }
        if matches!(trigger, Trigger::Friend) {
            self.start_quack_burst();
        }
    }

    /// Something caught its eye: a photo of it in a moment, once its head is on it — now and then,
    /// a curious duck more often, never in the dark.
    fn want_photo(&mut self, why: &'static str) {
        if self.photo_due.is_some() || self.clock < self.photo_next || self.night.dark {
            return;
        }
        if !self
            .rng
            .chance((PHOTO_CHANCE * factor(self.persona.curious, 1.5)).min(1.0))
        {
            return;
        }
        let at = self.clock + PHOTO_FRAME_S;
        self.photo_due = Some((why, at, at + PHOTO_WAIT_S));
    }

    /// The photo it meant to take, now that its head is on the thing and it is standing still; or
    /// none, when the moment passed.
    fn photo_now(&mut self, world: &World) -> Option<&'static str> {
        let (why, at, until) = self.photo_due?;
        if self.clock > until || self.night.dark {
            self.photo_due = None;
            return None;
        }
        let still = self.cmd.iter().all(|v| v.abs() < 0.02) && !world.busy && !world.sitting;
        if self.clock < at || !still {
            return None;
        }
        self.photo_due = None;
        self.photo_next = self.clock + PHOTO_GAP_S / factor(self.persona.curious, 2.0);
        tracing::info!(why, "a photo of what caught its eye");
        Some(why)
    }

    /// How much it likes a thing: 1 for the colour it loves, -1 for the one it hates, half a point
    /// either way for its shape. 1 or more it loves, -1 or less it will not have.
    fn taste(&self, o: &Thing) -> f64 {
        let p = &self.persona;
        let colour = match o.colour {
            Some(c) if c == p.loves => 1.0,
            Some(c) if c == p.hates => -1.0,
            _ => 0.0,
        };
        let form = match (p.likes, o.shape.and_then(|(long, _)| Form::of(long))) {
            (Some(likes), Some(is)) if likes == is => 0.5,
            (Some(_), Some(_)) => -0.5,
            _ => 0.0,
        };
        colour + form
    }

    /// How much it likes what is held out ([`Self::taste`]), from the picture of it while the hand
    /// came: `None` when the camera saw nothing it could name the colour of.
    fn offered_taste(&self) -> Option<f64> {
        let (held, at) = self.held_seen?;
        if self.clock - at > HELD_SEEN_S {
            return None;
        }
        Some(self.taste(&Thing {
            xy: [0.0; 2],
            seen: true,
            clipped: false,
            looks: 0,
            score: 0.0,
            shape: held.long.map(|long| (long, 0.0)),
            colour: held.colour,
        }))
    }

    /// Below this much company, it is lonely: higher for a sociable duck.
    fn lonely(&self) -> f64 {
        // A friend around is company of a kind: lonely at half the want.
        let friend = if self.ducks.friend_around() { 0.5 } else { 1.0 };
        (LONELY * factor(self.persona.sociable, 1.6)).min(0.6) * friend
    }

    /// The least time between two fetches: never under `FETCH_EVERY_S`, longer for a duck that
    /// plays little.
    fn fetch_every(&self) -> f64 {
        FETCH_EVERY_S * factor(1.0 - self.persona.playful, 2.0).max(1.0)
    }

    fn pick_next_state(&mut self, can_zoom: bool, can_nap: bool, can_ball: bool) -> State {
        let r = self.rng.unit();
        match self.state {
            State::Wander => {
                // Keep exploring more often than settling; a walk often ends with a shake. The
                // same odds as written for an ordinary duck, leaning with who it is.
                let p = self.persona;
                let (curious, playful) = (factor(p.curious, 2.0), factor(p.playful, 2.5));
                let pool = [
                    (State::TurnInPlace, 0.20 * curious),
                    (State::Zoomies, if can_zoom { 0.10 * playful } else { 0.0 }),
                    (State::Wander, 0.20 * curious * factor(p.energetic, 1.6)),
                    (State::Ruffle, 0.08),
                    (State::LookAround, 0.22),
                    (State::Chill, 0.20 / factor(p.energetic, 1.6)),
                ];
                let total: f64 = pool.iter().map(|(_, w)| w).sum();
                let mut x = r * total;
                for (state, w) in pool {
                    if x < w {
                        return state;
                    }
                    x -= w;
                }
                State::Chill
            }
            State::TurnInPlace => {
                // A turn is usually a prelude to going somewhere.
                if r < 0.55 {
                    State::Wander
                } else if r < 0.80 {
                    State::LookAround
                } else {
                    State::Chill
                }
            }
            // Catch its breath after zoomies.
            State::Zoomies => {
                if r < 0.5 {
                    State::Chill
                } else {
                    State::LookAround
                }
            }
            // Feathers back in place: look around, settle, or go somewhere.
            State::Ruffle => {
                if r < 0.40 {
                    State::LookAround
                } else if r < 0.70 {
                    State::Chill
                } else {
                    State::Wander
                }
            }
            // Shake it off after a sneeze, usually.
            State::Sneeze => {
                if r < 0.35 {
                    State::Ruffle
                } else if r < 0.70 {
                    State::LookAround
                } else {
                    State::Chill
                }
            }
            // Standing states: anything goes, but ENERGY shapes the pool. A fresh duck wants to
            // go; a tired one parks, grooms, naps.
            _ => {
                let e = self.energy;
                let lean_ok = !self.wall_behind(REAR_POSE_M);
                let p = self.persona;
                let (curious, playful) = (factor(p.curious, 2.0), factor(p.playful, 2.5));
                let lonely = if self.company < self.lonely() {
                    0.15 * factor(p.sociable, 2.0)
                } else {
                    0.0
                };
                let weights: [(State, f64); 9] = [
                    // A lonely duck goes looking for somebody.
                    (State::Wander, (0.16 + 0.28 * e) * curious + lonely),
                    (State::TurnInPlace, 0.06 * curious),
                    (
                        State::Zoomies,
                        if can_zoom && e > 0.5 {
                            0.07 * playful
                        } else {
                            0.0
                        },
                    ),
                    (
                        State::Nap,
                        if can_nap {
                            (0.03 + 0.11 * (1.0 - e)) * factor(1.0 - p.energetic, 1.8)
                        } else {
                            0.0
                        },
                    ),
                    // Both lean the body, and the gait may step back to hold it: never with a wall
                    // close behind.
                    (State::Stretch, if lean_ok { 0.05 } else { 0.0 }),
                    (State::Ruffle, 0.06),
                    (
                        State::Dance,
                        if e > 0.4 && lean_ok {
                            0.05 * playful
                        } else {
                            0.0
                        },
                    ),
                    (State::Sneeze, 0.03),
                    // A fresh, unbored duck goes looking for the ball fairly often; a bored one
                    // hardly ever.
                    (
                        State::BallPlay,
                        if can_ball {
                            0.08 * (1.0 - self.ball_boredom) * self.energy * playful
                        } else {
                            0.0
                        },
                    ),
                ];
                let look = (State::LookAround, (0.12 + 0.06 * (1.0 - e)) * curious);
                let total: f64 = weights.iter().map(|(_, w)| w).sum::<f64>() + look.1 + 0.10;
                let mut x = r * total;
                for (state, w) in weights.into_iter().chain([look]) {
                    if x < w {
                        return state;
                    }
                    x -= w;
                }
                State::Chill
            }
        }
    }
}

/// The widest gap between these sorted bearings, all the way round, and its middle.
fn widest_gap(near: &[f64]) -> Option<(f64, f64)> {
    (0..near.len())
        .map(|i| {
            let next = match near.get(i + 1) {
                Some(next) => *next,
                None => near[0] + std::f64::consts::TAU,
            };
            (next - near[i], wrap_angle((next + near[i]) / 2.0))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    const MAX_SPEED: f64 = 0.3;
    const MAX_TURN: f64 = 1.5;

    fn clear_ahead() -> Option<Obstacle> {
        Some(Obstacle {
            ahead_m: f64::INFINITY,
            drop_m: f64::INFINITY,
            away: 1.0,
            age_s: 0.0,
        })
    }

    fn person_at(x: f64, y: f64) -> Vec<Sighting> {
        vec![Sighting {
            label: "person".into(),
            xy: [x, y],
            z: 0.3,
            no_foot: false,
            top: None,
        }]
    }

    /// A second of standing about with somebody at `(x, y)`, seen twice a second: the steps.
    fn watched(b: &mut Brain, x: f64, y: f64, secs: f64) -> Vec<Step> {
        let w = world([0.0; 3]);
        (0..(secs * 50.0) as usize)
            .map(|k| {
                if k % 25 == 0 {
                    b.see(&person_at(x, y));
                }
                b.step(0.02, &w)
            })
            .collect()
    }

    /// A duck standing about, with its feelings on.
    fn feeling(seed: u64) -> Bench {
        let mut bench = quiet_bench(seed, 0.9);
        bench.brain.feels = true;
        bench.brain.enter(State::Chill);
        bench.brain.state_dur = 1e9;
        bench
    }

    /// Petted for `secs`, the hand there or not: the sounds it made, and whether it stayed Petted.
    fn pet_for(bench: &mut Bench, secs: f64, hand: bool) -> (Vec<Sound>, bool) {
        let mut sounds = Vec::new();
        let mut stayed = true;
        for _ in 0..(secs / 0.02).round() as usize {
            let step = bench.tick(|w| w.petting = hand);
            sounds.extend(step.sound);
            stayed &= bench.brain.state == State::Petted;
        }
        (sounds, stayed)
    }

    /// The mic hears petting in bouts with gaps of about 1.5 s between strokes. One petting, not
    /// several: it stays melted, and says nothing about the gaps.
    #[test]
    fn petting_survives_the_gaps_between_strokes() {
        let mut bench = quiet_bench(3, 0.9);
        bench.brain.energy = 0.5;
        pet_for(&mut bench, 0.1, true);
        assert_eq!(bench.brain.state, State::Petted);
        for _ in 0..6 {
            let (_, stayed) = pet_for(&mut bench, 2.5, true);
            assert!(stayed);
            let (sounds, stayed) = pet_for(&mut bench, 2.0, false);
            assert!(stayed, "a gap between strokes ended the petting");
            assert!(
                !sounds.contains(&Sound::Inquire),
                "asked at a gap: {sounds:?}"
            );
        }
    }

    /// Stopped too soon, it asks for more; the hand back, a chirp. Asked and left, it gives up.
    #[test]
    fn stopped_too_soon_it_asks_for_more() {
        let mut bench = quiet_bench(4, 0.9);
        bench.brain.energy = 0.5;
        pet_for(&mut bench, 3.0, true);
        let (sounds, stayed) = pet_for(&mut bench, PET_LINGER_S + PET_ASK_QUIET_S + 0.5, false);
        assert!(stayed, "it should still be hoping for the hand");
        assert!(sounds.contains(&Sound::Inquire), "{sounds:?}");
        let (sounds, stayed) = pet_for(&mut bench, 0.5, true);
        assert!(stayed);
        assert!(sounds.contains(&Sound::Chirp), "{sounds:?}");

        // A long petting does not ask: it is satisfied.
        pet_for(&mut bench, 20.0, true);
        let (sounds, _) = pet_for(&mut bench, PET_LINGER_S + 1.0, false);
        assert!(!sounds.contains(&Sound::Inquire), "{sounds:?}");
        assert_ne!(bench.brain.state, State::Petted);

        // Asked and nobody came: over within the asking time.
        let mut bench = quiet_bench(5, 0.9);
        bench.brain.energy = 0.5;
        pet_for(&mut bench, 2.0, true);
        pet_for(&mut bench, PET_LINGER_S + PET_ASK_S + 0.2, false);
        assert_ne!(bench.brain.state, State::Petted);
        assert!(!bench.brain.pet_asking);
    }

    /// Drowsy, it does not ask: the hand going is the moment to fall asleep.
    #[test]
    fn a_drowsy_duck_does_not_ask() {
        let mut bench = quiet_bench(6, 0.9);
        bench.brain.energy = 0.2;
        pet_for(&mut bench, 3.0, true);
        assert_eq!(bench.brain.pet_flavor, 2);
        let (sounds, _) = pet_for(&mut bench, PET_LINGER_S + PET_ASK_S, false);
        assert!(!sounds.contains(&Sound::Inquire), "{sounds:?}");
    }

    /// Petted again soon after, it starts with the excited wiggle; long after, as its mood says.
    #[test]
    fn petted_again_soon_it_wiggles() {
        for (wait, wiggles) in [(10.0, true), (60.0, false)] {
            let mut bench = quiet_bench(7, 0.9);
            pet_for(&mut bench, 10.0, true);
            pet_for(&mut bench, wait, false);
            assert_ne!(bench.brain.state, State::Petted);
            // Mid energy: no chance wiggle, only the "again" one.
            bench.brain.energy = 0.5;
            pet_for(&mut bench, 0.1, true);
            assert_eq!(bench.brain.state, State::Petted, "wait {wait}");
            assert_eq!(bench.brain.pet_flavor == 1, wiggles, "wait {wait}");
        }
    }

    /// Pushed while it stands still, it says so a moment later; pushed again, it goes elsewhere.
    /// Lifted, petted or walking, a jolt is not a push.
    #[test]
    fn a_push_is_answered() {
        let mut bench = feeling(1);
        for _ in 0..150 {
            bench.tick(|_| {});
        }
        let push = |bench: &mut Bench| {
            bench.tick(|w| w.gyro = [0.0, -2.5, 0.0]);
            (0..60).filter_map(|_| bench.tick(|_| {}).emotion).next()
        };
        let (name, secs) = push(&mut bench).expect("it minds");
        assert!(["angry", "defiant", "mock"].contains(&name), "{name}");
        for _ in 0..((secs + 5.0) * 50.0) as usize {
            assert_eq!(bench.tick(|_| {}).cmd[0], 0.0);
        }
        bench.brain.enter(State::Chill);
        bench.brain.state_dur = 1e9;
        for _ in 0..150 {
            bench.tick(|_| {});
        }
        assert!(push(&mut bench).is_some());
        assert_eq!(bench.brain.emote_next, Some(State::Wander));

        for lifted in [true, false] {
            let mut bench = feeling(2);
            for _ in 0..150 {
                bench.tick(|_| {});
            }
            bench.tick(|w| w.gyro = [0.0, -2.5, 0.0]);
            if lifted {
                bench.brain.picked_up();
            }
            let felt = (0..100).any(|_| bench.tick(|w| w.petting = !lifted).emotion.is_some());
            assert!(!felt, "lifted: {lifted}");
        }
    }

    /// Called by somebody in view, it goes to them whatever its company. With nobody in view it
    /// looks about, a few times, and then leaves it.
    #[test]
    fn called_it_comes() {
        for seen in [true, false] {
            let mut bench = feeling(3);
            bench.brain.company = 1.0;
            let (mut came, mut surveys, mut was) = (false, 0, State::Chill);
            for k in 0..(40 * 50) {
                if seen && k % 12 == 0 {
                    bench.brain.see(&person_at(2.0, 0.3));
                }
                bench.tick(|w| w.heard = (k == 200).then_some(Heard::Voice));
                let now = bench.brain.state();
                assert!(k >= 200 || now != State::Approach, "not before the call");
                came |= now == State::Approach;
                surveys += u32::from(now == State::Survey && was != now && k < 1400);
                was = now;
                if came {
                    break;
                }
            }
            assert_eq!(came, seen);
            assert_eq!(surveys, if seen { 0 } else { CALLED_LOOKS });
        }
    }

    /// Somebody there who does nothing with it for a while hears about it; and when they go, it is
    /// sad, once.
    #[test]
    fn it_minds_being_ignored_and_left() {
        let mut bench = feeling(4);
        let mut said = Vec::new();
        for k in 0..(150 * 50) {
            if k < 110 * 50 && k % 12 == 0 {
                bench.brain.see(&person_at(1.0, 0.0));
            }
            if bench.brain.state() != State::Emote {
                bench.brain.state = State::LookAround;
                bench.brain.state_dur = 1e9;
            }
            said.extend(bench.tick(|_| {}).emotion.map(|(n, _)| (k / 50, n)));
        }
        let ignored = |n: &str| n == "impatient" || n == "mock";
        assert!(
            said.iter()
                .any(|(t, n)| ignored(n) && (70..110).contains(t)),
            "{said:?}"
        );
        // After its hello. Seven times in ten it is sad; which one this is, is the seed's.
        let sad: Vec<_> = said.iter().filter(|(_, n)| *n == "sad").collect();
        assert!(sad.len() == 1 && sad[0].0 > 110, "{said:?}");
    }

    /// Now and then a closer look on the way to smell it: standing, the light on, the head on it,
    /// and the light off again before it walks up.
    #[test]
    fn it_shines_its_light_on_what_it_smells() {
        let mut bench = feeling(5);
        let at = [0.9, 0.0];
        bench.brain.sniff_at = Some(at);
        bench.brain.inspect = true;
        bench.brain.enter(State::Sniff);
        let (mut lit, mut down) = (0, 0.0f64);
        while bench.brain.state() != State::GroundPick && bench.brain.clock < 40.0 {
            let out = bench.tick(|w| w.can_ground_pick = true);
            if out.light.is_some() {
                assert_eq!(out.cmd, [0.0; 3]);
                lit += 1;
                down = down.min(out.head[1]);
            }
        }
        assert_eq!(bench.brain.state(), State::GroundPick);
        assert!((2 * 50..5 * 50).contains(&lit), "{lit} ticks");
        assert!(down < -0.3, "{down:.2}");
    }

    /// It breathes: the neck comes and goes, the camera's aim does not, and between breaths it is
    /// still for seconds at a time.
    #[test]
    fn it_breathes_without_losing_its_aim() {
        let mut bench = feeling(6);
        let (mut up, mut still) = (0.0f64, 0);
        for _ in 0..(20 * 50) {
            bench.brain.retarget_in = 1e9;
            bench.brain.head = [0.0; 4];
            let out = bench.tick(|_| {});
            assert!((out.head[0] + out.head[1]).abs() < 0.36, "{:?}", out.head);
            up = up.max(out.head[0]);
            still += usize::from(out.head[0].abs() < 1e-9);
        }
        assert!((up - BREATH_NECK_RAD).abs() < 0.01, "{up}");
        assert!(still > 4 * 50, "{still}");
    }

    /// Pushed from behind, it often looks over the shoulder it came from, then says so. From the
    /// front it never does.
    #[test]
    fn pushed_from_behind_it_looks_back() {
        for (gyro, behind) in [([0.5, 2.5, 0.0], true), ([0.5, -2.5, 0.0], false)] {
            let (mut looked, mut spoke) = (0, 0);
            for seed in 0..40 {
                let mut bench = feeling(seed);
                for _ in 0..150 {
                    bench.tick(|_| {});
                }
                bench.tick(|w| w.gyro = gyro);
                let (mut yaw, mut said) = (0.0f64, false);
                for _ in 0..150 {
                    let out = bench.tick(|_| {});
                    if bench.brain.state() == State::LookBack {
                        assert!(!said, "looks first");
                        yaw = yaw.max(out.head[2]);
                    }
                    said |= out.emotion.is_some();
                }
                looked += u32::from(yaw > 1.5);
                spoke += u32::from(said);
            }
            assert_eq!(spoke, 40);
            assert_eq!((15..38).contains(&looked), behind, "{looked} of 40");
            assert!(behind || looked == 0);
        }
    }

    /// The rooms as the robot read them: dark lights it, dim or lit does not, its own light does not
    /// put it out, day does, and it sleeps with it off.
    #[test]
    fn it_lights_its_way_in_the_dark() {
        let mut bench = feeling(7);
        let stay = |bench: &mut Bench, ms: f64, secs: usize| {
            let mut light = None;
            for _ in 0..(secs * 50) {
                bench.brain.state_dur = 1e9;
                light = bench.tick(|w| w.camera_ms = Some(ms)).light;
            }
            light
        };
        assert_eq!(stay(&mut bench, 10.0, 20), None);
        assert_eq!(stay(&mut bench, 80.0, 20), None);
        // A home in the evening, not that dark.
        assert_eq!(stay(&mut bench, 220.0, 120), None);
        assert_eq!(stay(&mut bench, 350.0, 10), None);
        assert_eq!(stay(&mut bench, 350.0, 10), Some(NIGHT_LIGHT));
        assert_eq!(stay(&mut bench, 160.0, 60), Some(NIGHT_LIGHT));
        assert_eq!(stay(&mut bench, 10.0, 20), None);
        stay(&mut bench, 350.0, 20);
        bench.brain.enter(State::Nap);
        assert_eq!(bench.tick(|w| w.camera_ms = Some(350.0)).light, None);
    }

    /// Its light off a wall close by reads as day: it does not blink on and off there for long.
    #[test]
    fn its_own_light_does_not_make_it_blink() {
        let mut night = Night::new();
        let (mut blinks, mut was) = (0, false);
        for k in 0..(1800 * 5) {
            let ms = if night.dark { 40.0 } else { 350.0 };
            night.step(f64::from(k) * 0.2, Some(ms));
            blinks += u32::from(was && !night.dark);
            was = night.dark;
        }
        assert!(blinks <= 9, "{blinks} in half an hour");
    }

    /// What a hand holds out is turned down now and then: no, then it turns away, the beak never
    /// opening, and the hand still there is left alone.
    #[test]
    fn some_offers_are_refused() {
        let mut refused = 0;
        for seed in 0..60 {
            let mut mouth = 0.0;
            let mut bench = feeling(seed);
            offers(&mut bench, &mut mouth, 2.5, None, false);
            let (mut no, mut turned) = (false, false);
            for _ in 0..(5 * 50) {
                let out = bench.tick(|w| w.offer = held_out(Some(0.12), mouth, false));
                mouth = out.mouth;
                no |= out.emotion.is_some_and(|(n, _)| n == "no");
                turned |= no && bench.brain.state() == State::TurnInPlace;
                assert!(!no || bench.brain.state() != State::Offered, "seed {seed}");
                assert!(!no || mouth < 0.9, "seed {seed}: {mouth}");
            }
            refused += u32::from(no);
            assert_eq!(no, turned, "seed {seed}");
        }
        assert!((3..20).contains(&refused), "{refused} of 60");
    }

    /// While a hand comes to the beak the camera looks at what it holds, and what it saw decides:
    /// the colour it hates is turned down every time, mostly with a "no", the one it loves is always taken,
    /// and run off with. The duck as written loves yellow and hates purple.
    #[test]
    fn what_is_held_out_is_judged_by_its_colour() {
        let offer = |seed: u64, colour: Colour| {
            let mut mouth = 0.0;
            let mut bench = feeling(seed);
            offers(&mut bench, &mut mouth, 2.5, None, false);
            let held = Held {
                colour: Some(colour),
                long: Some(1.2),
            };
            let (mut eyed, mut no, mut opened) = (false, false, false);
            // The hand comes from 30 cm, which the camera sees, to the beak.
            for k in 0..(5 * 50) {
                let range = (0.30 - 0.004 * k as f64).max(0.12);
                let out = bench.tick(|w| {
                    w.offer = held_out(Some(range), mouth, false);
                    w.held = Some(held);
                });
                mouth = out.mouth;
                eyed |= out.eyeing;
                no |= matches!(out.emotion, Some(("no" | "defiant" | "mock", _)));
                opened |= bench.brain.state() == State::Offered;
            }
            assert!(eyed, "seed {seed}: never looked");
            (no, opened, bench, mouth)
        };
        let mut nos = 0;
        for seed in 0..20 {
            let (no, opened, ..) = offer(seed, Colour::Purple);
            assert!(!opened, "seed {seed}: purple taken");
            nos += usize::from(no);
            let (no, opened, mut bench, mut mouth) = offer(seed, Colour::Yellow);
            assert!(!no && opened, "seed {seed}: yellow refused");
            offers(&mut bench, &mut mouth, 1.5, Some(0.05), true);
            assert!(bench.brain.holding.is_some(), "seed {seed}");
            assert_eq!(
                bench.brain.state(),
                State::RunOff,
                "seed {seed}: runs off with it"
            );
        }
        assert!(nos >= 12, "said no {nos} times in 20");
    }

    /// No hand, no looking: the object detector runs only while somebody holds something out.
    #[test]
    fn it_looks_at_a_hand_only_while_one_comes() {
        let mut mouth = 0.0;
        let mut bench = feeling(3);
        for _ in 0..(3 * 50) {
            assert!(
                !bench
                    .tick(|w| w.offer = held_out(None, mouth, false))
                    .eyeing
            );
        }
        let out = bench.tick(|w| w.offer = held_out(Some(0.3), mouth, false));
        mouth = out.mouth;
        assert!(out.eyeing);
        offers(&mut bench, &mut mouth, 1.0, None, false);
        assert!(
            !bench
                .tick(|w| w.offer = held_out(None, mouth, false))
                .eyeing
        );
    }

    /// The head turns to somebody: left for left, right for right, and back to its own drifting
    /// with nobody there.
    #[test]
    fn the_head_turns_to_a_person() {
        let mut left = Brain::new(MAX_SPEED, MAX_TURN, 3);
        let yaw = watched(&mut left, 1.5, 0.6, 1.0).last().unwrap().head[2];
        assert!(yaw > 0.2, "a person on the left: head yaw {yaw}");
        let mut right = Brain::new(MAX_SPEED, MAX_TURN, 3);
        let yaw = watched(&mut right, 1.5, -0.6, 1.0).last().unwrap().head[2];
        assert!(yaw < -0.2, "a person on the right: head yaw {yaw}");
    }

    /// Somebody behind the duck's shoulder gets the whole duck turned toward them, on the spot.
    #[test]
    fn somebody_far_to_the_side_turns_the_body() {
        let mut b = Brain::new(MAX_SPEED, MAX_TURN, 3);
        let steps = watched(&mut b, -0.5, 1.5, 1.5);
        assert!(
            steps.iter().any(|s| s.cmd[2] > 0.3 && s.cmd[0] == 0.0),
            "it turns left on the spot"
        );
    }

    /// Somebody new gets a chirp; the same person again, or a second one soon after, does not.
    #[test]
    fn somebody_new_gets_one_hello() {
        let mut b = Brain::new(MAX_SPEED, MAX_TURN, 3);
        let chirps = |steps: &[Step]| {
            steps
                .iter()
                .filter(|s| s.sound == Some(Sound::Chirp))
                .count()
        };
        assert_eq!(chirps(&watched(&mut b, 1.5, 0.0, 1.0)), 1);
        assert_eq!(
            chirps(&watched(&mut b, 1.5, 0.0, 1.0)),
            0,
            "the same person"
        );
        assert_eq!(
            chirps(&watched(&mut b, 1.0, -1.5, 1.0)),
            0,
            "another, too soon"
        );
    }

    /// Talked to by somebody who walked out of view a while ago, the duck turns to where they
    /// were.
    #[test]
    fn a_voice_turns_the_duck_to_who_was_seen() {
        let mut b = Brain::new(MAX_SPEED, MAX_TURN, 3);
        watched(&mut b, 0.0, 1.5, 0.6);
        let w = world([0.0; 3]);
        for _ in 0..(10.0 * 50.0) as usize {
            b.step(0.02, &w);
        }
        b.enter(State::Chill);
        let mut voice = w.clone();
        voice.heard = Some(Heard::Voice);
        let mut steps = vec![b.step(0.02, &voice)];
        steps.extend((0..25).map(|_| b.step(0.02, &w)));
        assert!(
            steps.iter().any(|s| s.cmd[2] > 0.3),
            "it turns left to the voice"
        );
    }

    /// The bench, with somebody standing at `(x, y)` and seen twice a second for `secs` — or until
    /// `until` says so. The steps, and the states the duck was in.
    fn with_somebody(
        bench: &mut Bench,
        person: Option<[f64; 2]>,
        secs: f64,
        until: impl Fn(&Bench) -> bool,
    ) -> (Vec<Step>, Vec<State>) {
        let mut steps = Vec::new();
        let mut states = Vec::new();
        for k in 0..(secs * 50.0) as usize {
            if let Some([x, y]) = person
                && k % 25 == 0
            {
                bench.brain.see(&person_at(x, y));
            }
            steps.push(bench.tick(|_| {}));
            states.push(bench.brain.state());
            if until(bench) {
                break;
            }
        }
        (steps, states)
    }

    fn quiet_bench(seed: u64, company: f64) -> Bench {
        let mut bench = Bench::new(seed);
        bench.brain.next_quack_in = 1e9;
        bench.brain.company = company;
        bench.brain.energy = 0.8;
        bench.brain.enter(State::Chill);
        bench
    }

    /// A duck that wants company looks at somebody a couple of metres off, walks over, and stops
    /// at their feet — not short, not into them — with a coo.
    #[test]
    fn a_lonely_duck_walks_over_and_stops_at_their_feet() {
        let person = [2.0, 0.6];
        let mut bench = quiet_bench(5, 0.2);
        let (steps, states) = with_somebody(&mut bench, Some(person), 40.0, |b| {
            b.brain.state() == State::Chill && b.brain.approach_after > 0.0
        });
        assert!(states.contains(&State::Approach), "never went over");
        let left = (person[0] - bench.pose[0]).hypot(person[1] - bench.pose[1]);
        assert!(
            (0.3..=APPROACH_ARRIVE_M + 0.1).contains(&left),
            "stopped {left:.2} m from their feet"
        );
        assert!(
            steps.iter().any(|s| s.sound == Some(Sound::Coo)),
            "no coo on arrival"
        );
        assert!(
            bench.brain.company > 0.4,
            "company {:.2}",
            bench.brain.company
        );
        // It looked for a moment before setting off.
        let first = states.iter().position(|s| *s == State::Approach).unwrap();
        assert!(
            first as f64 * 0.02 >= APPROACH_LOOK_S,
            "set off after {first} ticks"
        );
    }

    /// Close enough that the camera loses them — it frames only legs — is arrived, not given up.
    #[test]
    fn lost_from_sight_at_their_feet_is_arrived() {
        let mut bench = quiet_bench(5, 0.2);
        let person = [1.6, 0.0];
        with_somebody(&mut bench, Some(person), 30.0, |b| {
            (person[0] - b.pose[0]).hypot(person[1] - b.pose[1]) < APPROACH_LEGS_M - 0.1
        });
        assert_eq!(bench.brain.state(), State::Approach);
        let (steps, _) = with_somebody(&mut bench, None, 6.0, |b| {
            b.brain.state() != State::Approach
        });
        assert!(
            steps.iter().any(|s| s.sound == Some(Sound::Coo)),
            "given up, not arrived"
        );
    }

    /// A duck that has had company looks, and stays where it is.
    #[test]
    fn a_content_duck_only_looks() {
        let mut bench = quiet_bench(5, 0.9);
        let (_, states) = with_somebody(&mut bench, Some([2.0, 0.6]), 10.0, |_| false);
        assert!(!states.contains(&State::Approach));
    }

    /// Somebody who walks away mid-approach is given up on, and not chased again at once.
    #[test]
    fn an_approach_is_given_up_when_they_leave() {
        let mut bench = quiet_bench(5, 0.2);
        let (_, states) = with_somebody(&mut bench, Some([3.0, 0.0]), 2.5, |_| false);
        assert_eq!(
            states.last(),
            Some(&State::Approach),
            "{:?}",
            states.iter().collect::<std::collections::HashSet<_>>()
        );
        let (_, states) = with_somebody(&mut bench, None, 6.0, |_| false);
        assert_ne!(states.last(), Some(&State::Approach));
        let left = (3.0 - bench.pose[0]).hypot(bench.pose[1]);
        assert!(left > 1.0, "kept going: {left:.2} m left");
        // Back again soon after: looked at, not walked to.
        let (_, states) = with_somebody(&mut bench, Some([3.0, 0.0]), 5.0, |_| false);
        assert!(!states.contains(&State::Approach));
    }

    /// Open hands at `hands` until `gone`, seen as a duck's camera and ToF see them: with somebody's
    /// legs `behind` them, placed `misread` times as far as they are. Returns the states.
    fn hands_held_out(
        bench: &mut Bench,
        hands: &[[f64; 2]],
        misread: f64,
        secs: f64,
        fix: impl Fn(&mut World),
    ) -> Vec<(State, Step)> {
        use crate::hand_attention::{HandSighting, Pose};
        let reach = |p: [f64; 3], h: [f64; 2]| {
            let (dx, dy) = (h[0] - p[0], h[1] - p[1]);
            (dx.hypot(dy), wrap_angle(dy.atan2(dx) - p[2]))
        };
        (0..(secs * 50.0) as usize)
            .map(|k| {
                let p = bench.pose;
                if k % 12 == 0 {
                    // The camera loses hands right under the beak.
                    let seen: Vec<HandSighting> = hands
                        .iter()
                        .filter(|h| reach(p, **h).0 > 0.3 && reach(p, **h).1.abs() < 1.0)
                        .map(|h| HandSighting {
                            xy: [
                                p[0] + misread * (h[0] - p[0]),
                                p[1] + misread * (h[1] - p[1]),
                            ],
                            z: 0.1,
                            pose: Pose::Open,
                        })
                        .collect();
                    bench.brain.see_hands(&seen);
                }
                let ahead = hands
                    .iter()
                    .map(|h| reach(p, *h))
                    .filter(|(d, b)| (d * b.sin()).abs() < 0.12 && b.cos() > 0.0)
                    .map(|(d, _)| d - crate::obstacle::BEAK_M)
                    .fold(f64::INFINITY, f64::min);
                let out = bench.tick(|w| {
                    if let Some(o) = &mut w.obstacle {
                        o.ahead_m = o.ahead_m.min(ahead.max(0.0));
                    }
                    fix(w);
                });
                (bench.brain.state(), out)
            })
            .collect()
    }

    /// Open hands call it right up to them, with nobody seen behind them, hands misjudged by a
    /// quarter either way, and the map lost: it stops short, and does not touch them.
    #[test]
    fn open_hands_are_walked_right_up_to() {
        let pair = [[1.3, 0.35], [1.3, 0.2]];
        for misread in [0.75, 1.0, 1.25] {
            for lost in [false, true] {
                for hands in [&pair[..], &pair[..1]] {
                    let mut bench = quiet_bench(5, 0.9);
                    let run = hands_held_out(&mut bench, hands, misread, 20.0, |w| {
                        if lost {
                            w.map = MapFix::Lost;
                        }
                    });
                    let case = format!("misread {misread}, lost {lost}, {} hands", hands.len());
                    let coo = run
                        .iter()
                        .position(|(_, o)| o.sound == Some(Sound::Coo))
                        .unwrap_or_else(|| panic!("never got there: {case}"));
                    assert!(coo < 12 * 50, "slow: {case}");
                    let near = hands
                        .iter()
                        .map(|h| (h[0] - bench.pose[0]).hypot(h[1] - bench.pose[1]))
                        .fold(f64::INFINITY, f64::min)
                        - crate::obstacle::BEAK_M;
                    assert!((0.0..=0.3).contains(&near), "{near:.2} m short: {case}");
                    // It stays with them.
                    let stay = &run[coo..(coo + 6 * 50).min(run.len())];
                    assert!(
                        stay.iter().all(|(_, o)| o.cmd[0] <= 0.0),
                        "walked on: {case}"
                    );
                }
            }
        }
    }

    /// Something between it and the hands is still in the way, and an edge still stops it.
    #[test]
    fn hands_do_not_hide_what_is_in_the_way() {
        for drop in [false, true] {
            let mut bench = quiet_bench(5, 0.9);
            let at = 0.6;
            let mut nearest = f64::INFINITY;
            for _ in 0..500 {
                let x = bench.pose[0];
                nearest = nearest.min(at - x - crate::obstacle::BEAK_M);
                let gap = at - x - crate::obstacle::BEAK_M;
                hands_held_out(&mut bench, &[[1.6, 0.0]], 1.0, 0.02, |w| {
                    if let Some(o) = &mut w.obstacle {
                        o.ahead_m = gap;
                        o.drop_m = if drop { gap } else { f64::INFINITY };
                    }
                });
            }
            assert!(
                nearest < 0.35,
                "drop {drop}: never set off, {nearest:.2} m from it"
            );
            assert!(nearest > 0.05, "drop {drop}: {nearest:.2} m from it");
        }
    }

    /// Nobody goes over to somebody past an edge.
    #[test]
    fn no_approach_toward_an_edge() {
        let mut bench = quiet_bench(5, 0.2);
        let mut states = Vec::new();
        for k in 0..(5.0 * 50.0) as usize {
            bench.brain.edges = vec![([bench.pose[0] + 0.3, bench.pose[1]], bench.brain.clock)];
            if k % 25 == 0 {
                bench.brain.see(&person_at(2.0, 0.0));
            }
            bench.tick(|_| {});
            states.push(bench.brain.state());
        }
        assert!(!states.contains(&State::Approach));
    }

    /// Somebody seen across the room neither fills company nor lets it fade: they are worth going
    /// over to, which is what the approach is for.
    #[test]
    fn somebody_across_the_room_is_not_company_yet() {
        let mut b = Brain::new(MAX_SPEED, MAX_TURN, 3);
        b.company = 0.4;
        b.approach_after = 1e9;
        watched(&mut b, 2.8, 0.0, 30.0);
        assert!(
            (0.39..=0.41).contains(&b.company),
            "somebody far changed company to {:.2}",
            b.company
        );
    }

    /// Another duck seen for a while is gone over to and greeted, whatever the company; one seen
    /// for a look or two is not.
    #[test]
    fn a_duck_friend_is_gone_over_to() {
        let duck_at = |x: f64, y: f64| {
            vec![Sighting {
                label: "duck".into(),
                xy: [x, y],
                z: -0.05,
                no_foot: false,
                top: None,
            }]
        };
        let friend = [1.8, -0.4];
        let mut bench = quiet_bench(5, 1.0);
        let (mut states, mut sounds) = (Vec::new(), Vec::new());
        for k in 0..(40 * 50) {
            if k % 25 == 0 {
                bench.brain.see(&duck_at(friend[0], friend[1]));
            }
            sounds.push(bench.tick(|_| {}).sound);
            states.push(bench.brain.state());
            if bench.brain.state() == State::Chill && bench.brain.approach_after > 0.0 {
                break;
            }
        }
        assert!(states.contains(&State::Approach), "never went to see it");
        let left = (friend[0] - bench.pose[0]).hypot(friend[1] - bench.pose[1]);
        assert!(
            (0.25..=VISIT_ARRIVE_M + 0.1).contains(&left),
            "stopped {left:.2} m from the duck"
        );
        assert!(
            sounds.contains(&Some(Sound::Chirp)),
            "no hello for the duck"
        );

        // Two looks of a duck that is not there: looked at, not walked to.
        let mut bench = quiet_bench(5, 1.0);
        let mut states = Vec::new();
        for k in 0..(10 * 50) {
            if k == 0 || k == 25 {
                bench.brain.see(&duck_at(friend[0], friend[1]));
            }
            bench.tick(|_| {});
            states.push(bench.brain.state());
        }
        assert!(!states.contains(&State::Approach), "walked to a glimpse");
    }

    /// A duck seen clearly for a few seconds is greeted by who is on the air — a friend warmly,
    /// none on the air as a stranger — and a duck in a look or two, a false sighting, is not.
    #[test]
    fn a_duck_seen_clearly_is_greeted() {
        let duck = vec![Sighting {
            label: "duck".into(),
            xy: [1.0, 0.1],
            z: -0.05,
            no_foot: false,
            top: None,
        }];
        let friend = ducks::Known {
            met: ducks::FRIEND_MEETINGS,
            ..ducks::Known::default()
        };
        // Seen at 4 Hz for `secs`, or only in the `glimpses` first looks; the feelings it showed.
        let run = |on_air: bool, secs: usize, glimpses: usize| {
            let mut bench = feeling(7);
            bench.brain.approach_after = 1e9;
            bench
                .brain
                .restore_ducks(std::collections::BTreeMap::from([(1, friend.clone())]));
            let heard = [ducks::Heard {
                id: 1,
                rssi: Some(-60),
                willing: false,
            }];
            let mut said = Vec::new();
            for k in 0..secs * 50 {
                if k % 12 == 0 && k / 12 < glimpses {
                    bench.brain.see(&duck);
                }
                let out = bench.tick(|w| {
                    w.unix = 10_000_000 + (k / 50) as u64;
                    if on_air {
                        w.ducks = heard.to_vec();
                    }
                });
                said.extend(out.emotion.map(|(name, _)| name));
                // A feeling that did not come is a chirp.
                if k > 0 && out.sound == Some(Sound::Chirp) && said.is_empty() {
                    said.push("chirp");
                }
            }
            (said, bench.brain.duck_greeted_after > 0.0)
        };
        // A friend on the air is greeted on arrival by radio; seen a moment later, the feeling is
        // not felt twice (a chirp at most).
        let (said, by_sight) = run(true, 8, usize::MAX);
        assert!(by_sight, "seen clearly");
        assert_eq!(said.len(), 1, "{said:?}");
        assert!(
            matches!(said[0], "excited" | "laugh" | "yes_fast"),
            "{said:?}"
        );
        let (said, by_sight) = run(false, 8, usize::MAX);
        assert!(by_sight);
        assert!(
            matches!(said.first(), Some(&("curious" | "mmh" | "chirp"))),
            "{said:?}"
        );
        let (said, by_sight) = run(false, 8, 2);
        assert!(
            !by_sight && said.is_empty(),
            "a glimpse is not a duck: {said:?}"
        );
    }

    /// A duck close by that would sing is joined: sit, the chorale on, one piece, up again — and a
    /// duck far off, or nobody singing, is no song.
    #[test]
    fn it_joins_a_duck_that_sings() {
        let willing = |rssi: i16| ducks::Heard {
            id: 9,
            rssi: Some(rssi),
            willing: true,
        };
        let mut bench = feeling(3);
        let mut beats: Option<f64> = None;
        let (mut on_ticks, mut sat, mut over) = (0, false, false);
        for k in 0..50 * 90 {
            let chorale_on = bench.brain.sing_on;
            // The chorale, once up: a 3 s count-in, a 20-beat piece at 2 beats a second, then the
            // next piece's count-in.
            if chorale_on {
                on_ticks += 1;
                let s = f64::from(on_ticks) / 50.0;
                beats = Some(if s < 3.0 {
                    s - 3.0
                } else if s < 13.0 {
                    (s - 3.0) * 2.0
                } else {
                    -2.0
                });
            }
            let out = bench.tick(|w| {
                w.ducks = vec![willing(-60)];
                w.unix = 10_000_000 + k / 50;
                w.chorale_on = chorale_on;
                w.chorale_beats = beats.filter(|_| chorale_on);
            });
            sat |= bench.sitting && bench.brain.state() == State::Sing;
            assert!(!out.chorale || bench.brain.state() == State::Sing);
            if on_ticks > 0 && bench.brain.state() != State::Sing {
                over = true;
                break;
            }
        }
        assert!(sat, "it sat down to sing");
        assert!(
            on_ticks > 50 * 13,
            "the chorale was up for the piece: {on_ticks}"
        );
        assert!(over && !bench.sitting, "up again after one piece");
        assert!(!bench.brain.sing_on);

        // Far off: no song. Close but nobody sings: up again after the wait.
        let mut bench = feeling(3);
        for k in 0..50 * 20 {
            bench.tick(|w| {
                w.ducks = vec![willing(-85)];
                w.unix = 10_000_000 + k / 50;
            });
            assert_ne!(bench.brain.state(), State::Sing, "a far duck is no song");
        }
        let mut bench = feeling(3);
        let mut sang_s = 0.0;
        for k in 0..50 * 60 {
            let chorale_on = bench.brain.sing_on;
            bench.tick(|w| {
                w.ducks = vec![willing(-60)];
                w.unix = 10_000_000 + k / 50;
                w.chorale_on = chorale_on;
            });
            if bench.brain.state() == State::Sing {
                sang_s += 0.02;
            } else if sang_s > 0.0 {
                break;
            }
        }
        assert!(
            (SING_WAIT_S..SING_WAIT_S + 10.0).contains(&sang_s),
            "gave up after {sang_s:.0} s"
        );
    }

    /// Its own song is rare: only with a duck seen clearly lately and one close on the radio, and
    /// not in its first minutes.
    #[test]
    fn it_starts_a_song_only_with_a_duck_close_and_seen() {
        let duck = vec![Sighting {
            label: "duck".into(),
            xy: [1.0, 0.1],
            z: -0.05,
            no_foot: false,
            top: None,
        }];
        // Minutes of a duck in view, close or far on the radio: when it first went to sing.
        let run = |rssi: i16, seen: bool, seed: u64| {
            let mut bench = feeling(seed);
            bench.brain.approach_after = 1e9;
            let heard = [ducks::Heard {
                id: 4,
                rssi: Some(rssi),
                willing: false,
            }];
            for k in 0..50 * 60 * 12 {
                if seen && k % 12 == 0 {
                    bench.brain.see(&duck);
                }
                bench.tick(|w| {
                    w.unix = 10_000_000 + (k / 50) as u64;
                    w.ducks = heard.to_vec();
                });
                if bench.brain.state() == State::Sing {
                    return Some(f64::from(k) / 50.0);
                }
            }
            None
        };
        let started: Vec<_> = (1..=6).filter_map(|seed| run(-60, true, seed)).collect();
        assert!(started.len() >= 4, "{started:?}");
        assert!(started.iter().all(|s| *s >= SING_FIRST_S), "{started:?}");
        assert_eq!(run(-80, true, 1), None, "a duck far off");
        assert_eq!(run(-60, false, 1), None, "a duck not seen");
    }

    /// A walk stops to watch somebody who turns up.
    #[test]
    fn a_walk_stops_to_watch_somebody_new() {
        let mut bench = quiet_bench(5, 1.0);
        bench.brain.enter(State::Wander);
        let (_, states) = with_somebody(&mut bench, Some([2.0, 0.8]), 3.0, |b| {
            b.brain.state() == State::LookAround
        });
        assert_eq!(states.last(), Some(&State::LookAround), "walked on by");
    }

    /// Company fills while somebody is near, and empties slowly alone; a lonely duck calls out now
    /// and then, a content one never does.
    #[test]
    fn company_fills_with_somebody_and_a_lonely_duck_calls() {
        let mut b = Brain::new(MAX_SPEED, MAX_TURN, 3);
        b.company = 0.0;
        b.approach_after = 1e9;
        watched(&mut b, 1.5, 0.0, COMPANY_FILL_S + 2.0);
        assert!(b.company > 0.9, "company {:.2}", b.company);

        let alone = |company: f64| {
            let mut bench = Bench::new(7);
            bench.brain.company = company;
            bench.brain.next_quack_in = 1e9;
            for _ in 0..(4 * 60 * 50) {
                bench.tick(|_| {});
                // Spontaneous quacks are not calls; keep them out of the way.
                bench.brain.next_quack_in = 1e9;
            }
            (bench.brain.calls, bench.brain.company)
        };
        let (calls, left) = alone(0.1);
        assert!(calls >= 2, "a lonely duck called {calls} times in 4 min");
        assert!(left < 0.1);
        let (calls, left) = alone(0.9);
        assert_eq!(calls, 0, "a content duck called");
        assert!(
            (0.4..0.6).contains(&left),
            "four minutes alone left {left:.2}"
        );
    }

    fn world(pose: [f64; 3]) -> World {
        World {
            busy: false,
            petting: false,
            heard: None,
            can_ground_pick: true,
            can_sit_stand: true,
            sitting: false,
            obstacle: clear_ahead(),
            ways: Ways::default(),
            gyro: [0.0; 3],
            camera_ms: None,
            footing: Footing {
                seen: true,
                ..Footing::default()
            },
            pose,
            laser: Laser::default(),
            ball: Ball::default(),
            map: MapFix::Off,
            can_fetch: true,
            fetch: Fetch::default(),
            object: None,
            held: None,
            jaw_empty: false,
            ducks: Vec::new(),
            chorale_on: false,
            chorale_beats: None,
            unix: 0,
            offer: OfferInput::default(),
        }
    }

    /// A fake robot around the brain: integrates the twist into a pose (the wander pivot needs
    /// yaw feedback to complete, the novelty grid needs real displacement), runs a 4 s ground
    /// pick and a 2 s sit transition, both busy, as `robotd` does.
    struct Bench {
        brain: Brain,
        pose: [f64; 3],
        busy_ticks: u32,
        sitting: bool,
        sit_flip_pending: bool,
    }

    impl Bench {
        fn new(seed: u64) -> Self {
            Self {
                brain: Brain::new(MAX_SPEED, MAX_TURN, seed),
                pose: [0.0; 3],
                busy_ticks: 0,
                sitting: false,
                sit_flip_pending: false,
            }
        }

        fn tick(&mut self, world_fn: impl Fn(&mut World)) -> Step {
            let dt = 0.02;
            let busy = self.busy_ticks > 0;
            if self.busy_ticks > 0 {
                self.busy_ticks -= 1;
                if self.busy_ticks == 0 && self.sit_flip_pending {
                    self.sitting = !self.sitting;
                    self.sit_flip_pending = false;
                }
            }
            let mut w = world(self.pose);
            w.busy = busy;
            w.sitting = self.sitting;
            world_fn(&mut w);
            let out = self.brain.step(dt, &w);
            self.pose[2] = wrap_angle(self.pose[2] + out.cmd[2] * dt);
            self.pose[0] += out.cmd[0] * self.pose[2].cos() * dt;
            self.pose[1] += out.cmd[0] * self.pose[2].sin() * dt;
            if out.ground_pick && !busy {
                self.busy_ticks = 200;
            }
            if out.sit_toggle && !busy {
                self.busy_ticks = 100;
                self.sit_flip_pending = true;
            }
            out
        }
    }

    /// A duck walking in a room whose walls the ToF never sees, its legs taking it `track` of what
    /// it asks: how long it pushed against a wall at most, how many times it found itself stuck,
    /// and how far it walked. `walls`: the half-size of the square room, or none.
    fn walk_blind(seed: u64, track: f64, walls: Option<f64>, secs: usize) -> (f64, u32, f64, u32) {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, seed);
        brain.enter(State::Wander);
        let mut pose = [0.0f64; 3];
        let (mut pinned, mut longest, mut stuck, mut walked) = (0.0f64, 0.0f64, 0u32, 0.0f64);
        let mut last_stuck = f64::NEG_INFINITY;
        let mut runs = 0;
        for _ in 0..secs * 50 {
            let out = brain.step(0.02, &world(pose));
            if brain.stuck_at > last_stuck {
                last_stuck = brain.stuck_at;
                stuck += 1;
                runs = runs.max(brain.stuck_runs);
            }
            pose[2] = wrap_angle(pose[2] + out.cmd[2] * 0.02);
            let v = out.cmd[0] * track * 0.02;
            let next = [pose[0] + v * pose[2].cos(), pose[1] + v * pose[2].sin()];
            let inside = |p: [f64; 2]| walls.is_none_or(|h| p[0].abs() < h && p[1].abs() < h);
            if inside(next) {
                walked += v.abs();
                pose[0] = next[0];
                pose[1] = next[1];
                pinned = 0.0;
            } else if out.cmd[0] > STUCK_MIN_VX {
                pinned += 0.02;
                longest = longest.max(pinned);
            }
        }
        (longest, stuck, walked, runs)
    }

    /// Walking into what the ToF does not see, the duck notices within a few seconds that it is not
    /// getting anywhere, every time, and walks on elsewhere.
    #[test]
    fn it_notices_it_is_not_getting_anywhere() {
        for seed in 1..=4 {
            let (longest, stuck, walked, runs) = walk_blind(seed, 0.8, Some(1.0), 600);
            eprintln!(
                "seed {seed}: stuck {stuck}×, pushed {longest:.1} s at most, walked {walked:.0} m, {runs} running"
            );
            assert!(stuck >= 3, "seed {seed}: stuck {stuck} times");
            assert!(
                longest <= STUCK_START_S + STUCK_WINDOW_S + 1.0,
                "seed {seed}: pushed against a wall for {longest:.1} s"
            );
            assert!(walked > 15.0, "seed {seed}: walked {walked:.1} m");
        }
    }

    /// Walking free, even slowly — the legs giving half of what is asked — is never stuck.
    #[test]
    fn a_slow_walk_is_not_stuck() {
        for seed in 1..=4 {
            let (_, stuck, walked, _) = walk_blind(seed, 0.5, None, 600);
            assert_eq!(stuck, 0, "seed {seed}");
            assert!(walked > 10.0, "seed {seed}: walked {walked:.1} m");
        }
    }

    /// Stuck, it backs off — over the ground it just walked, as far as the floor behind allows, not
    /// at all with an edge just behind — then turns away. Stuck from where it stood, it does not
    /// back into what it has not crossed.
    #[test]
    fn stuck_it_backs_off_and_turns_away() {
        let run = |edge_behind: bool, wall_x: f64| {
            let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 2);
            brain.enter(State::Wander);
            brain.state_dur = 1e9;
            let mut pose = [0.0f64; 3];
            let mut states = Vec::new();
            let mut backed = 0.0f64;
            // What it set out to do the tick it found itself stuck: a step back, or none.
            let mut on_stuck = None;
            for _ in 0..50 * 15 {
                let mut w = world(pose);
                if edge_behind {
                    w.footing.edges = vec![[-0.12, 0.0]];
                }
                let was = brain.stuck_at;
                let out = brain.step(0.02, &w);
                if brain.stuck_at != was && on_stuck.is_none() {
                    on_stuck = Some(brain.step.is_some_and(|s| s.back));
                }
                if states.last() != Some(&brain.state()) {
                    states.push(brain.state());
                }
                pose[2] = wrap_angle(pose[2] + out.cmd[2] * 0.02);
                // A wall `wall_x` ahead, unseen: forward goes nowhere past it, back is free.
                let ahead = pose[0] + out.cmd[0] * 0.02 * pose[2].cos();
                if out.cmd[0] < 0.0 || ahead < wall_x {
                    pose[0] += out.cmd[0] * 0.02 * pose[2].cos();
                    pose[1] += out.cmd[0] * 0.02 * pose[2].sin();
                    backed -= out.cmd[0].min(0.0) * 0.02;
                }
                if states.len() > 1 && !matches!(brain.state(), State::BackOff | State::TurnInPlace)
                {
                    break;
                }
            }
            (states, backed, pose[2], on_stuck)
        };
        let (states, backed, yaw, on_stuck) = run(false, 0.5);
        assert_eq!(on_stuck, Some(true), "it set out to step back");
        let backoff = states.iter().position(|s| *s == State::BackOff);
        let turn = states.iter().position(|s| *s == State::TurnInPlace);
        assert!(backoff.is_some() && turn > backoff, "{states:?}");
        assert!((0.15..0.3).contains(&backed), "backed {backed:.2} m");
        assert!(yaw.abs() > 1.3, "turned {:.0}°", yaw.to_degrees());
        // An edge behind: no further back than leaves turning room, none with it just behind.
        let edge = |x: f64| Footing {
            edges: vec![[x, 0.0]],
            ..Footing::default()
        };
        assert_eq!(stuck_back_m(&Footing::default(), 1.0), Some(STUCK_BACK_M));
        assert_eq!(stuck_back_m(&edge(-0.45), 1.0), Some(0.10));
        assert_eq!(stuck_back_m(&edge(-0.12), 1.0), None);
        assert_eq!(stuck_back_m(&Footing::default(), 0.12), Some(0.10));
        assert_eq!(stuck_back_m(&Footing::default(), 0.05), None);
        // Stuck where it set off: nothing crossed to back over, so it only turns.
        let (states, backed, yaw, on_stuck) = run(false, 0.0);
        assert_eq!(on_stuck, Some(false));
        assert!(!states.contains(&State::BackOff), "{states:?}");
        assert!(states.contains(&State::TurnInPlace), "{states:?}");
        assert!(backed < 0.02 && yaw.abs() > 1.3);
    }

    /// Ten minutes at 50 Hz: everything stays in range, and the duck actually does things —
    /// walks, stands still more than it walks, picks, naps and stands back up.
    #[test]
    fn ten_minutes_of_duck_stay_in_bounds_and_do_things() {
        let mut bench = Bench::new(0x5eed);
        let (mut walk, mut still, mut picks, mut naps, mut quacks) = (0, 0, 0, 0, 0);
        let mut seen = std::collections::HashSet::new();
        let mut farthest = 0.0f64;
        for _ in 0..(10 * 60 * 50) {
            let out = bench.tick(|_| {});
            seen.insert(bench.brain.state());
            farthest = farthest.max(bench.pose[0].hypot(bench.pose[1]));
            assert!(
                (0.0..=MAX_SPEED + 1e-9).contains(&out.cmd[0]),
                "vx out of range: {}",
                out.cmd[0]
            );
            assert!(out.cmd[1] == 0.0, "the brain never strafes");
            assert!(
                out.cmd[2].abs() <= MAX_TURN + 0.6 + 1e-9,
                "wz: {}",
                out.cmd[2]
            );
            assert!((0.0..=1.0).contains(&out.mouth), "mouth: {}", out.mouth);
            assert!((0.0..=1.0).contains(&out.head_alpha));
            for h in out.head {
                assert!(h.abs() <= 1.5, "head target out of range: {h}");
            }
            assert!(out.body[0].abs() <= 0.025 && out.body[1].abs() <= 0.2618);
            assert!(out.body[2].abs() <= 0.2618);
            if out.cmd[0] > 0.01 {
                walk += 1;
            } else {
                still += 1;
            }
            picks += usize::from(out.ground_pick);
            naps += usize::from(out.sit_toggle && !bench.sitting);
            quacks += usize::from(out.sound == Some(Sound::Chirp));
        }
        // The runtime's bounds: wandering is deliberately dominant, so ask only that the duck walks
        // a good deal and still spends real time standing around being a duck.
        assert!(walk > 60 * 50, "barely walked: {walk} ticks");
        assert!(
            still > 60 * 50,
            "basically never stood still: {still} ticks"
        );
        // On a robot the random-heading wander stayed within half a metre of where it started.
        // Walking to goal points is what makes it range.
        assert!(
            farthest > 2.0,
            "never got far from the start: {farthest:.2} m"
        );
        assert_eq!(picks, 0, "pecked at nothing");
        assert!(naps > 0, "never napped");
        assert!(quacks >= 20, "too quiet: {quacks}");
        assert!(
            !bench.sitting || bench.brain.state() == State::Nap,
            "stuck seated"
        );
        for state in [
            State::Wander,
            State::TurnInPlace,
            State::LookAround,
            State::Chill,
        ] {
            assert!(seen.contains(&state), "never entered {state:?}");
        }
    }

    /// Two ducks left alone for half an hour: what they do follows who they are. Over several
    /// seeds each, so it is the personality and not the dice.
    #[test]
    fn who_a_duck_is_shows_in_what_it_does() {
        #[derive(Default, Debug)]
        struct Tally {
            play: usize,
            naps: usize,
            quacks: usize,
            walked_s: f64,
        }
        let live = |persona: Personality| {
            let mut t = Tally::default();
            for seed in 0..4 {
                let mut bench = Bench::new(seed);
                bench.brain.set_personality(persona);
                let mut was = bench.brain.state();
                for _ in 0..(30 * 60 * 50) {
                    let out = bench.tick(|_| {});
                    let now = bench.brain.state();
                    if now != was && matches!(now, State::Zoomies | State::Dance) {
                        t.play += 1;
                    }
                    was = now;
                    t.naps += usize::from(out.sit_toggle && !bench.sitting);
                    t.quacks += usize::from(out.sound == Some(Sound::Chirp));
                    if out.cmd[0] > 0.01 {
                        t.walked_s += 0.02;
                    }
                }
            }
            t
        };
        let lively = live(Personality {
            playful: 0.9,
            energetic: 0.9,
            expressive: 0.9,
            curious: 0.9,
            ..Personality::default()
        });
        let quiet = live(Personality {
            playful: 0.1,
            energetic: 0.1,
            expressive: 0.1,
            curious: 0.1,
            ..Personality::default()
        });
        assert!(lively.play > 2 * quiet.play, "{lively:?} vs {quiet:?}");
        assert!(quiet.naps > lively.naps, "{lively:?} vs {quiet:?}");
        assert!(lively.quacks > 2 * quiet.quacks, "{lively:?} vs {quiet:?}");
        assert!(
            lively.walked_s > 1.3 * quiet.walked_s,
            "{lively:?} vs {quiet:?}"
        );
    }

    /// A sociable duck left alone gets lonely and calls out; an aloof one hardly does.
    #[test]
    fn a_sociable_duck_calls_out_more() {
        let calls = |sociable: f64| {
            let mut bench = Bench::new(1);
            bench.brain.set_personality(Personality {
                sociable,
                ..Personality::default()
            });
            bench.brain.company = 0.5;
            for _ in 0..(20 * 60 * 50) {
                bench.tick(|_| {});
            }
            bench.brain.calls
        };
        let (warm, aloof) = (calls(0.9), calls(0.1));
        assert!(warm > aloof + 2, "sociable {warm} calls, aloof {aloof}");
    }

    /// With odometry believed, a wander bout walks to its goal and stops there — not short of it
    /// on the timer, not past it.
    #[test]
    fn a_wander_bout_walks_to_its_goal() {
        let mut bench = Bench::new(21);
        bench.brain.next_quack_in = 1e9;
        bench.brain.enter(State::Wander);
        let goal = bench.brain.goal.expect("a goal on entry");
        let start = goal[0].hypot(goal[1]);
        assert!(start >= 1.0, "a goal worth walking to: {start:.2} m");
        let mut closest = f64::MAX;
        while bench.brain.state() == State::Wander {
            bench.tick(|_| {});
            closest = closest.min((goal[0] - bench.pose[0]).hypot(goal[1] - bench.pose[1]));
        }
        assert!(closest < GOAL_REACHED_M, "ended {closest:.2} m short");
        assert!(bench.brain.bout.reached);
    }

    /// Where an obstacle stopped the duck, the next goal does not lead back.
    #[test]
    fn a_goal_avoids_where_the_way_was_shut() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 9);
        // A wall a little ahead in every direction but one: +y.
        for k in 0..16 {
            let a = std::f64::consts::TAU * k as f64 / 16.0;
            if (a - std::f64::consts::FRAC_PI_2).abs() > 1.0 {
                brain.blocked.push(([0.5 * a.cos(), 0.5 * a.sin()], 0.0));
            }
        }
        for _ in 0..20 {
            let goal = brain.pick_goal();
            assert!(goal[1] > 0.5, "goal {goal:?} goes through the wall");
        }
    }

    /// Every start from a standstill gets the kick, whatever stopped the duck before — the twin's
    /// gait does not get going below 0.25 m/s, and a bout that began after Chill used to inherit
    /// the last walk's timer and start at 0.2, standing still with `walk` on its label.
    #[test]
    fn every_walk_starts_with_a_kick() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 1);
        brain.cmd = [0.2, 0.0, 0.0];
        brain.walking_s = 10.0;
        assert_eq!(brain.walkable(0.2, 0.02), 0.2, "mid-walk: as asked");
        brain.cmd = [0.0; 3];
        assert_eq!(brain.walkable(0.2, 0.02), MAX_SPEED, "a start: the kick");
        brain.cmd = [0.3, 0.0, 0.0];
        for _ in 0..40 {
            brain.walkable(0.2, 0.02);
        }
        assert_eq!(
            brain.walkable(0.05, 0.02),
            MIN_WALK_VX,
            "never below what the gait walks at"
        );
    }

    /// No ToF at all must mean no walking — turning is fine, advancing blind is not.
    #[test]
    fn without_a_tof_the_duck_never_advances() {
        let mut bench = Bench::new(7);
        for _ in 0..(5 * 60 * 50) {
            let out = bench.tick(|w| w.obstacle = None);
            assert_eq!(
                out.cmd[0],
                0.0,
                "advanced blind in {:?}",
                bench.brain.state()
            );
        }
    }

    /// Something at beak distance ahead stops the walk and turns the duck away from it, toward
    /// the side the obstacle model said was clearer.
    #[test]
    fn an_obstacle_at_the_beak_turns_the_duck_away() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 3);
        brain.enter(State::Wander);
        let mut w = world([0.0; 3]);
        w.obstacle = Some(Obstacle {
            ahead_m: 0.10,
            drop_m: f64::INFINITY,
            away: -1.0,
            age_s: 0.0,
        });
        let out = look_then_turn(&mut brain, &w);
        assert!(out.cmd[2] < 0.0, "should turn right, got {}", out.cmd[2]);
    }

    /// Steps a stopped walk that has no way round, through its look left and right, to the turn away.
    fn look_then_turn(brain: &mut Brain, w: &World) -> Step {
        for _ in 0..200 {
            let out = brain.step(0.02, w);
            assert_eq!(out.cmd[0], 0.0, "never forward");
            if brain.state() != State::Wander {
                assert_eq!(brain.state(), State::TurnInPlace);
                return out;
            }
        }
        panic!("never turned away");
    }

    /// Picked up on its way from an edge and set down elsewhere, the duck does not go on running from
    /// an edge that is not there: in a test on a table it ran at the real one (2026-12-16).
    #[test]
    fn a_pick_up_forgets_the_edges() {
        let (mut brain, mut w) = wandering_by(&[], [0.0; 3], 0.0);
        w.obstacle = stopped_by(0.05, 0.05, 1.0);
        brain.step(0.02, &w);
        assert_eq!(brain.state(), State::BackOff);
        brain.picked_up();
        assert!(brain.edges.is_empty() && !brain.toward_edge(0.0));
        w.obstacle = clear_ahead();
        brain.step(0.02, &w);
        assert_eq!(brain.state(), State::LookAround);
    }

    /// Its goal to one side or behind, and something ahead, right at the beak or a little off: the duck
    /// turns to its goal at full rate, whichever side is clearer, and the walk is not over.
    #[test]
    fn it_turns_to_its_goal_whatever_is_ahead() {
        for ahead_m in [0.05, 0.16, 0.3] {
            for goal in [1.2, -1.2, 2.8] {
                let (mut brain, mut w) = wandering_by(&[], [0.0; 3], goal);
                w.obstacle = stopped_by(ahead_m, f64::INFINITY, -goal.signum());
                for _ in 0..50 {
                    let out = brain.step(0.02, &w);
                    assert_eq!(out.cmd, [0.0, 0.0, 0.9 * MAX_TURN * goal.signum()]);
                }
                assert_eq!(brain.state(), State::Wander);
            }
        }
    }

    /// Something in the way, and an open way to its left: the duck looks both ways standing, walks
    /// out to the left of it, and the walk to its goal goes on.
    #[test]
    fn it_walks_round_what_is_in_the_way() {
        let (mut brain, mut w) = wandering_by(&[], [0.0; 3], 0.0);
        w.obstacle = stopped_by(0.1, f64::INFINITY, 1.0);
        let mut yaws = (0.0f64, 0.0f64);
        let mut ways = Ways::default();
        for (i, way) in ways.0.iter_mut().enumerate() {
            let a = (i as f64 - 13.0) * 0.1;
            *way = Some(if a > 0.65 { f64::INFINITY } else { 0.1 });
        }
        w.ways = ways;
        for _ in 0..((LOOK_S / 0.02) as usize - 2) {
            let out = brain.step(0.02, &w);
            assert_eq!(out.cmd, [0.0; 3], "stands while it looks");
            yaws = (yaws.0.min(out.head[2]), yaws.1.max(out.head[2]));
        }
        assert!(yaws.0 < -0.5 && yaws.1 > 0.5, "both ways: {yaws:?}");
        let mut left = 0.0f64;
        for _ in 0..(12 * 50) {
            let out = brain.step(0.02, &w);
            if brain.state() != State::Wander {
                let left_m = (2.0 - w.pose[0]).hypot(w.pose[1]);
                assert!(left_m < GOAL_REACHED_M + 0.05, "ended {left_m} m short");
                break;
            }
            w.pose[2] += out.cmd[2] * 0.02;
            w.pose[0] += out.cmd[0] * w.pose[2].cos() * 0.02;
            w.pose[1] += out.cmd[0] * w.pose[2].sin() * 0.02;
            // It is 0.1 m past the beak of a duck at the start, and 0.2 m wide.
            let facing_it = w.pose[0] < 0.3 && w.pose[1] < 0.25 && w.pose[2].abs() < 0.5;
            w.obstacle = if facing_it { w.obstacle } else { clear_ahead() };
            left = left.max(w.pose[1]);
        }
        assert!(left > 0.25, "out to the left: {left}");
        assert!(w.pose[0] > 0.8, "and on: {:?}", w.pose);
    }

    /// The robot answers the next tick; the state stream says so the tick after. A pick that has
    /// not gone busy yet has not finished — the runtime read "idle" there as "done" in-process,
    /// where there was no round trip to wait for.
    #[test]
    fn a_ground_pick_is_finished_only_after_it_ran() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 11);
        brain.enter(State::GroundPick);
        let w = world([0.0; 3]);
        for _ in 0..45 {
            let out = brain.step(0.02, &w);
            assert!(!out.ground_pick, "standing still first");
            assert_eq!(out.cmd, [0.0; 3]);
        }
        let asked = (0..10).filter(|_| brain.step(0.02, &w).ground_pick).count();
        assert_eq!(asked, 1, "asks once");
        assert_eq!(
            brain.state(),
            State::GroundPick,
            "not running yet is not done"
        );
        let mut busy = w.clone();
        busy.busy = true;
        brain.step(0.02, &busy);
        brain.step(0.02, &w);
        assert_eq!(brain.state(), State::Chill, "ran, and is over");
    }

    /// Seated by someone else (the pad's D-pad down, then the pad let go): the brain adopts it as
    /// a nap and stands the robot back up in the end, rather than never asking.
    #[test]
    fn a_robot_left_seated_is_eventually_stood_up() {
        let mut bench = Bench::new(5);
        bench.sitting = true;
        let mut stood = false;
        for _ in 0..(60 * 50) {
            let out = bench.tick(|_| {});
            if out.sit_toggle && bench.sitting {
                stood = true;
                break;
            }
        }
        assert!(stood, "never asked to stand up");
    }

    /// A voice gets an answer, after a beat.
    #[test]
    fn a_voice_is_answered() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 13);
        // Silence the spontaneous quacks so the only chirp is the answer.
        brain.next_quack_in = 1e9;
        let mut w = world([0.0; 3]);
        w.heard = Some(Heard::Voice);
        brain.step(0.02, &w);
        w.heard = None;
        let answered = (0..100).any(|_| brain.step(0.02, &w).sound == Some(Sound::Chirp));
        assert!(answered);
    }

    /// A dot interrupts a wandering duck: laser on, hands off so `robotd` has the legs and head,
    /// and a chase that ends a couple of seconds after the dot goes.
    #[test]
    fn a_dot_is_chased_and_let_go_of() {
        let mut bench = Bench::new(3);
        bench.brain.enter(State::Wander);
        let out = bench.tick(|_| {});
        assert!(out.laser, "the laser is on while the duck could chase");
        let out = bench.tick(|w| {
            w.laser = Laser {
                on: true,
                dot: true,
            }
        });
        assert_eq!(bench.brain.state(), State::Laser);
        assert!(out.hands_off && out.cmd == [0.0; 3] && out.head == [0.0; 4]);
        for _ in 0..50 * 5 {
            bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                }
            });
        }
        assert_eq!(
            bench.brain.state(),
            State::Laser,
            "still chasing a dot in sight"
        );
        for _ in 0..(50.0 * (LASER_LOST_S + 0.5)) as usize {
            bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: false,
                }
            });
        }
        assert_eq!(
            bench.brain.state(),
            State::LookAround,
            "looking for where it went"
        );
    }

    /// Chasing tires the duck faster than walking. Tired, it switches the laser off and rests, and
    /// switches it back on only once it has rested.
    #[test]
    fn a_tired_duck_stops_chasing_and_plays_again_once_rested() {
        let mut bench = Bench::new(4);
        bench.brain.energy = 0.5;
        bench.brain.enter(State::Laser);
        let mut chased_s = 0.0;
        while bench.brain.state() == State::Laser {
            bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                }
            });
            chased_s += 0.02;
            assert!(chased_s < 60.0, "never tired of the dot");
        }
        // From 0.5 to the tired line at one unit per 50 s.
        assert!(
            (10.0..20.0).contains(&chased_s),
            "tired after {chased_s:.1} s"
        );
        assert_eq!(bench.brain.state(), State::Nap);
        let out = bench.tick(|w| {
            w.laser = Laser {
                on: true,
                dot: true,
            }
        });
        assert!(!out.laser, "the laser goes off for a nap after a chase");
        assert_ne!(
            bench.brain.state(),
            State::Laser,
            "a dot does not wake a napping duck"
        );
        // Rested and standing again (the bench's sit is cut short: a busy tick moves no energy).
        bench.busy_ticks = 0;
        bench.sit_flip_pending = false;
        bench.sitting = false;
        bench.brain.energy = LASER_RESTED_E + 0.05;
        bench.brain.enter(State::Chill);
        assert!(bench.tick(|_| {}).laser, "rested: the laser is back on");
    }

    /// A ball game with no ball around gives up after the search, and does not try again for a
    /// while — longer after every miss in a row.
    #[test]
    fn no_ball_around_backs_off() {
        let mut bench = Bench::new(5);
        bench.brain.enter(State::BallPlay);
        let out = bench.tick(|w| w.ball.on = true);
        assert!(out.soccer && !out.laser && out.hands_off);
        for _ in 0..(50.0 * (BALL_SEARCH_S + 1.0)) as usize {
            bench.tick(|w| w.ball.on = true);
        }
        assert_eq!(bench.brain.state(), State::LookAround);
        let first = bench.brain.ball_next_try - bench.brain.clock;
        assert!(
            (BALL_RETRY_S - 1.0..=BALL_RETRY_S).contains(&first),
            "{first}"
        );
        bench.brain.enter(State::BallPlay);
        for _ in 0..(50.0 * (BALL_SEARCH_S + 1.0)) as usize {
            bench.tick(|w| w.ball.on = true);
        }
        let second = bench.brain.ball_next_try - bench.brain.clock;
        assert!(
            second > 1.9 * first,
            "the second miss waits longer: {second} vs {first}"
        );
    }

    /// A game ends on enough kicks, with a cooldown before the next one, and leaves the duck a
    /// little bored of the ball.
    #[test]
    fn a_game_ends_and_the_ball_waits() {
        let mut bench = Bench::new(6);
        bench.brain.energy = 0.9;
        bench.brain.enter(State::BallPlay);
        let goal = bench.brain.ball_kick_goal;
        assert!((3..=8).contains(&goal));
        let mut kicks = 0;
        for i in 0..50 * 120 {
            if bench.brain.state() != State::BallPlay {
                break;
            }
            if i % (50 * 5) == 0 && i > 0 {
                kicks += 1;
            }
            let out = bench.tick(|w| {
                w.ball = Ball {
                    on: true,
                    seen: true,
                    kicks,
                }
            });
            if bench.brain.state() == State::BallPlay {
                assert!(out.soccer && out.hands_off);
            }
        }
        assert_ne!(bench.brain.state(), State::BallPlay, "the game ended");
        assert!(bench.brain.ball_boredom > 0.0);
        assert!(bench.brain.ball_next_try - bench.brain.clock >= 240.0);
        assert!(!bench.tick(|_| {}).soccer, "and soccer goes off");
    }

    /// Bored of the ball, the duck almost never picks it: the weight falls with boredom.
    #[test]
    fn a_bored_duck_rarely_picks_the_ball() {
        let count = |boredom: f64| {
            let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 7);
            brain.energy = 0.9;
            brain.ball_boredom = boredom;
            (0..20_000)
                .filter(|_| brain.pick_next_state(true, true, true) == State::BallPlay)
                .count()
        };
        let (fresh, bored) = (count(0.0), count(0.95));
        assert!(fresh > 500, "a fresh duck plays: {fresh}");
        assert!(bored * 10 < fresh, "a bored one hardly: {bored} vs {fresh}");
    }

    /// The first fix carries what was kept in odometry's frame into the map's: a place the duck
    /// dwelt in before the map knew it is the same place after.
    #[test]
    fn the_first_fix_moves_the_novelty_grid_into_the_map() {
        let mut bench = Bench::new(8);
        bench.brain.enter(State::Chill);
        for _ in 0..50 * 5 {
            bench.tick(|_| {});
        }
        assert!(bench.brain.visit_at(0.1, 0.1) > 4.0, "dwelt at the start");
        // The odometry origin sits at (10, -3) in the map, turned a quarter.
        let t = [10.0, -3.0, std::f64::consts::FRAC_PI_2];
        bench.tick(|w| w.map = MapFix::Known(t));
        assert!(bench.brain.in_map);
        let here = map::apply(t, [0.1, 0.1]);
        assert!(
            bench.brain.visit_at(here[0], here[1]) > 4.0,
            "the dwell moved with it"
        );
        assert!(
            bench.brain.visit_at(0.1, 0.1) < 1.0,
            "and left odometry's origin"
        );
        assert!(bench.brain.visits_in_map().is_some());
    }

    /// With a map, a wander bout that reaches its goal ends in a survey: standing still, the head
    /// sweeping both ways.
    #[test]
    fn a_goal_reached_is_surveyed() {
        let mut bench = Bench::new(9);
        bench.brain.next_quack_in = 1e9;
        let fix = |w: &mut World| w.map = MapFix::Known(map::IDENTITY);
        bench.tick(fix);
        bench.brain.enter(State::Wander);
        let mut ticks = 0;
        while bench.brain.state() == State::Wander {
            bench.tick(fix);
            ticks += 1;
            assert!(ticks < 50 * 60, "never arrived");
        }
        assert!(bench.brain.bout.reached, "the bout ended at its goal");
        assert_eq!(bench.brain.state(), State::Survey);
        let (mut left, mut right) = (false, false);
        while bench.brain.state() == State::Survey {
            let out = bench.tick(fix);
            assert_eq!(out.cmd, [0.0; 3], "a survey stands still");
            left |= out.head[2] > 0.5;
            right |= out.head[2] < -0.5;
        }
        assert!(left && right, "the head swept both ways");
    }

    /// Lost, the duck does not walk off: it surveys and turns, for a while — then lives again.
    #[test]
    fn a_lost_duck_surveys_in_place_then_gives_up_waiting() {
        let mut bench = Bench::new(10);
        bench.brain.energy = 1.0;
        bench.tick(|w| w.map = MapFix::Known(map::IDENTITY));
        bench.brain.enter(State::Wander);
        bench.tick(|w| w.map = MapFix::Lost);
        assert_eq!(
            bench.brain.state(),
            State::Survey,
            "stopped walking at once"
        );
        let start = bench.pose;
        let mut surveys = 0;
        let mut last = State::Survey;
        for _ in 0..(50.0 * (LOST_PATIENCE_S - 5.0)) as usize {
            bench.tick(|w| w.map = MapFix::Lost);
            let state = bench.brain.state();
            assert!(
                !matches!(state, State::Wander | State::Zoomies),
                "walked while lost"
            );
            if state == State::Survey && last != State::Survey {
                surveys += 1;
            }
            last = state;
        }
        assert!(surveys >= 5, "surveyed {surveys} times");
        let moved = (bench.pose[0] - start[0]).hypot(bench.pose[1] - start[1]);
        assert!(moved < 0.3, "stayed where it was lost: {moved:.2} m");
        let mut walked = false;
        for _ in 0..50 * 120 {
            bench.tick(|w| w.map = MapFix::Lost);
            walked |= bench.brain.state() == State::Wander;
        }
        assert!(walked, "past its patience, the duck walks again");
    }

    /// With a grid, goals keep off the walls it knows, and lean to where there is floor nobody has
    /// seen.
    #[test]
    fn goals_keep_off_known_walls_and_go_where_the_map_is_blank() {
        // 0.1 m cells, 8 m square, the robot in the middle. A wall runs north-south 1 m east of
        // it; west of it is all unknown; the rest is seen floor.
        let n = 80;
        let rows: Vec<String> = (0..n)
            .map(|_| {
                (0..n)
                    .map(|i| match i {
                        50 => '#',
                        0..30 => '?',
                        _ => '.',
                    })
                    .collect()
            })
            .collect();
        let rows: Vec<&str> = rows.iter().map(String::as_str).collect();
        let grid = map::tests::grid(&rows, 0.1);
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 11);
        let mut w = world([4.0, 4.0, 0.0]);
        w.map = MapFix::Known(map::IDENTITY);
        brain.step(0.02, &w);
        brain.set_grid(std::sync::Arc::new(grid));
        let mut west = 0;
        for _ in 0..200 {
            let g = brain.pick_goal();
            assert!(g[0] < 4.9, "a goal through or past the wall: {g:?}");
            west += usize::from(g[0] < 3.5);
        }
        assert!(
            west > 120,
            "the blank side wins most of the time: {west}/200"
        );
    }

    /// A dot ends a survey, as it ends the other standing states. Left out, the brain went on
    /// sweeping the head for the map while `robotd` walked the legs to the dot on the survey's zero
    /// twist. The map's check of where the duck is, cut short, comes after the chase instead.
    #[test]
    fn a_dot_interrupts_a_survey() {
        let mut bench = Bench::new(13);
        bench.brain.next_quack_in = 1e9;
        bench.tick(|w| w.map = MapFix::Known(map::IDENTITY));
        bench.brain.enter(State::Chill);
        let mut ticks = 0;
        while bench.brain.state() != State::Survey {
            bench.tick(|w| w.map = MapFix::Unsure);
            ticks += 1;
            assert!(ticks < 50 * 30, "the map's check never came");
        }
        bench.tick(|w| {
            w.map = MapFix::Unsure;
            w.laser = Laser {
                on: true,
                dot: true,
            }
        });
        assert_eq!(bench.brain.state(), State::Laser, "a dot ends a survey");
        assert!(
            bench.brain.survey_next,
            "and the check is owed for after the chase"
        );
        // The dot goes: the chase ends, and the check the dot cut short comes after it.
        let mut ticks = 0;
        while bench.brain.state() != State::Survey {
            bench.tick(|w| {
                w.map = MapFix::Unsure;
                w.laser = Laser {
                    on: true,
                    dot: false,
                }
            });
            ticks += 1;
            assert!(ticks < 50 * 60, "the owed check never came after the chase");
        }
        assert!(!bench.brain.survey_next, "and it is owed no longer");
    }

    /// A brace ends a chase. Left on, the laser kept the chase going through it, since a chase and
    /// a standing brace send the same zero twist, so the turning that drifted the duck backwards
    /// carried on into the wall.
    #[test]
    fn a_brace_ends_a_chase() {
        let dot = |w: &mut World| {
            w.laser = Laser {
                on: true,
                dot: true,
            };
            // Nothing clear ahead, so the brace stands rather than stepping away.
            w.obstacle = Some(Obstacle {
                ahead_m: REACT_M / 2.0,
                drop_m: f64::INFINITY,
                away: 1.0,
                age_s: 0.0,
            });
        };
        let mut bench = Bench::new(14);
        bench.brain.next_quack_in = 1e9;
        bench.tick(|_| {});
        bench.brain.enter(State::Laser);
        assert!(bench.tick(dot).laser, "chasing");
        bench.brain.enter(State::Brace);
        let out = bench.tick(dot);
        assert_eq!(
            bench.brain.state(),
            State::Brace,
            "a dot does not end a brace"
        );
        assert_eq!(out.cmd, [0.0; 3]);
        assert!(!out.laser, "the chase ends with the laser");
    }

    /// A dot wakes a napping duck — up at once, and after it once standing. A nap that is the rest
    /// after a chase is the exception: the laser is off for it, so nothing is seen.
    #[test]
    fn a_dot_wakes_a_napping_duck() {
        let mut bench = Bench::new(12);
        bench.brain.energy = 0.5;
        bench.brain.next_quack_in = 1e9;
        bench.brain.enter(State::Nap);
        // Sit down, and doze a few seconds.
        for _ in 0..50 * 5 {
            bench.tick(|_| {});
        }
        assert!(bench.sitting && bench.brain.state() == State::Nap);
        let out = bench.tick(|_| {});
        assert!(out.laser, "the laser stays on through an ordinary nap");
        let out = bench.tick(|w| {
            w.laser = Laser {
                on: true,
                dot: true,
            }
        });
        assert!(out.sit_toggle, "up at once");
        let mut chased = false;
        for _ in 0..50 * 5 {
            bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                }
            });
            chased |= bench.brain.state() == State::Laser;
        }
        assert!(chased, "standing, it went after the dot");
        assert!(!bench.sitting);
    }

    /// A friend arriving wakes a napping duck, which greets it once standing; a duck it does not
    /// know lets it sleep, and is still greeted if it wakes within the minute.
    #[test]
    fn a_friend_wakes_a_napping_duck() {
        let friend = ducks::Known {
            met: ducks::FRIEND_MEETINGS,
            ..ducks::Known::default()
        };
        let run = |id: u16| {
            let mut bench = Bench::new(12);
            bench.brain.feels = true;
            bench.brain.energy = 0.5;
            bench.brain.next_quack_in = 1e9;
            bench
                .brain
                .restore_ducks(std::collections::BTreeMap::from([(1, friend.clone())]));
            bench.brain.enter(State::Nap);
            bench.brain.state_dur = 1e9;
            for _ in 0..50 * 5 {
                bench.tick(|_| {});
            }
            assert!(bench.sitting && bench.brain.state() == State::Nap);
            let heard = [ducks::Heard {
                id,
                rssi: Some(-60),
                willing: false,
            }];
            let mut woke = false;
            let mut said = Vec::new();
            for k in 0..50 * 20 {
                let out = bench.tick(|w| {
                    w.unix = 10_000_000 + k / 50;
                    w.ducks = heard.to_vec();
                });
                woke |= out.sit_toggle;
                said.extend(out.emotion.map(|(name, _)| name));
            }
            (woke, said, bench.sitting)
        };
        let (woke, said, sitting) = run(1);
        assert!(woke && !sitting, "up for a friend");
        assert!(
            matches!(said.first(), Some(&("excited" | "laugh" | "yes_fast"))),
            "{said:?}"
        );
        let (woke, said, sitting) = run(2);
        assert!(!woke && sitting, "a stranger lets it sleep");
        assert!(said.is_empty(), "{said:?}");
    }

    /// A grid with a wall along x = 0 (one 10 cm column), seen floor east of it: a duck at x > 0
    /// facing +x has the wall behind it.
    fn wall_to_the_west() -> std::sync::Arc<Grid> {
        let rows: Vec<String> = (0..40)
            .map(|_| (0..40).map(|i| if i == 0 { '#' } else { '.' }).collect())
            .collect();
        let rows: Vec<&str> = rows.iter().map(String::as_str).collect();
        std::sync::Arc::new(map::tests::grid(&rows, 0.1))
    }

    /// A brain in the map, standing at `x` facing away from the wall to the west.
    fn by_the_wall(x: f64) -> (Brain, World) {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 13);
        let mut w = world([x, 2.0, 0.0]);
        w.map = MapFix::Known(map::IDENTITY);
        brain.step(0.02, &w);
        brain.set_grid(wall_to_the_west());
        brain.enter(State::Chill);
        (brain, w)
    }

    /// Drifting backwards towards a wall the map knows stops at once: whatever it was doing, the
    /// duck braces and steps forward onto floor the ToF sees clear — and never commands reverse.
    #[test]
    fn backing_into_a_known_wall_is_stopped() {
        let (mut brain, mut w) = by_the_wall(1.0);
        brain.enter(State::TurnInPlace);
        let mut braced_at = None;
        for i in 0..500 {
            // The gait drifting back at 10 cm/s, whatever was asked.
            w.pose[0] = 1.0 - 0.1 * 0.02 * f64::from(i);
            let out = brain.step(0.02, &w);
            assert!(out.cmd[0] >= 0.0, "never asks for reverse");
            if brain.state() == State::Brace {
                braced_at = Some(w.pose[0]);
                assert!(out.cmd[0] > 0.0, "steps forward onto clear floor");
                break;
            }
        }
        let at = braced_at.expect("braced before the wall");
        assert!(at > 0.1 + 0.2, "with room to spare: stopped at x = {at:.2}");
    }

    /// The step back a fetch lines up with is its own: braced against, it ended a fetch that was
    /// going well (robot, 2026-12-16).
    #[test]
    fn a_fetch_stepping_back_is_not_braced() {
        let (mut brain, mut w) = by_the_wall(0.4);
        brain.enter(State::Fetch);
        for i in 0..100 {
            w.pose[0] = 0.4 - 0.08 * 0.02 * f64::from(i);
            w.can_fetch = true;
            brain.step(0.02, &w);
            assert_ne!(brain.state(), State::Brace);
        }
    }

    /// A wall on the map right in front of the beak is no offer; the same range with no wall there is.
    #[test]
    fn a_wall_on_the_map_is_not_an_offer() {
        let (mut brain, mut w) = by_the_wall(0.3);
        w.pose[2] = std::f64::consts::PI;
        brain.step(0.02, &w);
        assert!(brain.wall_at_beak(0.12));
        w.pose[0] = 1.0;
        brain.step(0.02, &w);
        assert!(!brain.wall_at_beak(0.12));
    }

    /// A seated duck drifting back (sitting shifts the trunk) must not brace: otherwise the Nap
    /// and Brace checks trade the state every tick and the nap never runs.
    #[test]
    fn seated_nap_does_not_brace_on_backing() {
        let (mut brain, mut w) = by_the_wall(0.4);
        brain.enter(State::Nap);
        w.sitting = true;
        for i in 0..100 {
            w.pose[0] = 0.4 - 0.1 * 0.02 * f64::from(i);
            brain.step(0.02, &w);
            assert_eq!(brain.state(), State::Nap);
        }
        assert!(w.pose[0] < 0.25, "the bench does drift back, 20 cm in 2 s");
    }

    /// The trunk drifting back while seated must not carry into standing up: the first standing
    /// ticks would otherwise brace a duck that is standing still.
    #[test]
    fn standing_up_does_not_brace_on_the_seated_drift() {
        let (mut brain, mut w) = by_the_wall(0.4);
        brain.enter(State::Nap);
        w.sitting = true;
        for i in 0..100 {
            w.pose[0] = 0.4 - 0.1 * 0.02 * f64::from(i);
            brain.step(0.02, &w);
        }
        w.sitting = false;
        for _ in 0..10 {
            brain.step(0.02, &w);
            assert_ne!(brain.state(), State::Brace);
        }
    }

    /// Without a map nothing knows what is behind, so backing up is only logged.
    #[test]
    fn without_a_map_backing_up_is_only_logged() {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 14);
        let mut w = world([1.0, 2.0, 0.0]);
        brain.enter(State::Chill);
        for i in 0..200 {
            w.pose[0] = 1.0 - 0.1 * 0.02 * f64::from(i);
            brain.step(0.02, &w);
            assert_ne!(brain.state(), State::Brace);
        }
        assert!(brain.backing_logged);
    }

    /// With a wall close behind: no body pose that leans, and a turn creeps forward rather than
    /// pivoting where the policy would drift back into it.
    #[test]
    fn by_a_wall_no_leaning_and_turns_creep_forward() {
        let (mut brain, w) = by_the_wall(0.35);
        brain.energy = 0.9;
        for _ in 0..5000 {
            let next = brain.pick_next_state(true, true, false);
            assert!(!matches!(next, State::Stretch | State::Dance), "{next:?}");
        }
        brain.enter(State::TurnInPlace);
        let out = brain.step(0.02, &w);
        assert!(
            out.cmd[0] > 0.0 && out.cmd[2] != 0.0,
            "creeping turn: {:?}",
            out.cmd
        );

        // Far from it, a turn is a pivot again.
        let (mut brain, w) = by_the_wall(2.5);
        brain.enter(State::TurnInPlace);
        assert_eq!(brain.step(0.02, &w).cmd[0], 0.0);
    }

    /// A brain wandering at `pose` to a goal 2 m off, `goal` off its nose, with drops having
    /// stopped it a moment ago at each of `edges`.
    fn wandering_by(edges: &[[f64; 2]], pose: [f64; 3], goal: f64) -> (Brain, World) {
        let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 16);
        brain.edges = edges.iter().map(|&p| (p, 0.0)).collect();
        brain.last_pose = pose;
        brain.enter(State::Wander);
        let h = pose[2] + goal;
        brain.goal = Some([pose[0] + 2.0 * h.cos(), pose[1] + 2.0 * h.sin()]);
        (brain, world(pose))
    }

    /// Something `ahead_m` past the beak and a drop `drop_m` past it, the ToF's clear side `away`.
    fn stopped_by(ahead_m: f64, drop_m: f64, away: f64) -> Option<Obstacle> {
        Some(Obstacle {
            ahead_m,
            drop_m,
            away,
            age_s: 0.0,
        })
    }

    /// A drop that stops the duck is remembered just past its beak, in odometry's frame, and for
    /// `EDGE_S`. A wall is not.
    #[test]
    fn a_drop_that_stops_the_duck_is_remembered() {
        let (mut brain, mut w) = wandering_by(&[], [1.0, 2.0, 0.5], 0.0);
        w.map = MapFix::Known([5.0, -3.0, 1.0]);
        w.obstacle = stopped_by(0.05, f64::INFINITY, 1.0);
        look_then_turn(&mut brain, &w);
        assert!(brain.edges.is_empty(), "a wall: {:?}", brain.edges);

        // A drop 10 cm past the beak, behind something nearer.
        brain.enter(State::Wander);
        w.obstacle = stopped_by(0.05, 0.10, 1.0);
        brain.step(0.02, &w);
        let reach = crate::obstacle::BEAK_M + 0.10;
        let [p] = brain.edges[..] else {
            panic!("{:?}", brain.edges)
        };
        assert!(
            (p.0[0] - (1.0 + reach * 0.5f64.cos())).abs() < 1e-9,
            "{p:?}"
        );
        assert!(
            (p.0[1] - (2.0 + reach * 0.5f64.sin())).abs() < 1e-9,
            "{p:?}"
        );

        // One too far past whatever stopped the duck is not what stopped it.
        brain.enter(State::Wander);
        w.obstacle = stopped_by(0.05, 0.30, 1.0);
        brain.step(0.02, &w);
        assert_eq!(brain.edges.len(), 1);

        // Zoomies stop for it the same, and leave it.
        brain.enter(State::Zoomies);
        w.obstacle = stopped_by(0.0, 0.0, 1.0);
        brain.step(0.02, &w);
        assert_eq!(brain.state(), State::BackOff);
        assert_eq!(brain.edges.len(), 2);

        // The next one, after `EDGE_S`, finds them forgotten.
        brain.clock += EDGE_S + 1.0;
        brain.enter(State::Wander);
        brain.step(0.02, &w);
        assert_eq!(brain.edges.len(), 1);
    }

    /// The ToF sees floor again once the duck has turned a little, and the edge is still right
    /// there: no step until it is `EDGE_FACING_RAD` off the nose, within `EDGE_NEAR_M`, for
    /// `EDGE_S`. The map moving its frame does not move the edge.
    #[test]
    fn no_step_toward_an_edge_that_stopped_it() {
        let steps = |edges: &[[f64; 2]], yaw: f64, later: f64| {
            let (mut brain, mut w) = wandering_by(edges, [0.0, 0.0, yaw], 0.0);
            brain.clock = later;
            w.map = MapFix::Known([5.0, -3.0, 1.0]);
            brain.step(0.02, &w).cmd[0] > 0.0
        };
        assert!(steps(&[], 0.0, 0.0));
        for (yaw, free) in [(0.0, false), (1.25, false), (-1.25, false), (1.35, true)] {
            assert_eq!(steps(&[[0.3, 0.0]], yaw, 0.0), free, "edge {yaw} rad off");
        }
        assert!(!steps(&[[0.44, 0.0]], 0.0, 0.0));
        assert!(steps(&[[0.46, 0.0]], 0.0, 0.0), "out of reach");
        assert!(!steps(&[[0.3, 0.0]], 0.0, EDGE_S - 1.0));
        assert!(steps(&[[0.3, 0.0]], 0.0, EDGE_S + 1.0), "forgotten");
        // Edges on both sides, as on a plank: along it is free.
        let plank = [[0.0, 0.3], [0.0, -0.3]];
        assert!(steps(&plank, 0.0, 0.0));
        assert!(!steps(&plank, 0.4, 0.0));
        // Stops all along both edges of a corner: only the way straight out of it is free.
        let corner = [-1.11, 0.0, 0.785, 1.57, 2.68].map(|a: f64| [0.3 * a.cos(), 0.3 * a.sin()]);
        assert!(steps(&corner, -2.2, 0.0));
        assert!(!steps(&corner, -2.06, 0.0));
        // A wider one keeps the duck further off each side of it.
        let wide = [-1.0, 0.5, 2.48].map(|a: f64| [0.3 * a.cos(), 0.3 * a.sin()]);
        assert!(steps(&wide, -2.2, 0.0));
        assert!(!steps(&wide, -2.1, 0.0));
        // A tighter one leaves less, and no less than `EDGE_CORNER_RAD` off each.
        let tight = [-1.4, 0.0, 1.3, 2.68].map(|a: f64| [0.3 * a.cos(), 0.3 * a.sin()]);
        assert!(steps(&tight, -2.5, 0.0));
        assert!(!steps(&tight, -2.35, 0.0));
    }

    /// Facing an edge with a goal away from it, a wander pivots to the goal before it walks. A
    /// goal past the edge is given up, and the next one is not picked there.
    #[test]
    fn by_an_edge_a_wander_goes_for_a_goal_away_from_it() {
        // The edge 0.8 rad to the right of a duck facing 2 rad.
        let pose = [0.0, 0.0, 2.0];
        let edge = [[0.3 * 1.2f64.cos(), 0.3 * 1.2f64.sin()]];
        let (mut brain, w) = wandering_by(&edge, pose, 0.6);
        let out = brain.step(0.02, &w);
        assert_eq!(out.cmd[0], 0.0);
        assert_eq!(out.cmd[2], 0.9 * MAX_TURN, "pivoting left, to the goal");
        assert_eq!(brain.state(), State::Wander);

        // The same in the map's frame, wherever that puts the duck.
        let (mut brain, mut w) = wandering_by(&edge, pose, -0.3);
        w.map = MapFix::Known([5.0, -3.0, 1.0]);
        assert_eq!(brain.step(0.02, &w).cmd[0], 0.0);
        let [x, y, yaw] = brain.here();
        let off_the_nose = |g: [f64; 2]| (g[1] - y).atan2(g[0] - x) - yaw;
        let goal = brain.goal.unwrap();
        assert!(
            brain.state() != State::Wander || !brain.toward_edge(off_the_nose(goal)),
            "gave up on it: {:?} {goal:?}",
            brain.state()
        );
        for _ in 0..200 {
            let goal = brain.pick_goal();
            assert!(!brain.toward_edge(off_the_nose(goal)), "{goal:?}");
        }
    }

    /// Stopped by a wall with an edge remembered to one side, the duck turns to the other, whatever
    /// the ToF says of the sides. With that edge straight ahead the ToF picks.
    #[test]
    fn a_stop_by_an_edge_turns_away_from_it() {
        let turn = |edges_off: &[f64], away: f64| {
            let at: Vec<[f64; 2]> = edges_off
                .iter()
                .map(|a| [0.3 * a.cos(), 0.3 * a.sin()])
                .collect();
            let (mut brain, mut w) = wandering_by(&at, [0.0; 3], 0.0);
            w.obstacle = stopped_by(0.0, f64::INFINITY, away);
            look_then_turn(&mut brain, &w).cmd[2].signum()
        };
        assert_eq!(turn(&[1.5], 1.0), -1.0, "edge on the left: right");
        assert_eq!(turn(&[-1.5], -1.0), 1.0, "edge on the right: left");
        assert_eq!(turn(&[0.3], 1.0), -1.0);
        assert_eq!(turn(&[0.1], 1.0), 1.0, "edge ahead: the ToF's side");
        assert_eq!(turn(&[1.5, 0.0, 0.05, -0.05, 0.02], 1.0), -1.0);
        for away in [1.0, -1.0] {
            let sides = [std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2];
            assert_eq!(turn(&sides, away), away, "one on each side: the ToF's");
        }
    }

    /// A table, and a duck whose turns on the spot slide as the robot's do: 3 cm/s, whichever way.
    struct Table {
        bench: Bench,
        half: [f64; 2],
        slide: f64,
        since: f64,
        t: f64,
    }

    impl Table {
        fn new(seed: u64, half: [f64; 2]) -> Self {
            Self {
                bench: Bench::new(seed),
                half,
                slide: seed as f64 * 2.4,
                since: 0.0,
                t: 0.0,
            }
        }

        /// How far the floor goes from the duck, `a` off its nose.
        fn floor(&self, a: f64) -> f64 {
            let [x, y, yaw] = self.bench.pose;
            let (s, c) = (yaw + a).sin_cos();
            let along = |p: f64, d: f64, half: f64| {
                if d.abs() < 1e-6 {
                    f64::INFINITY
                } else {
                    ((half * d.signum() - p) / d).max(0.0)
                }
            };
            along(x, c, self.half[0]).min(along(y, s, self.half[1]))
        }

        fn spare(&self) -> f64 {
            let [x, y, _] = self.bench.pose;
            (self.half[0] - x.abs()).min(self.half[1] - y.abs())
        }

        fn tick(&mut self) -> Step {
            let footing = Footing {
                edges: (0..24)
                    .map(|k| f64::from(k) * std::f64::consts::TAU / 24.0)
                    .map(|a| (a, self.floor(a)))
                    .filter(|(_, d)| *d < 0.7)
                    .map(|(a, d)| [d * a.cos(), d * a.sin()])
                    .collect(),
                seen: true,
                ahead_m: self.floor(0.0).min(0.7),
            };
            let gap = (self.floor(0.0) - crate::obstacle::BEAK_M).max(0.0);
            let drop = if gap < 1.3 { gap } else { f64::INFINITY };
            let out = self.bench.tick(|w| {
                w.can_sit_stand = false;
                w.obstacle = stopped_by(drop, drop, 1.0);
                w.footing = footing.clone();
            });
            self.t += 0.02;
            if out.cmd[0].abs() < 0.05 && out.cmd[2].abs() > 0.05 {
                if self.t - self.since > 1.0 {
                    self.slide += 2.4;
                }
                self.since = self.t;
                self.bench.pose[0] += 0.03 * 0.02 * self.slide.cos();
                self.bench.pose[1] += 0.03 * 0.02 * self.slide.sin();
            }
            out
        }
    }

    /// The two falls of 2026-12-16, beside an edge and turning: half an hour on tables down to
    /// 80 by 70 cm, with the robot's own slide, and the trunk stays where its feet have floor.
    #[test]
    fn a_duck_that_slides_as_it_turns_stays_on_its_table() {
        for (seed, half) in [
            (1, [0.4, 0.35]),
            (2, [0.4, 0.35]),
            (3, [0.5, 0.4]),
            (4, [0.8, 0.6]),
            (5, [0.8, 0.6]),
            (6, [0.6, 0.6]),
        ] {
            let mut table = Table::new(seed, half);
            let mut walked = 0.0;
            for tick in 0..(5 * 60 * 50) {
                let out = table.tick();
                walked += out.cmd[0].abs() * 0.02;
                assert!(
                    table.spare() > 0.15,
                    "{half:?} seed {seed}: {:.2} m from the edge at {:.1} s, {:?}",
                    table.spare(),
                    f64::from(tick) * 0.02,
                    table.bench.brain.state()
                );
            }
            // On the smallest it has no room to turn, and stands.
            assert!(
                walked > 1.0 || half[0] < 0.5,
                "{half:?} seed {seed}: walked {walked:.1} m"
            );
        }
    }

    /// At an edge it steps straight back over what it has just walked before it turns. Set down
    /// there, with nothing known behind, it stands and calls.
    #[test]
    fn it_steps_back_from_an_edge_before_turning() {
        let mut table = Table::new(7, [0.6, 0.6]);
        table.bench.brain.energy = 0.9;
        for i in 0..25 {
            table.bench.brain.clock += 0.1;
            table.bench.brain.last_pose = [f64::from(i) * 0.01, 0.0, 0.0];
            table.bench.brain.lay_trail();
        }
        table.bench.pose = [0.32, 0.0, 0.0];
        table.bench.brain.enter(State::Wander);
        table.bench.brain.goal = Some([2.0, 0.0]);
        let mut back = 0.0;
        for _ in 0..(6 * 50) {
            let out = table.tick();
            assert!(
                out.cmd[2].abs() < 0.05 || table.spare() > TURN_CLEAR_M - 0.05 || out.cmd[0] != 0.0,
                "turned {:.2} m from the edge",
                table.spare()
            );
            back += (-out.cmd[0]).max(0.0) * 0.02;
        }
        assert!((0.05..=STEP_AWAY_M + 0.02).contains(&back), "{back:.2}");

        let mut table = Table::new(8, [0.22, 0.22]);
        table.bench.brain.enter(State::TurnInPlace);
        let mut called = false;
        for _ in 0..(4 * 50) {
            let out = table.tick();
            assert_eq!(out.cmd, [0.0; 3]);
            called |= out.sound.is_some();
        }
        assert!(called);
    }

    /// Set down facing the top of the stairs, nothing known behind: one short step back blind,
    /// then it turns away — not standing there for good (the robot, 2026-12-18). Only once there.
    #[test]
    fn set_down_facing_an_edge_it_steps_back_blind_once() {
        // 24 cm off: the shortest step. 10 cm off, as on the robot: as far as a tight turn needs.
        for (edge_m, most) in [(0.24, 0.15), (0.10, 0.22)] {
            let mut table = Table::new(9, [1.5, 1.5]);
            table.bench.brain.energy = 0.9;
            table.bench.pose = [1.5 - edge_m, 0.0, 0.0];
            table.bench.brain.picked_up();
            table.bench.brain.enter(State::TurnInPlace);
            let mut back = 0.0;
            let mut blind_steps = 0;
            // Each time it means to turn, as in a long stand there.
            for round in 0..3 {
                table.bench.brain.enter(State::TurnInPlace);
                let mut turned = 0.0;
                for _ in 0..(5 * 50) {
                    let was = table.bench.brain.blind_at;
                    let out = table.tick();
                    back += (-out.cmd[0]).max(0.0) * 0.02;
                    turned += out.cmd[2].abs() * 0.02;
                    if table.bench.brain.blind_at != was {
                        blind_steps += 1;
                    }
                }
                assert!(
                    round == 0 || turned > 0.5,
                    "{edge_m} m off, round {round}: turned {turned:.2} rad"
                );
            }
            assert_eq!(blind_steps, 1, "{edge_m} m off");
            assert!(
                (0.07..=most).contains(&back),
                "{edge_m} m off: backed {back:.2} m"
            );
        }

        // Having walked there itself and stood a minute, the way it came is still known.
        let mut brain = quiet_bench(1, 0.9).brain;
        for i in 0..25 {
            brain.last_pose = [f64::from(i) * 0.01, 0.0, 0.0];
            brain.on_foot_s += 0.1;
            brain.lay_trail();
        }
        brain.clock += 120.0;
        assert!(
            brain.trodden_behind() >= 0.2,
            "{:.2}",
            brain.trodden_behind()
        );
    }

    /// Where the floor beside it was never seen, it looks down before it turns, once.
    #[test]
    fn it_looks_at_the_floor_before_it_turns_on_it() {
        let mut bench = quiet_bench(3, 0.9);
        bench.brain.enter(State::TurnInPlace);
        bench.brain.turn_rate = 1.0;
        let unseen = |w: &mut World| w.footing = Footing::default();
        let mut looked = 0;
        let mut turned = 0;
        for _ in 0..(4 * 50) {
            let out = bench.tick(unseen);
            if bench.brain.look_down.is_some() {
                assert_eq!(out.cmd, [0.0; 3]);
                assert!(out.head[1] < -0.4, "{:?}", out.head);
                looked += 1;
            } else if out.cmd[2].abs() > 0.1 {
                turned += 1;
                assert!(looked > 0);
            }
        }
        assert!((looked as f64 * 0.02 - LOOK_S).abs() < 0.1, "{looked}");
        assert!(turned > 10, "{turned}");
    }

    /// Going back, it meets another edge: out between the two, not turning about there. With edges
    /// on every try it stands where it is.
    #[test]
    fn a_second_edge_on_the_way_back_sends_it_out_between_them() {
        let mut bench = quiet_bench(6, 0.9);
        bench.brain.enter(State::Wander);
        let drop = |w: &mut World| w.obstacle = stopped_by(0.1, 0.1, 1.0);
        bench.tick(drop);
        let first = bench.brain.back_to.unwrap();
        assert!(first[0] < -0.5, "no way back known: straight away from it");
        bench.pose[2] = 2.7;
        bench.tick(drop);
        assert_eq!(bench.brain.state(), State::BackOff);
        let to = bench.brain.back_to.unwrap();
        assert!(to[1] < -0.5, "{to:?}");
        for _ in 0..BACK_OFF_TRIES {
            if bench.brain.state() == State::BackOff {
                let to = bench.brain.back_to.unwrap();
                bench.pose[2] = to[1].atan2(to[0]);
                bench.tick(drop);
            }
        }
        assert_eq!(bench.brain.state(), State::LookAround);
        for _ in 0..(10 * 50) {
            assert_eq!(
                bench.tick(|_| {}).cmd,
                [0.0; 3],
                "{:?}",
                bench.brain.state()
            );
        }
    }

    /// Nothing else steps toward the edge either: not a turn's creep by a wall, not a brace, not
    /// zoomies, which end there and do not start.
    #[test]
    fn no_state_steps_toward_an_edge() {
        for edge in [false, true] {
            let by_the_edge = |brain: &mut Brain, w: &World| {
                if edge {
                    brain.edges = vec![([w.pose[0] + 0.3, w.pose[1]], brain.clock)];
                }
            };
            let (mut brain, w) = by_the_wall(0.35);
            by_the_edge(&mut brain, &w);
            for state in [State::TurnInPlace, State::Brace, State::Zoomies] {
                brain.enter(state);
                let out = brain.step(0.02, &w);
                assert_eq!(out.cmd[0] > 0.0, !edge, "{state:?} {:?}", out.cmd);
            }
            assert_eq!(
                brain.state() == State::Zoomies,
                !edge,
                "{:?}",
                brain.state()
            );

            let mut brain = Brain::new(MAX_SPEED, MAX_TURN, 18);
            let w = world([0.0; 3]);
            by_the_edge(&mut brain, &w);
            brain.energy = 1.0;
            let mut zoomed = false;
            for _ in 0..50 * 600 {
                brain.step(0.02, &w);
                brain.edges.iter_mut().for_each(|(_, at)| *at = brain.clock);
                zoomed |= brain.state() == State::Zoomies;
            }
            assert_eq!(zoomed, !edge);
        }
    }

    /// The map checking the duck after it sat by itself is one survey, not the stay-put of a duck
    /// that was carried off.
    #[test]
    fn a_check_after_a_sit_is_one_survey() {
        let mut bench = Bench::new(15);
        bench.brain.energy = 1.0;
        bench.tick(|w| w.map = MapFix::Known(map::IDENTITY));
        bench.brain.enter(State::Chill);
        let mut surveys = 0;
        let mut walked = false;
        let mut last = bench.brain.state();
        for _ in 0..50 * 60 {
            bench.tick(|w| w.map = MapFix::Unsure);
            let state = bench.brain.state();
            surveys += usize::from(state == State::Survey && last != State::Survey);
            walked |= state == State::Wander;
            last = state;
        }
        assert!(!bench.brain.lost_mode());
        assert!(surveys >= 1, "surveyed to settle it");
        assert!(walked, "and got on with its life");
    }

    /// Laser and soccer walk the duck from `robotd`, past the gate, so a drop ends them: the legs
    /// come back to `autod` that tick, the edge is remembered and the duck leaves it. Next
    /// to that edge neither starts again.
    #[test]
    fn a_drop_ends_the_chase_and_the_ball_game() {
        let on = |w: &mut World| {
            w.laser = Laser {
                on: true,
                dot: true,
            };
            w.ball.on = true;
            w.ball.seen = true;
        };
        for playing in [State::Laser, State::BallPlay] {
            let mut bench = Bench::new(7);
            bench.brain.enter(playing);
            assert!(bench.tick(on).hands_off, "{playing:?} drives");
            let out = bench.tick(|w| {
                on(w);
                w.obstacle = stopped_by(0.10, 0.10, 1.0);
            });
            assert_eq!(bench.brain.state(), State::BackOff, "{playing:?}");
            assert!(
                !out.hands_off && !out.laser && !out.soccer,
                "{playing:?}: the legs are back"
            );
            assert_eq!(out.cmd[0], 0.0);
            assert_eq!(bench.brain.edges_near().len(), 1, "{playing:?}");
            if playing == State::BallPlay {
                assert!(bench.brain.ball_next_try - bench.brain.clock >= BALL_RETRY_S - 0.1);
            }
            let mut near_ticks = 0;
            let mut laser_again = false;
            let stopped_at = bench.brain.clock;
            for _ in 0..50 * 40 {
                let out = bench.tick(|w| {
                    on(w);
                    w.obstacle = clear_ahead();
                });
                let near = !bench.brain.edges_near().is_empty();
                if near {
                    near_ticks += 1;
                    assert!(!out.laser && !out.hands_off, "{playing:?}: by the edge");
                } else if out.laser {
                    assert!(
                        playing == State::BallPlay
                            || bench.brain.clock - stopped_at >= LASER_EDGE_S,
                        "the laser waits after a chase that ended at an edge"
                    );
                    laser_again = true;
                }
            }
            assert!(near_ticks > 50, "{playing:?}: {near_ticks}");
            assert!(
                laser_again,
                "{playing:?}: away from the edge, the laser is back"
            );
        }
    }

    /// Off next to an edge, the laser comes back only well clear of it, not on and off along the
    /// line.
    #[test]
    fn the_laser_comes_back_only_well_clear_of_an_edge() {
        let mut bench = Bench::new(7);
        bench.brain.edges.push(([0.0, 0.0], 0.0));
        let at = |x: f64| move |w: &mut World| w.pose = [x, 0.0, 0.0];
        assert!(!bench.tick(at(0.3)).laser, "next to it");
        assert!(!bench.tick(at(0.5)).laser, "just past the near radius");
        assert!(bench.tick(at(0.7)).laser, "well clear");
        assert!(bench.tick(at(0.5)).laser, "and on again until near");
    }

    /// A seated duck does not walk, so a dot seen from a nap is no edge stop.
    #[test]
    fn a_seated_duck_is_not_stopped_at_an_edge() {
        let mut bench = Bench::new(7);
        bench.sitting = true;
        bench.brain.enter(State::Nap);
        let out = bench.tick(|w| {
            w.laser = Laser {
                on: true,
                dot: true,
            };
            w.obstacle = stopped_by(0.10, 0.10, 1.0);
        });
        assert_ne!(bench.brain.state(), State::TurnInPlace);
        assert_eq!(out.cmd[2], 0.0);
    }

    /// A wall is part of the game: the ball ends up against one, and a chase may run up to one.
    #[test]
    fn a_wall_does_not_end_the_chase_or_the_ball_game() {
        for playing in [State::Laser, State::BallPlay] {
            let mut bench = Bench::new(8);
            bench.brain.enter(playing);
            let out = bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                };
                w.ball.on = true;
                w.ball.seen = true;
                w.obstacle = stopped_by(0.05, f64::INFINITY, 1.0);
            });
            assert_eq!(bench.brain.state(), playing);
            assert!(out.hands_off);
        }
    }

    /// A drop ends a game however long ago the path ahead was looked at: the head follows the
    /// ball, and robotd walks on where the gate would have waited.
    #[test]
    fn a_drop_ends_the_ball_game_however_old_the_look_ahead() {
        for age_s in [0.0, STALE_S + 0.05, f64::INFINITY] {
            let mut bench = Bench::new(9);
            bench.brain.enter(State::BallPlay);
            bench.tick(|w| {
                w.ball.on = true;
                w.obstacle = Some(Obstacle {
                    age_s,
                    ..stopped_by(0.10, 0.10, 1.0).unwrap()
                });
            });
            assert_eq!(bench.brain.state(), State::BackOff, "{age_s} s old");
        }
    }

    /// Soccer steps sideways and back, where the ToF does not look: a game that comes back near
    /// an edge the duck stopped at ends, and it goes clear of it.
    #[test]
    fn a_game_that_comes_back_near_an_edge_ends() {
        for playing in [State::Laser, State::BallPlay] {
            let mut bench = Bench::new(11);
            bench.brain.enter(playing);
            bench.brain.edges = vec![([0.0, 0.3], bench.brain.clock)];
            let out = bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                };
                w.ball.on = playing == State::BallPlay;
            });
            assert_eq!(bench.brain.state(), State::BackOff, "{playing:?}");
            assert!(!out.hands_off);
            let to = bench.brain.back_to.unwrap();
            assert!(to[1] < -0.5, "{playing:?}: away from the edge on the left");
        }
    }

    /// The laser walks the duck to a dot in any state whose own twist is zero, not only in Laser.
    #[test]
    fn a_dot_past_an_edge_stops_a_surveying_duck() {
        let mut bench = Bench::new(12);
        bench.brain.enter(State::Survey);
        let out = bench.tick(|w| {
            w.laser = Laser {
                on: true,
                dot: true,
            };
            w.obstacle = stopped_by(0.10, 0.10, 1.0);
        });
        assert_eq!(bench.brain.state(), State::BackOff);
        assert!(!out.laser, "and the laser goes off");
    }

    /// One edge is one stop. robotd still says the laser is on with a dot for a few frames after
    /// the brain switches it off; each of those ticks used to take the legs back again, adding a
    /// hard stop and an edge every tick, until the duck was "boxed in" and spun on the spot at
    /// the edge.
    #[test]
    fn an_edge_held_in_view_is_one_stop() {
        let mut bench = Bench::new(15);
        bench.brain.next_quack_in = 1e9;
        bench.brain.enter(State::Laser);
        for tick in 0..50 {
            let out = bench.tick(|w| {
                w.laser = Laser {
                    on: true,
                    dot: true,
                };
                w.obstacle = stopped_by(0.10, 0.10, 1.0);
            });
            assert!(
                out.cmd[2].abs() < 1.5,
                "tick {tick}: no break-out spin at the edge"
            );
        }
        assert_eq!(bench.brain.edges.len(), 1, "one edge for one stop");
        assert!(
            bench.brain.stop_heat < 2.0,
            "heat {}",
            bench.brain.stop_heat
        );
    }

    /// The duck does not pick a ball game next to an edge it stopped at: soccer steps sideways
    /// and back, where the ToF does not look.
    #[test]
    fn no_ball_game_next_to_an_edge() {
        let games = |edge: bool| {
            let mut bench = Bench::new(10);
            bench.brain.ball_next_try = 0.0;
            let mut games = 0;
            for _ in 0..50 * 6000 {
                bench.brain.energy = 1.0;
                bench.brain.ball_boredom = 0.0;
                if edge {
                    let [x, y, _] = bench.pose;
                    bench.brain.edges = vec![([x + 0.2, y], bench.brain.clock)];
                }
                let was = bench.brain.state();
                bench.tick(|w| w.obstacle = clear_ahead());
                if bench.brain.state() == State::BallPlay {
                    games += usize::from(was != State::BallPlay);
                    bench.brain.enter(State::Chill);
                    bench.brain.ball_next_try = 0.0;
                }
            }
            games
        };
        assert!(games(false) > 0, "the bench plays at all");
        assert_eq!(games(true), 0);
    }

    /// A small compact object at `xy`, seen enough to be believed.
    fn lego(xy: [f64; 2]) -> Thing {
        Thing {
            xy,
            seen: true,
            clipped: false,
            looks: 20,
            score: 0.8,
            shape: Some((1.2, 0.03)),
            colour: None,
        }
    }

    /// A duck in the mood for an object, quiet otherwise.
    fn keen(seed: u64) -> Bench {
        let mut bench = quiet_bench(seed, 0.9);
        bench.brain.fetch_next = 0.0;
        bench
    }

    /// Ticks until the brain asks for the fetch of an object ahead; the ticks it took.
    fn asks(bench: &mut Bench, thing: Thing, secs: f64) -> Option<usize> {
        (0..(secs / 0.02) as usize).find(|_| bench.tick(|w| w.object = Some(thing)).fetch)
    }

    /// Asks, runs a fetch of `secs` with the robot busy, and ends it.
    fn fetches(bench: &mut Bench, held: bool) {
        asks(bench, lego([bench.pose[0] + 0.5, bench.pose[1]]), 20.0).expect("a fetch");
        for _ in 0..200 {
            let out = bench.tick(|w| {
                w.busy = true;
                w.fetch.running = true;
            });
            assert!(out.fetch && out.hands_off && !out.laser);
            assert_eq!(out.mouth, 0.0);
        }
        bench.tick(|w| w.fetch.held = held);
    }

    /// Nothing that would abort a fetch is still going when it is asked for, and nothing the
    /// brain sends during one would.
    #[test]
    fn a_fetch_waits_for_the_laser_and_then_sends_nothing() {
        let mut bench = keen(3);
        for _ in 0..100 {
            let out = bench.tick(|w| {
                w.object = Some(lego([0.5, 0.0]));
                w.laser.on = true;
            });
            assert!(!out.fetch, "the laser is still on");
        }
        assert_eq!(bench.brain.state(), State::Fetch);
        let out = bench.tick(|_| {});
        assert!(out.fetch && !out.laser && !out.soccer && !out.body_active);
        assert_eq!((out.cmd, out.head, out.mouth), ([0.0; 3], [0.0; 4], 0.0));
    }

    #[test]
    fn only_small_believed_objects_are_fetched() {
        let good = lego([0.5, 0.0]);
        assert!(asks(&mut keen(4), good, 20.0).is_some());
        for (why, bad) in [
            (
                "longer than a pen",
                Thing {
                    shape: Some((8.0, 0.30)),
                    colour: None,
                    ..good
                },
            ),
            (
                "big",
                Thing {
                    shape: Some((1.2, 0.12)),
                    colour: None,
                    ..good
                },
            ),
            (
                "no shape",
                Thing {
                    shape: None,
                    colour: None,
                    ..good
                },
            ),
            ("a look or two", Thing { looks: 2, ..good }),
            ("unsure", Thing { score: 0.4, ..good }),
            (
                "cut off",
                Thing {
                    clipped: true,
                    ..good
                },
            ),
            (
                "remembered",
                Thing {
                    seen: false,
                    ..good
                },
            ),
        ] {
            assert!(asks(&mut keen(4), bad, 20.0).is_none(), "{why}");
        }
    }

    /// What it cannot stand it does not fetch; what it loves it fetches as soon as the floor of
    /// 30 s allows, even playing little. The duck as written loves yellow and hates purple.
    #[test]
    fn it_fetches_what_it_loves_and_not_what_it_hates() {
        let coloured = |c| Thing {
            colour: Some(c),
            ..lego([0.5, 0.0])
        };
        assert!(asks(&mut keen(4), coloured(Colour::Purple), 20.0).is_none());
        assert!(asks(&mut keen(4), coloured(Colour::Yellow), 20.0).is_some());
        let lazy = |seed| {
            let mut bench = keen(seed);
            bench.brain.set_personality(Personality {
                playful: 0.1,
                ..Personality::default()
            });
            // 42 s since the last one: past the floor, short of what a duck this lazy waits.
            bench.brain.fetch_next = bench.brain.clock + 10.0;
            bench
        };
        assert!(asks(&mut lazy(4), coloured(Colour::Green), 5.0).is_none());
        assert!(asks(&mut lazy(4), coloured(Colour::Yellow), 5.0).is_some());
    }

    /// What it loves it goes back to smell; an ordinary thing is smelled once.
    #[test]
    fn it_goes_back_to_what_it_loves() {
        let sniffs = |colour| {
            let mut bench = keen(8);
            bench.brain.feels = true;
            bench.brain.sniff_next = 0.0;
            bench.brain.fetch_next = 1e9;
            let at = [bench.pose[0] + 0.8, bench.pose[1]];
            let pen = Thing {
                shape: Some((6.0, 0.14)),
                colour: Some(colour),
                ..lego(at)
            };
            let (mut n, mut delighted) = (0, false);
            for _ in 0..(150 * 50) {
                let out = bench.tick(|w| w.object = Some(pen));
                n += usize::from(out.ground_pick);
                delighted |= matches!(out.emotion, Some(("excited" | "laugh" | "yes_fast", _)));
            }
            (n, delighted)
        };
        assert_eq!(sniffs(Colour::Green).0, 1);
        let (n, delighted) = sniffs(Colour::Yellow);
        assert!(n >= 2, "smelled {n} times");
        assert!(delighted);
    }

    /// One it cannot stand, put down in front of it: a "no", and it does not go near it.
    #[test]
    fn it_says_no_to_what_it_hates() {
        let said = (0..20)
            .filter(|&seed| {
                let mut bench = keen(seed);
                bench.brain.feels = true;
                bench.brain.sniff_next = 1e9;
                bench.brain.fetch_next = 1e9;
                bench.brain.enter(State::Chill);
                bench.brain.state_dur = 1e9;
                for _ in 0..200 {
                    bench.tick(|_| {});
                }
                let [x, y, yaw] = bench.pose;
                let thing = Thing {
                    colour: Some(Colour::Purple),
                    ..lego([x + 0.8 * yaw.cos(), y + 0.8 * yaw.sin()])
                };
                let mut no = false;
                for _ in 0..300 {
                    let out = bench.tick(|w| w.object = Some(thing));
                    assert_ne!(bench.brain.state(), State::Sniff, "seed {seed}");
                    no |= matches!(out.emotion, Some(("no" | "defiant" | "mock", _)));
                }
                no
            })
            .count();
        // A thing put down is news three times in five (`an_object_thrown_in_front_of_it_is_investigated`),
        // and news it hates gets its "no" eight times in ten.
        assert!(said >= 6, "{said} of 20 said no");
    }

    /// What caught its eye is photographed a moment later, standing still; not twice within the
    /// gap, not in its first minutes, not in the dark, and only some of the time.
    #[test]
    fn it_takes_a_photo_of_what_caught_its_eye() {
        let shots = |dark: bool, seed: u64| {
            let mut bench = quiet_bench(seed, 0.9);
            bench.brain.enter(State::Chill);
            bench.brain.state_dur = 1e9;
            bench.brain.night.dark = dark;
            bench.brain.want_photo("too early");
            let mut taken = Vec::new();
            for k in 0..(20 * 60 * 50) {
                if k % (30 * 50) == 0 {
                    bench.brain.want_photo("a duck");
                }
                if let Some(why) = bench.tick(|_| {}).photo {
                    taken.push((bench.brain.clock, why));
                }
            }
            taken
        };
        let mut all = 0;
        for seed in 0..6 {
            let taken = shots(false, seed);
            assert!(
                taken.iter().all(|(t, _)| *t >= PHOTO_FIRST_S),
                "seed {seed}: {taken:?}"
            );
            assert!(
                taken
                    .windows(2)
                    .all(|w| w[1].0 - w[0].0 >= PHOTO_GAP_S / 2.0),
                "seed {seed}: {taken:?}"
            );
            assert!(taken.iter().all(|(_, why)| *why == "a duck"));
            all += taken.len();
            assert!(shots(true, seed).is_empty(), "seed {seed}: in the dark");
        }
        // Twenty minutes, a moment every 30 s: about one every ten minutes after the first three.
        assert!((6..=14).contains(&all), "{all} photos in 6 runs");
    }

    /// Walking, it waits to stand before it takes the photo, and lets the moment go if it never does.
    #[test]
    fn a_photo_waits_for_the_duck_to_stand_still() {
        let mut bench = quiet_bench(2, 0.9);
        bench.brain.photo_next = 0.0;
        bench.brain.photo_due = Some(("a duck", 0.0, 3.0));
        bench.brain.cmd = [0.2, 0.0, 0.0];
        let world = world(bench.pose);
        assert_eq!(bench.brain.photo_now(&world), None, "walking");
        bench.brain.cmd = [0.0; 3];
        assert_eq!(bench.brain.photo_now(&world), Some("a duck"));
        bench.brain.photo_due = Some(("a duck", 0.0, -1.0));
        assert_eq!(bench.brain.photo_now(&world), None, "the moment passed");
        assert!(bench.brain.photo_due.is_none());
    }

    /// A friend arriving gets a delighted hello, a stranger a curious look round, and a friend
    /// that stayed a while and left a sigh.
    #[test]
    fn it_greets_the_ducks_it_knows() {
        let friend = ducks::Known {
            met: ducks::FRIEND_MEETINGS,
            ..ducks::Known::default()
        };
        let felt = |id: u16, stay_s: usize| {
            let mut bench = feeling(5);
            bench
                .brain
                .restore_ducks(std::collections::BTreeMap::from([(1, friend.clone())]));
            let mut said = Vec::new();
            let heard = [ducks::Heard {
                id,
                rssi: Some(-60),
                willing: false,
            }];
            for k in 0..(stay_s + 60) * 50 {
                let here = k < stay_s * 50;
                let out = bench.tick(|w| {
                    w.unix = 10_000_000 + (k / 50) as u64;
                    if here {
                        w.ducks = heard.to_vec();
                    }
                });
                if let Some((name, _)) = out.emotion {
                    said.push(name);
                }
            }
            said
        };
        let with_friend = felt(1, 120);
        assert!(
            matches!(
                with_friend.first(),
                Some(&("excited" | "laugh" | "yes_fast"))
            ),
            "{with_friend:?}"
        );
        assert_eq!(with_friend.last(), Some(&"sad"), "{with_friend:?}");
        let stranger = felt(2, 120);
        assert!(
            matches!(stranger.first(), Some(&("curious" | "mmh"))),
            "{stranger:?}"
        );
        assert!(!stranger.contains(&"sad"), "{stranger:?}");
    }

    /// The pen of 2026-12-16, 8.6 times as long as wide.
    #[test]
    fn a_pen_is_tried() {
        let pen = Thing {
            shape: Some((8.64, 0.1093)),
            colour: None,
            ..lego([0.5, 0.0])
        };
        assert!(asks(&mut keen(4), pen, 20.0).is_some());
    }

    /// Half out of the picture, the head goes to it, down and to its side, and once it is whole
    /// it is fetched.
    #[test]
    fn half_out_of_the_picture_it_is_looked_at_then_fetched() {
        for side in [-1.0, 1.0] {
            let mut bench = keen(4);
            let cut = Thing {
                clipped: true,
                ..lego([0.35, 0.15 * side])
            };
            let peers = (0..1000).any(|_| {
                bench.tick(|w| w.object = Some(cut));
                bench.brain.peering().is_some()
            });
            assert!(peers);
            for _ in 0..40 {
                bench.tick(|w| w.object = Some(cut));
            }
            let head = bench.tick(|w| w.object = Some(cut)).head;
            assert!(head[1] < -0.2 && head[2] * side > 0.1, "{head:?}");
            assert!(
                asks(
                    &mut bench,
                    Thing {
                        clipped: false,
                        ..cut
                    },
                    2.0
                )
                .is_some()
            );
        }
    }

    /// Something in the way for a moment does not end a walk to smell something.
    #[test]
    fn a_sniff_waits_for_the_way_to_clear() {
        let mut bench = keen(4);
        bench.brain.fetch_next = 1e9;
        bench.brain.sniff_at = Some([1.0, 0.0]);
        bench.brain.enter(State::Sniff);
        let shut = |w: &mut World| {
            w.obstacle = Some(Obstacle {
                ahead_m: 0.14,
                ..clear_ahead().unwrap()
            });
        };
        for _ in 0..75 {
            assert_eq!(bench.tick(shut).cmd, [0.0; 3]);
        }
        assert_eq!(bench.brain.state(), State::Sniff);
        bench.tick(|_| {});
        assert!(bench.tick(|_| {}).cmd[0] > 0.0);
        for _ in 0..75 {
            bench.tick(shut);
        }
        assert_ne!(
            bench.brain.state(),
            State::Sniff,
            "it does not wait forever"
        );
    }

    /// An edge stops it: back the way it came, well clear, and not by turning about at the edge.
    #[test]
    fn it_leaves_an_edge_the_way_it_came() {
        let mut bench = quiet_bench(6, 0.9);
        bench.brain.enter(State::Wander);
        for k in 0..30 {
            bench.pose = [0.05 * f64::from(k), 0.0, 0.0];
            bench.brain.last_pose = bench.pose;
            bench.brain.lay_trail();
        }
        let edge = bench.pose;
        bench.tick(|w| {
            w.obstacle = Some(Obstacle {
                ahead_m: 0.1,
                drop_m: 0.1,
                ..clear_ahead().unwrap()
            });
        });
        assert_eq!(bench.brain.state(), State::BackOff);
        for _ in 0..(10 * 50) {
            bench.tick(|_| {});
            assert!(bench.pose[0] <= edge[0] + 0.01, "toward the edge");
            if bench.brain.state() != State::BackOff {
                break;
            }
        }
        assert!(edge[0] - bench.pose[0] > 0.4, "{:?}", bench.pose);
    }

    /// Only their legs in the picture, it looks up at their face, and back down if that loses them.
    #[test]
    fn it_looks_up_at_a_person_not_at_their_legs() {
        let mut bench = quiet_bench(5, 0.9);
        bench.brain.enter(State::LookAround);
        bench.brain.state_dur = 1e9;
        let mut legs = person_at(0.9, 0.0);
        legs[0].z = 0.15;
        let mut pitch = 0.0;
        for k in 0..150 {
            if k % 12 == 0 {
                bench.brain.see(&legs);
            }
            bench.brain.state = State::LookAround;
            pitch = bench.tick(|_| {}).head[1];
        }
        assert!(pitch > 0.6, "{pitch:.2}");
        for _ in 0..100 {
            bench.brain.state = State::LookAround;
            pitch = bench.tick(|_| {}).head[1];
        }
        assert!(pitch < 0.4, "{pitch:.2}");
    }

    /// Stopped by something on every try, with somebody there all along: it shows it to them and puts
    /// it down, rather than standing there starting over (a robot did for 14 s, 2026-12-16).
    #[test]
    fn stopped_on_every_try_it_puts_it_down_for_them() {
        let mut bench = keen(5);
        fetches(&mut bench, true);
        let who = [bench.pose[0] + 2.5, bench.pose[1]];
        let (mut carries, mut was) = (0, State::Carry);
        for k in 0..(30 * 50) {
            if k % 12 == 0 {
                bench.brain.see(&person_at(who[0], who[1]));
            }
            bench.tick(|w| {
                w.obstacle = Some(Obstacle {
                    ahead_m: 0.1,
                    ..clear_ahead().unwrap()
                });
            });
            let now = bench.brain.state();
            carries += usize::from(now == State::Carry && was != now);
            was = now;
            if now == State::PutDown {
                break;
            }
        }
        assert_eq!(was, State::PutDown);
        assert!(bench.brain.give_to.is_some() && carries <= 4, "{carries}");
    }

    /// Most gifts are not run off with.
    #[test]
    fn it_runs_off_with_some_gifts_only() {
        let ran = (0..60)
            .filter(|&seed| {
                let mut mouth = 0.0;
                given(seed, &mut mouth).brain.state() == State::RunOff
            })
            .count();
        assert!((8..30).contains(&ran), "{ran} of 60");
    }

    /// Held, with a person in view: walked over, looked up at with the beak shut on it and a
    /// quack, put down, then looked up at again with a quack.
    #[test]
    fn it_brings_the_object_to_a_person_looks_up_and_quacks() {
        let mut bench = keen(5);
        fetches(&mut bench, true);
        assert_eq!(bench.brain.state(), State::Carry);
        let who = [bench.pose[0] + 1.5, bench.pose[1] + 0.2];
        let (mut showed, mut dropped, mut proud) = (false, false, false);
        for k in 0..(60 * 50) {
            if k % 12 == 0 {
                bench.brain.see(&person_at(who[0], who[1]));
            }
            let before = bench.brain.holding.is_some();
            let out = bench.tick(|_| {});
            let state = bench.brain.state();
            if before && bench.brain.holding.is_some() {
                assert_eq!(out.mouth, 0.0, "the beak opened in {state:?}");
                assert!(!out.laser);
            }
            if state == State::PutDown {
                assert_eq!(out.cmd, [0.0; 3]);
                let quack = out.sound == Some(Sound::Chirp);
                showed |= quack && !dropped && out.head[1] > 0.3;
                proud |= quack && dropped && out.head[1] > 0.3;
                dropped |= out.mouth == 1.0;
            } else if dropped {
                break;
            }
        }
        assert!(showed, "looked up and quacked with it");
        assert!(dropped, "put it down");
        assert!(proud, "and quacked up at them again");
        let left = (who[0] - bench.pose[0]).hypot(who[1] - bench.pose[1]);
        assert!(left < 0.7, "at their feet: {left:.2} m");
        assert!(bench.brain.holding.is_none());
        // What it just put down is not gone for again, and nothing else is for five minutes.
        let at = [bench.pose[0] + 0.15, bench.pose[1]];
        assert!(asks(&mut bench, lego(at), 200.0).is_none());
    }

    /// The map losing the duck during the grasp does not keep the object from somebody in view.
    #[test]
    fn lost_in_the_map_it_still_brings_the_object() {
        let mut bench = keen(5);
        bench.tick(|w| w.map = MapFix::Known(map::IDENTITY));
        fetches(&mut bench, true);
        let who = [bench.pose[0] + 1.5, bench.pose[1] + 0.2];
        for k in 0..(60 * 50) {
            if k % 12 == 0 {
                bench.brain.see(&person_at(who[0], who[1]));
            }
            bench.tick(|w| w.map = MapFix::Lost);
            if bench.brain.state() == State::PutDown {
                break;
            }
        }
        assert!(bench.brain.lost_mode());
        assert!(bench.brain.give_to.is_some(), "given to them");
        let left = (who[0] - bench.pose[0]).hypot(who[1] - bench.pose[1]);
        assert!(left < 0.7, "at their feet: {left:.2} m");
    }

    /// A duck in view gets the object when there is no person, and the beak drops it level.
    #[test]
    fn it_brings_the_object_to_another_duck() {
        let mut bench = keen(5);
        fetches(&mut bench, true);
        let who = [bench.pose[0] + 1.5, bench.pose[1] + 0.2];
        for k in 0..(60 * 50) {
            if k % 12 == 0 {
                let mut duck = person_at(who[0], who[1]);
                duck[0].label = "duck".into();
                duck[0].z = 0.0;
                bench.brain.see(&duck);
            }
            bench.tick(|w| w.map = MapFix::Lost);
            if bench.brain.state() == State::PutDown {
                break;
            }
        }
        assert!(bench.brain.give_to.is_some() && bench.brain.give_duck);
        let left = (who[0] - bench.pose[0]).hypot(who[1] - bench.pose[1]);
        assert!(left < 0.7, "at their feet: {left:.2} m");
    }

    /// Lost with nobody in view, it keeps its head up for somebody rather than surveying.
    #[test]
    fn lost_with_an_object_it_looks_for_somebody() {
        let mut bench = keen(6);
        fetches(&mut bench, true);
        while bench.brain.holding.is_some() {
            bench.tick(|w| w.map = MapFix::Lost);
            assert_ne!(bench.brain.state(), State::Survey);
        }
    }

    /// Content with company, it still goes after somebody who moves; not after one who stands.
    #[test]
    fn it_follows_somebody_who_moves_however_content() {
        for moves in [true, false] {
            let mut bench = quiet_bench(3, 0.9);
            bench.brain.company = 1.0;
            bench.brain.enter(State::LookAround);
            bench.brain.state_dur = 1e9;
            let mut went = false;
            for k in 0..(12 * 50) {
                if k % 12 == 0 {
                    let y = if moves {
                        -0.6 + 0.1 * f64::from(k / 12)
                    } else {
                        0.0
                    };
                    bench.brain.see(&person_at(1.6, y.min(0.8)));
                }
                bench.tick(|_| {});
                went |= bench.brain.state() == State::Approach;
            }
            assert_eq!(went, moves, "moves: {moves}");
        }
    }

    /// Nobody is gone over to from memory alone.
    #[test]
    fn it_does_not_set_off_to_somebody_out_of_sight() {
        let mut bench = quiet_bench(3, 0.9);
        bench.brain.company = 0.0;
        bench.brain.energy = 0.0;
        for k in 0..100 {
            if k % 12 == 0 {
                bench.brain.see(&person_at(1.6, 0.0));
            }
            bench.tick(|_| {});
        }
        for _ in 0..100 {
            bench.tick(|_| {});
        }
        bench.brain.energy = 0.9;
        for _ in 0..100 {
            bench.tick(|_| {});
            assert_ne!(bench.brain.state(), State::Approach);
        }
    }

    /// A long thing it does not fetch is walked up to and smelled, and not again soon.
    #[test]
    fn an_object_it_does_not_fetch_is_smelled() {
        let mut bench = keen(8);
        bench.brain.sniff_next = 0.0;
        bench.brain.fetch_next = 1e9;
        let at = [bench.pose[0] + 0.8, bench.pose[1]];
        let pen = Thing {
            shape: Some((6.0, 0.14)),
            colour: None,
            ..lego(at)
        };
        let mut sniffs = 0;
        let mut near = f64::MAX;
        for _ in 0..(120 * 50) {
            let was = bench.brain.state();
            let out = bench.tick(|w| w.object = Some(pen));
            if out.ground_pick {
                sniffs += 1;
                near = (at[0] - bench.pose[0]).hypot(at[1] - bench.pose[1]);
                assert_eq!(was, State::GroundPick);
            }
            assert!(!out.fetch);
        }
        assert_eq!(sniffs, 1);
        assert!((0.10..0.22).contains(&near), "nose at it: {near:.2} m");
    }

    /// Something thrown in front of a duck standing still is gone to whatever it did lately; the
    /// same thing come into view because the head turned is not.
    #[test]
    fn an_object_thrown_in_front_of_it_is_investigated() {
        let went = |turned: bool| {
            (0..40)
                .filter(|&seed| {
                    let mut bench = keen(seed);
                    bench.brain.sniff_next = 1e9;
                    bench.brain.fetch_next = 1e9;
                    bench.brain.enter(State::Chill);
                    bench.brain.state_dur = 1e9;
                    for _ in 0..200 {
                        bench.tick(|_| {});
                    }
                    if turned {
                        for g in &mut bench.brain.gazes {
                            g.1 += 1.0;
                        }
                    }
                    let [x, y, yaw] = bench.pose;
                    let at = [x + 0.8 * yaw.cos(), y + 0.8 * yaw.sin()];
                    (0..100).any(|_| {
                        bench.tick(|w| w.object = Some(lego(at)));
                        bench.brain.state() == State::Sniff
                    })
                })
                .count()
        };
        let (thrown, turned) = (went(false), went(true));
        assert!(thrown >= 24, "{thrown} of 40");
        assert_eq!(turned, 0);
    }

    /// Two things lying there, reported by turns, are news once each at most.
    #[test]
    fn two_objects_by_turns_are_not_thrown_again_and_again() {
        let mut bench = keen(3);
        bench.brain.sniff_next = 1e9;
        bench.brain.fetch_next = 1e9;
        let [x, y, yaw] = bench.pose;
        let at = |b: f64| [x + 0.8 * (yaw + b).cos(), y + 0.8 * (yaw + b).sin()];
        let mut news = 0;
        for k in 0..(60 * 50) {
            bench.brain.enter(State::Chill);
            bench.brain.cmd = [0.0; 3];
            let side = if k / 50 % 2 == 0 { 0.25 } else { -0.25 };
            bench.tick(|w| w.object = Some(lego(at(side))));
            news += usize::from(bench.brain.state() == State::Sniff);
        }
        assert!(news <= 2, "{news} times");
    }

    /// The circle game, `secs` long: a hand making `pose` in front of the duck, 5 looks a second.
    /// `robotd` sits the robot down for `devastated`, as the bench is told to.
    fn ring_shown(bench: &mut Bench, pose: &str, secs: f64) -> Vec<(State, Step)> {
        use crate::hand_attention::{HandSighting, Pose};
        (0..(secs * 50.0) as usize)
            .map(|k| {
                if k % 10 == 0 {
                    bench.brain.see_hands(&[HandSighting {
                        xy: [bench.pose[0] + 0.7, bench.pose[1]],
                        z: 0.2,
                        pose: Pose::of(pose),
                    }]);
                }
                let out = bench.tick(|_| {});
                if out.emotion.is_some_and(|(n, _)| n == "devastated") {
                    bench.busy_ticks = 100;
                    bench.sit_flip_pending = true;
                }
                (bench.brain.state(), out)
            })
            .collect()
    }

    /// It looks at the ring: one honk with the beak wide open, then devastated and sat down, then
    /// up again — once, though the ring is still there.
    #[test]
    fn the_finger_circle_fools_it() {
        for seed in 1..12 {
            let mut bench = feeling(seed);
            let run = ring_shown(&mut bench, "circle", 40.0);
            let honks: Vec<usize> = run
                .iter()
                .enumerate()
                .filter(|(_, (_, o))| o.sound == Some(Sound::Alarm))
                .map(|(k, _)| k)
                .collect();
            assert_eq!(honks.len(), 1, "seed {seed}");
            assert!(honks[0] < 100, "seed {seed}: slow to see it");
            assert_eq!(run[honks[0]].1.mouth, 1.0);
            let tragedy: Vec<usize> = run
                .iter()
                .enumerate()
                .filter(|(_, (_, o))| o.emotion.is_some_and(|(n, _)| n == "devastated"))
                .map(|(k, _)| k)
                .collect();
            assert_eq!(tragedy.len(), 1, "seed {seed}");
            assert!(tragedy[0] > honks[0]);
            // Nothing else is said, and it does not walk, until it is up.
            let up = run.iter().rposition(|(s, _)| *s == State::Fooled).unwrap();
            for (_, o) in &run[honks[0] + 1..up] {
                assert!(o.sound.is_none() && o.cmd == [0.0; 3], "seed {seed}");
            }
            // Up again by itself; what it does with its life after that, a nap say, is its own.
            let ups = run[..=up].iter().filter(|(_, o)| o.sit_toggle).count();
            assert_eq!(ups, 1, "seed {seed}");
            assert_eq!(run[up + 1].0, State::LookAround, "seed {seed}");
        }
    }

    /// A trained duck is fooled about half the time. The rest it turns its head from the ring,
    /// keeps its feet and beak still, and does not look back at the ring while it is held.
    #[test]
    fn a_trained_duck_looks_away_half_the_time() {
        let (mut fooled, mut wise) = (0, 0);
        for seed in 1..61 {
            let mut bench = feeling(seed);
            bench.brain.restore_circle(Circle {
                lessons: crate::circle::TRAINED,
                ..Circle::default()
            });
            let run = ring_shown(&mut bench, "circle", 12.0);
            assert!(bench.brain.circle_news().is_some());
            if run.iter().any(|(s, _)| *s == State::Fooled) {
                fooled += 1;
                continue;
            }
            wise += 1;
            let away: Vec<&Step> = run
                .iter()
                .filter(|(s, _)| *s == State::Innocent)
                .map(|(_, o)| o)
                .collect();
            let secs = away.len() as f64 * 0.02;
            assert!((secs - INNOCENT_S).abs() < 0.1, "seed {seed}: {secs}");
            // Well away from it both times, never all the way back to it, and leaning little enough
            // to stay on its feet.
            let far = |s: f64| away[(s * 50.0) as usize].head[2].abs() > 1.2;
            assert!(far(1.5) && far(3.0) && far(5.5), "seed {seed}");
            assert!(
                away[60..].iter().all(|o| o.head[2].abs() > 0.1),
                "seed {seed}"
            );
            assert!(
                away.iter()
                    .all(|o| o.cmd == [0.0; 3] && o.emotion.is_none())
            );
            assert!(
                away.iter()
                    .all(|o| o.body[1].abs() <= 0.2 && o.body[2].abs() <= 0.14)
            );
            let said: Vec<Sound> = away.iter().filter_map(|o| o.sound).collect();
            assert_eq!(said, INNOCENT_SOUNDS.map(|(_, s)| s), "seed {seed}");
            // And then it laughs.
            let laughs = run.iter().filter_map(|(_, o)| o.emotion).count();
            assert_eq!(laughs, 1, "seed {seed}");
            assert!(
                bench.brain.watched_hand().is_none(),
                "seed {seed}: it looked"
            );
        }
        assert!((18..=42).contains(&fooled), "{fooled} fooled, {wise} not");
    }

    /// Any other hand is no joke; nor is a ring while it is seated or has something in its beak.
    #[test]
    fn it_is_not_always_fooled() {
        let fooled = |bench: &mut Bench, pose| {
            ring_shown(bench, pose, 8.0)
                .iter()
                .any(|(s, _)| *s == State::Fooled)
        };
        for pose in ["open", "point", "fist", "other"] {
            assert!(!fooled(&mut feeling(3), pose), "{pose}");
        }
        let mut napping = feeling(3);
        napping.brain.enter(State::Nap);
        napping.brain.state_dur = 1e9;
        assert!(!fooled(&mut napping, "circle"));
        let mut unfeeling = feeling(3);
        unfeeling.brain.feels = false;
        assert!(!fooled(&mut unfeeling, "circle"));
    }

    /// `secs` with a hand in front of the duck, 5 looks a second, making what `pose` says at that
    /// second. Playing dead keeps the robot busy as `robotd` does, unless it is refused.
    fn aimed_at(
        bench: &mut Bench,
        secs: f64,
        plays_dead: bool,
        pose: impl Fn(f64) -> Option<&'static str>,
        world_fn: impl Fn(&mut World),
    ) -> Vec<(State, Step)> {
        use crate::hand_attention::{HandSighting, Pose};
        (0..(secs * 50.0) as usize)
            .map(|k| {
                if k % 10 == 0
                    && let Some(pose) = pose(k as f64 * 0.02)
                {
                    bench.brain.see_hands(&[HandSighting {
                        xy: [bench.pose[0] + 0.7, bench.pose[1]],
                        z: 0.3,
                        pose: Pose::of(pose),
                    }]);
                }
                let out = bench.tick(&world_fn);
                if out.play_dead && plays_dead {
                    bench.busy_ticks = 450;
                }
                if out.emotion.is_some_and(|(n, _)| n == "devastated") {
                    bench.busy_ticks = 100;
                    bench.sit_flip_pending = true;
                }
                (bench.brain.state(), out)
            })
            .collect()
    }

    /// A duck that has been where it is for a while.
    fn settled(seed: u64) -> Bench {
        let mut bench = feeling(seed);
        bench.brain.clock = 100.0;
        bench
    }

    fn first(run: &[(State, Step)], what: impl Fn(&Step) -> bool) -> Option<f64> {
        run.iter()
            .position(|(_, o)| what(o))
            .map(|k| k as f64 * 0.02)
    }

    fn fires_at(at: f64) -> impl Fn(f64) -> Option<&'static str> {
        move |t| match t {
            t if t < at => Some("gun"),
            t if t < at + 0.6 => Some("bang"),
            _ => None,
        }
    }

    /// Aimed at, it freezes and waits; shot, it honks, staggers on its feet, and only then goes
    /// over, once.
    #[test]
    fn a_finger_gun_kills_it() {
        for seed in 1..12 {
            let mut bench = settled(seed);
            let run = aimed_at(&mut bench, 18.0, true, fires_at(2.0), |_| {});
            let froze = run.iter().position(|(s, _)| *s == State::Shot).unwrap() as f64 * 0.02;
            assert!(froze < 1.0, "seed {seed}: slow to see it, {froze}");
            let honk = first(&run, |o| o.sound == Some(Sound::Alarm)).unwrap();
            assert!((2.0..2.3).contains(&honk), "seed {seed}: {honk}");
            let over = first(&run, |o| o.play_dead).unwrap();
            assert!((over - honk - shot::DYING_S).abs() < 0.1, "seed {seed}");
            assert_eq!(run.iter().filter(|(_, o)| o.play_dead).count(), 1);
            let show = &run[(froze * 50.0) as usize..=(over * 50.0) as usize];
            assert!(show.iter().all(|(_, o)| o.cmd == [0.0; 3] && !o.laser));
            // Up again: pleased, and not shot by the gun that did it.
            bench.brain.risen();
            let after = aimed_at(&mut bench, 8.0, true, |_| Some("gun"), |_| {});
            assert_eq!(
                after.iter().filter(|(_, o)| o.emotion.is_some()).count(),
                1,
                "seed {seed}"
            );
            assert!(after.iter().all(|(s, _)| *s != State::Shot), "seed {seed}");
        }
    }

    /// Nobody pulls the trigger: it dies of nerves. Put away: it is let off.
    #[test]
    fn a_gun_that_never_fires() {
        let mut bench = settled(4);
        let run = aimed_at(&mut bench, 12.0, true, |_| Some("gun"), |_| {});
        let honk = first(&run, |o| o.sound == Some(Sound::Alarm)).unwrap();
        assert!((2.5..4.0).contains(&honk), "{honk}");

        let mut bench = settled(4);
        let run = aimed_at(
            &mut bench,
            10.0,
            true,
            |t| (t < 1.6).then_some("gun"),
            |_| {},
        );
        assert!(run.iter().any(|(s, _)| *s == State::Shot));
        assert!(run.iter().all(|(_, o)| !o.play_dead));
        assert!(first(&run, |o| o.sound == Some(Sound::Alarm)).is_none());
        assert_ne!(bench.brain.state(), State::Shot);
    }

    /// The hand jumps and the tracker takes it for another one: still held up, not let off.
    #[test]
    fn a_gun_taken_for_a_new_hand_is_still_a_gun() {
        use crate::hand_attention::{HandSighting, Pose};
        let mut bench = settled(6);
        let mut sounds = Vec::new();
        for k in 0..140 {
            if k % 10 == 0 {
                let xy = if k < 60 { [0.7, -0.6] } else { [0.9, 0.6] };
                bench.brain.see_hands(&[HandSighting {
                    xy,
                    z: 0.3,
                    pose: Pose::Gun,
                }]);
            }
            sounds.extend(bench.tick(|_| {}).sound);
        }
        assert_eq!(bench.brain.state(), State::Shot);
        assert!(!sounds.contains(&Sound::Alarm));
    }

    /// One look of it as a new hand, just before the old one is given up: held up still.
    #[test]
    fn a_gun_that_changed_hands_at_the_last_moment_is_not_let_off() {
        use crate::hand_attention::{HandSighting, Pose};
        let mut bench = settled(6);
        for k in 0..120 {
            if k % 10 == 0 && !(50..80).contains(&k) {
                let xy = if k < 50 { [0.7, -0.6] } else { [0.9, 0.6] };
                bench.brain.see_hands(&[HandSighting {
                    xy,
                    z: 0.3,
                    pose: Pose::Gun,
                }]);
            }
            bench.tick(|_| {});
        }
        assert_eq!(bench.brain.state(), State::Shot);
    }

    /// It does not see behind it: near where the floor ended, or just put down, or with a `robotd`
    /// that does not know how, it dies sitting down.
    #[test]
    fn it_does_not_fall_off_a_table() {
        let sat = |run: &[(State, Step)]| {
            run.iter()
                .any(|(_, o)| o.emotion.is_some_and(|(n, _)| n == "devastated"))
        };
        let mut bench = settled(5);
        bench.brain.ledge = Some(([1.0, 0.5], 90.0));
        let run = aimed_at(&mut bench, 15.0, true, fires_at(2.0), |_| {});
        assert!(run.iter().all(|(_, o)| !o.play_dead) && sat(&run));

        let mut bench = settled(5);
        let run = aimed_at(&mut bench, 15.0, true, fires_at(2.0), |w| {
            w.footing.edges = vec![[0.5, 0.2]];
        });
        assert!(run.iter().all(|(_, o)| !o.play_dead) && sat(&run));

        let mut bench = settled(5);
        bench.brain.picked_up();
        let run = aimed_at(&mut bench, 15.0, true, fires_at(2.0), |_| {});
        assert!(run.iter().all(|(_, o)| !o.play_dead) && sat(&run));

        let mut bench = settled(5);
        let run = aimed_at(&mut bench, 18.0, false, fires_at(2.0), |_| {});
        assert_eq!(run.iter().filter(|(_, o)| o.play_dead).count(), 1);
        assert!(sat(&run));
    }

    /// The jaw and the hand as a robot reports them: the jaw follows the mouth, stops 2° short of
    /// its target on nothing, and further open on a gift.
    fn held_out(hand: Option<f64>, mouth: f64, in_beak: bool) -> OfferInput {
        let target = (-5.0 + 35.0 * mouth).to_radians();
        let stop: f64 = if in_beak { 1.0 } else { -3.0 };
        OfferInput {
            hand: hand.map(|range_m| Hand {
                range_m,
                closeness: 0.5,
                zones: 10,
                held: false,
            }),
            jaw_rad: Some(target.max(stop.to_radians())),
            jaw_target_rad: Some(target),
            jaw_ma: Some(20.0),
        }
    }

    /// Runs `secs` with a hand at that range and something in the beak or not.
    fn offers(bench: &mut Bench, mouth: &mut f64, secs: f64, hand: Option<f64>, in_beak: bool) {
        for _ in 0..(secs * 50.0) as usize {
            *mouth = bench
                .tick(|w| w.offer = held_out(hand, *mouth, in_beak))
                .mouth;
        }
    }

    fn run_off_with(bench: &mut Bench) {
        let h = bench.brain.holding.as_mut().unwrap();
        h.gift = true;
        bench.brain.enter(State::RunOff);
    }

    /// Standing about, takes a gift and has just shut its beak on it.
    fn given(seed: u64, mouth: &mut f64) -> Bench {
        let mut bench = quiet_bench(seed, 0.9);
        bench.brain.enter(State::LookAround);
        bench.brain.state_dur = 1e9;
        offers(&mut bench, mouth, 2.5, None, false);
        offers(&mut bench, mouth, 0.8, Some(0.12), false);
        assert_eq!(bench.brain.state(), State::Offered);
        assert_eq!((*mouth, bench.brain.cmd), (1.0, [0.0; 3]));
        offers(&mut bench, mouth, 1.5, Some(0.05), true);
        bench
    }

    #[test]
    fn what_a_hand_holds_out_is_taken_run_off_with_dropped_and_smelled() {
        for seed in 0..5 {
            let mut mouth = 0.0;
            let mut bench = given(seed, &mut mouth);
            run_off_with(&mut bench);
            let from = bench.pose;
            let (mut in_beak, mut picked, mut wheee) = (true, false, false);
            for _ in 0..(70 * 50) {
                let out = bench.tick(|w| w.offer = held_out(None, mouth, in_beak));
                mouth = out.mouth;
                wheee |= out.wheee;
                if in_beak && mouth > 0.0 {
                    assert_eq!(bench.brain.state(), State::PutDown, "dropped on the way");
                    let ran = (bench.pose[0] - from[0]).hypot(bench.pose[1] - from[1]);
                    assert!(ran > 2.0, "{ran:.2} m");
                    in_beak = false;
                }
                // The smell after the drop, or the gentle drop's own pick, which noses it on the
                // way down and opens the beak at the floor after.
                picked |= out.ground_pick;
                if picked && !in_beak {
                    break;
                }
            }
            assert!(!in_beak && picked && wheee, "seed {seed}");
        }
    }

    /// Pulled back out of its beak on the run, it is not run off with any further.
    #[test]
    fn a_gift_that_falls_out_is_noticed() {
        let mut mouth = 0.0;
        let mut bench = given(2, &mut mouth);
        run_off_with(&mut bench);
        assert!(bench.tick(|w| w.offer = held_out(None, 0.0, true)).muffled);
        offers(&mut bench, &mut mouth, 2.0, None, false);
        assert!(bench.brain.holding.is_none());
        assert_ne!(bench.brain.state(), State::RunOff);
        assert!(!bench.tick(|_| {}).muffled, "its voice is back");
    }

    /// A hand that shows nothing gets its beak back; one already there at the start, or in front of
    /// a walking duck, is no offer.
    #[test]
    fn only_a_hand_that_arrives_at_a_standing_duck_is_an_offer() {
        let mut mouth = 0.0;
        let mut bench = quiet_bench(1, 0.9);
        bench.brain.enter(State::LookAround);
        bench.brain.state_dur = 1e9;
        offers(&mut bench, &mut mouth, 5.0, Some(0.12), false);
        assert_ne!(bench.brain.state(), State::Offered, "it was always there");
        offers(&mut bench, &mut mouth, 2.5, None, false);
        offers(&mut bench, &mut mouth, 0.8, Some(0.12), false);
        assert_eq!(bench.brain.state(), State::Offered);
        offers(&mut bench, &mut mouth, 12.0, None, false);
        assert_ne!(bench.brain.state(), State::Offered, "they left");
        assert!(bench.brain.holding.is_none());
    }

    /// The ground pick is for smelling something: never out of nowhere.
    #[test]
    fn it_never_picks_at_nothing() {
        for seed in 0..5 {
            let mut bench = quiet_bench(seed, 0.9);
            for _ in 0..(20 * 60 * 50) {
                assert!(!bench.tick(|_| {}).ground_pick);
            }
        }
    }

    /// With nobody around it walks off with it and puts it down, with nothing dropped on the way.
    #[test]
    fn with_nobody_around_it_is_carried_a_little_and_put_down() {
        for seed in 0..10 {
            let mut bench = keen(seed);
            fetches(&mut bench, true);
            let from = bench.pose;
            let mut ticks = 0;
            while bench.brain.holding.is_some() {
                let out = bench.tick(|_| {});
                assert!(out.mouth == 0.0 || bench.brain.letting_go());
                ticks += 1;
                assert!(ticks < 70 * 50, "still carrying it");
            }
            let far = (bench.pose[0] - from[0]).hypot(bench.pose[1] - from[1]);
            assert!(far < 2.5, "a little way: {far:.2} m");
        }
    }

    /// Carried until it puts it down, then told how: `gently`, with or without a ground pick to
    /// do it with. What it did: asked for a pick, opened the beak while the pick ran, ended free.
    fn puts_down(seed: u64, gently: bool, can_pick: bool) -> (bool, bool, Bench) {
        let mut bench = keen(seed);
        fetches(&mut bench, true);
        let mut ticks = 0;
        while bench.brain.state() != State::PutDown {
            bench.tick(|w| w.can_ground_pick = can_pick);
            ticks += 1;
            assert!(ticks < 70 * 50, "never put it down");
        }
        bench.brain.drop_gently = gently;
        let (mut picked, mut open_in_pick) = (false, false);
        for _ in 0..15 * 50 {
            let held = bench.brain.holding.is_some();
            let busy = bench.busy_ticks > 0;
            let out = bench.tick(|w| w.can_ground_pick = can_pick);
            picked |= out.ground_pick;
            // Sent while busy too, or the beak would never open: autod sends nothing else then.
            open_in_pick |= busy && out.mouth > 0.9 && out.mouth_in_skill;
            assert!(
                !held || out.mouth == 0.0 || bench.brain.letting_go(),
                "the beak opened on its own"
            );
            if bench.brain.state() != State::PutDown && bench.brain.holding.is_none() {
                break;
            }
        }
        (picked, open_in_pick, bench)
    }

    /// Gently: down with a ground pick, the beak opening at the floor while the pick runs.
    #[test]
    fn put_down_gently_it_lets_go_at_the_floor() {
        for seed in 0..5 {
            let (picked, open_in_pick, bench) = puts_down(seed, true, true);
            assert!(picked, "seed {seed}: no ground pick");
            assert!(
                open_in_pick,
                "seed {seed}: the beak never opened at the floor"
            );
            assert!(bench.brain.holding.is_none());
            assert_ne!(bench.brain.state(), State::PutDown, "seed {seed}");
        }
    }

    /// No ground pick to do it with, the gentle drop is a drop from standing, and still a drop.
    #[test]
    fn with_no_ground_pick_it_drops_it_anyway() {
        let (picked, open_in_pick, bench) = puts_down(1, true, false);
        assert!(!picked && !open_in_pick);
        assert!(bench.brain.holding.is_none());
        assert_ne!(bench.brain.state(), State::PutDown);
    }

    /// What it loves, it puts down gently far more often than anything else.
    #[test]
    fn what_it_loves_goes_down_gently() {
        let share = |loved: bool| {
            let mut bench = keen(3);
            let mut gently = 0;
            for _ in 0..400 {
                bench.brain.holding = Some(Holding {
                    since: 0.0,
                    from: [0.0; 2],
                    carry_m: 1.0,
                    goes: 0,
                    empty_s: 0.0,
                    gift: false,
                    loved,
                });
                bench.brain.enter_put_down(None);
                gently += usize::from(bench.brain.drop_gently);
            }
            gently as f64 / 400.0
        };
        let (loved, plain) = (share(true), share(false));
        assert!(
            loved > 0.8 && plain < 0.35,
            "loved {loved:.2}, plain {plain:.2}"
        );
    }

    #[test]
    fn a_beak_that_closes_lost_it() {
        let mut bench = keen(7);
        fetches(&mut bench, true);
        for _ in 0..100 {
            bench.tick(|_| {});
        }
        assert!(bench.brain.holding.is_some());
        for _ in 0..60 {
            bench.tick(|w| w.jaw_empty = true);
        }
        assert!(bench.brain.holding.is_none());
        assert_ne!(bench.brain.state(), State::PutDown);
    }

    /// Half a minute at least between two, whether it got it or not.
    #[test]
    fn the_next_fetch_waits_whether_it_got_it_or_not() {
        for held in [false, true] {
            let mut bench = keen(8);
            fetches(&mut bench, held);
            assert!((bench.brain.fetch_next - bench.brain.clock - FETCH_EVERY_S).abs() < 1.0);
        }
    }

    /// Busy on footsteps with an edge ahead: the fetch is let go of at once, and not while the
    /// grasp has the beak at the floor.
    #[test]
    fn an_edge_ends_a_fetch_even_while_busy() {
        let run = |moving: bool| {
            let mut bench = keen(9);
            asks(&mut bench, lego([0.5, 0.0]), 20.0).expect("a fetch");
            let mut out = bench.tick(|_| {});
            for _ in 0..5 {
                out = bench.tick(|w| {
                    w.busy = true;
                    w.fetch = Fetch {
                        running: true,
                        moving,
                        held: false,
                    };
                    w.obstacle = stopped_by(0.1, 0.1, 1.0);
                });
            }
            (out.fetch, bench.brain.edges.len())
        };
        assert_eq!(run(true), (false, 1));
        assert_eq!(run(false), (true, 0));
    }

    /// A robot that will not fetch (no grasp installed) is asked once, then left a while.
    #[test]
    fn a_refused_fetch_is_not_asked_again_at_once() {
        let mut bench = keen(10);
        let thing = lego([0.5, 0.0]);
        asks(&mut bench, thing, 20.0).expect("a fetch");
        while bench.brain.state() == State::Fetch {
            bench.tick(|w| w.object = Some(thing));
        }
        assert!(asks(&mut bench, thing, 60.0).is_none());
    }
}
