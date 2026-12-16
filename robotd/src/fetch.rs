//! Fetch: find the small object on the floor, walk to it, place the feet, pick it up, check.
//!
//! `docs/robot/fetch.md` is how to set it up and run it, and what each reason means; this is the
//! short version, for whoever reads the code.
//!
//! **It strings three things together and owns none of them.** Where the object is comes from
//! [`crate::object`] (`robot.state.object`), which this keeps asking; the walk is a goal for the
//! footstep walk (`robot.footstepGoal`, in the odometry's world); the grasp is the configured
//! skill, asked exactly as `robot.do --command` asks it. What is here is the order, the geometry
//! between them, and when to stop.
//!
//! **A try, phase by phase:**
//!
//! | phase | what it does | what ends it |
//! |---|---|---|
//! | `finding` | head on the floor ahead, then far ahead, left, right and at its feet, then a turn in place, again | an object seen twice; nothing after `find_timeout_ms` |
//! | `approaching` | a footstep goal `leg_m` towards it, when it is farther than one goal goes | the walk ending; the placing goal coming within reach |
//! | `placing` | the footstep goal that puts the object at the aim, facing it ([`place`]) | the walk ending |
//! | `settling` | stands, `settle_ms` | time |
//! | `looking` | the last look: head tracking, then head down | `looks_min` fresh sightings; or `look_ms` |
//! | `readying` | brings the head inside the poses the grasp was trained to start from | the head there; `ready_ms` |
//! | `grasping` | the skill, with the object's place as its command | the skill ending |
//! | `checking` | watches the beak's opening and the floor where the object was | `check_ms` |
//!
//! **The decision after the last look** is the one place a grasp can start. The object's place,
//! in the grasp frame, must be inside the box — `accept_x_m` / `accept_y_m` round the aim, cut
//! to the range the skill declares — with an uncertainty under `sigma_max_m`. Inside: grasp.
//! Outside: a corrective walk and another look, `max_corrections` times. Unseen: the remembered
//! place when it is recent and sure enough, and otherwise a step back to see it again. The range
//! is asked again on the tick the grasp is sent, against what the skill declares *then*, and a
//! place outside it is never sent: not moved to the edge, not sent.
//!
//! **Facing it.** The goal's heading is the direction of the walk: the robot ends on the line
//! from where it stood to the object, with the object at the aim. A heading error at the end
//! moves the object sideways in the grasp frame by the 10 cm it is ahead times the error — the
//! last look measures that, and the correction is a short walk.
//!
//! **Held or not** is read off the beak: after the grasp the mouth is commanded shut, and
//! something between the pads keeps it open. `held_mouth_deg` is the opening that counts, and
//! the floor is looked at again — an object still where it was is a miss whatever the beak says.
//! Neither was measured on a robot before this was written; every try's opening is in its log
//! line so that the threshold can be read off the journal.
//!
//! **Everything that takes the robot ends it**: `robot.fetch {stop}`, the policy stopping, a
//! fall, a stick, another game, a move that is not its own, a walk somebody cancelled. Ending
//! stops its walk and lets the object lease lapse. Every phase has a way out by time, and the
//! whole fetch has `timeout_ms`.
//!
//! **One line a try** in the journal, `fetch: try`, with where it started, how far it walked,
//! what it saw at the last look, what it sent, what the beak measured and how it ended.

use std::time::{Duration, Instant};

use duck_footstep_control::{FEET_SPACING, compose, relative, stance_frame};
use duck_ipc_proto as proto;
use kinematics::head::HeadFk;
use robotd_params::{CommandRange, FetchParams};

use crate::object::HeadMode;

/// How long the state stays published after a fetch ends.
const LINGER: Duration = Duration::from_secs(10);
/// A sighting this recent is the object being looked at now.
const FRESH: Duration = Duration::from_millis(450);
/// How long each look of the search lasts: the detector looks twice a second with nothing in
/// sight, and the head takes a third of a second to get there.
const FIND_LOOK: Duration = Duration::from_millis(1600);
/// Sightings before an object is believed to be one.
const FIND_LOOKS: u32 = 2;
/// A footstep goal not answered by the loop within this was not taken.
const GOAL_ANSWER: Duration = Duration::from_secs(1);
/// A walk the loop took that shows neither walking nor an ending for this long is over.
const WALK_VANISHED: Duration = Duration::from_millis(1500);
/// The longest one walk may take: the walk's own limit is 30 s.
const WALK_MAX: Duration = Duration::from_secs(40);
/// How often a walk may be re-aimed, and how many times.
const REAIM_EVERY: Duration = Duration::from_millis(700);
const REAIM_MAX: u32 = 8;
/// A change of heading that re-aims a walk whatever the distance, radians.
const REAIM_YAW: f64 = 0.14;
/// Footstep walks one try may start, turns and corrections included.
const WALKS_MAX: u32 = 14;
/// A corrective goal nearer than this in both is not worth a walk: it is under what the walk
/// can place. Metres and radians.
const GOAL_MIN_M: f64 = 0.004;
const GOAL_MIN_YAW: f64 = 0.03;
/// The step back when the object cannot be seen at the last look, metres.
const STEP_BACK_M: f64 = 0.06;
/// A refused grasp is asked again this often, this many times.
const GRASP_RETRY: Duration = Duration::from_millis(400);
const GRASP_ASKS: u32 = 6;
/// A grasp that started has run at least this long before "not busy" means it ended.
const GRASP_MIN: Duration = Duration::from_millis(300);
/// After the grasp, how long before the beak is measured: the walking policy takes the robot
/// back and the mouth is commanded shut.
const CHECK_SETTLE: Duration = Duration::from_millis(700);
/// An object seen within this of where the grasped one was is the grasped one, still there.
const SAME_PLACE_M: f64 = 0.07;
/// A walk on the walking policy that has not got there by this is over, whatever it was for.
const DRIVE_MAX: Duration = Duration::from_secs(40);
/// How often the footstep plan the approach steers by is asked again.
const REPLAN_EVERY: Duration = Duration::from_millis(200);
/// A plan's twist older than this is not steered by: the straight line is, until the next.
const PLAN_STALE: Duration = Duration::from_secs(1);
/// The farthest goal the planner is asked for, metres: it was trained on goals within a
/// metre. Farther, it is asked for the point this far along the way.
const PLAN_REACH_M: f64 = 0.9;
/// Not seen for this long while walking at it on the walking policy: stop and look for it.
const DRIVE_BLIND: Duration = Duration::from_secs(3);
/// After a hand-over the footstep walk takes it from this much farther than `handover_m`
/// too, so that a robot stopped at the hand-over does not start walking again for a
/// centimetre.
const HANDOVER_AGAIN_M: f64 = 0.08;
/// Facing the object within this ends a turn towards it, radians; and the gain and the
/// slowest turn that gets there, rad/s per rad and rad/s.
const TURN_DONE: f64 = 0.21;
const TURN_GAIN: f64 = 2.0;
const TURN_MIN: f64 = 0.35;
/// A turn in place of the search is there within this, radians.
/// The walking policy is not making a walk when, over this long with a twist asked, the trunk
/// has moved less than [`STALL_M`] — or, turning on the spot, turned less than [`STALL_RAD`].
/// The slowest twist it is sent covers four times that.
const STALL: Duration = Duration::from_millis(1500);
const STALL_M: f64 = 0.03;
const STALL_RAD: f64 = 0.08;
/// The most the footstep network is asked to turn in one goal.
const TURN_STEPS_MAX: f64 = 1.2;
const TURN_THERE: f64 = 0.12;
/// The slowest twist that is still a walk: under the walking policy's standing threshold
/// (0.05) the robot would stand, half way there.
const TWIST_MIN: f64 = 0.09;
/// How fast the walking policy steps back, m/s.
const BACK_SPEED: f64 = 0.12;
/// The approach slows to this share of its speed over the last stretch before the hand-over,
/// metres.
const SLOW_SHARE: f64 = 0.6;
const SLOW_OVER_M: f64 = 0.15;
/// Where the stance centre is from the trunk origin with the robot standing, when the soles
/// are not known: the foot sites are 31 mm behind the trunk origin and the sole centres 7 mm
/// ahead of them.
pub(crate) const STANCE_DEFAULT: Stance = Stance {
    offset: [-0.024, 0.0],
    yaw: 0.0,
};

/// The head joints the grasp was trained to start from, as offsets from the home pose,
/// `[neck_pitch, head_pitch, head_yaw, head_roll]` — microduck_rl's `HEAD_RESET_RANGES` for the
/// object grasp ("the head was tracking the object").
const HEAD_START: [(f64, f64); 4] = [(-0.3, 0.5), (-0.3, 0.6), (-0.5, 0.5), (-0.2, 0.2)];
/// How far inside those the head is brought, and how far outside still counts as there.
const HEAD_MARGIN: f64 = 0.05;
const HEAD_SLACK: f64 = 0.03;
/// How much of the head's remaining error goes into its command each tick while it is brought
/// there.
const HEAD_GAIN: f64 = 0.15;

pub(crate) fn wrap(a: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let a = (a + std::f64::consts::PI).rem_euclid(two_pi);
    a - std::f64::consts::PI
}

pub(crate) fn rot([x, y]: [f64; 2], a: f64) -> [f64; 2] {
    let (s, c) = a.sin_cos();
    [x * c - y * s, x * s + y * c]
}

pub(crate) fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Where the stance frame — the footstep walk's — is from the trunk: the stance centre in the
/// trunk's heading frame, and the stance heading minus the trunk's.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stance {
    pub offset: [f64; 2],
    pub yaw: f64,
}

impl Stance {
    /// From the stance centre's pose and the trunk's, both in the odometry's world.
    pub fn measured(stance: [f64; 3], trunk: [f64; 2], yaw: f64) -> Self {
        Self {
            offset: rot([stance[0] - trunk[0], stance[1] - trunk[1]], -yaw),
            yaw: wrap(stance[2] - yaw),
        }
    }

    /// The footstep goal — the stance centre's pose — that has the trunk at `trunk`, heading
    /// `heading`.
    pub(crate) fn goal(self, trunk: [f64; 2], heading: f64) -> [f64; 3] {
        let at = rot(self.offset, heading);
        [trunk[0] + at[0], trunk[1] + at[1], wrap(heading + self.yaw)]
    }

    /// The trunk's place and heading for a footstep goal: [`Self::goal`] backwards.
    fn trunk_of(self, goal: [f64; 3]) -> ([f64; 2], f64) {
        let heading = wrap(goal[2] - self.yaw);
        let at = rot(self.offset, heading);
        ([goal[0] - at[0], goal[1] - at[1]], heading)
    }
}

/// Where to stand for the grasp: the trunk's place and heading, and the footstep goal for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Place {
    pub trunk: [f64; 2],
    pub heading: f64,
    pub goal: [f64; 3],
}

/// The pose that puts `object` at `aim` in the grasp frame, reached by walking straight at it
/// from `from`: the trunk ends on the line from `from` to the object. All in the odometry's
/// world; `yaw` is the trunk's heading now, kept when the object is under the robot and the
/// line has no direction.
pub fn place(object: [f64; 2], from: [f64; 2], yaw: f64, aim: [f64; 2], stance: Stance) -> Place {
    let heading = if dist(object, from) < 0.03 {
        yaw
    } else {
        let bearing = (object[1] - from[1]).atan2(object[0] - from[0]);
        wrap(bearing - aim[1].atan2(aim[0]))
    };
    let reach = rot(aim, heading);
    let trunk = [object[0] - reach[0], object[1] - reach[1]];
    Place {
        trunk,
        heading,
        goal: stance.goal(trunk, heading),
    }
}

/// One leg of the approach: `leg` metres from `from` towards `towards`, facing it.
fn leg(from: [f64; 2], towards: [f64; 2], leg: f64, stance: Stance) -> [f64; 3] {
    let bearing = (towards[1] - from[1]).atan2(towards[0] - from[0]);
    let trunk = [from[0] + leg * bearing.cos(), from[1] + leg * bearing.sin()];
    stance.goal(trunk, bearing)
}

/// A sole's length and width, metres: FootstepNet's own, the ones its plans are drawn with.
const SOLE_M: [f64; 2] = [0.054, 0.041];
/// What is taken for the size of an object whose shape was never seen, and the longest one
/// believed, metres.
const THING_DEFAULT_M: f64 = 0.03;
const THING_MAX_M: f64 = 0.30;
/// Two sides of a long object cost the same when one is this much nearer per radian the robot
/// would turn less for the other, metres; and the side once chosen is kept until the other is
/// this much better, so that an estimate that wobbles does not send the robot round and back.
const SIDE_TURN_M: f64 = 0.05;
const SIDE_KEEP_M: f64 = 0.10;
/// How far behind where it will stand the walk goes first when the straight way there crosses
/// the object, metres; and how close to that point counts as being there.
const VIA_BACK_M: f64 = 0.16;
const VIA_THERE_M: f64 = 0.04;
/// Going round an end of the object: how far past the end, beyond the robot's own half width
/// and `clear_m`, metres.
const ROUND_M: f64 = 0.05;
/// The way to a goal is checked for the soles every this far, metres; not within this of
/// where the robot stands now, which it cannot change; and within this of the goal the robot
/// is taken to face as the goal does.
const PATH_STEP_M: f64 = 0.02;
const PATH_FROM_M: f64 = 0.04;
const PATH_TURN_M: f64 = 0.06;
/// The planner's obstacle stays this far from the soles of where the robot will stand and of
/// where it stands, metres, and is not given at all under this radius.
const KEEP_GAP_M: f64 = 0.006;
const KEEP_MIN_M: f64 = 0.012;
/// How many of a walk's next landings are checked against the object. The first is the swing
/// foot's, which nothing can move any more; the others the planner moves at its next
/// touchdown, once it is told to keep the feet off the object.
const STEPS_CHECKED: usize = 3;
/// What the soles keep from the object's own footprint when the way and the landings are
/// checked, metres: the footprint, not `clear_m`, which is for choosing where to stand.
const FOOT_MARGIN_M: f64 = 0.005;
/// A landing is checked only this long after the walk began: before, the footsteps state can
/// still be the last walk's.
const LANDINGS_AFTER: Duration = Duration::from_millis(500);
/// The standing place, once chosen, is kept until the object is this far from where it was
/// chosen for, metres.
const STAND_MOVED_M: f64 = 0.03;
/// What one re-aim may move a walk's goal by, metres and radians: a better estimate moves the
/// feet a little at each touchdown, not across the floor at once.
const REAIM_STEP_M: f64 = 0.04;
const REAIM_STEP_YAW: f64 = 0.26;
/// How the object's shape is held on to: a long object's direction changes only when this many
/// looks in a row put it farther than [`LIE_TURN`] from the one kept, and what it is — long or
/// compact — only when that many in a row say the other.
const LIE_LOOKS: u32 = 3;
const LIE_TURN: f64 = 0.52;

/// The object on the floor as far as its shape is known, in the odometry's world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thing {
    pub at: [f64; 2],
    /// The direction of its long axis, when it is a long one.
    pub dir: Option<f64>,
    pub length: f64,
    pub width: f64,
}

impl Thing {
    /// From the estimate. Without a direction it is taken for a square of its length: whichever
    /// way it lies, it is inside that.
    pub fn of(o: &proto::ObjectState, at: [f64; 2], dir: Option<f64>) -> Self {
        let [length, width] = o
            .extent_m
            .unwrap_or([THING_DEFAULT_M; 2])
            .map(|v| v.clamp(0.005, THING_MAX_M));
        Self {
            at,
            dir,
            length,
            width: if dir.is_some() { width } else { length },
        }
    }

    /// Its footprint grown by `grow` on every side: what the soles stay out of.
    fn rect(&self, grow: f64) -> Rect {
        Rect {
            at: self.at,
            dir: self.dir.unwrap_or(0.0),
            half: [self.length / 2.0 + grow, self.width / 2.0 + grow],
        }
    }
}

/// What the fetch keeps of the object's shape over a try: whether it is long, and which way it
/// lies — classified at the first look that measures it, changed only when [`LIE_LOOKS`] looks
/// in a row disagree. The estimator's own answer moves with every look, and a standing place
/// that follows it turns the robot a quarter turn and back.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Latch {
    long: Option<bool>,
    dir: Option<f64>,
    against: u32,
    looks: u32,
}

impl Latch {
    fn see(&mut self, o: &proto::ObjectState) {
        if o.looks == self.looks || o.elongation.is_none() {
            return;
        }
        self.looks = o.looks;
        let long = o.axis_odom.is_some();
        let Some(was) = self.long else {
            (self.long, self.dir, self.against) = (Some(long), o.axis_odom, 0);
            return;
        };
        let turned = match (self.dir, o.axis_odom) {
            (Some(a), Some(b)) => wrap(2.0 * (a - b)).abs() / 2.0 > LIE_TURN,
            _ => false,
        };
        if was != long || turned {
            self.against += 1;
            if self.against >= LIE_LOOKS {
                (self.long, self.dir, self.against) = (Some(long), o.axis_odom, 0);
            }
        } else {
            self.against = 0;
        }
    }

    /// The long axis's direction, for an object held to be long.
    fn dir(&self) -> Option<f64> {
        self.dir.filter(|_| self.long == Some(true))
    }
}

/// A standing place and what it was chosen for.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Chosen {
    at: [f64; 2],
    dir: Option<f64>,
    place: Place,
}

/// `to`, moved from `from` by no more than [`REAIM_STEP_M`] and [`REAIM_STEP_YAW`].
fn step_towards(from: [f64; 3], to: [f64; 3]) -> [f64; 3] {
    let far = dist([from[0], from[1]], [to[0], to[1]]);
    let k = if far > REAIM_STEP_M {
        REAIM_STEP_M / far
    } else {
        1.0
    };
    let turn = wrap(to[2] - from[2]).clamp(-REAIM_STEP_YAW, REAIM_STEP_YAW);
    [
        from[0] + k * (to[0] - from[0]),
        from[1] + k * (to[1] - from[1]),
        wrap(from[2] + turn),
    ]
}

/// A rectangle on the floor: its centre, the direction of its first side, and its half sides.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Rect {
    at: [f64; 2],
    dir: f64,
    half: [f64; 2],
}

impl Rect {
    fn sole(pose: [f64; 3]) -> Self {
        Self {
            at: [pose[0], pose[1]],
            dir: pose[2],
            half: [SOLE_M[0] / 2.0, SOLE_M[1] / 2.0],
        }
    }

    fn axes(&self) -> [[f64; 2]; 2] {
        let (s, c) = self.dir.sin_cos();
        [[c, s], [-s, c]]
    }

    /// Two rectangles overlap unless some side of one has the other wholly beyond it.
    fn overlaps(&self, other: &Rect) -> bool {
        let between = [other.at[0] - self.at[0], other.at[1] - self.at[1]];
        let (mine, theirs) = (self.axes(), other.axes());
        mine.iter().chain(theirs.iter()).all(|axis| {
            let reach = |r: &Rect, axes: &[[f64; 2]; 2]| {
                (0..2)
                    .map(|k| r.half[k] * (axes[k][0] * axis[0] + axes[k][1] * axis[1]).abs())
                    .sum::<f64>()
            };
            (between[0] * axis[0] + between[1] * axis[1]).abs()
                <= reach(self, &mine) + reach(other, &theirs)
        })
    }

    /// How far a point is from it; 0 inside.
    fn away(&self, point: [f64; 2]) -> f64 {
        let local = rot([point[0] - self.at[0], point[1] - self.at[1]], -self.dir);
        (local[0].abs() - self.half[0])
            .max(0.0)
            .hypot((local[1].abs() - self.half[1]).max(0.0))
    }
}

/// The two soles of a stance pose, left then right.
fn soles_of(stance: [f64; 3]) -> [[f64; 3]; 2] {
    [
        compose(stance, [0.0, FEET_SPACING / 2.0, 0.0]),
        compose(stance, [0.0, -FEET_SPACING / 2.0, 0.0]),
    ]
}

fn steps_on(stance: [f64; 3], keep: &Rect) -> bool {
    soles_of(stance)
        .iter()
        .any(|sole| Rect::sole(*sole).overlaps(keep))
}

/// Walking straight from `from` to the stance pose `to` would put a sole on `keep`: the stance
/// every [`PATH_STEP_M`] of the way, facing along it until it turns into the goal.
fn blocked(from: [f64; 2], to: [f64; 3], keep: &Rect) -> bool {
    let far = dist(from, [to[0], to[1]]);
    if far < 1e-6 {
        return false;
    }
    let along = (to[1] - from[1]).atan2(to[0] - from[0]);
    let n = (far / PATH_STEP_M).ceil() as usize;
    (1..=n).any(|k| {
        let t = k as f64 / n as f64;
        if far * t < PATH_FROM_M {
            return false;
        }
        let yaw = if far * (1.0 - t) < PATH_TURN_M {
            to[2]
        } else {
            along
        };
        let pose = [
            from[0] + (to[0] - from[0]) * t,
            from[1] + (to[1] - from[1]) * t,
            yaw,
        ];
        steps_on(pose, keep)
    })
}

/// Where the walk to the stance pose `goal` goes first, from `from`, to keep the soles off
/// `thing`: `None` when the straight way is clear.
///
/// A place [`VIA_BACK_M`] behind the goal, facing as the goal does — from there the last of the
/// walk is straight ahead at the object, which is how the standing place was chosen to be
/// clear. When the way to *that* is across the object too (the robot is on its far side), a
/// place past whichever end of the object makes the shorter way round.
pub fn route(thing: &Thing, from: [f64; 2], goal: [f64; 3], clear: f64) -> Option<[f64; 3]> {
    let keep = thing.rect(clear.min(FOOT_MARGIN_M));
    // Nowhere to stand clear of it: no way round makes that better.
    if steps_on(goal, &keep) || !blocked(from, goal, &keep) {
        return None;
    }
    let (s, c) = goal[2].sin_cos();
    let via = [goal[0] - VIA_BACK_M * c, goal[1] - VIA_BACK_M * s, goal[2]];
    if dist(from, [via[0], via[1]]) < VIA_THERE_M {
        return None;
    }
    if !blocked(from, via, &keep) {
        return Some(via);
    }
    let dir = thing
        .dir
        .unwrap_or((via[1] - from[1]).atan2(via[0] - from[0]) + std::f64::consts::FRAC_PI_2);
    let out = thing.length / 2.0 + clear + FEET_SPACING / 2.0 + SOLE_M[1] / 2.0 + ROUND_M;
    let corner = |k: f64| {
        let at = [
            thing.at[0] + k * out * dir.cos(),
            thing.at[1] + k * out * dir.sin(),
        ];
        let facing = (via[1] - at[1]).atan2(via[0] - at[0]);
        let pose = [at[0], at[1], facing];
        let cost = dist(from, at)
            + dist(at, [via[0], via[1]])
            + if blocked(from, pose, &keep) {
                10.0
            } else {
                0.0
            };
        (pose, cost)
    };
    let (a, b) = (corner(1.0), corner(-1.0));
    let (pose, _) = if a.1 <= b.1 { a } else { b };
    (dist(from, [pose[0], pose[1]]) >= VIA_THERE_M).then_some(pose)
}

/// A footstep plan the approach steers by: the two soles it was planned from, left then right,
/// and the landings in order, each with the foot that lands (0 left, 1 right) — poses
/// `[x, y, yaw]` of sole centres in the odometry's world. `id` tells one plan from the next.
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    pub id: u64,
    pub soles: [[f64; 3]; 2],
    pub steps: Vec<([f64; 3], usize)>,
}

/// What a plan says to the walking policy.
#[derive(Debug, Clone, PartialEq)]
pub struct Ahead {
    /// The stance — midway between the soles, their mean heading — after the steps looked
    /// ahead, in the odometry's world.
    pub point: [f64; 3],
    /// The twist that takes the stance there in the time those steps take: `[vx, vy, yaw
    /// rate]` in the stance's own frame, m/s and rad/s. Not clipped.
    pub twist: [f64; 3],
    /// The stance centre after every planned step.
    pub path: Vec<[f64; 2]>,
}

/// The look-ahead on a plan: where the stance is after `steps` of its landings (or all of
/// them, when it has fewer), and the mean velocity that gets it there with `period` seconds a
/// step. `None` for a plan with no step — the robot is where it was going.
pub fn lookahead(plan: &Plan, steps: u32, period: f64) -> Option<Ahead> {
    let n = (steps.max(1) as usize).min(plan.steps.len());
    if n == 0 {
        return None;
    }
    let start = stance_frame(plan.soles);
    let mut soles = plan.soles;
    let mut point = start;
    let mut path = Vec::with_capacity(plan.steps.len());
    for (k, (pose, foot)) in plan.steps.iter().enumerate() {
        soles[(*foot).min(1)] = *pose;
        let stance = stance_frame(soles);
        path.push([stance[0], stance[1]]);
        if k + 1 == n {
            point = stance;
        }
    }
    let by = relative(start, point);
    let time = n as f64 * period;
    Some(Ahead {
        point,
        twist: by.map(|v| v / time),
        path,
    })
}

/// A twist kept inside what the approach may ask of the walking policy, each axis on its own,
/// and never so slow that the robot would stand instead of walking.
pub fn clip_twist(twist: [f64; 3], params: &FetchParams) -> [f64; 3] {
    let mut out = [
        twist[0].clamp(-params.drive_vx_max, params.drive_vx_max),
        twist[1].clamp(-params.drive_vy_max, params.drive_vy_max),
        twist[2].clamp(-params.drive_wz_max, params.drive_wz_max),
    ];
    let size = out.iter().map(|v| v * v).sum::<f64>().sqrt();
    if size > 1e-6 && size < TWIST_MIN {
        out = out.map(|v| v * TWIST_MIN / size);
    }
    out
}

/// `twist` moved towards `want` by at most what `accel` allows in `dt` seconds: m/s² on the
/// two speeds, four times that in rad/s² on the turn.
pub fn slew(twist: [f64; 3], want: [f64; 3], accel: f64, dt: f64) -> [f64; 3] {
    let most = [accel * dt, accel * dt, 4.0 * accel * dt];
    std::array::from_fn(|k| twist[k] + (want[k] - twist[k]).clamp(-most[k], most[k]))
}

/// A rectangle of the grasp frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Box2 {
    pub x: [f64; 2],
    pub y: [f64; 2],
}

impl Box2 {
    pub fn contains(&self, [x, y]: [f64; 2]) -> bool {
        x >= self.x[0] && x <= self.x[1] && y >= self.y[0] && y <= self.y[1]
    }

    fn corners(&self) -> [[f64; 2]; 4] {
        [
            [self.x[0], self.y[0]],
            [self.x[1], self.y[0]],
            [self.x[1], self.y[1]],
            [self.x[0], self.y[1]],
        ]
    }
}

/// The x and y of the range a skill declares for its command, or why the fetch cannot use it:
/// none declared, a malformed one, or one whose third slot does not take the zero the grasp is
/// sent.
pub fn declared(range: &Result<Option<CommandRange>, String>) -> Result<Box2, String> {
    match range {
        Ok(Some(range)) if range.min[2] <= 0.0 && range.max[2] >= 0.0 => Ok(Box2 {
            x: [range.min[0], range.max[0]],
            y: [range.min[1], range.max[1]],
        }),
        Ok(Some(range)) => Err(format!(
            "its command range's third slot is {} to {}, which does not take the 0 a grasp is \
             sent",
            range.min[2], range.max[2]
        )),
        Ok(None) => Err(
            "it declares no command range: add it again with `robotctl policy add ... \
             --command-min X,Y,0 --command-max X,Y,0`"
                .to_owned(),
        ),
        Err(reason) => Err(format!("its command range is malformed: {reason}")),
    }
}

/// The range a skill declares for its command's third slot, when it is a range: the angle of a
/// long object ([`crate::object::grasp_angle`]). A skill that declares 0 to 0 there is not told
/// one.
pub fn declared_angle(range: &Result<Option<CommandRange>, String>) -> Option<[f64; 2]> {
    match range {
        Ok(Some(range)) if range.max[2] - range.min[2] > 1e-6 => Some([range.min[2], range.max[2]]),
        _ => None,
    }
}

/// The box a grasp is triggered in: `accept` round the aim, cut to what the skill declares.
/// `None` when the two do not meet — an aim the skill does not take.
pub fn accept_box(params: &FetchParams, declared: &Box2) -> Option<Box2> {
    let x = [
        (params.aim_x_m - params.accept_x_m).max(declared.x[0]),
        (params.aim_x_m + params.accept_x_m).min(declared.x[1]),
    ];
    let y = [
        (params.aim_y_m - params.accept_y_m).max(declared.y[0]),
        (params.aim_y_m + params.accept_y_m).min(declared.y[1]),
    ];
    let aim = [params.aim_x_m, params.aim_y_m];
    let cut = Box2 { x, y };
    (x[0] <= x[1] && y[0] <= y[1] && declared.contains(aim) && cut.contains(aim)).then_some(cut)
}

/// The head joints, measured, brought inside the poses the grasp starts from. `home` is the
/// home pose's head joints.
fn head_start(measured: [f64; 4], home: [f64; 4]) -> [f64; 4] {
    std::array::from_fn(|i| {
        let (lo, hi) = HEAD_START[i];
        measured[i].clamp(home[i] + lo + HEAD_MARGIN, home[i] + hi - HEAD_MARGIN)
    })
}

/// Whether the measured head is a pose the grasp starts from.
fn head_ready(measured: [f64; 4], home: [f64; 4]) -> bool {
    (0..4).all(|i| {
        let (lo, hi) = HEAD_START[i];
        (home[i] + lo - HEAD_SLACK..=home[i] + hi + HEAD_SLACK).contains(&measured[i])
    })
}

/// What the loop tells the fetch each tick.
#[derive(Debug, Clone)]
pub struct Inputs<'a> {
    pub now: Instant,
    /// The trunk in the odometry's world, and its heading.
    pub trunk: [f64; 2],
    pub yaw: f64,
    /// The stance centre's pose there, from the two soles. `None` before the odometry runs.
    pub stance: Option<[f64; 3]>,
    /// The head joints, measured, and what the head is being asked this tick.
    pub head: [f64; 4],
    pub head_command: [f64; 4],
    /// The mouth joint, measured, radians.
    pub mouth: f64,
    /// This tick's object estimate. `None` while the estimator has nothing to say yet.
    pub object: Option<&'a proto::ObjectState>,
    /// A walk on footsteps is running; and how the last one ended, while that is published.
    pub walking: bool,
    pub walk_done: Option<&'a proto::FootstepsDone>,
    /// The policy is driving a robot that is up.
    pub driving: bool,
    pub fallen: bool,
    /// A stick is pushed.
    pub stick: bool,
    /// Something else has the robot — another game, body-pose mode, the seat — by name.
    pub other: Option<&'static str>,
    /// A scripted move is in flight.
    pub busy: bool,
    /// What the grasp skill declares now, or why it cannot be used.
    pub range: Result<Box2, String>,
    /// The range it declares for its command's third slot, when that is more than the one
    /// value 0: a skill that is told which way the object lies.
    pub angle_range: Option<[f64; 2]>,
    /// The running footstep walk's next landings, soonest first: sole poses in the odometry's
    /// world.
    pub landings: &'a [[f64; 3]],
    /// The two soles in the odometry's world, left then right, for the picture.
    pub soles: Option<[[f64; 3]; 2]>,
    /// The footstep plan last made for [`Drive::plan_to`], when the planner made one.
    pub plan: Option<&'a Plan>,
}

/// What the fetch asks of the loop this tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// Keep the object estimate running, with the head in this mode. `None`: let it lapse.
    pub object: Option<HeadMode>,
    /// A head pose that goes over the estimator's.
    pub head: Option<[f64; 4]>,
    /// A footstep goal to start, answered with [`Fetch::goal_outcome`].
    pub goal: Option<proto::FootstepGoalParams>,
    /// End the walk on footsteps now.
    pub stop_walk: bool,
    /// The grasp to start, answered with [`Fetch::grasp_outcome`]: the skill and its command.
    pub grasp: Option<(String, [f64; 3])>,
    /// The twist for the walking policy this tick, `[vx, vy, yaw rate]`. `None`: none of the
    /// fetch's, and the robot stands unless a footstep walk has it.
    pub twist: Option<[f64; 3]>,
    /// Plan footsteps from where the feet are to this stance pose in the odometry's world;
    /// the plan comes back as [`Inputs::plan`].
    pub plan_to: Option<[f64; 3]>,
    /// The disc the footstep planner keeps the feet out of, `[x, y, radius]` in the odometry's
    /// world: the object. For the walk on footsteps and for [`Self::plan_to`] alike.
    pub obstacle: Option<[f64; 3]>,
    pub state: proto::FetchState,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Walk {
    /// A turn in place while looking for the object.
    Turn,
    /// A leg towards an object farther than one goal goes.
    Approach,
    /// To the pose the grasp is triggered from.
    Place,
    /// A step back to see the object again.
    Back,
}

/// What a walk on the walking policy is for.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Go {
    /// Towards where it will stand, until the hand-over distance.
    Approach,
    /// A turn in place to this heading, while looking for the object.
    Turn { to: f64 },
    /// Straight back by this much, to see the object again.
    Back { m: f64 },
}

/// What the footstep network does in the walking policy's place.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Steps {
    /// Turn on the spot to this heading in the odometry's world.
    Turn { to: f64 },
    /// Step straight back by this many metres.
    Back { m: f64 },
}

/// The walks the walking policy has been seen not to make in this fetch.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Stuck {
    Approach = 0,
    Turn = 1,
    Back = 2,
}

/// What a look, standing, is for.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Look {
    /// After the hand-over: where to place the feet.
    Place,
    /// The last look: grasp, correct, or give up.
    Decide,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Find {
    Ahead,
    Far,
    Left,
    Right,
    Near,
}

#[derive(Debug, Clone, PartialEq)]
enum Phase {
    Finding {
        since: Instant,
        look: Find,
        look_since: Instant,
    },
    Walking {
        kind: Walk,
        sent: Instant,
        /// The loop took the goal.
        taken: bool,
        /// The walk was seen walking.
        began: bool,
        goal: [f64; 3],
        /// Where the trunk was when this walk was planned: the line it walks.
        from: [f64; 2],
        reaimed: Instant,
        reaims: u32,
    },
    /// Walking on the walking policy, steered by a twist.
    Driving {
        kind: Go,
        since: Instant,
        /// Where the trunk was, and its heading, when this began.
        from: [f64; 2],
        yaw0: f64,
        /// Turning on the spot to face the object before walking at it.
        turning: bool,
        /// When a plan was last asked for.
        planned: Option<Instant>,
        /// The window being watched for a walk that is not happening: since when, where the
        /// trunk was and its heading then, and whether it was a turn on the spot (1) or not.
        watch: Option<(Instant, [f64; 2], f64, u8)>,
        /// The tick before this one: when, and where the trunk was.
        tick: Instant,
        last: [f64; 2],
    },
    /// Standing still before a footstep walk that takes over from the walking policy.
    Stopping {
        since: Instant,
        then: Steps,
    },
    Settling {
        since: Instant,
        look: Look,
    },
    Looking {
        since: Instant,
        /// The estimate's look count when the look began.
        base: u32,
        look: Look,
    },
    Readying {
        since: Instant,
        /// The head command, moved each tick until the measured head is at `want`.
        head: [f64; 4],
        want: [f64; 4],
    },
    Grasping {
        asked: Instant,
        asks: u32,
        /// Waiting for the loop's answer to an ask.
        pending: bool,
        started: Option<Instant>,
    },
    Checking {
        since: Instant,
        mouth_sum: f64,
        mouth_n: u32,
        base: u32,
        floor: bool,
    },
    Ended {
        at: Instant,
    },
}

/// What one try did, for its line in the journal.
#[derive(Debug, Clone, Default)]
struct Try {
    /// How far the object was from the trunk when it was found, metres.
    start_m: Option<f64>,
    walks: u32,
    steps: u32,
    corrections: u32,
    /// Walks on the walking policy, and how long and how far they went, seconds and metres.
    drives: u32,
    drive_s: f64,
    drive_m: f64,
    /// The last look: the place, the uncertainty, and whether it was seen or remembered.
    target: Option<[f64; 2]>,
    sigma: Option<f64>,
    seen: Option<bool>,
    command: Option<[f64; 2]>,
    /// The angle the grasp was told, its command's third slot.
    command_angle: Option<f64>,
    /// The place at the first last-look of the try: where the walk put the object, before any
    /// correction.
    first: Option<[f64; 2]>,
    /// The object's shape at the last look: length, width, and for a long one how it lay to
    /// the beak ([`proto::ObjectState::angle`]).
    extent: Option<[f64; 2]>,
    angle: Option<f64>,
    score: Option<f32>,
    /// Corrective walks that were for the angle alone.
    turned: u32,
    /// Footstep goals sent, re-aims included.
    goals: u32,
    /// Where the object really was when the grasp was sent, when something knows (duck-sim).
    truth: Option<[f64; 2]>,
    mouth_deg: Option<f64>,
    floor: Option<bool>,
}

pub struct Fetch {
    fk: HeadFk,
    trunk_height: f64,
    home_head: [f64; 4],
    params: FetchParams,
    phase: Option<Phase>,
    started: Instant,
    try_started: Instant,
    tries: u32,
    this: Try,
    stop: Option<String>,
    reason: Option<String>,
    outcome: &'static str,
    detail: String,
    goal: Option<[f64; 3]>,
    object_odom: Option<[f64; 2]>,
    /// Where the object was, in the odometry's world, when the grasp was sent.
    grasped_at: Option<[f64; 2]>,
    stance: Stance,
    /// When the search began, kept across a turn in place.
    find_resume: Option<Instant>,
    /// The estimate's look count when the search began.
    find_base: Option<u32>,
    /// The last look saw nothing and a step back was the answer.
    /// The walks the walking policy would not make in this fetch, by [`Stuck`]: footsteps make
    /// those from then on.
    stuck: [bool; 3],
    stepped_back: bool,
    /// The next search begins with a step back: the try before it grasped and missed.
    back_first: bool,
    /// A grasp has been at the object since it was last seen whole.
    disturbed: bool,
    /// The twist being sent to the walking policy, and what the last plan says it should be,
    /// with when that plan came and which it was.
    twist: [f64; 3],
    want: Option<([f64; 3], Instant)>,
    plan_id: Option<u64>,
    /// The plan's path and the point on it the twist aims at, for the picture.
    path: Vec<[f64; 2]>,
    ahead: Option<[f64; 2]>,
    /// Answers the loop owes: a footstep goal, a grasp.
    goal_asked: bool,
    grasp_asked: bool,
    /// The object's shape as last known, and for a long one the heading of the side it is
    /// being stood at from.
    thing: Option<Thing>,
    side: Option<f64>,
    lie: Latch,
    chosen: Option<Chosen>,
    /// The planner is told to keep the feet off the object for the rest of the try: a landing
    /// on it was planned.
    keep_feet: bool,
    /// Where the walk is going first, round the object.
    via: Option<[f64; 3]>,
    /// The planner's obstacle this tick.
    keep_out: Option<[f64; 3]>,
    /// Tries not yet written to the record, one JSON object each.
    records: Vec<String>,
    last_state: proto::FetchState,
}

impl Fetch {
    pub fn new(home_head: [f64; 4]) -> Self {
        let now = Instant::now();
        Self {
            fk: HeadFk::alpha(),
            trunk_height: kinematics::Model::alpha().trunk_height_m(),
            home_head,
            params: FetchParams::default(),
            phase: None,
            started: now,
            try_started: now,
            tries: 0,
            this: Try::default(),
            stop: None,
            reason: None,
            outcome: "",
            detail: String::new(),
            goal: None,
            object_odom: None,
            grasped_at: None,
            stance: STANCE_DEFAULT,
            find_resume: None,
            find_base: None,
            stuck: [false; 3],
            stepped_back: false,
            back_first: false,
            disturbed: false,
            twist: [0.0; 3],
            want: None,
            plan_id: None,
            path: Vec::new(),
            ahead: None,
            goal_asked: false,
            grasp_asked: false,
            thing: None,
            side: None,
            lie: Latch::default(),
            chosen: None,
            keep_feet: false,
            via: None,
            keep_out: None,
            records: Vec::new(),
            last_state: proto::FetchState::default(),
        }
    }

    /// There is something to tick: a fetch running, or one just ended whose state is still
    /// published.
    pub fn active(&self) -> bool {
        self.phase.is_some()
    }

    /// The grasp skill of the fetch that is running.
    pub fn skill(&self) -> Option<&str> {
        self.running().then_some(self.params.skill.as_str())
    }

    /// A fetch is running — not ended, not absent.
    pub fn running(&self) -> bool {
        matches!(&self.phase, Some(phase) if !matches!(phase, Phase::Ended { .. }))
    }

    /// Start one, with the `[fetch]` section as it is now. One already running starts over.
    pub fn start(&mut self, params: FetchParams, now: Instant) {
        tracing::warn!(
            skill = %params.skill,
            aim_x = params.aim_x_m,
            aim_y = params.aim_y_m,
            tries = params.max_tries,
            "fetch: started"
        );
        *self = Self {
            params,
            phase: Some(Phase::Finding {
                since: now,
                look: Find::Ahead,
                look_since: now,
            }),
            started: now,
            try_started: now,
            tries: 1,
            records: std::mem::take(&mut self.records),
            ..Self::new(self.home_head)
        };
    }

    /// The tries that ended since this was last asked, one JSON object each, for the record
    /// (`robotctl robot fetch --stats`).
    pub fn take_records(&mut self) -> Vec<String> {
        std::mem::take(&mut self.records)
    }

    /// End it at the next tick, for `why`. Nothing to do with none running.
    pub fn stop(&mut self, why: &str) {
        if self.running() {
            self.stop = Some(why.to_owned());
        }
    }

    /// What became of the footstep goal [`Drive::goal`] asked for this tick.
    pub fn goal_outcome(&mut self, outcome: Result<(), String>) {
        if !std::mem::take(&mut self.goal_asked) {
            return;
        }
        match (outcome, self.phase.as_mut()) {
            (Ok(()), Some(Phase::Walking { taken, .. })) => *taken = true,
            (Err(why), Some(Phase::Walking { .. })) => {
                self.stop = Some(format!("the footstep goal was refused: {why}"));
            }
            _ => {}
        }
    }

    /// What became of the grasp [`Drive::grasp`] asked for this tick: `Ok` it started.
    pub fn grasp_outcome(&mut self, outcome: Result<(), String>, now: Instant) {
        if !std::mem::take(&mut self.grasp_asked) {
            return;
        }
        let Some(Phase::Grasping {
            asks,
            pending,
            started,
            ..
        }) = self.phase.as_mut()
        else {
            return;
        };
        *pending = false;
        match outcome {
            Ok(()) => *started = Some(now),
            Err(why) => {
                tracing::warn!(asks = *asks, %why, "fetch: the grasp was refused");
                if *asks >= GRASP_ASKS {
                    self.stop = Some(format!("the grasp was refused {asks} times: {why}"));
                } else {
                    self.detail = format!("grasp refused ({why}), asking again");
                }
            }
        }
    }

    /// One tick. `None` with no fetch running and none just ended.
    pub fn tick(&mut self, i: &Inputs<'_>) -> Option<Drive> {
        let phase = self.phase.clone()?;
        if let Phase::Ended { at } = phase {
            if i.now.saturating_duration_since(at) >= LINGER {
                self.phase = None;
                return None;
            }
            return Some(self.quiet());
        }
        let now = i.now;
        let driving = matches!(phase, Phase::Driving { .. });
        if !i.walking
            && !driving
            && let Some(stance) = i.stance
        {
            self.stance = Stance::measured(stance, i.trunk, i.yaw);
        }
        let object = i.object.and_then(|o| Some((o, o.target_m?, o.odom_m?)));
        if let Some((o, _, odom)) = object {
            self.lie.see(o);
            self.thing = Some(Thing::of(o, odom, self.lie.dir()));
            self.object_odom = Some(odom);
        }

        // Whatever takes the robot ends it, before anything is asked of the loop this tick.
        let grasping = matches!(phase, Phase::Grasping { .. });
        // The grasp puts the beak on the floor with the trunk pitched most of the way over,
        // which the fall verdict calls a fall — and the loop does not act on it while a move
        // runs either. So it is a fall only once the grasp is over and the robot has had the
        // time to be standing again.
        let bowing = grasping
            || matches!(phase, Phase::Checking { since, .. }
                if now.saturating_duration_since(since) < CHECK_SETTLE);
        let over = if let Some(why) = self.stop.take() {
            Some(why)
        } else if i.fallen && !bowing {
            Some("the robot fell".to_owned())
        } else if !i.driving {
            Some("the policy stopped driving".to_owned())
        } else if i.stick {
            Some("a stick took over".to_owned())
        } else if let Some(other) = i.other {
            Some(format!("{other} took over"))
        } else if i.busy && !grasping {
            Some("another move started".to_owned())
        } else if now.saturating_duration_since(self.started)
            >= Duration::from_millis(self.params.timeout_ms)
        {
            Some(format!(
                "not done after {} s, while {}",
                self.params.timeout_ms / 1000,
                name(&phase)
            ))
        } else {
            None
        };
        if let Some(why) = over {
            return Some(self.end("aborted", why, i));
        }
        let range = match &i.range {
            Ok(range) => *range,
            Err(why) => {
                let why = format!("{}: {why}", self.params.skill);
                return Some(self.end("aborted", why, i));
            }
        };
        let Some(accept) = accept_box(&self.params, &range) else {
            let why = format!(
                "{} does not take the aim ({}, {}): its range is x {} to {}, y {} to {}",
                self.params.skill,
                self.params.aim_x_m,
                self.params.aim_y_m,
                range.x[0],
                range.x[1],
                range.y[0],
                range.y[1]
            );
            return Some(self.end("aborted", why, i));
        };

        let mut drive = Drive {
            object: Some(HeadMode::Track),
            head: None,
            goal: None,
            stop_walk: false,
            grasp: None,
            twist: None,
            plan_to: None,
            obstacle: None,
            state: proto::FetchState::default(),
        };
        let fresh = |o: &proto::ObjectState| {
            o.seen && o.age_ms.is_some_and(|ms| ms <= FRESH.as_millis() as u64)
        };

        match phase {
            Phase::Finding {
                since,
                look,
                look_since,
            } => {
                // Looks are counted from when this search began: a track left over from before,
                // with one stray look on it, is not the object found.
                let base = match i.object {
                    Some(o) => *self
                        .find_base
                        .insert(self.find_base.map_or(o.looks, |b| b.min(o.looks))),
                    None => 0,
                };
                let in_sight = i.object.is_some_and(fresh);
                // After a grasp that missed the robot stands over where the object was: a step
                // back first, and the last look again from there.
                if std::mem::take(&mut self.back_first) && self.walks() < WALKS_MAX {
                    self.detail = "stepping back for another try".to_owned();
                    self.back(self.params.retry_back_m, i, &mut drive);
                } else
                // A box cut by the picture's edge says roughly where to point the head and
                // nothing about where to walk: the head goes there and the next look is whole.
                if let Some((o, target, odom)) = object
                    && o.looks.saturating_sub(base) >= FIND_LOOKS
                    && fresh(o)
                    && !o.clipped
                {
                    if self.this.start_m.is_none() {
                        self.this.start_m = Some(target[0].hypot(target[1]));
                    }
                    tracing::info!(
                        x = target[0],
                        y = target[1],
                        sigma = o.sigma_m,
                        "fetch: found it"
                    );
                    self.walk_to(odom, i, &mut drive, true);
                } else if let Some(camera) = i
                    .object
                    .map(|o| o.camera.as_str())
                    .filter(|line| !line.starts_with("looking") && !line.starts_with("retuning"))
                    .filter(|line| *line != "off")
                    .filter(|_| now.saturating_duration_since(since) >= Duration::from_secs(4))
                {
                    let why = format!("the camera is not looking: {camera}");
                    return Some(self.end("aborted", why, i));
                } else if let Some(missing) = i
                    .object
                    .and_then(|o| o.camera.split_once("not running: "))
                    .map(|(_, what)| what)
                {
                    let why = format!("the object detector is not running: {missing}");
                    return Some(self.end("aborted", why, i));
                } else if now.saturating_duration_since(since)
                    >= Duration::from_millis(self.params.find_timeout_ms)
                {
                    let why = format!(
                        "no object found in {} s",
                        self.params.find_timeout_ms / 1000
                    );
                    return Some(self.fail(why, i));
                } else if now.saturating_duration_since(look_since) >= FIND_LOOK {
                    // The next look: the sweep, then a turn, then the sweep again.
                    let next = match look {
                        Find::Ahead => Some(Find::Far),
                        Find::Far => Some(Find::Left),
                        Find::Left => Some(Find::Right),
                        Find::Right => Some(Find::Near),
                        Find::Near => None,
                    };
                    let turn = self.params.turn_deg.to_radians();
                    match next {
                        Some(look) => {
                            self.phase = Some(Phase::Finding {
                                since,
                                look,
                                look_since: now,
                            });
                        }
                        None if turn.abs() > 1e-3 && self.walks() < WALKS_MAX => {
                            self.detail = "turning to look elsewhere".to_owned();
                            if self.params.handover_m > 0.0 {
                                let to = wrap(i.yaw + turn);
                                self.go(Go::Turn { to }, i, &mut drive);
                            } else {
                                self.turn_steps(turn, i, &mut drive);
                            }
                            // The search's clock goes on across the turn.
                            self.find_resume = Some(since);
                        }
                        None => {
                            self.phase = Some(Phase::Finding {
                                since,
                                look: Find::Ahead,
                                look_since: now,
                            });
                        }
                    }
                }
                if let Some(Phase::Finding { look, .. }) = &self.phase {
                    let (ahead, side, what) = match look {
                        Find::Ahead => (0.35, 0.0, "looking ahead"),
                        Find::Far => (1.0, 0.0, "looking far ahead"),
                        Find::Left => (0.6, 0.5, "looking left"),
                        Find::Right => (0.6, -0.5, "looking right"),
                        Find::Near => (0.14, 0.0, "looking at its feet"),
                    };
                    // The head is the search's until something is in sight; then the estimator
                    // centres it.
                    if !in_sight {
                        drive.head = Some(
                            self.fk
                                .look_at([ahead, side, -self.trunk_height], 0.0)
                                .joints,
                        );
                    }
                    self.detail = what.to_owned();
                }
            }

            Phase::Walking {
                kind,
                sent,
                taken,
                began,
                goal,
                from,
                reaimed,
                reaims,
            } => {
                let since = now.saturating_duration_since(sent);
                let began = began || (taken && i.walking);
                self.phase = Some(Phase::Walking {
                    kind,
                    sent,
                    taken,
                    began,
                    goal,
                    from,
                    reaimed,
                    reaims,
                });
                if !taken {
                    if since >= GOAL_ANSWER {
                        let why = "the footstep goal was not taken".to_owned();
                        return Some(self.end("aborted", why, i));
                    }
                } else if kind != Walk::Turn && kind != Walk::Back && object.is_none() {
                    // Walking at something that is no longer there to walk at.
                    drive.stop_walk = i.walking;
                    self.detail = "lost it while walking".to_owned();
                    self.find_again(now);
                } else if i.walking {
                    if since >= WALK_MAX {
                        drive.stop_walk = true;
                        let why = "a walk did not end".to_owned();
                        return Some(self.end("aborted", why, i));
                    }
                    // A landing on the object's footprint. One the planner can still move: it is
                    // told to keep the feet off the object from now on. The swing foot's, which
                    // nothing can move: the walk stops short of it, and a look decides the next
                    // walk. (Where it will stand is checked when it is chosen; a goal with no
                    // clear place to stand is walked to all the same.)
                    let mut stopped = false;
                    if matches!(kind, Walk::Approach | Walk::Place)
                        && began
                        && since >= LANDINGS_AFTER
                        && let Some(thing) = self.thing
                    {
                        let keep = thing.rect(FOOT_MARGIN_M);
                        let on = |sole: &[f64; 3]| Rect::sole(*sole).overlaps(&keep);
                        if !steps_on(goal, &keep) {
                            let mut next = i.landings.iter().take(STEPS_CHECKED);
                            let swing = next.next().is_some_and(on);
                            if next.any(on) && !self.keep_feet {
                                tracing::info!(
                                    "fetch: a planned landing is on the object; \
                                                the planner keeps the feet off it from now on"
                                );
                                self.keep_feet = true;
                            }
                            if swing {
                                drive.stop_walk = true;
                                self.keep_feet = true;
                                if self.this.corrections >= self.params.max_corrections {
                                    let why = "the next footstep would have landed on the \
                                               object"
                                        .to_owned();
                                    return Some(self.fail(why, i));
                                }
                                self.this.corrections += 1;
                                self.detail = "stopped short of stepping on it".to_owned();
                                tracing::info!(
                                    "fetch: the next footstep would land on the object; \
                                     stopped, looking again"
                                );
                                self.goal = None;
                                self.phase = Some(Phase::Settling {
                                    since: now,
                                    look: Look::Place,
                                });
                                stopped = true;
                            }
                        }
                    }
                    // Re-aim from a fresh sighting: the estimate gets better as it gets nearer.
                    // The standing place is kept unless the object moved (`stand`), and a
                    // re-aim moves the goal a step at a time.
                    if !stopped
                        && matches!(kind, Walk::Approach | Walk::Place)
                        && reaims < REAIM_MAX
                        && now.saturating_duration_since(reaimed) >= REAIM_EVERY
                        && let Some((o, _, odom)) = object
                        && fresh(o)
                    {
                        let to = self.stand(odom, from, i, false);
                        let moved = dist([to.goal[0], to.goal[1]], [goal[0], goal[1]])
                            > self.params.reaim_m
                            || wrap(to.goal[2] - goal[2]).abs() > REAIM_YAW;
                        let next = step_towards(goal, to.goal);
                        // Not while the way there is round the object: that walk ends first.
                        let within = dist(i.trunk, to.trunk) <= self.params.leg_m
                            && self.way(i, &to).is_none();
                        let resend = match kind {
                            Walk::Approach => within,
                            _ => moved,
                        };
                        if resend {
                            let next = match kind {
                                Walk::Approach => to.goal,
                                _ => next,
                            };
                            self.this.goals += 1;
                            self.phase = Some(Phase::Walking {
                                kind: Walk::Place,
                                sent,
                                taken,
                                began,
                                goal: next,
                                from,
                                reaimed: now,
                                reaims: reaims + 1,
                            });
                            self.goal = Some(next);
                            self.goal_asked = true;
                            drive.goal = Some(world_goal(next));
                        }
                    }
                } else if let Some(done) = i.walk_done.filter(|_| began) {
                    if !done.settling {
                        self.this.steps += done.touchdowns;
                        match done.outcome.as_str() {
                            "cancelled" => {
                                let why = format!(
                                    "the walk was cancelled: {}",
                                    done.reason.as_deref().unwrap_or("no reason given")
                                );
                                return Some(self.end("aborted", why, i));
                            }
                            outcome => {
                                if outcome != "reached" {
                                    tracing::info!(
                                        outcome,
                                        reason = done.reason.as_deref().unwrap_or(""),
                                        "fetch: the walk did not reach its goal; looking anyway"
                                    );
                                }
                                self.after_walk(kind, now);
                            }
                        }
                    }
                } else if since >= WALK_VANISHED {
                    self.after_walk(kind, now);
                }
            }

            Phase::Driving {
                kind,
                since,
                from,
                yaw0,
                turning,
                planned,
                watch,
                tick,
                last,
            } => {
                let dt = now.saturating_duration_since(tick).as_secs_f64().min(0.1);
                self.this.drive_s += dt;
                self.this.drive_m += dist(i.trunk, last);
                let ran = now.saturating_duration_since(since);
                let mut turning = turning;
                let mut planned = planned;
                // The angle left of a turn on the spot, when this tick is one.
                let mut spin: Option<f64> = None;
                // What the walking policy should be doing now, before it is smoothed — or
                // `None` when this walk is over.
                let want: Option<[f64; 3]> = match kind {
                    Go::Turn { to } => {
                        let off = wrap(to - i.yaw);
                        spin = Some(off);
                        (off.abs() > TURN_THERE && ran < Duration::from_secs(10))
                            .then(|| [0.0, 0.0, turn_rate(off, &self.params)])
                    }
                    Go::Back { m } => {
                        let (sin, cos) = yaw0.sin_cos();
                        let back = -((i.trunk[0] - from[0]) * cos + (i.trunk[1] - from[1]) * sin);
                        let limit = Duration::from_secs_f64(2.0 + m / BACK_SPEED);
                        (back < m && ran < limit).then_some([-BACK_SPEED, 0.0, 0.0])
                    }
                    Go::Approach => match object {
                        // Nothing to walk at any more, or nothing seen of it for too long.
                        None => None,
                        Some((o, _, _))
                            if o.age_ms
                                .is_none_or(|ms| ms > DRIVE_BLIND.as_millis() as u64) =>
                        {
                            None
                        }
                        Some((o, _, odom)) => {
                            let to = self.stand(odom, i.trunk, i, false);
                            let far = dist(i.trunk, to.trunk);
                            self.goal = Some(to.goal);
                            // Round the object first, when the straight way crosses it: the
                            // feet are handed over only on the clear side.
                            let via = self.way(i, &to);
                            self.via = via;
                            let towards = via.unwrap_or(to.goal);
                            let (towards_trunk, _) = self.stance.trunk_of(towards);
                            if far <= self.params.handover_m && via.is_none() {
                                None
                            } else {
                                // Face it first when it is well off to a side: the camera
                                // keeps it, and the plan is then a walk ahead.
                                let bearing = wrap(
                                    (odom[1] - i.trunk[1]).atan2(odom[0] - i.trunk[0]) - i.yaw,
                                );
                                turning = if turning {
                                    bearing.abs() > TURN_DONE
                                } else {
                                    bearing.abs() > self.params.turn_first_deg.to_radians()
                                };
                                // The plan, asked again as the robot and the estimate move —
                                // only on an object in sight, so a stale place is not chased
                                // with fresh plans.
                                if !turning
                                    && planned.is_none_or(|at| {
                                        now.saturating_duration_since(at) >= REPLAN_EVERY
                                    })
                                    && (fresh(o) || self.want.is_none())
                                {
                                    planned = Some(now);
                                    drive.plan_to =
                                        Some(plan_goal(self.stance.goal(i.trunk, i.yaw), towards));
                                }
                                if let Some(plan) = i.plan
                                    && self.plan_id != Some(plan.id)
                                {
                                    self.plan_id = Some(plan.id);
                                    match lookahead(
                                        plan,
                                        self.params.lookahead_steps,
                                        self.params.step_period_s,
                                    ) {
                                        Some(ahead) => {
                                            self.want = Some((ahead.twist, now));
                                            self.path = ahead.path;
                                            self.ahead = Some([ahead.point[0], ahead.point[1]]);
                                        }
                                        None => self.want = None,
                                    }
                                }
                                let slow = SLOW_SHARE
                                    + (1.0 - SLOW_SHARE)
                                        * ((far - self.params.handover_m) / SLOW_OVER_M)
                                            .clamp(0.0, 1.0);
                                Some(if turning {
                                    self.detail = "turning to face it".to_owned();
                                    spin = Some(bearing);
                                    [0.0, 0.0, turn_rate(bearing, &self.params)]
                                } else if let Some((twist, at)) = self.want
                                    && now.saturating_duration_since(at) <= PLAN_STALE
                                {
                                    self.detail = "on the plan".to_owned();
                                    twist.map(|v| v * slow)
                                } else {
                                    // No plan to steer by (the planner has none yet, or gave
                                    // none): straight at where it will stand.
                                    self.detail = "straight at it".to_owned();
                                    let ahead = rot(
                                        [
                                            towards_trunk[0] - i.trunk[0],
                                            towards_trunk[1] - i.trunk[1],
                                        ],
                                        -i.yaw,
                                    );
                                    let far = ahead[0].hypot(ahead[1]);
                                    let speed = self.params.drive_vx_max * slow / far.max(1e-6);
                                    [ahead[0] * speed, ahead[1] * speed, TURN_GAIN * bearing]
                                })
                            }
                        }
                    },
                };
                // A walk that is not happening: some floors, and the simulator, hold the walking
                // policy's feet where they are below some command. Watched in windows; a window
                // with a twist asked the whole time and next to no movement hands this piece —
                // and every later one like it in this fetch — to the footstep network.
                let mut watch = watch;
                let mut on_steps = false;
                // A twist that is nearly all turn is watched for its turning.
                let turns =
                    want.is_some_and(|w| w[0].hypot(w[1]) * STALL.as_secs_f64() < 2.0 * STALL_M);
                let moving = u8::from(spin.is_some() || turns);
                match (want, watch) {
                    (Some(_), Some((at, was, yaw, kind_was))) if kind_was == moving => {
                        if now.saturating_duration_since(at) >= STALL {
                            let stalled = if moving == 1 {
                                wrap(i.yaw - yaw).abs() < STALL_RAD
                            } else {
                                dist(i.trunk, was) < STALL_M
                            };
                            if stalled {
                                on_steps = true;
                            } else {
                                watch = Some((now, i.trunk, i.yaw, moving));
                            }
                        }
                    }
                    (Some(_), _) => watch = Some((now, i.trunk, i.yaw, moving)),
                    (None, _) => watch = None,
                }
                // A turn on the spot it has already been seen not to make is not tried again.
                on_steps |= want.is_some() && spin.is_some() && self.stuck[Stuck::Turn as usize];
                if on_steps {
                    self.halt();
                    let (which, then) = match (kind, spin) {
                        (Go::Turn { to }, _) => (Stuck::Turn, Some(Steps::Turn { to })),
                        (Go::Approach, Some(left)) => (
                            Stuck::Turn,
                            Some(Steps::Turn {
                                to: wrap(i.yaw + left),
                            }),
                        ),
                        (Go::Back { m }, _) => {
                            let (sin, cos) = yaw0.sin_cos();
                            let done =
                                -((i.trunk[0] - from[0]) * cos + (i.trunk[1] - from[1]) * sin);
                            (
                                Stuck::Back,
                                Some(Steps::Back {
                                    m: (m - done).max(0.02),
                                }),
                            )
                        }
                        (Go::Approach, None) => (Stuck::Approach, None),
                    };
                    self.stuck[which as usize] = true;
                    tracing::warn!(
                        what = ?which,
                        "fetch: the walking policy is not moving the robot; footsteps do this"
                    );
                    self.detail = "the walk is not moving it: footsteps".to_owned();
                    self.phase = Some(match then {
                        Some(then) => Phase::Stopping { since: now, then },
                        // The approach: what is left of it is the footstep network's, after the
                        // same look a hand-over takes.
                        None => Phase::Settling {
                            since: now,
                            look: Look::Place,
                        },
                    });
                }
                match want {
                    _ if on_steps => {}
                    Some(want) if ran < DRIVE_MAX => {
                        let want = clip_twist(want, &self.params);
                        self.twist = slew(self.twist, want, self.params.drive_accel, dt.max(0.02));
                        drive.twist = Some(self.twist);
                        self.phase = Some(Phase::Driving {
                            kind,
                            since,
                            from,
                            yaw0,
                            turning,
                            planned,
                            watch,
                            tick: now,
                            last: i.trunk,
                        });
                    }
                    Some(_) => {
                        let why = "a walk did not end".to_owned();
                        return Some(self.end("aborted", why, i));
                    }
                    None => {
                        // Over: the twist goes, and the robot stands. What comes next looks
                        // from standing still.
                        self.halt();
                        match kind {
                            Go::Turn { .. } => {
                                self.phase = Some(Phase::Finding {
                                    since: self.find_resume.take().unwrap_or(now),
                                    look: Find::Ahead,
                                    look_since: now,
                                });
                            }
                            Go::Back { .. } => {
                                self.phase = Some(Phase::Settling {
                                    since: now,
                                    look: Look::Decide,
                                });
                            }
                            Go::Approach
                                if object.is_some_and(|(o, _, _)| {
                                    o.age_ms
                                        .is_some_and(|ms| ms <= DRIVE_BLIND.as_millis() as u64)
                                }) =>
                            {
                                tracing::info!(
                                    secs = (self.this.drive_s * 10.0).round() / 10.0,
                                    m = (self.this.drive_m * 100.0).round() / 100.0,
                                    "fetch: at the hand-over; footsteps from here"
                                );
                                self.phase = Some(Phase::Settling {
                                    since: now,
                                    look: Look::Place,
                                });
                            }
                            Go::Approach => {
                                // Lost before it got anywhere: the same approach again would
                                // lose it the same way, so what it was failing to do is the
                                // footstep network's from here.
                                let turned = wrap(i.yaw - yaw0).abs();
                                let walked = dist(i.trunk, from);
                                if ran >= Duration::from_secs(1) && walked < 2.0 * STALL_M {
                                    if turning && turned < 3.0 * STALL_RAD {
                                        self.stuck[Stuck::Turn as usize] = true;
                                    } else if !turning && turned < 3.0 * STALL_RAD {
                                        self.stuck[Stuck::Approach as usize] = true;
                                    }
                                }
                                self.detail = "lost it while walking".to_owned();
                                self.find_again(now);
                            }
                        }
                    }
                }
            }

            // Stopped on the walking policy, to do on footsteps what it would not: the twist is
            // let die first, since a footstep walk does not start under one.
            Phase::Stopping { since, then } => {
                if !i.walking
                    && now.saturating_duration_since(since)
                        >= Duration::from_millis(self.params.settle_ms.max(500))
                {
                    match then {
                        Steps::Turn { to } => self.turn_steps(wrap(to - i.yaw), i, &mut drive),
                        Steps::Back { m } => self.back_steps(m, i, &mut drive),
                    }
                }
            }

            Phase::Settling { since, look } => {
                self.detail.clear();
                if !i.walking
                    && now.saturating_duration_since(since)
                        >= Duration::from_millis(self.params.settle_ms)
                {
                    self.phase = Some(Phase::Looking {
                        since: now,
                        base: i.object.map_or(0, |o| o.looks),
                        look,
                    });
                }
            }

            // After the hand-over: a look, standing, at where the object is, and the footstep
            // goal that places the feet for it. No decision here — that is the last look's.
            Phase::Looking {
                since,
                base,
                look: Look::Place,
            } => {
                self.detail = "where to place the feet".to_owned();
                let waited = now.saturating_duration_since(since);
                let over = waited >= Duration::from_millis(self.params.look_ms);
                match object {
                    None => {
                        self.detail = "lost it at the hand-over".to_owned();
                        self.find_again(now);
                    }
                    Some((o, _, odom)) => {
                        let base = base.min(o.looks);
                        self.phase = Some(Phase::Looking {
                            since,
                            base,
                            look: Look::Place,
                        });
                        let seen = fresh(o)
                            && !o.clipped
                            && o.looks.saturating_sub(base) >= self.params.looks_min;
                        let remembered = over
                            && o.age_ms
                                .is_some_and(|ms| ms <= self.params.remembered_max_ms);
                        if seen || remembered {
                            // From a look standing still: the place afresh, on the same side.
                            self.chosen = None;
                            self.walk_to(odom, i, &mut drive, false);
                        } else if over {
                            self.detail = "not seen at the hand-over".to_owned();
                            self.find_again(now);
                        }
                    }
                }
            }

            Phase::Looking {
                since,
                base,
                look: Look::Decide,
            } => {
                let waited = now.saturating_duration_since(since);
                let look_for = Duration::from_millis(self.params.look_ms);
                // The second half with the head down: under the beak is where it hides.
                if waited >= look_for / 2 {
                    drive.object = Some(HeadMode::Down);
                    self.detail = "head down".to_owned();
                } else {
                    self.detail = "head tracking".to_owned();
                }
                match object {
                    None => {
                        self.detail = "lost it at the last look".to_owned();
                        self.find_again(now);
                    }
                    Some((o, target, odom)) => {
                        // A track that started over counts from where it started.
                        let base = base.min(o.looks);
                        self.phase = Some(Phase::Looking {
                            since,
                            base,
                            look: Look::Decide,
                        });
                        let sigma = o.sigma_m.unwrap_or(f64::INFINITY);
                        let sure = sigma <= self.params.sigma_max_m;
                        let seen = fresh(o)
                            && !o.clipped
                            && o.looks.saturating_sub(base) >= self.params.looks_min;
                        // A memory from before a grasp is of an object the beak has since
                        // been at: it is not where the robot goes blind.
                        let remembered = waited >= look_for
                            && !self.disturbed
                            && o.age_ms
                                .is_some_and(|ms| ms <= self.params.remembered_max_ms);
                        if sure && (seen || remembered) {
                            self.stepped_back = false;
                            self.disturbed &= !seen;
                            self.this.target = Some(target);
                            self.this.sigma = Some(sigma);
                            self.this.seen = Some(seen);
                            self.this.first.get_or_insert(target);
                            self.this.extent = o.extent_m;
                            self.this.angle = self.lying(o, i.yaw);
                            self.this.score = o.score;
                            // A long object that lies too far from across the beak is worth a
                            // walk, while there are walks left; after that it is grasped as
                            // it lies.
                            let inside = accept.contains(target);
                            let more = self.this.corrections < self.params.max_corrections;
                            let askew = self.params.across
                                && self.lying(o, i.yaw).is_some_and(|a| {
                                    a.abs() > self.params.across_max_deg.to_radians()
                                });
                            if inside && !(askew && more) {
                                self.ready(i, now);
                            } else if more {
                                self.this.corrections += 1;
                                self.this.turned += u32::from(inside);
                                self.detail = format!(
                                    "correction {} of {}",
                                    self.this.corrections, self.params.max_corrections
                                );
                                tracing::info!(
                                    x = target[0],
                                    y = target[1],
                                    angle_deg = self.lying(o, i.yaw).map(f64::to_degrees),
                                    correction = self.this.corrections,
                                    "fetch: outside the box, or lying wrong, at the last look; \
                                     correcting"
                                );
                                // From a look standing still: the place afresh, on the same side.
                                self.chosen = None;
                                self.walk_to(odom, i, &mut drive, false);
                            } else {
                                let why = format!(
                                    "the object is at ({:.3}, {:.3}), outside the box, after {} \
                                     corrections",
                                    target[0], target[1], self.this.corrections
                                );
                                return Some(self.fail(why, i));
                            }
                        } else if waited >= look_for {
                            // Not seen, and not remembered well enough: a step back, for an
                            // object hidden under the beak — and when that showed nothing
                            // either, it is not where it is remembered, and the search starts
                            // over.
                            let more = self.this.corrections < self.params.max_corrections
                                && self.this.walks < WALKS_MAX;
                            if more && std::mem::replace(&mut self.stepped_back, false) {
                                self.this.corrections += 1;
                                tracing::info!(
                                    "fetch: not seen after a step back; searching again"
                                );
                                self.find_again(now);
                                self.detail = "not where it was; looking again".to_owned();
                            } else if more {
                                self.this.corrections += 1;
                                self.stepped_back = true;
                                self.detail = "stepping back to see it".to_owned();
                                self.back(STEP_BACK_M, i, &mut drive);
                            } else {
                                let why = format!(
                                    "cannot see the object well enough to grasp it: ±{:.1} cm, \
                                     last seen {:.1} s ago",
                                    sigma * 100.0,
                                    o.age_ms.unwrap_or(0) as f64 / 1000.0
                                );
                                return Some(self.fail(why, i));
                            }
                        }
                    }
                }
            }

            Phase::Readying { since, head, want } => {
                // Closed on the measured joints, so it holds whatever the command's zero is.
                let head: [f64; 4] =
                    std::array::from_fn(|k| head[k] + HEAD_GAIN * (want[k] - i.head[k]));
                self.phase = Some(Phase::Readying { since, head, want });
                drive.head = Some(head);
                self.detail = "head to a start pose".to_owned();
                let waited = now.saturating_duration_since(since);
                let there = head_ready(i.head, self.home_head);
                if there || waited >= Duration::from_millis(self.params.ready_ms) {
                    if !there {
                        tracing::warn!(
                            head = ?i.head,
                            "fetch: the head is not in a pose the grasp starts from; grasping anyway"
                        );
                    }
                    // The place as it is now, asked against the range as it is now.
                    match object {
                        Some((o, target, odom)) if accept.contains(target) => {
                            // Which way it lies, for a skill that takes it; 0 for one that
                            // does not, and for an object that lies no way in particular.
                            let lies = self.lying(o, i.yaw);
                            let angle = match (i.angle_range, lies) {
                                (Some([low, high]), Some(angle)) => angle.clamp(low, high),
                                _ => 0.0,
                            };
                            self.this.target = Some(target);
                            self.this.command = Some(target);
                            self.this.command_angle = Some(angle);
                            self.this.extent = o.extent_m;
                            self.this.angle = lies;
                            self.this.truth = o.truth_m;
                            self.grasped_at = Some(odom);
                            self.phase = Some(Phase::Grasping {
                                asked: now,
                                asks: 1,
                                pending: true,
                                started: None,
                            });
                            self.grasp_asked = true;
                            self.disturbed = true;
                            drive.grasp =
                                Some((self.params.skill.clone(), [target[0], target[1], angle]));
                            drive.object = Some(HeadMode::Off);
                        }
                        Some(_) => {
                            // It left the box while the head moved: look again.
                            self.phase = Some(Phase::Looking {
                                since: now,
                                base: i.object.map_or(0, |o| o.looks),
                                look: Look::Decide,
                            });
                        }
                        None => self.find_again(now),
                    }
                }
            }

            Phase::Grasping {
                asked,
                asks,
                pending,
                started,
            } => {
                drive.object = Some(HeadMode::Off);
                self.detail.clear();
                match started {
                    Some(at) => {
                        let ran = now.saturating_duration_since(at);
                        if !i.busy && ran >= GRASP_MIN {
                            self.phase = Some(Phase::Checking {
                                since: now,
                                mouth_sum: 0.0,
                                mouth_n: 0,
                                base: i.object.map_or(0, |o| o.looks),
                                floor: false,
                            });
                        } else if ran >= Duration::from_millis(self.params.grasp_timeout_ms) {
                            let why = "the grasp did not end".to_owned();
                            return Some(self.end("aborted", why, i));
                        }
                    }
                    None if pending => {
                        if now.saturating_duration_since(asked) >= GOAL_ANSWER {
                            let why = "the grasp was not taken".to_owned();
                            return Some(self.end("aborted", why, i));
                        }
                    }
                    None => {
                        if now.saturating_duration_since(asked) >= GRASP_RETRY {
                            // Asked again with the place as it is now — and only inside the box.
                            match object {
                                Some((_, target, _)) if accept.contains(target) => {
                                    self.this.command = Some(target);
                                    self.phase = Some(Phase::Grasping {
                                        asked: now,
                                        asks: asks + 1,
                                        pending: true,
                                        started: None,
                                    });
                                    self.grasp_asked = true;
                                    drive.grasp = Some((
                                        self.params.skill.clone(),
                                        [target[0], target[1], 0.0],
                                    ));
                                }
                                _ => {
                                    self.phase = Some(Phase::Looking {
                                        since: now,
                                        base: i.object.map_or(0, |o| o.looks),
                                        look: Look::Decide,
                                    });
                                }
                            }
                        }
                    }
                }
            }

            Phase::Checking {
                since,
                mut mouth_sum,
                mut mouth_n,
                base,
                mut floor,
            } => {
                self.detail = "is it in the beak?".to_owned();
                let waited = now.saturating_duration_since(since);
                if waited >= CHECK_SETTLE {
                    mouth_sum += i.mouth;
                    mouth_n += 1;
                    // An object seen again, since the grasp, where the grasped one was.
                    if let (Some((o, _, odom)), Some(was)) = (object, self.grasped_at)
                        && fresh(o)
                        && o.looks.saturating_sub(base.min(o.looks)) >= FIND_LOOKS
                        && dist(odom, was) <= SAME_PLACE_M
                    {
                        floor = true;
                    }
                }
                self.phase = Some(Phase::Checking {
                    since,
                    mouth_sum,
                    mouth_n,
                    base: base.min(i.object.map_or(base, |o| o.looks)),
                    floor,
                });
                if waited >= CHECK_SETTLE + Duration::from_millis(self.params.check_ms)
                    && mouth_n > 0
                {
                    let mouth = (mouth_sum / f64::from(mouth_n)).to_degrees();
                    self.this.mouth_deg = Some(mouth);
                    self.this.floor = Some(floor);
                    let open = mouth >= self.params.held_mouth_deg;
                    return Some(match (open, floor) {
                        (true, false) => self.end("held", String::new(), i),
                        (true, true) => self.fail(
                            format!(
                                "the beak is open by {mouth:.1}° but an object is still on the \
                                 floor where it was"
                            ),
                            i,
                        ),
                        (false, true) => self.fail(
                            format!(
                                "the beak closed to {mouth:.1}° and the object is still on the \
                                 floor"
                            ),
                            i,
                        ),
                        (false, false) => {
                            self.fail(format!("the beak closed to {mouth:.1}°: nothing in it"), i)
                        }
                    });
                }
            }

            Phase::Ended { .. } => unreachable!("returned above"),
        }

        if !matches!(
            self.phase,
            Some(
                Phase::Driving {
                    kind: Go::Approach,
                    ..
                } | Phase::Walking {
                    kind: Walk::Approach,
                    ..
                } | Phase::Stopping { .. }
            )
        ) {
            self.via = None;
        }
        drive.obstacle = self.obstacle(i);
        self.keep_out = drive.obstacle;
        drive.state = self.state(i, Some(&accept), Some(&range));
        self.last_state = drive.state.clone();
        Some(drive)
    }

    /// Nothing asked of the loop: the ended fetch's state, kept for a moment.
    fn quiet(&self) -> Drive {
        Drive {
            object: None,
            head: None,
            goal: None,
            stop_walk: false,
            grasp: None,
            twist: None,
            plan_to: None,
            obstacle: None,
            state: self.last_state.clone(),
        }
    }

    /// Start a footstep walk and enter [`Phase::Walking`]. `world` is the goal as the stance
    /// centre's pose in the odometry's world, for the picture, whichever frame it is sent in.
    fn send(
        &mut self,
        kind: Walk,
        goal: proto::FootstepGoalParams,
        world: [f64; 3],
        i: &Inputs<'_>,
        drive: &mut Drive,
    ) {
        self.this.walks += 1;
        self.this.goals += 1;
        self.goal = Some(world);
        self.goal_asked = true;
        drive.goal = Some(goal);
        self.phase = Some(Phase::Walking {
            kind,
            sent: i.now,
            taken: false,
            began: false,
            goal: world,
            from: i.trunk,
            reaimed: i.now,
            reaims: 0,
        });
    }

    /// Walk towards the object at `odom`: the placing goal when it is within a leg, a leg
    /// towards it otherwise — or straight to the last look when it is already there.
    ///
    /// `switch`: the side of a long object may be chosen afresh — at the first walk of a try,
    /// not between the walks of one approach.
    fn walk_to(&mut self, odom: [f64; 2], i: &Inputs<'_>, drive: &mut Drive, switch: bool) {
        if self.walks() >= WALKS_MAX {
            self.stop = Some(format!("{WALKS_MAX} walks in one try"));
            return;
        }
        let to = self.stand(odom, i.trunk, i, switch);
        let far = dist(i.trunk, to.trunk);
        let via = self.way(i, &to);
        self.via = via;
        // No hand-over distance, or a walking policy that would not walk: footsteps all the way.
        let handover = if self.stuck[Stuck::Approach as usize] {
            0.0
        } else {
            self.params.handover_m
        };
        if handover > 0.0 && far > handover + HANDOVER_AGAIN_M {
            // Too far for footsteps: the walking policy takes it to the hand-over.
            self.goal = Some(to.goal);
            self.go(Go::Approach, i, drive);
        } else if let Some(via) = via {
            // Round the object first, on footsteps: the place to stand comes after.
            let (trunk, _) = self.stance.trunk_of(via);
            let goal = if dist(i.trunk, trunk) > self.params.leg_m {
                leg(i.trunk, trunk, self.params.leg_m, self.stance)
            } else {
                via
            };
            self.send(Walk::Approach, world_goal(goal), goal, i, drive);
        } else if handover <= 0.0 && far > self.params.leg_m {
            let goal = leg(i.trunk, to.trunk, self.params.leg_m, self.stance);
            self.send(Walk::Approach, world_goal(goal), goal, i, drive);
        } else if far < GOAL_MIN_M && wrap(to.heading - i.yaw).abs() < GOAL_MIN_YAW {
            // Already standing where it would be sent: look, do not walk.
            self.phase = Some(Phase::Settling {
                since: i.now,
                look: Look::Decide,
            });
        } else {
            self.send(Walk::Place, world_goal(to.goal), to.goal, i, drive);
        }
    }

    /// Where to stand for the object at `odom`.
    ///
    /// A long one, so that it lies **across the beak**: the beak is wide from side to side and
    /// closes from above, so a pen along it is under one corner and a pen across it is under
    /// all of it. There are two such places, one on each side of the object; the nearer is
    /// taken — nearer in metres, with the turn it costs counted in — unless a sole would be on
    /// the object there, and the side once taken is kept while the other is not clearly better
    /// — and, unless `switch`, kept whatever the other is. Anything else is walked straight at,
    /// from `from` ([`place`]).
    ///
    /// **Once chosen, the place is kept** while the object stays within [`STAND_MOVED_M`] of
    /// where it was chosen for and its direction is the one held ([`Latch`]): a fresh estimate
    /// at every look would move the goal at every touchdown.
    fn stand(&mut self, odom: [f64; 2], from: [f64; 2], i: &Inputs<'_>, switch: bool) -> Place {
        let aim = [self.params.aim_x_m, self.params.aim_y_m];
        let (stance, clear, kept) = (self.stance, self.params.clear_m, self.side);
        let long = self
            .thing
            .filter(|_| self.params.across)
            .and_then(|thing| Some((thing, thing.dir?)));
        let dir = long.map(|(_, dir)| dir);
        // A compact object's place faces it from where the walk starts: kept while that is
        // still roughly the way to it, chosen afresh after a turn or a detour.
        let fresh = place(odom, from, i.yaw, aim, stance);
        if let Some(chosen) = self.chosen
            && chosen.dir == dir
            && dist(chosen.at, odom) <= STAND_MOVED_M
            && (dir.is_some() || wrap(fresh.heading - chosen.place.heading).abs() < LIE_TURN)
        {
            return chosen.place;
        }
        let Some((thing, dir)) = long else {
            self.side = None;
            let to = fresh;
            self.chosen = Some(Chosen {
                at: odom,
                dir: None,
                place: to,
            });
            return to;
        };
        let keep = Thing { at: odom, ..thing }.rect(clear);
        let side = |heading: f64| {
            let heading = wrap(heading);
            let reach = rot(aim, heading);
            let trunk = [odom[0] - reach[0], odom[1] - reach[1]];
            let to = Place {
                trunk,
                heading,
                goal: stance.goal(trunk, heading),
            };
            let mut cost = dist(i.trunk, trunk) + SIDE_TURN_M * wrap(heading - i.yaw).abs();
            if kept.is_some_and(|was| wrap(heading - was).abs() < std::f64::consts::FRAC_PI_2) {
                // Kept while the other is not clearly better; mid-approach, kept.
                cost -= if switch { SIDE_KEEP_M } else { 5.0 };
            }
            if steps_on(to.goal, &keep) {
                cost += 10.0;
            }
            (to, cost)
        };
        let quarter = std::f64::consts::FRAC_PI_2;
        let (a, b) = (side(dir - quarter), side(dir + quarter));
        let (to, _) = if a.1 <= b.1 { a } else { b };
        self.side = Some(to.heading);
        self.chosen = Some(Chosen {
            at: odom,
            dir: Some(dir),
            place: to,
        });
        to
    }

    /// Where the walk to `to` goes first to keep the soles off the object ([`route`]), from
    /// where the stance is now.
    fn way(&self, i: &Inputs<'_>, to: &Place) -> Option<[f64; 3]> {
        let thing = self.thing?;
        let from = i.stance.unwrap_or(self.stance.goal(i.trunk, i.yaw));
        route(&thing, [from[0], from[1]], to.goal, self.params.clear_m)
    }

    /// The disc the footstep planner is told to keep the feet out of: the object, as far out
    /// as half its length and `clear_m` — but never over the soles where the robot will stand,
    /// nor over the ones it stands on, which a disc round a long object would cover. (The
    /// rectangle is what the fetch itself checks landings against.)
    ///
    /// **Only when it is in the way**: the straight walk to where the robot will stand crosses
    /// the object's footprint, or a landing on it was planned. Otherwise the object is in front
    /// of the feet where they stop, and FootstepNet, which keeps a margin round its obstacle,
    /// stops them short of it — 2 cm of reach the grasp does not have.
    fn obstacle(&self, i: &Inputs<'_>) -> Option<[f64; 3]> {
        let thing = self.thing?;
        let from = i.stance.unwrap_or(self.stance.goal(i.trunk, i.yaw));
        let in_way = self
            .goal
            .is_some_and(|goal| blocked([from[0], from[1]], goal, &thing.rect(FOOT_MARGIN_M)));
        if !self.keep_feet && !in_way {
            return None;
        }
        let mut radius = thing.length / 2.0 + self.params.clear_m;
        let standing = self.goal.map(soles_of).into_iter().flatten();
        for sole in standing.chain(i.soles.into_iter().flatten()) {
            radius = radius.min(Rect::sole(sole).away(thing.at) - KEEP_GAP_M);
        }
        (radius >= KEEP_MIN_M).then_some([thing.at[0], thing.at[1], radius])
    }

    /// How a long object lies to the beak, as the grasp is told it ([`crate::object::grasp_angle`]):
    /// the estimator's latest angle — the closest to how it lies now — for an object the fetch
    /// holds to be long, the held direction when the estimator has just stopped saying one, and
    /// nothing for a compact one.
    fn lying(&self, o: &proto::ObjectState, yaw: f64) -> Option<f64> {
        let held = self.lie.dir()?;
        Some(
            o.angle
                .unwrap_or_else(|| crate::object::grasp_angle(held, yaw)),
        )
    }

    /// Footstep walks and walks on the walking policy this try has started.
    fn walks(&self) -> u32 {
        self.this.walks + self.this.drives
    }

    /// Start a walk on the walking policy and enter [`Phase::Driving`].
    fn go(&mut self, kind: Go, i: &Inputs<'_>, drive: &mut Drive) {
        match kind {
            Go::Turn { to } if self.stuck[Stuck::Turn as usize] => {
                return self.turn_steps(wrap(to - i.yaw), i, drive);
            }
            Go::Back { m } if self.stuck[Stuck::Back as usize] => {
                return self.back_steps(m, i, drive);
            }
            _ => {}
        }
        self.this.drives += 1;
        self.halt();
        self.phase = Some(Phase::Driving {
            kind,
            since: i.now,
            from: i.trunk,
            yaw0: i.yaw,
            turning: false,
            planned: None,
            watch: None,
            tick: i.now,
            last: i.trunk,
        });
    }

    /// The walking policy's twist goes, with the plan it came from.
    fn halt(&mut self) {
        self.twist = [0.0; 3];
        self.want = None;
        self.path.clear();
        self.ahead = None;
    }

    /// Straight back by `m` metres: on the walking policy when the approach is its, on
    /// footsteps otherwise. Either way a look follows, standing.
    fn back(&mut self, m: f64, i: &Inputs<'_>, drive: &mut Drive) {
        if self.params.handover_m > 0.0 {
            self.go(Go::Back { m }, i, drive);
        } else {
            self.back_steps(m, i, drive);
        }
    }

    /// A turn on the spot by `by` radians, on footsteps; the search goes on after it.
    fn turn_steps(&mut self, by: f64, i: &Inputs<'_>, drive: &mut Drive) {
        let by = by.clamp(-TURN_STEPS_MAX, TURN_STEPS_MAX);
        let goal = proto::FootstepGoalParams {
            x: 0.0,
            y: 0.0,
            yaw: by,
            foot: None,
            odom: false,
        };
        let world = self.stance.goal(i.trunk, i.yaw + by);
        self.send(Walk::Turn, goal, world, i, drive);
    }

    fn back_steps(&mut self, m: f64, i: &Inputs<'_>, drive: &mut Drive) {
        let goal = proto::FootstepGoalParams {
            x: -m,
            y: 0.0,
            yaw: 0.0,
            foot: None,
            odom: false,
        };
        let world = self.stance.goal(
            [i.trunk[0] - m * i.yaw.cos(), i.trunk[1] - m * i.yaw.sin()],
            i.yaw,
        );
        self.send(Walk::Back, goal, world, i, drive);
    }

    fn after_walk(&mut self, kind: Walk, now: Instant) {
        self.goal = None;
        match kind {
            Walk::Turn => {
                self.phase = Some(Phase::Finding {
                    since: self.find_resume.take().unwrap_or(now),
                    look: Find::Ahead,
                    look_since: now,
                });
            }
            // A walk round the object, or a leg of a long one: a look, and on to the place.
            Walk::Approach => {
                self.phase = Some(Phase::Settling {
                    since: now,
                    look: Look::Place,
                });
            }
            Walk::Place | Walk::Back => {
                self.phase = Some(Phase::Settling {
                    since: now,
                    look: Look::Decide,
                });
            }
        }
    }

    /// Back to looking for it, within the same try.
    fn find_again(&mut self, now: Instant) {
        self.goal = None;
        self.halt();
        self.find_base = None;
        self.phase = Some(Phase::Finding {
            since: now,
            look: Find::Ahead,
            look_since: now,
        });
    }

    /// The last look was inside the box: bring the head to a pose the grasp starts from.
    fn ready(&mut self, i: &Inputs<'_>, now: Instant) {
        self.phase = Some(Phase::Readying {
            since: now,
            head: i.head_command,
            want: head_start(i.head, self.home_head),
        });
    }

    /// A try failed: another one, or the end.
    fn fail(&mut self, why: String, i: &Inputs<'_>) -> Drive {
        if self.tries >= self.params.max_tries {
            return self.end("failed", why, i);
        }
        self.log("failed", &why, i.now);
        self.reason = Some(why);
        self.tries += 1;
        self.back_first = self.this.command.is_some() && self.params.retry_back_m >= GOAL_MIN_M;
        self.this = Try::default();
        self.side = None;
        self.chosen = None;
        self.keep_feet = false;
        self.stepped_back = false;
        self.try_started = i.now;
        self.grasped_at = None;
        self.find_again(i.now);
        let mut drive = self.quiet();
        drive.object = Some(HeadMode::Track);
        drive.state = self.state(i, None, None);
        self.last_state = drive.state.clone();
        drive
    }

    /// The fetch is over: `held`, `failed` or `aborted`.
    fn end(&mut self, outcome: &'static str, why: String, i: &Inputs<'_>) -> Drive {
        self.log(outcome, &why, i.now);
        if !why.is_empty() {
            self.reason = Some(why);
        } else {
            self.reason = None;
        }
        self.outcome = outcome;
        let walking = matches!(self.phase, Some(Phase::Walking { .. })) && i.walking;
        self.phase = Some(Phase::Ended { at: i.now });
        self.goal = None;
        self.halt();
        self.detail.clear();
        let state = self.state(i, None, None);
        self.last_state = state.clone();
        Drive {
            stop_walk: walking,
            state,
            ..self.quiet()
        }
    }

    /// The try's line in the journal, and in the record.
    fn log(&mut self, outcome: &str, why: &str, now: Instant) {
        let t = &self.this;
        let cm = |v: Option<f64>| v.map(|v| (v * 1000.0).round() / 10.0);
        let at = |p: Option<[f64; 2]>, k: usize| p.map(|p| (p[k] * 1000.0).round() / 1000.0);
        let deg = |v: Option<f64>| v.map(|v| (v.to_degrees() * 10.0).round() / 10.0);
        let secs = (now
            .saturating_duration_since(self.try_started)
            .as_secs_f64()
            * 10.0)
            .round()
            / 10.0;
        // What kind of object it was, as far as the shape was seen.
        let kind = match (t.extent, t.angle) {
            (None, _) => "unknown",
            (Some(_), Some(_)) => "long",
            (Some(_), None) => "compact",
        };
        tracing::warn!(
            n = self.tries,
            of = self.params.max_tries,
            outcome,
            reason = why,
            start_cm = cm(t.start_m),
            walks = t.walks,
            steps = t.steps,
            corrections = t.corrections,
            turned = t.turned,
            goals = t.goals,
            drives = t.drives,
            drive_s = (t.drive_s * 10.0).round() / 10.0,
            drive_m = (t.drive_m * 100.0).round() / 100.0,
            first_x = at(t.first, 0),
            first_y = at(t.first, 1),
            target_x = at(t.target, 0),
            target_y = at(t.target, 1),
            sigma_cm = cm(t.sigma),
            seen = t.seen,
            cmd_x = at(t.command, 0),
            cmd_y = at(t.command, 1),
            cmd_angle_deg = deg(t.command_angle),
            kind,
            length_cm = cm(t.extent.map(|e| e[0])),
            width_cm = cm(t.extent.map(|e| e[1])),
            angle_deg = deg(t.angle),
            truth_x = at(t.truth, 0),
            truth_y = at(t.truth, 1),
            mouth_deg = t.mouth_deg.map(|v| (v * 10.0).round() / 10.0),
            floor = t.floor,
            secs,
            "fetch: try"
        );
        let unix = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let record = serde_json::json!({
            "unix": unix,
            "try": self.tries,
            "of": self.params.max_tries,
            "outcome": outcome,
            "reason": why,
            "skill": self.params.skill,
            "aim": [self.params.aim_x_m, self.params.aim_y_m],
            "kind": kind,
            "length_cm": cm(t.extent.map(|e| e[0])),
            "width_cm": cm(t.extent.map(|e| e[1])),
            "angle_deg": deg(t.angle),
            "score": t.score.map(|v| (f64::from(v) * 100.0).round() / 100.0),
            "start_cm": cm(t.start_m),
            "walks": t.walks,
            "steps": t.steps,
            "corrections": t.corrections,
            "turned": t.turned,
            "goals": t.goals,
            "drives": t.drives,
            "drive_s": (t.drive_s * 10.0).round() / 10.0,
            "drive_m": (t.drive_m * 100.0).round() / 100.0,
            "first": t.first.map(|p| [at(Some(p), 0), at(Some(p), 1)]),
            "target": t.target.map(|p| [at(Some(p), 0), at(Some(p), 1)]),
            "sigma_cm": cm(t.sigma),
            "seen": t.seen,
            "cmd": t.command.map(|p| [at(Some(p), 0), at(Some(p), 1)]),
            "cmd_angle_deg": deg(t.command_angle),
            "truth": t.truth.map(|p| [at(Some(p), 0), at(Some(p), 1)]),
            "mouth_deg": t.mouth_deg.map(|v| (v * 10.0).round() / 10.0),
            "floor": t.floor,
            "secs": secs,
        });
        self.records.push(record.to_string());
    }

    fn state(
        &self,
        i: &Inputs<'_>,
        accept: Option<&Box2>,
        range: Option<&Box2>,
    ) -> proto::FetchState {
        let round = |v: f64| (v * 1e4).round() / 1e4;
        let running = self.running();
        let phase = match &self.phase {
            Some(Phase::Ended { .. }) | None => self.outcome,
            Some(phase) => name(phase),
        };
        // The box where the robot will stand, or where it stands.
        let (trunk, heading) = match self.goal {
            Some(goal) => self.stance.trunk_of(goal),
            None => (i.trunk, i.yaw),
        };
        let keep = &self.last_state;
        proto::FetchState {
            phase: phase.to_owned(),
            running,
            detail: self.detail.clone(),
            tries: self.tries,
            max_tries: self.params.max_tries,
            reason: self.reason.clone(),
            skill: self.params.skill.clone(),
            aim_m: [self.params.aim_x_m, self.params.aim_y_m],
            box_x_m: accept.map_or(keep.box_x_m, |b| b.x),
            box_y_m: accept.map_or(keep.box_y_m, |b| b.y),
            range_x_m: range.map_or(keep.range_x_m, |b| b.x),
            range_y_m: range.map_or(keep.range_y_m, |b| b.y),
            goal: self.goal.map(|g| g.map(round)),
            box_odom: accept.filter(|_| running).map(|b| {
                b.corners().map(|corner| {
                    let at = rot(corner, heading);
                    [round(trunk[0] + at[0]), round(trunk[1] + at[1])]
                })
            }),
            object_odom: self.object_odom.map(|o| o.map(round)),
            command_m: self.this.command.map(|c| c.map(round)),
            walks: self.this.walks,
            corrections: self.this.corrections,
            mouth_deg: self.this.mouth_deg.map(|v| (v * 10.0).round() / 10.0),
            gait: match &self.phase {
                Some(Phase::Driving { .. }) => "velstand",
                Some(Phase::Walking { .. }) => "footsteps",
                _ => "",
            }
            .to_owned(),
            twist: matches!(self.phase, Some(Phase::Driving { .. }))
                .then(|| self.twist.map(|v| (v * 1e3).round() / 1e3)),
            path: self.path.iter().map(|p| p.map(round)).collect(),
            lookahead: self.ahead.map(|p| p.map(round)),
            soles: i.soles.filter(|_| running).map(|s| s.map(|p| p.map(round))),
            drive_s: (self.this.drive_s * 10.0).round() / 10.0,
            drive_m: (self.this.drive_m * 100.0).round() / 100.0,
            object_shape: self
                .thing
                .filter(|_| running && self.object_odom.is_some())
                .map(|t| [t.dir.unwrap_or(0.0), t.length, t.width].map(round)),
            long: running && self.thing.is_some_and(|t| t.dir.is_some()),
            command_angle: self.this.command_angle.map(round),
            keep_out: self.keep_out.filter(|_| running).map(|d| d.map(round)),
            via: self.via.filter(|_| running).map(|p| p.map(round)),
            elapsed_s: (i.now.saturating_duration_since(self.started).as_secs_f64() * 10.0).round()
                / 10.0,
        }
    }
}

/// Where the tries are recorded on a robot: one JSON object a line, readable by anybody
/// (`robotctl robot fetch --stats`). Beside the vet book, in the one tree an update keeps.
pub const RECORD_PATH: &str = "/var/lib/robot/fetch.jsonl";
/// The record is started over past this size, the old one kept beside it as `.1`: years of
/// fetching at 600 bytes a try.
const RECORD_MAX_BYTES: u64 = 8 << 20;

/// The file tries are recorded in: `DUCK_FETCH_RECORD` when set (the simulator's), the robot's
/// own where there is a `/var/lib/robot`, and nowhere on a laptop.
pub fn record_path() -> Option<std::path::PathBuf> {
    if let Some(path) = std::env::var_os("DUCK_FETCH_RECORD") {
        return Some(path.into());
    }
    let path = std::path::Path::new(RECORD_PATH);
    path.parent()
        .is_some_and(std::path::Path::is_dir)
        .then(|| path.to_owned())
}

/// Add tries to the record, off the control loop: a write to flash is not a thing to wait for
/// between two ticks. A record that cannot be written is said once a try and costs nothing
/// else.
pub fn record(path: Option<&std::path::Path>, lines: Vec<String>) {
    let Some(path) = path
        .filter(|_| !lines.is_empty())
        .map(std::path::Path::to_owned)
    else {
        return;
    };
    std::thread::spawn(move || {
        use std::io::Write;
        if std::fs::metadata(&path).is_ok_and(|m| m.len() > RECORD_MAX_BYTES) {
            let mut old = path.clone().into_os_string();
            old.push(".1");
            let _ = std::fs::rename(&path, old);
        }
        let written = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .and_then(|mut file| lines.iter().try_for_each(|line| writeln!(file, "{line}")));
        if let Err(error) = written {
            tracing::warn!(path = %path.display(), %error, "fetch: the try was not recorded");
        }
    });
}

/// The turn rate that closes a heading error of `off` radians: proportional, never slower than
/// gets there, never faster than the approach may turn.
fn turn_rate(off: f64, params: &FetchParams) -> f64 {
    off.signum()
        * (TURN_GAIN * off.abs()).clamp(TURN_MIN.min(params.drive_wz_max), params.drive_wz_max)
}

/// The goal the planner is asked for: `goal` itself within [`PLAN_REACH_M`] of the stance, and
/// otherwise the point that far along the way, facing along it.
fn plan_goal(stance: [f64; 3], goal: [f64; 3]) -> [f64; 3] {
    let far = dist([stance[0], stance[1]], [goal[0], goal[1]]);
    if far <= PLAN_REACH_M {
        return goal;
    }
    let bearing = (goal[1] - stance[1]).atan2(goal[0] - stance[0]);
    [
        stance[0] + PLAN_REACH_M * bearing.cos(),
        stance[1] + PLAN_REACH_M * bearing.sin(),
        bearing,
    ]
}

fn world_goal(goal: [f64; 3]) -> proto::FootstepGoalParams {
    proto::FootstepGoalParams {
        x: goal[0],
        y: goal[1],
        yaw: goal[2],
        foot: None,
        odom: true,
    }
}

fn name(phase: &Phase) -> &'static str {
    match phase {
        Phase::Finding { .. } => "finding",
        Phase::Walking {
            kind: Walk::Turn, ..
        } => "finding",
        Phase::Walking {
            kind: Walk::Approach,
            ..
        } => "approaching",
        Phase::Walking { .. } => "placing",
        Phase::Driving {
            kind: Go::Approach, ..
        } => "approaching",
        Phase::Driving {
            kind: Go::Turn { .. },
            ..
        } => "finding",
        Phase::Driving { .. } => "placing",
        Phase::Stopping {
            then: Steps::Turn { .. },
            ..
        } => "finding",
        Phase::Stopping { .. } => "placing",
        Phase::Settling { .. } => "settling",
        Phase::Looking { .. } => "looking",
        Phase::Readying { .. } => "readying",
        Phase::Grasping { .. } => "grasping",
        Phase::Checking { .. } => "checking",
        Phase::Ended { .. } => "ended",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TICK: Duration = Duration::from_millis(20);
    const HOME: [f64; 4] = [0.3491, 0.3491, 0.0, 0.0];

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    /// The object's place in the grasp frame of a trunk at `trunk`, heading `yaw`.
    fn seen_from(object: [f64; 2], trunk: [f64; 2], yaw: f64) -> [f64; 2] {
        rot([object[0] - trunk[0], object[1] - trunk[1]], -yaw)
    }

    fn range() -> Box2 {
        Box2 {
            x: [0.05, 0.15],
            y: [-0.06, 0.05],
        }
    }

    // ---- the geometry ----

    #[test]
    fn the_placing_pose_puts_the_object_at_the_aim_and_the_robot_on_the_line_to_it() {
        let stance = STANCE_DEFAULT;
        for (object, from, aim) in [
            ([0.5, 0.2], [0.0, 0.0], [0.10, -0.01]),
            ([-0.3, 0.4], [0.1, -0.2], [0.10, -0.01]),
            ([0.2, -0.6], [0.0, 0.0], [0.12, 0.02]),
            ([-0.4, -0.1], [0.3, 0.3], [0.10, 0.0]),
        ] {
            let to = place(object, from, 0.3, aim, stance);
            let at = seen_from(object, to.trunk, to.heading);
            assert!(
                near(at[0], aim[0], 1e-9) && near(at[1], aim[1], 1e-9),
                "{at:?}"
            );
            // On the line: the trunk's new place is straight between where it was and the
            // object, give or take the aim's sideways centimetre.
            let bearing = (object[1] - from[1]).atan2(object[0] - from[0]);
            let off = rot([to.trunk[0] - from[0], to.trunk[1] - from[1]], -bearing);
            assert!(off[1].abs() <= aim[1].abs() + 1e-9, "{off:?}");
            // And the footstep goal is that pose, as the stance centre's.
            let (trunk, heading) = stance.trunk_of(to.goal);
            assert!(dist(trunk, to.trunk) < 1e-9 && near(heading, to.heading, 1e-9));
        }
    }

    #[test]
    fn an_aim_on_the_axis_faces_the_object_squarely() {
        let to = place([0.3, 0.3], [0.0, 0.0], 0.0, [0.10, 0.0], STANCE_DEFAULT);
        assert!(near(to.heading, std::f64::consts::FRAC_PI_4, 1e-9));
    }

    #[test]
    fn an_object_under_the_robot_keeps_the_heading() {
        let to = place([0.01, 0.0], [0.0, 0.0], 1.2, [0.10, -0.01], STANCE_DEFAULT);
        assert!(near(to.heading, 1.2, 1e-12));
        let at = seen_from([0.01, 0.0], to.trunk, to.heading);
        assert!(near(at[0], 0.10, 1e-9) && near(at[1], -0.01, 1e-9));
    }

    #[test]
    fn the_stance_frame_is_measured_from_the_soles_and_goes_both_ways() {
        let stance = Stance::measured([0.976, 2.0, 0.55], [1.0, 2.0], 0.5);
        assert!(near(stance.yaw, 0.05, 1e-12));
        let back = rot(stance.offset, 0.5);
        assert!(near(back[0], -0.024, 1e-12) && near(back[1], 0.0, 1e-12));
        let goal = stance.goal([0.4, -0.2], -1.0);
        let (trunk, heading) = stance.trunk_of(goal);
        assert!(dist(trunk, [0.4, -0.2]) < 1e-12 && near(heading, -1.0, 1e-12));
    }

    #[test]
    fn a_leg_is_its_length_towards_the_place_and_faces_it() {
        let goal = leg([0.0, 0.0], [0.0, 2.0], 0.6, STANCE_DEFAULT);
        let (trunk, heading) = STANCE_DEFAULT.trunk_of(goal);
        assert!(dist(trunk, [0.0, 0.6]) < 1e-9);
        assert!(near(heading, std::f64::consts::FRAC_PI_2, 1e-9));
    }

    #[test]
    fn the_box_is_round_the_aim_and_never_wider_than_what_the_skill_declares() {
        let params = FetchParams::default();
        let cut = accept_box(&params, &range()).unwrap();
        assert!(near(cut.x[0], 0.085, 1e-12) && near(cut.x[1], 0.115, 1e-12));
        assert!(near(cut.y[0], -0.03, 1e-12) && near(cut.y[1], 0.03, 1e-12));
        // A narrower skill cuts it.
        let narrow = Box2 {
            x: [0.09, 0.11],
            y: [-0.02, 0.0],
        };
        let cut = accept_box(&params, &narrow).unwrap();
        assert_eq!((cut.x, cut.y), (narrow.x, narrow.y));
        // And an aim the skill does not take is no box at all.
        let elsewhere = Box2 {
            x: [0.12, 0.2],
            y: [-0.02, 0.0],
        };
        assert_eq!(accept_box(&params, &elsewhere), None);
    }

    #[test]
    fn a_skill_is_used_only_with_a_range_that_takes_the_grasp() {
        let good = CommandRange {
            min: [0.05, -0.06, 0.0],
            max: [0.15, 0.05, 0.0],
        };
        assert_eq!(declared(&Ok(Some(good))), Ok(range()));
        assert!(
            declared(&Ok(None))
                .unwrap_err()
                .contains("no command range")
        );
        assert!(
            declared(&Err("two slots".to_owned()))
                .unwrap_err()
                .contains("malformed")
        );
        let third = CommandRange {
            min: [0.05, -0.06, 0.5],
            max: [0.15, 0.05, 1.0],
        };
        assert!(declared(&Ok(Some(third))).unwrap_err().contains("third"));
    }

    #[test]
    fn the_head_is_brought_inside_the_poses_the_grasp_starts_from() {
        assert!(head_ready(HOME, HOME));
        // Looking down at an object under the beak is past what the grasp was started from.
        let down = [HOME[0] + 0.9, HOME[1] + 0.8, 0.7, 0.0];
        assert!(!head_ready(down, HOME));
        let want = head_start(down, HOME);
        assert!(head_ready(want, HOME));
        assert!(near(want[0], HOME[0] + 0.45, 1e-12));
        assert!(near(want[1], HOME[1] + 0.55, 1e-12));
        assert!(near(want[2], 0.45, 1e-12));
        // A head already there is left where it is.
        assert_eq!(head_start(HOME, HOME), HOME);
    }

    // ---- the state machine, against a world that does what it is asked ----

    struct World {
        now: Instant,
        trunk: [f64; 2],
        yaw: f64,
        head: [f64; 4],
        object: Option<[f64; 2]>,
        /// The detector sees it (when it is there).
        visible: bool,
        clipped: bool,
        sigma: f64,
        looks: u32,
        last_seen: Option<Instant>,
        ticks: u32,
        walk: Option<(Instant, proto::FootstepGoalParams)>,
        done: Option<proto::FootstepsDone>,
        /// What every walk ends off its goal by, in the trunk's frame at the goal.
        miss: [f64; 2],
        refuse_goals: bool,
        refuse_grasps: bool,
        busy_until: Option<Instant>,
        /// The beak's opening once a grasp has run, radians.
        beak_after: f64,
        /// The grasp takes the object off the floor.
        takes: bool,
        /// How far forward the grasp leaves the robot, metres.
        lunge: f64,
        mouth: f64,
        fallen: bool,
        stick: bool,
        driving: bool,
        other: Option<&'static str>,
        busy_other: bool,
        range: Result<Box2, String>,
        /// The range the skill declares for the angle, when it takes one.
        angle_range: Option<[f64; 2]>,
        /// How the object lies, when the estimator says: its long axis's direction in the
        /// world, its length and its width.
        lies: Option<(f64, f64, f64)>,
        /// What the estimate of how it lies does from one look to the next: its direction
        /// swings this far either way, and every other look it says compact.
        wobble: f64,
        flips: bool,
        /// The running walk's next landings, as the loop would hand them over.
        landings: Vec<[f64; 3]>,
        /// Every obstacle the planner was given.
        obstacles: Vec<[f64; 3]>,
        goals: Vec<proto::FootstepGoalParams>,
        /// Every twist the fetch sent the walking policy, and the one it is walking on.
        twists: Vec<[f64; 3]>,
        twist: Option<[f64; 3]>,
        /// The planner: asked how many times, and what it last answered.
        planner: bool,
        /// The walking policy: the slowest twist it walks on, and whether it turns on the spot.
        walks_at: f64,
        spins: bool,
        plans: u64,
        plan: Option<Plan>,
        grasps: Vec<[f64; 3]>,
        phases: Vec<String>,
        last: Option<Drive>,
    }

    impl World {
        fn new(object: Option<[f64; 2]>) -> Self {
            Self {
                now: Instant::now(),
                trunk: [0.0, 0.0],
                yaw: 0.0,
                head: HOME,
                object,
                visible: true,
                clipped: false,
                sigma: 0.004,
                looks: 0,
                last_seen: None,
                ticks: 0,
                walk: None,
                done: None,
                miss: [0.0, 0.0],
                refuse_goals: false,
                refuse_grasps: false,
                busy_until: None,
                beak_after: (-5.0f64).to_radians(),
                takes: false,
                lunge: 0.0,
                mouth: (-5.0f64).to_radians(),
                fallen: false,
                stick: false,
                driving: true,
                other: None,
                busy_other: false,
                range: Ok(range()),
                angle_range: None,
                lies: None,
                wobble: 0.0,
                flips: false,
                landings: Vec::new(),
                obstacles: Vec::new(),
                goals: Vec::new(),
                twists: Vec::new(),
                twist: None,
                planner: true,
                walks_at: 0.0,
                spins: true,
                plans: 0,
                plan: None,
                grasps: Vec::new(),
                phases: Vec::new(),
                last: None,
            }
        }

        fn estimate(&mut self) -> Option<proto::ObjectState> {
            // Under the robot is out of the picture.
            let seen = self.visible
                && self
                    .object
                    .is_some_and(|o| seen_from(o, self.trunk, self.yaw)[0] >= 0.04);
            if seen && self.ticks.is_multiple_of(6) {
                self.looks += 1;
                self.last_seen = Some(self.now);
            }
            let object = self.object.filter(|_| self.last_seen.is_some())?;
            let age = self.now.duration_since(self.last_seen?).as_millis() as u64;
            Some(proto::ObjectState {
                camera: "looking at 8 Hz".to_owned(),
                target_m: Some(seen_from(object, self.trunk, self.yaw)),
                odom_m: Some(object),
                sigma_m: Some(if seen { self.sigma } else { 0.08 }),
                age_ms: Some(age),
                seen: age < 300,
                clipped: self.clipped,
                looks: self.looks,
                extent_m: self.lies.map(|(_, length, width)| [length, width]),
                elongation: self.lies.map(|(_, length, width)| length / width),
                axis_odom: self.said().map(|dir| dir.rem_euclid(std::f64::consts::PI)),
                angle: self
                    .said()
                    .map(|dir| crate::object::grasp_angle(dir, self.yaw)),
                ..Default::default()
            })
        }

        /// The long axis's direction as this look's estimate says it, for a long object.
        fn said(&self) -> Option<f64> {
            let odd = self.looks % 2 == 1;
            self.lies
                .filter(|(_, length, width)| length / width >= 2.0)
                .filter(|_| !(self.flips && odd))
                .map(|(dir, _, _)| dir + if odd { self.wobble } else { -self.wobble })
        }

        fn soles(&self) -> [[f64; 3]; 2] {
            let stance = STANCE_DEFAULT.goal(self.trunk, self.yaw);
            [
                compose(stance, [0.0, 0.0475, 0.0]),
                compose(stance, [0.0, -0.0475, 0.0]),
            ]
        }

        /// A planner with no network: 5 cm and 0.3 rad a step, straight at the goal, the feet
        /// landing in turn either side of the line.
        fn plan_to(&self, goal: [f64; 3]) -> Vec<([f64; 3], usize)> {
            let mut stance = STANCE_DEFAULT.goal(self.trunk, self.yaw);
            let mut steps = Vec::new();
            for k in 0..40 {
                let left = dist([stance[0], stance[1]], [goal[0], goal[1]]);
                let facing = if left > 0.05 {
                    (goal[1] - stance[1]).atan2(goal[0] - stance[0])
                } else {
                    goal[2]
                };
                let off = wrap(facing - stance[2]);
                if left < 0.005 && off.abs() < 0.02 {
                    break;
                }
                let yaw = wrap(stance[2] + off.clamp(-0.3, 0.3));
                let by = if off.abs() > 0.6 { 0.0 } else { left.min(0.05) };
                stance = [stance[0] + by * yaw.cos(), stance[1] + by * yaw.sin(), yaw];
                let foot = k % 2;
                let side = if foot == 0 { 0.0475 } else { -0.0475 };
                steps.push((compose(stance, [0.0, side, 0.0]), foot));
            }
            steps
        }

        /// One tick of the loop: the fetch, then what the loop does with what it asked.
        fn step(&mut self, fetch: &mut Fetch) -> Option<Drive> {
            self.now += TICK;
            self.ticks += 1;
            // The walking policy does what the last tick's twist said.
            if let Some([vx, vy, wz]) = self.twist {
                let (vx, vy) = if vx.hypot(vy) >= self.walks_at {
                    (vx, vy)
                } else {
                    (0.0, 0.0)
                };
                let wz = if self.spins || vx != 0.0 || vy != 0.0 {
                    wz
                } else {
                    0.0
                };
                let by = rot([vx * 0.02, vy * 0.02], self.yaw);
                self.trunk = [self.trunk[0] + by[0], self.trunk[1] + by[1]];
                self.yaw = wrap(self.yaw + wz * 0.02);
            }
            // A walk arrives a second after it was asked, off by `miss`.
            if let Some((at, goal)) = self.walk
                && self.now.duration_since(at) >= Duration::from_secs(1)
            {
                if goal.odom {
                    let (trunk, yaw) = STANCE_DEFAULT.trunk_of([goal.x, goal.y, goal.yaw]);
                    self.trunk = trunk;
                    self.yaw = yaw;
                } else {
                    let by = rot([goal.x, goal.y], self.yaw);
                    self.trunk = [self.trunk[0] + by[0], self.trunk[1] + by[1]];
                    self.yaw = wrap(self.yaw + goal.yaw);
                }
                let miss = rot(self.miss, self.yaw);
                self.trunk = [self.trunk[0] + miss[0], self.trunk[1] + miss[1]];
                self.walk = None;
                self.done = Some(proto::FootstepsDone {
                    outcome: "reached".to_owned(),
                    reason: None,
                    miss_mm: None,
                    miss_deg: None,
                    touchdowns: 8,
                    settling: false,
                });
            }
            if self.busy_until.is_some_and(|at| self.now >= at) {
                self.busy_until = None;
                self.mouth = self.beak_after;
                let by = rot([self.lunge, 0.0], self.yaw);
                self.trunk = [self.trunk[0] + by[0], self.trunk[1] + by[1]];
                if self.takes {
                    self.object = None;
                }
            }
            let object = self.estimate();
            let inputs = Inputs {
                now: self.now,
                trunk: self.trunk,
                yaw: self.yaw,
                stance: Some(STANCE_DEFAULT.goal(self.trunk, self.yaw)),
                head: self.head,
                head_command: self.head,
                mouth: self.mouth,
                object: object.as_ref(),
                walking: self.walk.is_some(),
                walk_done: self.done.as_ref(),
                driving: self.driving,
                fallen: self.fallen,
                stick: self.stick,
                other: self.other,
                busy: self.busy_until.is_some() || self.busy_other,
                range: self.range.clone(),
                angle_range: self.angle_range,
                landings: &self.landings,
                soles: Some(self.soles()),
                plan: self.plan.as_ref(),
            };
            let drive = fetch.tick(&inputs)?;
            self.obstacles.extend(drive.obstacle);
            self.twist = drive.twist;
            if let Some(twist) = drive.twist {
                assert!(self.walk.is_none(), "a twist during a footstep walk");
                assert!(drive.goal.is_none() && drive.grasp.is_none());
                self.twists.push(twist);
            }
            if let Some(goal) = drive.plan_to {
                self.plans += 1;
                self.plan = self.planner.then(|| Plan {
                    id: self.plans,
                    soles: self.soles(),
                    steps: self.plan_to(goal),
                });
            }
            if let Some(head) = drive.head {
                self.head = head;
            }
            if drive.stop_walk {
                self.walk = None;
            }
            if let Some(goal) = &drive.goal {
                self.goals.push(*goal);
                if self.refuse_goals {
                    fetch.goal_outcome(Err("no footstep networks".to_owned()));
                } else {
                    self.walk = Some((self.now, *goal));
                    self.done = None;
                    fetch.goal_outcome(Ok(()));
                }
            }
            if let Some((skill, command)) = &drive.grasp {
                assert_eq!(skill, "object-grasp-v2");
                self.grasps.push(*command);
                if self.refuse_grasps {
                    fetch.grasp_outcome(Err("the robot is not settled".to_owned()), self.now);
                } else {
                    self.busy_until = Some(self.now + Duration::from_secs(2));
                    fetch.grasp_outcome(Ok(()), self.now);
                }
            }
            if self.phases.last() != Some(&drive.state.phase) {
                self.phases.push(drive.state.phase.clone());
            }
            self.last = Some(drive.clone());
            Some(drive)
        }

        /// Run until the fetch ends, or `secs` have passed. The ended state.
        fn run(&mut self, fetch: &mut Fetch, secs: u64) -> proto::FetchState {
            for _ in 0..secs * 50 {
                let drive = self.step(fetch).expect("a fetch to tick");
                if !drive.state.running {
                    return drive.state;
                }
            }
            panic!(
                "still {} after {secs} s: {:?}",
                self.last.as_ref().map_or("?", |d| d.state.phase.as_str()),
                self.phases
            );
        }

        /// Run until the phase is `phase`.
        fn until(&mut self, fetch: &mut Fetch, phase: &str) {
            for _ in 0..3000 {
                let drive = self.step(fetch).expect("a fetch to tick");
                if drive.state.phase == phase {
                    return;
                }
                assert!(
                    drive.state.running,
                    "ended before {phase}: {:?}",
                    drive.state
                );
            }
            panic!("never {phase}: {:?}", self.phases);
        }
    }

    fn started(world: &World) -> Fetch {
        started_with(world, FetchParams::default())
    }

    /// The whole way on footsteps, as before the walking policy had the approach.
    fn footsteps_only() -> FetchParams {
        FetchParams {
            handover_m: 0.0,
            ..FetchParams::default()
        }
    }

    fn started_with(world: &World, params: FetchParams) -> Fetch {
        let mut fetch = Fetch::new(HOME);
        fetch.start(params, world.now);
        fetch
    }

    #[test]
    fn it_finds_walks_places_looks_grasps_and_holds() {
        let mut world = World::new(Some([0.4, 0.15]));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(end.reason, None);
        assert_eq!(end.tries, 1);
        assert_eq!(
            world.phases,
            [
                "finding", "placing", "settling", "looking", "readying", "grasping", "checking",
                "held"
            ]
        );
        // One walk, in the odometry's world, and one grasp at the aim.
        assert_eq!(world.goals.len(), 1);
        assert!(world.goals[0].odom);
        assert_eq!(world.grasps.len(), 1);
        let [x, y, z] = world.grasps[0];
        assert!(
            near(x, 0.10, 1e-6) && near(y, 0.0, 1e-6) && z == 0.0,
            "{x} {y}"
        );
        assert_eq!(end.command_m, Some([0.1, 0.0]));
        assert!(near(end.mouth_deg.unwrap(), 12.0, 0.05));
        // The robot faces it: the object is ahead, a centimetre to the right.
        let at = seen_from([0.4, 0.15], world.trunk, world.yaw);
        assert!(near(at[0], 0.10, 1e-6) && near(at[1], 0.0, 1e-6));
        // Ended: the lease lapses, and the state is published for a while and then gone.
        let after = world.step(&mut fetch).unwrap();
        assert_eq!(after.object, None);
        assert!(!fetch.running() && fetch.active());
        for _ in 0..(LINGER.as_millis() / TICK.as_millis()) {
            world.step(&mut fetch);
        }
        assert!(!fetch.active());
    }

    #[test]
    fn an_object_farther_than_one_goal_is_approached_in_legs() {
        let mut world = World::new(Some([1.6, -0.3]));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        // On footsteps the whole way.
        let mut fetch = started_with(&world, footsteps_only());
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{end:?}");
        assert!(world.phases.contains(&"approaching".to_owned()));
        // No goal is longer than a leg (plus the stance centre's offset).
        let mut at = [0.0, 0.0];
        for goal in &world.goals {
            assert!(goal.odom);
            let (trunk, _) = STANCE_DEFAULT.trunk_of([goal.x, goal.y, goal.yaw]);
            assert!(dist(trunk, at) <= 0.6 + 1e-6, "{}", dist(trunk, at));
            at = trunk;
        }
        assert!(world.goals.len() >= 3);
    }

    #[test]
    fn a_closed_beak_is_a_miss_and_it_tries_again_as_many_times_as_it_is_told() {
        let mut world = World::new(Some([0.3, 0.0]));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 120);
        assert_eq!(end.phase, "failed");
        assert_eq!(end.tries, 3);
        assert_eq!(world.grasps.len(), 3);
        let reason = end.reason.unwrap();
        assert!(reason.contains("still on the floor"), "{reason}");
    }

    #[test]
    fn after_a_miss_it_steps_back_from_over_the_object_and_looks_before_it_tries_again() {
        // The grasp leaves the robot 10 cm ahead: standing over the object, which it cannot see.
        let mut world = World::new(Some([0.3, 0.0]));
        world.lunge = 0.10;
        let mut fetch = started_with(&world, footsteps_only());
        world.until(&mut fetch, "checking");
        let walks = world.goals.len();
        // The second try: a step back, by what `retry_back_m` says, before anything else.
        for _ in 0..3000 {
            world.step(&mut fetch).unwrap();
            if world.goals.len() > walks {
                break;
            }
        }
        let back = *world.goals.last().unwrap();
        assert!(!back.odom && near(back.x, -0.10, 1e-12) && back.y == 0.0 && back.yaw == 0.0);
        let state = world.last.clone().unwrap().state;
        assert_eq!((state.tries, world.grasps.len()), (2, 1));
        // And no second grasp on the memory of where it was: only once it is seen again.
        world.visible = false;
        for _ in 0..500 {
            world.step(&mut fetch).unwrap();
        }
        assert_eq!(world.grasps.len(), 1);
        world.visible = true;
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(world.grasps.len(), 2);
        for [x, y, _] in &world.grasps {
            assert!(range().contains([*x, *y]));
        }
    }

    #[test]
    fn a_closed_beak_over_an_empty_floor_says_so() {
        let mut world = World::new(Some([0.3, 0.0]));
        world.takes = true;
        let params = FetchParams {
            max_tries: 1,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "failed");
        assert!(end.reason.unwrap().contains("nothing in it"));
    }

    #[test]
    fn a_walk_that_ends_off_is_corrected_before_the_grasp() {
        let mut world = World::new(Some([0.4, 0.0]));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let mut fetch = started(&world);
        // The first walk stops 5 cm short: the object is at 15 cm, outside the box.
        world.miss = [-0.05, 0.0];
        world.until(&mut fetch, "settling");
        world.miss = [0.0, 0.0];
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(end.corrections, 1);
        assert_eq!(world.goals.len(), 2);
        assert_eq!(world.grasps.len(), 1);
    }

    #[test]
    fn nothing_is_grasped_from_outside_the_box_however_many_walks_it_takes() {
        let mut world = World::new(Some([0.4, 0.0]));
        // Every walk ends 5 cm short.
        world.miss = [-0.05, 0.0];
        let params = FetchParams {
            max_tries: 1,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 120);
        assert_eq!(end.phase, "failed");
        assert!(world.grasps.is_empty());
        assert_eq!(end.corrections, 3);
        let reason = end.reason.unwrap();
        assert!(reason.contains("outside the box"), "{reason}");
    }

    #[test]
    fn a_grasp_is_never_sent_outside_what_the_skill_declares() {
        // The skill takes 9 to 11 cm; walks land the object anywhere within 3 cm of the aim.
        for miss in [-0.025, -0.015, 0.0, 0.015, 0.025] {
            let mut world = World::new(Some([0.4, 0.1]));
            world.range = Ok(Box2 {
                x: [0.09, 0.11],
                y: [-0.03, 0.01],
            });
            world.miss = [miss, 0.0];
            let params = FetchParams {
                max_tries: 1,
                ..FetchParams::default()
            };
            let mut fetch = started_with(&world, params);
            world.run(&mut fetch, 120);
            for [x, y, _] in &world.grasps {
                assert!(
                    (0.09..=0.11).contains(x) && (-0.03..=0.01).contains(y),
                    "{x} {y}"
                );
            }
            assert_eq!(world.grasps.is_empty(), miss.abs() > 0.011, "{miss}");
        }
    }

    #[test]
    fn a_skill_that_loses_its_range_ends_the_fetch() {
        let mut world = World::new(Some([0.4, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "placing");
        world.range = Err("it declares no command range".to_owned());
        let drive = world.step(&mut fetch).unwrap();
        assert_eq!(drive.state.phase, "aborted");
        assert!(drive.stop_walk);
        assert!(drive.state.reason.unwrap().contains("object-grasp-v2"));
        assert!(world.grasps.is_empty());
    }

    #[test]
    fn whatever_takes_the_robot_ends_it_stops_its_walk_and_lets_the_object_go() {
        type Take = fn(&mut World, &mut Fetch);
        let takes: [(Take, &str); 6] = [
            (|_, f| f.stop("stopped by a client"), "stopped by a client"),
            (|w, _| w.stick = true, "a stick took over"),
            (|w, _| w.fallen = true, "the robot fell"),
            (|w, _| w.driving = false, "the policy stopped driving"),
            (|w, _| w.other = Some("soccer"), "soccer took over"),
            (|w, _| w.busy_other = true, "another move started"),
        ];
        for (take, why) in takes {
            for phase in ["finding", "approaching", "placing", "looking"] {
                let mut world = World::new(Some([0.9, 0.1]));
                let mut fetch = started(&world);
                world.until(&mut fetch, phase);
                take(&mut world, &mut fetch);
                let drive = world.step(&mut fetch).unwrap();
                assert_eq!(drive.state.phase, "aborted", "{why} while {phase}");
                assert_eq!(drive.state.reason.as_deref(), Some(why));
                assert!(!drive.state.running);
                assert_eq!(drive.stop_walk, phase == "placing", "{why} while {phase}");
                assert_eq!((drive.goal, drive.grasp.clone()), (None, None));
                assert_eq!((drive.twist, drive.plan_to), (None, None));
                assert_eq!(drive.object, None);
                assert!(!fetch.running());
                // And it stays ended: nothing more is asked.
                let after = world.step(&mut fetch).unwrap();
                assert_eq!((after.object, after.goal, after.grasp), (None, None, None));
                assert_eq!(after.twist, None);
                assert!(world.grasps.is_empty());
            }
        }
    }

    #[test]
    fn the_bow_of_the_grasp_is_not_a_fall_but_a_fall_after_it_is() {
        let mut world = World::new(Some([0.3, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "grasping");
        world.fallen = true;
        for _ in 0..50 {
            let drive = world.step(&mut fetch).unwrap();
            assert_eq!(drive.state.phase, "grasping");
        }
        world.until(&mut fetch, "checking");
        // Still down once it should be standing: a fall.
        let end = world.run(&mut fetch, 5);
        assert_eq!(end.phase, "aborted");
        assert_eq!(end.reason.as_deref(), Some("the robot fell"));
    }

    #[test]
    fn a_stop_during_the_grasp_ends_the_fetch() {
        let mut world = World::new(Some([0.3, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "grasping");
        fetch.stop("stopped by a client");
        let drive = world.step(&mut fetch).unwrap();
        assert_eq!(drive.state.phase, "aborted");
    }

    #[test]
    fn with_nothing_in_sight_it_sweeps_turns_and_gives_up_in_time() {
        let mut world = World::new(None);
        let params = FetchParams {
            max_tries: 2,
            find_timeout_ms: 12_000,
            ..footsteps_only()
        };
        let mut fetch = started_with(&world, params);
        let mut heads = std::collections::BTreeSet::new();
        let mut end = None;
        for _ in 0..60 * 50 {
            let drive = world.step(&mut fetch).unwrap();
            if let Some(head) = drive.head {
                heads.insert(head.map(|v| (v * 100.0).round() as i64));
            }
            if !drive.state.running {
                end = Some(drive.state);
                break;
            }
        }
        let end = end.expect("it to give up");
        assert_eq!(end.phase, "failed");
        assert_eq!(end.tries, 2);
        assert_eq!(end.reason.as_deref(), Some("no object found in 12 s"));
        // Five looks of the sweep, and turns in place between sweeps, the same way each time.
        assert_eq!(heads.len(), 5);
        assert!(world.goals.len() >= 2);
        for goal in &world.goals {
            assert!(!goal.odom && goal.x == 0.0 && goal.y == 0.0);
            assert!(near(goal.yaw, 60.0f64.to_radians(), 1e-9));
        }
        assert!(world.grasps.is_empty());
    }

    #[test]
    fn an_object_that_comes_into_sight_after_a_turn_is_fetched() {
        let mut world = World::new(Some([-0.2, 0.5]));
        world.visible = false;
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let mut fetch = started(&world);
        for _ in 0..3000 {
            world.step(&mut fetch).unwrap();
            if world.goals.len() == 1 && world.walk.is_none() {
                break;
            }
        }
        world.visible = true;
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
    }

    #[test]
    fn a_box_cut_by_the_edge_of_the_picture_starts_no_walk_and_no_grasp() {
        let mut world = World::new(Some([0.4, 0.0]));
        world.clipped = true;
        let mut fetch = started(&world);
        for _ in 0..150 {
            let drive = world.step(&mut fetch).unwrap();
            assert_eq!(drive.state.phase, "finding");
            // In sight: the head is the estimator's, to bring it whole into the picture.
            if world.looks > 0 {
                assert_eq!(drive.head, None);
            }
        }
        assert!(world.goals.is_empty());
        world.clipped = false;
        world.until(&mut fetch, "looking");
        // Cut again at the last look: no decision on it.
        world.clipped = true;
        for _ in 0..100 {
            let drive = world.step(&mut fetch).unwrap();
            assert_eq!(drive.state.phase, "looking");
        }
        assert!(world.grasps.is_empty());
    }

    #[test]
    fn a_track_left_over_from_before_is_not_the_object_found() {
        // The estimator still remembers an object, with many looks on it, that is not seen now.
        let mut world = World::new(Some([0.3, 0.0]));
        world.looks = 40;
        world.now += Duration::from_secs(5);
        world.last_seen = Some(world.now - Duration::from_secs(5));
        world.visible = false;
        let mut fetch = started(&world);
        for _ in 0..100 {
            let drive = world.step(&mut fetch).unwrap();
            assert_eq!(drive.state.phase, "finding");
            assert!(drive.goal.is_none());
            // And the head is the search's, not pointed at the memory.
            assert!(drive.head.is_some());
        }
    }

    #[test]
    fn unseen_at_the_last_look_it_steps_back_and_then_searches_again() {
        let mut world = World::new(Some([0.4, 0.0]));
        let mut fetch = started_with(&world, footsteps_only());
        world.until(&mut fetch, "settling");
        // It went under the beak: remembered, unsure, never seen.
        world.visible = false;
        world.until(&mut fetch, "placing");
        let back = *world.goals.last().unwrap();
        assert!(!back.odom && near(back.x, -STEP_BACK_M, 1e-12) && back.yaw == 0.0);
        // Nothing after the step back either: the search starts over, with no second step back.
        world.until(&mut fetch, "finding");
        assert_eq!(world.goals.len(), 2);
        assert!(world.grasps.is_empty());
        // Seen again, the try goes on.
        world.visible = true;
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(end.tries, 1);
    }

    #[test]
    fn a_remembered_place_is_used_only_when_it_is_sure_and_recent() {
        // Sure and just seen: the grasp goes on the memory.
        let mut world = World::new(Some([0.4, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "looking");
        world.visible = false;
        // The estimator's own figure for a remembered place, here still a sure one.
        let mut grasped = false;
        for _ in 0..400 {
            world.now += TICK;
            let object = proto::ObjectState {
                camera: "looking at 8 Hz".to_owned(),
                target_m: Some(seen_from([0.4, 0.0], world.trunk, world.yaw)),
                odom_m: Some([0.4, 0.0]),
                sigma_m: Some(0.008),
                age_ms: Some(3000),
                seen: false,
                looks: world.looks,
                ..Default::default()
            };
            let inputs = Inputs {
                now: world.now,
                trunk: world.trunk,
                yaw: world.yaw,
                stance: None,
                head: HOME,
                head_command: HOME,
                mouth: 0.0,
                object: Some(&object),
                walking: false,
                walk_done: None,
                driving: true,
                fallen: false,
                stick: false,
                other: None,
                busy: false,
                range: Ok(range()),
                angle_range: None,
                landings: &[],
                soles: None,
                plan: None,
            };
            let drive = fetch.tick(&inputs).unwrap();
            assert!(drive.goal.is_none(), "no walk on a sure memory");
            if drive.grasp.is_some() {
                grasped = true;
                break;
            }
        }
        assert!(grasped);
    }

    #[test]
    fn a_refused_footstep_goal_ends_it_with_the_refusal() {
        let mut world = World::new(Some([0.4, 0.0]));
        world.refuse_goals = true;
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 20);
        assert_eq!(end.phase, "aborted");
        assert_eq!(
            end.reason.as_deref(),
            Some("the footstep goal was refused: no footstep networks")
        );
    }

    #[test]
    fn a_refused_grasp_is_asked_again_a_few_times_and_then_ends_it() {
        let mut world = World::new(Some([0.3, 0.0]));
        world.refuse_grasps = true;
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "aborted");
        assert_eq!(world.grasps.len(), GRASP_ASKS as usize);
        let reason = end.reason.unwrap();
        assert!(
            reason.contains("refused 6 times: the robot is not settled"),
            "{reason}"
        );
    }

    #[test]
    fn a_walk_somebody_cancelled_ends_it() {
        let mut world = World::new(Some([0.5, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "placing");
        for _ in 0..5 {
            world.step(&mut fetch);
        }
        world.walk = None;
        world.done = Some(proto::FootstepsDone {
            outcome: "cancelled".to_owned(),
            reason: Some("a stop".to_owned()),
            miss_mm: None,
            miss_deg: None,
            touchdowns: 2,
            settling: false,
        });
        let drive = world.step(&mut fetch).unwrap();
        assert_eq!(drive.state.phase, "aborted");
        assert_eq!(
            drive.state.reason.as_deref(),
            Some("the walk was cancelled: a stop")
        );
    }

    #[test]
    fn the_whole_fetch_has_a_time_limit() {
        let mut world = World::new(None);
        let params = FetchParams {
            timeout_ms: 5_000,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 10);
        assert_eq!(end.phase, "aborted");
        let reason = end.reason.unwrap();
        assert!(reason.starts_with("not done after 5 s"), "{reason}");
        assert!(end.elapsed_s >= 5.0 && end.elapsed_s < 5.2);
    }

    #[test]
    fn the_state_carries_the_box_on_the_floor_where_the_robot_will_stand() {
        let mut world = World::new(Some([0.5, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "placing");
        let state = world.last.clone().unwrap().state;
        assert_eq!(state.skill, "object-grasp-v2");
        assert_eq!(state.aim_m, [0.10, 0.0]);
        assert_eq!(state.range_x_m, [0.05, 0.15]);
        assert!(near(state.box_x_m[0], 0.085, 1e-9) && near(state.box_x_m[1], 0.115, 1e-9));
        let goal = state.goal.expect("the goal it walks to");
        let (trunk, heading) = STANCE_DEFAULT.trunk_of(goal);
        // The object is inside the box drawn for the goal, at the aim.
        let corners = state.box_odom.expect("the box");
        let xs = corners.map(|c| seen_from(c, trunk, heading)[0]);
        let ys = corners.map(|c| seen_from(c, trunk, heading)[1]);
        assert!(near(xs[0], 0.085, 1e-3) && near(xs[1], 0.115, 1e-3));
        assert!(near(ys[0], -0.03, 1e-3) && near(ys[2], 0.03, 1e-3));
        assert_eq!(state.object_odom, Some([0.5, 0.0]));
        let at = seen_from([0.5, 0.0], trunk, heading);
        assert!(near(at[0], 0.10, 1e-3) && near(at[1], 0.0, 1e-3));
    }

    #[test]
    fn a_fetch_started_again_starts_over() {
        let mut world = World::new(Some([0.5, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "looking");
        fetch.start(FetchParams::default(), world.now);
        let drive = world.step(&mut fetch).unwrap();
        assert_eq!(drive.state.phase, "finding");
        assert_eq!(drive.state.tries, 1);
        assert_eq!(drive.state.walks, 0);
    }
    // ---- the approach on the walking policy ----

    /// A plan straight ahead: `n` landings, each stance 5 cm further.
    fn straight_plan(n: usize) -> Plan {
        let soles = [[0.0, 0.0475, 0.0], [0.0, -0.0475, 0.0]];
        let steps = (0..n)
            .map(|k| {
                let side = if k % 2 == 0 { 0.0475 } else { -0.0475 };
                ([0.05 * (k + 1) as f64, side, 0.0], k % 2)
            })
            .collect();
        Plan {
            id: 1,
            soles,
            steps,
        }
    }

    #[test]
    fn the_twist_is_the_plans_displacement_over_the_steps_looked_ahead() {
        // Feet landing 5 cm further each: after the first half step the stance advances 5 cm
        // a step, so four steps are 17.5 cm, in one second.
        let ahead = lookahead(&straight_plan(12), 4, 0.25).unwrap();
        assert!(near(ahead.point[0], 0.175, 1e-12) && near(ahead.point[1], 0.0, 1e-12));
        assert!(near(ahead.twist[0], 0.175, 1e-12), "{:?}", ahead.twist);
        assert!(near(ahead.twist[1], 0.0, 1e-12) && near(ahead.twist[2], 0.0, 1e-12));
        assert_eq!(ahead.path.len(), 12);
        assert!(near(ahead.path[11][0], 0.575, 1e-12));
        // A slower step, a slower walk; a longer look, the steady 5 cm a step.
        assert!(near(
            lookahead(&straight_plan(12), 4, 0.5).unwrap().twist[0],
            0.0875,
            1e-12
        ));
        assert!(near(
            lookahead(&straight_plan(12), 10, 0.25).unwrap().twist[0],
            0.19,
            1e-12
        ));
        // A plan shorter than the look is taken whole, and one with no step says nothing.
        let short = lookahead(&straight_plan(2), 4, 0.25).unwrap();
        assert!(near(short.point[0], 0.075, 1e-12) && near(short.twist[0], 0.15, 1e-12));
        assert_eq!(lookahead(&straight_plan(0), 4, 0.25), None);
    }

    #[test]
    fn a_plan_that_turns_and_sidesteps_gives_a_twist_that_does() {
        // Both feet a quarter turn to the left and 4 cm to the left, in two steps.
        let turn = std::f64::consts::FRAC_PI_4;
        let mut plan = straight_plan(0);
        plan.steps = vec![([0.0, 0.0875, turn], 0), ([0.0, -0.0075, turn], 1)];
        let ahead = lookahead(&plan, 4, 0.25).unwrap();
        assert!(near(ahead.twist[2], turn / 0.5, 1e-9), "{:?}", ahead.twist);
        assert!(near(ahead.twist[1], 0.04 / 0.5, 1e-9) && near(ahead.twist[0], 0.0, 1e-9));
        // In the stance's own frame: the same plan from a robot facing the other way.
        let about = |p: [f64; 3]| [-p[0], -p[1], wrap(p[2] + std::f64::consts::PI)];
        let turned = Plan {
            id: 2,
            soles: [about(plan.soles[0]), about(plan.soles[1])],
            steps: plan.steps.iter().map(|(p, f)| (about(*p), *f)).collect(),
        };
        let same = lookahead(&turned, 4, 0.25).unwrap();
        for k in 0..3 {
            assert!(
                near(same.twist[k], ahead.twist[k], 1e-9),
                "{:?}",
                same.twist
            );
        }
    }

    #[test]
    fn the_twist_stays_inside_what_the_walking_policy_may_be_asked() {
        let params = FetchParams::default();
        assert_eq!(clip_twist([0.9, -0.5, 3.0], &params), [0.25, -0.10, 0.8]);
        assert_eq!(clip_twist([-0.9, 0.5, -3.0], &params), [-0.25, 0.10, -0.8]);
        assert_eq!(clip_twist([0.2, 0.05, -0.3], &params), [0.2, 0.05, -0.3]);
        // Never a twist so small the robot would stand instead: it is brought up to a walk.
        let slow = clip_twist([0.03, 0.0, 0.0], &params);
        assert!(near(slow[0], TWIST_MIN, 1e-12));
        assert_eq!(clip_twist([0.0; 3], &params), [0.0; 3]);
        // The defaults are inside what velstand was trained on, and so is anything accepted.
        assert!(params.drive_vx_max <= 0.4 && params.drive_vy_max <= 0.3);
        assert!(params.drive_wz_max <= 1.0);
    }

    #[test]
    fn the_twist_changes_no_faster_than_it_is_allowed() {
        let next = slew([0.0; 3], [0.25, -0.1, 0.8], 0.5, 0.02);
        assert!(near(next[0], 0.01, 1e-12) && near(next[1], -0.01, 1e-12));
        assert!(near(next[2], 0.04, 1e-12));
        // And it arrives, without overshooting.
        let mut twist = [0.0; 3];
        for _ in 0..100 {
            twist = slew(twist, [0.25, -0.1, 0.8], 0.5, 0.02);
        }
        assert_eq!(twist, [0.25, -0.1, 0.8]);
    }

    #[test]
    fn the_planner_is_asked_for_nothing_farther_than_it_was_trained_on() {
        assert_eq!(plan_goal([0.0; 3], [0.5, 0.2, 1.0]), [0.5, 0.2, 1.0]);
        let far = plan_goal([0.0; 3], [0.0, 2.0, 0.3]);
        assert!(near(far[0], 0.0, 1e-9) && near(far[1], PLAN_REACH_M, 1e-9));
        assert!(near(far[2], std::f64::consts::FRAC_PI_2, 1e-9));
    }

    #[test]
    fn far_away_it_walks_on_the_walking_policy_and_hands_over_to_one_short_footstep_goal() {
        let object = [1.2, 0.3];
        let mut world = World::new(Some(object));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let params = FetchParams::default();
        let mut fetch = started(&world);
        let (mut last_twist, mut first_goal) = (0, 0);
        let mut handed_over_at = None;
        let mut end = None;
        for tick in 1..60 * 50 {
            let before = world.trunk;
            let drive = world.step(&mut fetch).unwrap();
            let state = &drive.state;
            if let Some(twist) = drive.twist {
                last_twist = tick;
                assert_eq!(
                    (state.phase.as_str(), state.gait.as_str()),
                    ("approaching", "velstand")
                );
                let said = state.twist.expect("the twist in the state");
                assert!(
                    (0..3).all(|k| near(said[k], twist[k], 1e-3)),
                    "{said:?} {twist:?}"
                );
                // The head stays on the object all the way.
                assert_eq!((drive.object, drive.head), (Some(HeadMode::Track), None));
            } else if state.phase == "settling" && handed_over_at.is_none() {
                handed_over_at = Some(before);
            }
            if drive.goal.is_some() && first_goal == 0 {
                first_goal = tick;
                assert_eq!(
                    (state.phase.as_str(), state.gait.as_str()),
                    ("placing", "footsteps")
                );
            }
            if !state.running {
                end = Some(state.clone());
                break;
            }
        }
        let end = end.expect("it to end");
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(
            world.phases,
            [
                "finding",
                "approaching",
                "settling",
                "looking",
                "placing",
                "settling",
                "looking",
                "readying",
                "grasping",
                "checking",
                "held"
            ]
        );
        // Every twist inside the limits, and no jump between two of them.
        let mut was = [0.0; 3];
        for twist in &world.twists {
            assert!(twist[0].abs() <= params.drive_vx_max + 1e-9, "{twist:?}");
            assert!(twist[1].abs() <= params.drive_vy_max + 1e-9, "{twist:?}");
            assert!(twist[2].abs() <= params.drive_wz_max + 1e-9, "{twist:?}");
            assert!(
                (twist[0] - was[0]).abs() <= 0.5 * 0.02 + 1e-9,
                "{was:?} {twist:?}"
            );
            assert!(
                (twist[2] - was[2]).abs() <= 2.0 * 0.02 + 1e-9,
                "{was:?} {twist:?}"
            );
            was = *twist;
        }
        // It walked forward at about the plan's speed, steered by plans asked again and again.
        let fastest = world.twists.iter().map(|t| t[0]).fold(0.0, f64::max);
        assert!((0.12..=0.25).contains(&fastest), "{fastest}");
        assert!(world.plans >= 10, "{}", world.plans);
        // The hand-over: at the distance asked, from where the standing place was then.
        let stood = handed_over_at.expect("a hand-over");
        let to = place(object, stood, 0.0, [0.10, -0.01], STANCE_DEFAULT);
        let far = dist(stood, to.trunk);
        assert!((0.24..=0.285).contains(&far), "{far}");
        // Then standing still — no twist — through the settling and a look, before the one
        // footstep goal, which is a short one.
        let still = (first_goal - last_twist) as u64 * 20;
        assert!(still >= params.settle_ms + 300, "{still} ms");
        assert_eq!(world.goals.len(), 1);
        assert!(world.goals[0].odom);
        assert_eq!((end.walks, end.corrections), (1, 0));
        // And the try's walking on the walking policy is counted.
        assert!((0.75..=0.95).contains(&end.drive_m), "{}", end.drive_m);
        assert!(end.drive_s > 3.0 && end.drive_s < 12.0, "{}", end.drive_s);
    }

    #[test]
    fn the_path_and_the_point_it_aims_at_are_published_while_it_approaches() {
        let mut world = World::new(Some([1.2, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "approaching");
        for _ in 0..50 {
            world.step(&mut fetch).unwrap();
        }
        let state = world.last.clone().unwrap().state;
        assert_eq!(state.gait, "velstand");
        assert!(state.path.len() >= 4, "{:?}", state.path);
        let ahead = state.lookahead.expect("the look-ahead point");
        // Ahead of the robot, on the way to the object, about four steps on.
        let by = seen_from(ahead, world.trunk, world.yaw);
        assert!(
            (0.05..=0.25).contains(&by[0]) && by[1].abs() < 0.03,
            "{by:?}"
        );
        assert_eq!(
            state.soles,
            Some(world.soles().map(|p| p.map(|v| (v * 1e4).round() / 1e4)))
        );
        assert!(state.goal.is_some() && state.box_odom.is_some());
        // Gone once it stands.
        world.until(&mut fetch, "settling");
        let state = world.last.clone().unwrap().state;
        assert_eq!((state.gait.as_str(), state.twist), ("", None));
        assert!(state.path.is_empty() && state.lookahead.is_none());
    }

    #[test]
    fn an_object_well_off_to_a_side_is_faced_before_it_is_walked_at() {
        let object = [-0.6, 0.7];
        let mut world = World::new(Some(object));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let mut fetch = started(&world);
        world.until(&mut fetch, "approaching");
        // On the spot, to the left, until it is ahead.
        let from = world.trunk;
        let mut turned = 0;
        loop {
            let drive = world.step(&mut fetch).unwrap();
            let twist = drive.twist.expect("a twist");
            if twist[0] != 0.0 || twist[1] != 0.0 {
                break;
            }
            assert!(twist[2] > 0.0);
            turned += 1;
        }
        assert!(turned > 50 && dist(world.trunk, from) < 1e-9);
        let bearing =
            wrap((object[1] - world.trunk[1]).atan2(object[0] - world.trunk[0]) - world.yaw);
        assert!(bearing.abs() <= TURN_DONE + 0.03, "{bearing}");
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
    }

    #[test]
    fn with_no_plan_to_steer_by_it_walks_straight_at_it() {
        let mut world = World::new(Some([1.0, -0.2]));
        world.planner = false;
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
        assert!(world.twists.len() > 100 && world.plans > 0);
        assert!(world.phases.contains(&"approaching".to_owned()));
    }

    #[test]
    fn an_object_that_vanishes_during_the_approach_stops_the_walk_and_is_looked_for() {
        let mut world = World::new(Some([1.4, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "approaching");
        for _ in 0..50 {
            world.step(&mut fetch).unwrap();
        }
        world.visible = false;
        // It goes on a while on what it remembers, then stops and searches.
        let mut walked_blind = 0;
        loop {
            let drive = world.step(&mut fetch).unwrap();
            if drive.state.phase != "approaching" {
                assert_eq!(drive.state.phase, "finding");
                assert_eq!(drive.twist, None);
                break;
            }
            walked_blind += 1;
        }
        assert!((100..=160).contains(&walked_blind), "{walked_blind}");
        assert!(world.goals.is_empty() && world.grasps.is_empty());
    }

    #[test]
    fn the_search_turns_on_the_walking_policy_and_never_on_footsteps() {
        let mut world = World::new(None);
        let params = FetchParams {
            max_tries: 1,
            find_timeout_ms: 20_000,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 30);
        assert_eq!(end.reason.as_deref(), Some("no object found in 20 s"));
        assert!(world.goals.is_empty());
        assert!(!world.twists.is_empty());
        for twist in &world.twists {
            assert!(
                twist[0] == 0.0 && twist[1] == 0.0 && twist[2] > 0.0,
                "{twist:?}"
            );
        }
        // Pure turns to the left: by now it has looked most of the way round.
        let turned = world.yaw.rem_euclid(std::f64::consts::TAU);
        assert!(turned > 1.6, "{turned}");
        assert!(end.drive_s > 1.0 && end.drive_m < 1e-9);
    }

    #[test]
    fn the_steps_back_are_the_walking_policys_and_end_in_a_look() {
        // Unseen at the last look: 6 cm back, on a twist.
        let mut world = World::new(Some([0.4, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "settling");
        world.visible = false;
        let stood = world.trunk;
        let walks = world.goals.len();
        world.until(&mut fetch, "placing");
        assert_eq!(world.last.clone().unwrap().state.gait, "velstand");
        world.until(&mut fetch, "settling");
        assert_eq!(world.goals.len(), walks);
        let back = stood[0] - world.trunk[0];
        assert!((STEP_BACK_M..=STEP_BACK_M + 0.02).contains(&back), "{back}");
        assert!(
            world
                .twists
                .iter()
                .all(|t| t[0] < 0.0 && t[1] == 0.0 && t[2] == 0.0)
        );
        // After a miss: `retry_back_m` back the same way, then the look, then another grasp.
        let mut world = World::new(Some([0.3, 0.0]));
        world.lunge = 0.10;
        let mut fetch = started(&world);
        world.until(&mut fetch, "checking");
        let over = loop {
            world.step(&mut fetch).unwrap();
            if world.twist.is_some() {
                break world.trunk;
            }
        };
        world.until(&mut fetch, "settling");
        let back = over[0] - world.trunk[0];
        assert!((0.10..=0.12).contains(&back), "{back}");
        world.until(&mut fetch, "grasping");
        assert_eq!(world.grasps.len(), 2);
    }

    #[test]
    fn an_object_pushed_far_away_is_walked_to_again_on_the_walking_policy() {
        let mut world = World::new(Some([0.4, 0.0]));
        let mut fetch = started(&world);
        world.until(&mut fetch, "looking");
        // It rolls away while the robot stands over it: too far for a footstep correction.
        world.object = Some([1.3, 0.2]);
        world.until(&mut fetch, "approaching");
        assert_eq!(world.last.clone().unwrap().state.corrections, 1);
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{end:?}");
    }

    #[test]
    fn a_walking_policy_that_does_not_walk_hands_the_whole_fetch_to_footsteps() {
        // The simulator's: nothing under 0.5 m/s moves it, and it does not turn on the spot.
        let mut world = World::new(Some([-0.5, 0.8]));
        world.walks_at = 0.5;
        world.spins = false;
        world.lunge = 0.10;
        let params = FetchParams {
            max_tries: 2,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 120);
        assert_eq!(end.phase, "failed", "{end:?}");
        assert_eq!(world.grasps.len(), 2);
        // Each kind of walk was tried once on the walking policy, for a second or two, and
        // then never again: the turn to face it, the approach, the step back after the miss.
        let asked = world.twists.len() as f64 * 0.02;
        assert!((3.0..=7.5).contains(&asked), "{asked} s of twist");
        assert!(world.goals.len() >= 4, "{}", world.goals.len());
    }

    #[test]
    fn a_walking_policy_that_does_not_turn_leaves_the_searchs_turns_to_footsteps() {
        let mut world = World::new(None);
        world.spins = false;
        let params = FetchParams {
            max_tries: 1,
            find_timeout_ms: 25_000,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 40);
        assert_eq!(end.reason.as_deref(), Some("no object found in 25 s"));
        // One turn tried on a twist, for the time it takes to see it is not turning.
        let asked = world.twists.len() as f64 * 0.02;
        assert!((1.4..=1.7).contains(&asked), "{asked}");
        assert!(world.goals.len() >= 2);
        assert!(
            world
                .goals
                .iter()
                .all(|g| g.x == 0.0 && g.yaw > 0.5 && !g.odom)
        );
        // The first footstep turn is to where the twist was turning to.
        assert!(near(world.goals[0].yaw, 60.0f64.to_radians(), 1e-9));
    }

    #[test]
    fn a_slow_approach_that_moves_is_not_taken_for_a_stalled_one() {
        // The slowest the approach is allowed to be, turning first: nothing goes to footsteps
        // but the placing.
        let mut world = World::new(Some([0.2, 0.9]));
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        let params = FetchParams {
            drive_vx_max: 0.05,
            drive_wz_max: 0.2,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 120);
        assert_eq!(end.phase, "held", "{end:?}");
        assert_eq!(world.goals.len(), 1);
    }

    // ---- long objects, and feet off the object ----

    /// A world whose grasp takes the object and holds it.
    fn taking(object: Option<[f64; 2]>) -> World {
        let mut world = World::new(object);
        world.beak_after = 12.0f64.to_radians();
        world.takes = true;
        world
    }

    fn pen(at: [f64; 2], dir: f64) -> Thing {
        Thing {
            at,
            dir: Some(dir),
            length: 0.14,
            width: 0.01,
        }
    }

    #[test]
    fn two_rectangles_overlap_when_no_side_separates_them() {
        let sole = Rect::sole([0.0, 0.0, 0.0]);
        let long = |at: [f64; 2], dir: f64| pen(at, dir).rect(0.0);
        assert!(sole.overlaps(&long([0.0, 0.0], 1.0)));
        // A pen across the toes, a centimetre ahead of them; and the same pen touching.
        assert!(!sole.overlaps(&long([0.043, 0.0], std::f64::consts::FRAC_PI_2)));
        assert!(sole.overlaps(&long([0.030, 0.0], std::f64::consts::FRAC_PI_2)));
        // Beside the corner, on a diagonal that clears it and one that does not.
        assert!(!sole.overlaps(&long([0.09, 0.09], -0.8)));
        assert!(sole.overlaps(&long([0.02, 0.015], -0.8)));
        assert!(near(sole.away([0.047, 0.0]), 0.02, 1e-12));
        assert!(near(sole.away([0.0, 0.0]), 0.0, 1e-12));
    }

    #[test]
    fn a_long_object_is_stood_at_across_the_beak_from_its_nearer_side() {
        // A pen 40 cm ahead, lying along the robot's heading: pointing at the beak.
        let mut world = taking(Some([0.4, 0.0]));
        world.lies = Some((0.0, 0.14, 0.01));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        // It stood beside the pen, facing across it, the pen's middle at the aim.
        let pen_from = seen_from([0.4, 0.0], world.trunk, world.yaw);
        assert!(
            near(pen_from[0], 0.10, 0.02) && near(pen_from[1], 0.0, 0.02),
            "{pen_from:?}"
        );
        let across = wrap(world.yaw).abs();
        assert!(
            near(across, std::f64::consts::FRAC_PI_2, 0.1),
            "heading {}",
            world.yaw
        );
        // og7 is told no angle.
        assert_eq!(world.grasps.last().unwrap()[2], 0.0);
        // No sole was ever asked onto it.
        let thing = pen([0.4, 0.0], 0.0);
        for goal in &world.goals {
            assert!(goal.odom);
            assert!(
                !steps_on([goal.x, goal.y, goal.yaw], &thing.rect(0.0)),
                "{goal:?}"
            );
        }
    }

    #[test]
    fn the_nearer_side_is_the_one_the_robot_is_on_and_it_is_kept() {
        let mut world = taking(Some([0.4, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.14, 0.01));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        // A pen already across: walked straight at, as a cube would be.
        assert!(
            wrap(world.yaw).abs() < 0.1 && world.trunk[0] < 0.4,
            "{:?}",
            world.trunk
        );

        // From a little to one side of a pen that points at the robot: that side's place.
        for side in [1.0, -1.0] {
            let mut world = taking(Some([0.4, 0.03 * side]));
            world.lies = Some((0.0, 0.14, 0.01));
            let mut fetch = started(&world);
            let end = world.run(&mut fetch, 90);
            assert_eq!(end.phase, "held", "{:?}", end.reason);
            assert!(
                (world.trunk[1] - 0.03 * side) * side < -0.05,
                "side {side}: {:?}",
                world.trunk
            );
        }
    }

    #[test]
    fn a_compact_object_is_walked_straight_at_whatever_its_shape_reads() {
        let mut world = taking(Some([0.4, 0.1]));
        world.lies = Some((0.3, 0.03, 0.025));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        let bearing = 0.1f64.atan2(0.4);
        assert!(near(world.yaw, bearing, 0.08), "{}", world.yaw);
        let state = world.last.clone().unwrap().state;
        assert!(!state.long);
    }

    #[test]
    fn a_skill_that_takes_an_angle_is_told_how_the_object_lies() {
        // Lying 20° off across the beak, and left so (`across` off): told as it lies.
        let mut world = taking(Some([0.10, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2 + 0.35, 0.14, 0.01));
        world.angle_range = Some([-1.5, 1.5]);
        let params = FetchParams {
            across: false,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        let [_, _, angle] = *world.grasps.last().unwrap();
        let lies = crate::object::grasp_angle(std::f64::consts::FRAC_PI_2 + 0.35, world.yaw);
        assert!(
            near(angle, lies, 1e-9) && angle.abs() > 0.05,
            "{angle} {lies}"
        );
        assert_eq!(end.command_angle, Some((angle * 1e4).round() / 1e4));

        // The same object and a skill that declares no angle: zero.
        let mut world = taking(Some([0.10, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2 + 0.35, 0.14, 0.01));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert_eq!(world.grasps.last().unwrap()[2], 0.0);
    }

    #[test]
    fn the_angle_is_from_the_lateral_axis_and_wraps_at_a_quarter_turn() {
        use crate::object::grasp_angle;
        use std::f64::consts::FRAC_PI_2;
        // Across the beak is 0, whichever end is called the first.
        assert!(near(grasp_angle(FRAC_PI_2, 0.0), 0.0, 1e-12));
        assert!(near(grasp_angle(-FRAC_PI_2, 0.0), 0.0, 1e-12));
        // Counter-clockwise from across is positive; straight ahead is -π/2, never +π/2.
        assert!(near(grasp_angle(FRAC_PI_2 + 0.3, 0.0), 0.3, 1e-12));
        assert!(near(grasp_angle(FRAC_PI_2 - 0.3, 0.0), -0.3, 1e-12));
        assert!(near(grasp_angle(0.0, 0.0), -FRAC_PI_2, 1e-12));
        assert!(near(
            grasp_angle(std::f64::consts::PI, 0.0),
            -FRAC_PI_2,
            1e-12
        ));
        // In the robot's frame: the robot turned, the object did not.
        assert!(near(grasp_angle(FRAC_PI_2, 0.4), -0.4, 1e-12));
    }

    #[test]
    fn a_long_object_lying_wrong_at_the_last_look_is_walked_round_before_the_grasp() {
        // Standing right at a pen that points at the beak: in the box, and not to be grasped
        // like that while a walk can fix it.
        let mut world = taking(Some([0.10, 0.0]));
        world.lies = Some((0.0, 0.14, 0.01));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert!(!world.goals.is_empty());
        let lies = crate::object::grasp_angle(0.0, world.yaw);
        assert!(lies.abs() < 0.3, "{lies}");

        // With `across` off it is grasped as it lies.
        let mut world = taking(Some([0.10, 0.0]));
        world.lies = Some((0.0, 0.14, 0.01));
        let params = FetchParams {
            across: false,
            ..FetchParams::default()
        };
        let mut fetch = started_with(&world, params);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert!(world.goals.is_empty());
        assert_eq!(world.grasps.len(), 1);
    }

    #[test]
    fn the_way_goes_round_an_object_that_is_between_the_robot_and_its_place() {
        use std::f64::consts::FRAC_PI_2;
        // A pen across the world's x axis at 30 cm; the place to stand is beyond it, facing
        // back — and the robot at the origin would walk over it.
        let thing = pen([0.30, 0.0], FRAC_PI_2);
        let beyond = STANCE_DEFAULT.goal([0.40, 0.0], std::f64::consts::PI);
        let via = route(&thing, [0.0, 0.0], beyond, 0.015).expect("a way round");
        let keep = thing.rect(0.015);
        // Past an end of the pen, and clear to get to.
        assert!(via[1].abs() > 0.07 + 0.068, "{via:?}");
        assert!(!blocked([0.0, 0.0], via, &keep));
        // From there, behind the place; and from behind the place, straight in.
        let behind = route(&thing, [via[0], via[1]], beyond, 0.015).expect("behind the place");
        assert!(behind[0] > 0.5 && behind[1].abs() < 1e-6, "{behind:?}");
        assert!(!blocked([via[0], via[1]], behind, &keep));
        assert_eq!(route(&thing, [behind[0], behind[1]], beyond, 0.015), None);

        // On the near side there is nothing to go round.
        let near_side = STANCE_DEFAULT.goal([0.20, 0.0], 0.0);
        assert_eq!(route(&thing, [0.0, 0.0], near_side, 0.015), None);
        // A pen pointing at the robot, stood at from its side: the straight way grazes its
        // near end, so the walk goes behind the place first.
        let thing = pen([0.30, 0.0], 0.0);
        let beside = STANCE_DEFAULT.goal([0.30, 0.10], -FRAC_PI_2);
        let via = route(&thing, [0.0, 0.0], beside, 0.015);
        if let Some(via) = via {
            assert!(via[1] > 0.2, "{via:?}");
            assert!(!blocked([0.0, 0.0], via, &thing.rect(0.015)));
        }
        assert!(!steps_on(beside, &thing.rect(0.015)));
    }

    #[test]
    fn the_planner_is_given_the_object_and_never_a_disc_over_the_soles() {
        let mut world = taking(Some([0.5, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.14, 0.01));
        let mut fetch = started(&world);
        // Walked straight at, the pen is never in the way: no disc, which FootstepNet would
        // stop the feet short of.
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert!(world.obstacles.is_empty(), "{:?}", world.obstacles);

        // Told to keep the feet off it (a landing on it was planned): the disc, never over a sole.
        let mut world = taking(Some([0.5, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.14, 0.01));
        let mut fetch = started(&world);
        fetch.keep_feet = true;
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert!(!world.obstacles.is_empty());
        for [x, y, radius] in &world.obstacles {
            assert!(near(*x, 0.5, 1e-9) && near(*y, 0.0, 1e-9));
            assert!(
                *radius >= KEEP_MIN_M && *radius <= 0.07 + 0.015 + 1e-9,
                "{radius}"
            );
        }
        // Far away the disc is the whole pen, and where the robot stands it covers no sole.
        assert!(near(world.obstacles[0][2], 0.085, 1e-9));
        let last = *world.obstacles.last().unwrap();
        for sole in world.soles() {
            assert!(
                Rect::sole(sole).away([last[0], last[1]]) > last[2],
                "{sole:?} {last:?}"
            );
        }
        // And next to a sole it is cut to stop short of it.
        world.object = Some([0.5, 0.0]);
        world.trunk = [0.44, 0.0];
        world.obstacles.clear();
        let mut fetch = started(&world);
        fetch.keep_feet = true;
        world.step(&mut fetch);
        let near_one = *world.obstacles.last().expect("an obstacle");
        let gap = world
            .soles()
            .iter()
            .map(|sole| Rect::sole(*sole).away([0.5, 0.0]))
            .fold(f64::INFINITY, f64::min);
        assert!(
            near(near_one[2], gap - KEEP_GAP_M, 1e-9) && near_one[2] < 0.085,
            "{near_one:?}"
        );
        let state = world.last.clone().unwrap().state;
        assert!(state.long);
        let [dir, length, width] = state.object_shape.unwrap();
        assert!(
            near(dir, std::f64::consts::FRAC_PI_2, 1e-3)
                && near(length, 0.14, 1e-9)
                && near(width, 0.01, 1e-9)
        );
    }

    #[test]
    fn a_landing_on_the_object_stops_the_walk_short_and_only_fails_when_it_keeps_on() {
        // The swing foot's landing on the pen: the walk stops, a look, another walk — and only
        // when every walk would step on it, after the corrections, does the try fail.
        let mut world = taking(Some([0.25, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.14, 0.01));
        let params = FetchParams {
            max_tries: 1,
            ..footsteps_only()
        };
        let mut fetch = started_with(&world, params);
        world.until(&mut fetch, "placing");
        world.landings = vec![[0.25, 0.02, 0.0]];
        let end = world.run(&mut fetch, 30);
        assert_eq!(end.phase, "failed");
        assert!(end.reason.unwrap().contains("landed on the object"));
        assert_eq!(end.corrections, FetchParams::default().max_corrections);
        assert!(world.grasps.is_empty());
        // From the first stop on, the planner was told to keep the feet off it.
        assert!(!world.obstacles.is_empty());

        // A planned landing on it, not the swing foot's: the planner is told, nothing stops.
        let mut world = taking(Some([0.25, 0.0]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.14, 0.01));
        let mut fetch = started_with(&world, footsteps_only());
        world.until(&mut fetch, "placing");
        world.landings = vec![[0.0, 0.3, 0.0], [0.25, 0.02, 0.0]];
        for _ in 0..40 {
            world.step(&mut fetch);
        }
        world.landings.clear();
        assert!(fetch.keep_feet && !world.obstacles.is_empty());
        let end = world.run(&mut fetch, 60);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert_eq!(end.corrections, 0);
    }

    #[test]
    fn every_try_leaves_a_line_for_the_record() {
        let mut world = taking(Some([0.4, 0.0]));
        world.lies = Some((0.0, 0.14, 0.01));
        let mut fetch = started(&world);
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        let records = fetch.take_records();
        assert_eq!(records.len(), 1);
        let line: serde_json::Value = serde_json::from_str(&records[0]).unwrap();
        assert_eq!(line["outcome"], "held");
        assert_eq!(line["kind"], "long");
        assert_eq!(line["length_cm"], 14.0);
        assert_eq!(line["skill"], "object-grasp-v2");
        assert!(line["angle_deg"].as_f64().unwrap().abs() < 20.0);
        assert!(line["cmd"][0].as_f64().is_some() && line["secs"].as_f64().is_some());
        assert!(fetch.take_records().is_empty());
    }

    #[test]
    fn a_wavering_estimate_does_not_move_where_the_robot_stands() {
        // From far: the direction swings 25° either way at every look, and every other look
        // says compact. The standing place is what the first look said, kept the whole walk.
        let mut world = taking(Some([0.5, 0.1]));
        world.lies = Some((std::f64::consts::FRAC_PI_2, 0.095, 0.04));
        world.wobble = 25f64.to_radians();
        world.flips = true;
        let mut fetch = started_with(&world, footsteps_only());
        let end = world.run(&mut fetch, 90);
        assert_eq!(end.phase, "held", "{:?}", end.reason);
        assert_eq!(world.goals.len(), 1, "{:?}", world.goals);
        // It stood across the object, as the first look had it.
        assert!(wrap(world.yaw).abs() < 0.2, "{}", world.yaw);
    }

    #[test]
    fn the_shape_held_changes_only_when_looks_in_a_row_say_so() {
        let state = |looks: u32, dir: Option<f64>| proto::ObjectState {
            looks,
            elongation: Some(if dir.is_some() { 3.0 } else { 1.5 }),
            axis_odom: dir,
            ..Default::default()
        };
        let mut lie = Latch::default();
        // No shape measured yet: nothing held.
        lie.see(&proto::ObjectState {
            looks: 1,
            ..Default::default()
        });
        assert_eq!(lie.long, None);
        lie.see(&state(2, Some(0.3)));
        assert_eq!(lie.dir(), Some(0.3));
        // Two looks that say compact, one that agrees: still long, still 0.3.
        lie.see(&state(3, None));
        lie.see(&state(4, None));
        lie.see(&state(5, Some(0.35)));
        assert_eq!(lie.dir(), Some(0.3));
        // The same look twice counts once.
        lie.see(&state(6, Some(1.2)));
        lie.see(&state(6, Some(1.2)));
        lie.see(&state(7, Some(1.2)));
        assert_eq!(lie.dir(), Some(0.3));
        lie.see(&state(8, Some(1.25)));
        assert_eq!(lie.dir(), Some(1.25));
        // Across the wrap a direction is the same line: 3.1 and 0.0 do not differ.
        let mut lie = Latch::default();
        lie.see(&state(1, Some(3.1)));
        for k in 2..6 {
            lie.see(&state(k, Some(0.0)));
        }
        assert_eq!(lie.dir(), Some(3.1));
    }

    #[test]
    fn a_re_aim_moves_the_goal_a_step_at_a_time() {
        let from = [0.0, 0.0, 0.0];
        let to = step_towards(from, [0.3, 0.0, 1.0]);
        assert!(near(to[0], REAIM_STEP_M, 1e-12) && near(to[2], REAIM_STEP_YAW, 1e-12));
        let small = step_towards(from, [0.01, 0.01, 0.1]);
        assert!(
            near(small[0], 0.01, 1e-12)
                && near(small[1], 0.01, 1e-12)
                && near(small[2], 0.1, 1e-12)
        );
    }
}
