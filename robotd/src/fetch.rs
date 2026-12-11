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
//! | `finding` | head on the floor ahead, then a sweep left, right and near, then a turn in place, again | an object seen twice; nothing after `find_timeout_ms` |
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
/// Where the stance centre is from the trunk origin with the robot standing, when the soles
/// are not known: the foot sites are 31 mm behind the trunk origin and the sole centres 7 mm
/// ahead of them.
const STANCE_DEFAULT: Stance = Stance {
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

fn wrap(a: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    let a = (a + std::f64::consts::PI).rem_euclid(two_pi);
    a - std::f64::consts::PI
}

fn rot([x, y]: [f64; 2], a: f64) -> [f64; 2] {
    let (s, c) = a.sin_cos();
    [x * c - y * s, x * s + y * c]
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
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
    fn goal(self, trunk: [f64; 2], heading: f64) -> [f64; 3] {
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

#[derive(Debug, Clone, Copy, PartialEq)]
enum Find {
    Ahead,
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
    Settling {
        since: Instant,
    },
    Looking {
        since: Instant,
        /// The estimate's look count when the look began.
        base: u32,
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
    /// The last look: the place, the uncertainty, and whether it was seen or remembered.
    target: Option<[f64; 2]>,
    sigma: Option<f64>,
    seen: Option<bool>,
    command: Option<[f64; 2]>,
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
    stepped_back: bool,
    /// The next search begins with a step back: the try before it grasped and missed.
    back_first: bool,
    /// A grasp has been at the object since it was last seen whole.
    disturbed: bool,
    /// Answers the loop owes: a footstep goal, a grasp.
    goal_asked: bool,
    grasp_asked: bool,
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
            stepped_back: false,
            back_first: false,
            disturbed: false,
            goal_asked: false,
            grasp_asked: false,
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
            ..Self::new(self.home_head)
        };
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
        if !i.walking
            && let Some(stance) = i.stance
        {
            self.stance = Stance::measured(stance, i.trunk, i.yaw);
        }
        let object = i.object.and_then(|o| Some((o, o.target_m?, o.odom_m?)));
        if let Some((_, _, odom)) = object {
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
            state: proto::FetchState::default(),
        };
        let aim = [self.params.aim_x_m, self.params.aim_y_m];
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
                if std::mem::take(&mut self.back_first) && self.this.walks < WALKS_MAX {
                    let back = self.params.retry_back_m;
                    self.detail = "stepping back for another try".to_owned();
                    let goal = proto::FootstepGoalParams {
                        x: -back,
                        y: 0.0,
                        yaw: 0.0,
                        foot: None,
                        odom: false,
                    };
                    let world = self.stance.goal(
                        [
                            i.trunk[0] - back * i.yaw.cos(),
                            i.trunk[1] - back * i.yaw.sin(),
                        ],
                        i.yaw,
                    );
                    self.send(Walk::Back, goal, world, i, &mut drive);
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
                    self.walk_to(odom, i, &mut drive);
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
                        Find::Ahead => Some(Find::Left),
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
                        None if turn.abs() > 1e-3 && self.this.walks < WALKS_MAX => {
                            self.detail = "turning to look elsewhere".to_owned();
                            let goal = proto::FootstepGoalParams {
                                x: 0.0,
                                y: 0.0,
                                yaw: turn,
                                foot: None,
                                odom: false,
                            };
                            let world = self.stance.goal(i.trunk, i.yaw + turn);
                            self.send(Walk::Turn, goal, world, i, &mut drive);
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
                        Find::Left => (0.30, 0.25, "looking left"),
                        Find::Right => (0.30, -0.25, "looking right"),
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
                    // Re-aim from a fresh sighting: the estimate gets better as it gets nearer.
                    if matches!(kind, Walk::Approach | Walk::Place)
                        && reaims < REAIM_MAX
                        && now.saturating_duration_since(reaimed) >= REAIM_EVERY
                        && let Some((o, _, odom)) = object
                        && fresh(o)
                    {
                        let to = place(odom, from, i.yaw, aim, self.stance);
                        let moved = dist([to.goal[0], to.goal[1]], [goal[0], goal[1]])
                            > self.params.reaim_m
                            || wrap(to.goal[2] - goal[2]).abs() > REAIM_YAW;
                        let within = dist(i.trunk, to.trunk) <= self.params.leg_m;
                        let resend = match kind {
                            Walk::Approach => within,
                            _ => moved,
                        };
                        if resend {
                            self.phase = Some(Phase::Walking {
                                kind: Walk::Place,
                                sent,
                                taken,
                                began,
                                goal: to.goal,
                                from,
                                reaimed: now,
                                reaims: reaims + 1,
                            });
                            self.goal = Some(to.goal);
                            self.goal_asked = true;
                            drive.goal = Some(world_goal(to.goal));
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

            Phase::Settling { since } => {
                self.detail.clear();
                if !i.walking
                    && now.saturating_duration_since(since)
                        >= Duration::from_millis(self.params.settle_ms)
                {
                    self.phase = Some(Phase::Looking {
                        since: now,
                        base: i.object.map_or(0, |o| o.looks),
                    });
                }
            }

            Phase::Looking { since, base } => {
                let waited = now.saturating_duration_since(since);
                let look = Duration::from_millis(self.params.look_ms);
                // The second half with the head down: under the beak is where it hides.
                if waited >= look / 2 {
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
                        self.phase = Some(Phase::Looking { since, base });
                        let sigma = o.sigma_m.unwrap_or(f64::INFINITY);
                        let sure = sigma <= self.params.sigma_max_m;
                        let seen = fresh(o)
                            && !o.clipped
                            && o.looks.saturating_sub(base) >= self.params.looks_min;
                        // A memory from before a grasp is of an object the beak has since
                        // been at: it is not where the robot goes blind.
                        let remembered = waited >= look
                            && !self.disturbed
                            && o.age_ms
                                .is_some_and(|ms| ms <= self.params.remembered_max_ms);
                        if sure && (seen || remembered) {
                            self.stepped_back = false;
                            self.disturbed &= !seen;
                            self.this.target = Some(target);
                            self.this.sigma = Some(sigma);
                            self.this.seen = Some(seen);
                            if accept.contains(target) {
                                self.ready(i, now);
                            } else if self.this.corrections < self.params.max_corrections {
                                self.this.corrections += 1;
                                self.detail = format!(
                                    "correction {} of {}",
                                    self.this.corrections, self.params.max_corrections
                                );
                                tracing::info!(
                                    x = target[0],
                                    y = target[1],
                                    correction = self.this.corrections,
                                    "fetch: outside the box at the last look; correcting"
                                );
                                self.walk_to(odom, i, &mut drive);
                            } else {
                                let why = format!(
                                    "the object is at ({:.3}, {:.3}), outside the box, after {} \
                                     corrections",
                                    target[0], target[1], self.this.corrections
                                );
                                return Some(self.fail(why, i));
                            }
                        } else if waited >= look {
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
                                let goal = proto::FootstepGoalParams {
                                    x: -STEP_BACK_M,
                                    y: 0.0,
                                    yaw: 0.0,
                                    foot: None,
                                    odom: false,
                                };
                                self.send(
                                    Walk::Back,
                                    goal,
                                    self.stance.goal(
                                        [
                                            i.trunk[0] - STEP_BACK_M * i.yaw.cos(),
                                            i.trunk[1] - STEP_BACK_M * i.yaw.sin(),
                                        ],
                                        i.yaw,
                                    ),
                                    i,
                                    &mut drive,
                                );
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
                            self.this.target = Some(target);
                            self.this.command = Some(target);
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
                                Some((self.params.skill.clone(), [target[0], target[1], 0.0]));
                            drive.object = Some(HeadMode::Off);
                        }
                        Some(_) => {
                            // It left the box while the head moved: look again.
                            self.phase = Some(Phase::Looking {
                                since: now,
                                base: i.object.map_or(0, |o| o.looks),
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
    fn walk_to(&mut self, odom: [f64; 2], i: &Inputs<'_>, drive: &mut Drive) {
        let aim = [self.params.aim_x_m, self.params.aim_y_m];
        if self.this.walks >= WALKS_MAX {
            self.stop = Some(format!("{WALKS_MAX} walks in one try"));
            return;
        }
        let to = place(odom, i.trunk, i.yaw, aim, self.stance);
        let far = dist(i.trunk, to.trunk);
        if far > self.params.leg_m {
            let goal = leg(i.trunk, to.trunk, self.params.leg_m, self.stance);
            self.send(Walk::Approach, world_goal(goal), goal, i, drive);
        } else if far < GOAL_MIN_M && wrap(to.heading - i.yaw).abs() < GOAL_MIN_YAW {
            // Already standing where it would be sent: look, do not walk.
            self.phase = Some(Phase::Settling { since: i.now });
        } else {
            self.send(Walk::Place, world_goal(to.goal), to.goal, i, drive);
        }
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
            Walk::Approach | Walk::Place | Walk::Back => {
                self.phase = Some(Phase::Settling { since: now });
            }
        }
    }

    /// Back to looking for it, within the same try.
    fn find_again(&mut self, now: Instant) {
        self.goal = None;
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
        self.detail.clear();
        let state = self.state(i, None, None);
        self.last_state = state.clone();
        Drive {
            stop_walk: walking,
            state,
            ..self.quiet()
        }
    }

    /// The try's line in the journal.
    fn log(&self, outcome: &str, why: &str, now: Instant) {
        let t = &self.this;
        let cm = |v: Option<f64>| v.map(|v| (v * 1000.0).round() / 10.0);
        let at = |p: Option<[f64; 2]>, k: usize| p.map(|p| (p[k] * 1000.0).round() / 1000.0);
        tracing::warn!(
            n = self.tries,
            of = self.params.max_tries,
            outcome,
            reason = why,
            start_cm = cm(t.start_m),
            walks = t.walks,
            steps = t.steps,
            corrections = t.corrections,
            target_x = at(t.target, 0),
            target_y = at(t.target, 1),
            sigma_cm = cm(t.sigma),
            seen = t.seen,
            cmd_x = at(t.command, 0),
            cmd_y = at(t.command, 1),
            truth_x = at(t.truth, 0),
            truth_y = at(t.truth, 1),
            mouth_deg = t.mouth_deg.map(|v| (v * 10.0).round() / 10.0),
            floor = t.floor,
            secs = (now
                .saturating_duration_since(self.try_started)
                .as_secs_f64()
                * 10.0)
                .round()
                / 10.0,
            "fetch: try"
        );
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
            elapsed_s: (i.now.saturating_duration_since(self.started).as_secs_f64() * 10.0).round()
                / 10.0,
        }
    }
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
        assert_eq!(cut.x, [0.07, 0.13]);
        assert!(near(cut.y[0], -0.04, 1e-12) && near(cut.y[1], 0.02, 1e-12));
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
        goals: Vec<proto::FootstepGoalParams>,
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
                goals: Vec::new(),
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
                ..Default::default()
            })
        }

        /// One tick of the loop: the fetch, then what the loop does with what it asked.
        fn step(&mut self, fetch: &mut Fetch) -> Option<Drive> {
            self.now += TICK;
            self.ticks += 1;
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
            };
            let drive = fetch.tick(&inputs)?;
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
            near(x, 0.10, 1e-6) && near(y, -0.01, 1e-6) && z == 0.0,
            "{x} {y}"
        );
        assert_eq!(end.command_m, Some([0.1, -0.01]));
        assert!(near(end.mouth_deg.unwrap(), 12.0, 0.05));
        // The robot faces it: the object is ahead, a centimetre to the right.
        let at = seen_from([0.4, 0.15], world.trunk, world.yaw);
        assert!(near(at[0], 0.10, 1e-6) && near(at[1], -0.01, 1e-6));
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
        // Seen once at the start and then only from close: nothing re-aims the legs.
        let mut fetch = started(&world);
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
        let mut fetch = started(&world);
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
            for phase in ["finding", "placing", "looking"] {
                let mut world = World::new(Some([0.5, 0.1]));
                let mut fetch = started(&world);
                world.until(&mut fetch, phase);
                take(&mut world, &mut fetch);
                let drive = world.step(&mut fetch).unwrap();
                assert_eq!(drive.state.phase, "aborted", "{why} while {phase}");
                assert_eq!(drive.state.reason.as_deref(), Some(why));
                assert!(!drive.state.running);
                assert_eq!(drive.stop_walk, phase == "placing", "{why} while {phase}");
                assert_eq!((drive.goal, drive.grasp.clone()), (None, None));
                assert_eq!(drive.object, None);
                assert!(!fetch.running());
                // And it stays ended: nothing more is asked.
                let after = world.step(&mut fetch).unwrap();
                assert_eq!((after.object, after.goal, after.grasp), (None, None, None));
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
            ..FetchParams::default()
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
        // Four looks of the sweep, and turns in place between sweeps, the same way each time.
        assert_eq!(heads.len(), 4);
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
        let mut fetch = started(&world);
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
        assert_eq!(state.aim_m, [0.10, -0.01]);
        assert_eq!(state.range_x_m, [0.05, 0.15]);
        assert_eq!(state.box_x_m, [0.07, 0.13]);
        let goal = state.goal.expect("the goal it walks to");
        let (trunk, heading) = STANCE_DEFAULT.trunk_of(goal);
        // The object is inside the box drawn for the goal, at the aim.
        let corners = state.box_odom.expect("the box");
        let xs = corners.map(|c| seen_from(c, trunk, heading)[0]);
        let ys = corners.map(|c| seen_from(c, trunk, heading)[1]);
        assert!(near(xs[0], 0.07, 1e-3) && near(xs[1], 0.13, 1e-3));
        assert!(near(ys[0], -0.04, 1e-3) && near(ys[2], 0.02, 1e-3));
        assert_eq!(state.object_odom, Some([0.5, 0.0]));
        let at = seen_from([0.5, 0.0], trunk, heading);
        assert!(near(at[0], 0.10, 1e-3) && near(at[1], -0.01, 1e-3));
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
}
