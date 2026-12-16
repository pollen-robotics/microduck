//! Docking: find the charging dock, back up onto it, sit down.
//!
//! `docs/robot/dock.md` is the manual — the dock, its tag, how to run it and what to do when it
//! does not work. This is how it goes, for whoever reads the code.
//!
//! The dock is a low deck with a ramp up its front and a pedestal at its back; two tags lie flat
//! on the deck between the two, a big one by the ramps and a small one behind it. A docked robot
//! sits on the pedestal facing out over them, so it has to arrive **backwards**. Hence the order:
//!
//! 1. *finding* — look round with the head, then turn on the spot, until a tag is seen;
//! 2. *approaching* — walk round to in front of the dock, facing it;
//! 3. *measuring* — stand still and look at the tags from close;
//! 4. *turning* — turn round just short of the ramps, and peek back between the legs;
//! 5. *backing* — up the ramps, just onto the deck;
//! 6. *checking* — look down at the tags between the feet, measure again, and *correct* where the
//!    feet are until sitting lands on the pedestal;
//! 7. *sitting* — and check the trunk ended up where it should. If not, stand up and go back to 6.
//!
//! **Backing is not done blind.** A foot that rides over a ramp's edge slips, and leg odometry
//! does not see it: in simulation the robot was up to 6 cm farther back than it believed, and went
//! over the pedestal. With the neck tipped back the camera sees between the robot's own legs, so
//! the small tag is looked at all the way, and nothing on the deck is walked farther than the
//! last look allows.
//!
//! Everything is planned in the **dock's frame** ([`proto::DockState`]): origin where a docked
//! trunk is, x the way it faces. The dock is kept as a pose in the odometry's world, so the robot
//! moving does not move it, and each measurement replaces it.
//!
//! **Two walks.** To places, the footstep walk: it is the one that can put feet somewhere. Up the
//! ramps, the ordinary walking gait, held on the dock's middle line by odometry — it lifts its
//! feet higher and does not mind where they land. When it gets nowhere, footsteps take over.
//!
//! Like the fetch, this only says what it wants ([`Drive`]); the loop in `main.rs` does it, and
//! answers ([`Dock::goal_outcome`]). Anything that takes the robot — a stick, a fall, another game
//! — ends it.

use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use robotd_params::DockParams;

use crate::dock_eye::{Setup, Sight};
use crate::fetch::{STANCE_DEFAULT, Stance, dist, rot, wrap};

/// How long the state stays published after a docking ends.
const LINGER: Duration = Duration::from_secs(10);
/// Where the head looks for the tag, in order: degrees to the left, and metres ahead.
const FIND_LOOKS: [(f64, f64); 8] = [
    (0.0, 0.35),
    (0.0, 0.7),
    (40.0, 0.6),
    (75.0, 0.5),
    (40.0, 0.3),
    (-40.0, 0.3),
    (-75.0, 0.5),
    (-40.0, 0.6),
];
/// How long each of those lasts: the head gets there and the detector has a few looks.
const FIND_LOOK: Duration = Duration::from_millis(1300);
/// Sightings before the dock is believed to be there.
const FIND_SIGHTS: usize = 2;
/// A footstep goal the loop has not answered within this was not taken.
const GOAL_ANSWER: Duration = Duration::from_secs(1);
/// A walk the loop took that never shows as walking was already there.
const WALK_STARTS: Duration = Duration::from_millis(1500);
/// The longest one walk may take: the walk's own limit is 30 s.
const WALK_MAX: Duration = Duration::from_secs(40);
/// Walks one try may take, corrections on the deck apart.
const WALKS_MAX: u32 = 16;
/// The longest footstep goal, metres: FootstepNet plans up to 1 m.
const LEG_M: f64 = 0.6;
/// Near enough to where the dock is measured from, metres and radians: it only has to see it.
const STAGE_M: f64 = 0.05;
const STAGE_YAW: f64 = 0.26;
/// Near enough to where the backing starts from. Across is what matters: the deck is only so wide,
/// and the robot does not see its edges.
const TURNED_Y_M: f64 = 0.012;
const TURNED_X_M: f64 = 0.03;
const TURNED_YAW: f64 = 0.10;
const TURNS_MAX: u32 = 4;
/// What the robot walks round, in the dock's frame: the dock, and the room its feet need.
const KEEP_X: [f64; 2] = [-0.17, 0.225];
const KEEP_Y: f64 = 0.18;
/// How far to the side of the dock it is passed, metres.
const PASS_Y: f64 = 0.28;
/// The walking gait, backing: it stops this much before where the feet should be, and coasts.
const BACK_EARLY_M: f64 = 0.015;
/// Holding the middle line while backing: m/s per metre off it, rad/s per radian, and the most.
const BACK_KY: f64 = 1.5;
const BACK_VY: f64 = 0.06;
const BACK_KYAW: f64 = 1.5;
const BACK_WZ: f64 = 0.5;
/// Less than this far back in this long is the walking gait getting nowhere.
const STALL: Duration = Duration::from_millis(1500);
const STALL_M: f64 = 0.012;
/// Backing on footsteps, this long without getting any nearer is a heel against the edge of a ramp.
/// Left alone it shuffles sideways until a foot hangs over the side of the deck.
const STUCK: Duration = Duration::from_secs(3);
/// Standing this much farther out than `land_m`, the feet are not both on the deck yet. Metres.
const UP_M: f64 = 0.02;
/// Farther to the side than this while backing, a foot is about to come down past the deck's edge:
/// stop, and line up again. Metres; for longer than a step, because the trunk sways nearly that far
/// to each side on every one; and only from where the ramps begin.
const BACK_OFF_M: f64 = 0.03;
const BACK_OFF_FOR: Duration = Duration::from_millis(700);
const RAMPS_M: f64 = 0.20;
/// With no tag to be seen once up, the robot creeps back this much, this many times, for one to
/// come out from under its feet.
const CREEP_M: f64 = 0.02;
const CREEPS_MAX: u32 = 3;
/// Having gone forwards to line up again with no tag seen since, where the robot is has become a
/// guess, and one it does not guess twice: this far past `stage_m` to be clear of the ramps
/// whatever it is, round, and measured again. Metres.
const CLEAR_M: f64 = 0.06;
/// How many times one try backs up, creeping included.
const BACKS_MAX: u32 = 8;
/// Nearer than this the robot has the deck under its feet, as far as anybody can say: the plane
/// the tags are on is the one it stands on. Metres.
const DECK_FROM_M: f64 = 0.155;
/// How long the robot stands before it backs up on footsteps, and after a foot was caught.
const BACK_HOLD: Duration = Duration::from_millis(800);
/// The neck's pitch when looking down at the tag from close, radians: far enough back that the
/// tag is in the middle of the picture with the head's own pitch short of its end.
const NECK_DOWN: f64 = -0.3;
/// The same for the small tag, from farther out than [`NEAR_FROM_M`]: it is behind the feet then,
/// and the picture has to reach back between the legs.
const NECK_BACK: f64 = -0.9;
const NEAR_FROM_M: f64 = 0.09;
/// The looks on the deck, in order, until one finds a tag: the tag the feet should leave in sight,
/// the other one, and either side of the first. Metres along the dock, and whether the other.
const DECK_LOOKS: [(f64, bool); 3] = [(0.0, false), (0.0, true), (-0.03, false)];
/// How long each is given with nothing seen.
const DECK_LOOK: Duration = Duration::from_millis(1200);
/// Sights that make a peek back count, and how long it lasts without.
const PEEK_SIGHTS: usize = 3;
const PEEK: Duration = Duration::from_millis(1500);
/// The dock measured on the deck this far from where it was believed to be is not a correction,
/// it is a wrong measurement. Metres.
const JUMP_M: f64 = 0.12;
/// A stance this many times the accepted error off is still sat down from once the corrections
/// have run out: the seat guides the last few millimetres.
const LAST_CALL: f64 = 1.8;
/// The looks from the seat: the big tag past the feet, then the small one between them. The neck's
/// pitch, and whether the small one.
const SEAT_LOOKS: [(f64, bool); 3] = [(0.0, false), (NECK_DOWN, true), (NECK_DOWN, false)];
const SEAT_SIGHTS: usize = 3;
const SEAT_LOOK: Duration = Duration::from_millis(1500);

/// What the loop knows this tick.
pub struct Inputs<'a> {
    pub now: Instant,
    /// The trunk in the odometry's world, and its heading.
    pub trunk: [f64; 2],
    pub yaw: f64,
    /// The stance centre's pose there. `None` before the odometry runs.
    pub stance: Option<[f64; 3]>,
    /// The dock, from a look that arrived since the last tick.
    pub sight: Option<Sight>,
    /// The detector's side, for the state.
    pub camera: &'a str,
    /// A walk on footsteps is running.
    pub walking: bool,
    /// The policy is driving a robot that is up.
    pub driving: bool,
    pub fallen: bool,
    /// A stick is pushed.
    pub stick: bool,
    /// Something else has the robot, by name.
    pub other: Option<&'static str>,
    /// The robot is in the seat or on its way there; and a move is in flight.
    pub sitting: bool,
    pub busy: bool,
}

/// A place on the deck for the head to look at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gaze {
    /// In the odometry's world.
    pub at: [f64; 2],
    /// The neck's pitch, radians; `None` leaves it where it is.
    pub neck: Option<f64>,
}

/// What the docking asks of the loop this tick.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Drive {
    pub gaze: Option<Gaze>,
    /// A footstep goal to start, answered with [`Dock::goal_outcome`].
    pub goal: Option<proto::FootstepGoalParams>,
    /// End the walk on footsteps now.
    pub stop_walk: bool,
    /// The twist for the walking policy this tick.
    pub twist: Option<[f64; 3]>,
    /// Sit down, or stand up: `sit_toggle`, once.
    pub sit_toggle: bool,
    pub state: proto::DockState,
}

/// What a footstep walk is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Leg {
    /// A turn on the spot, looking for the dock.
    Search,
    /// To where the dock is measured from, or round the dock towards it.
    Approach,
    Turn,
    Back,
    Correct,
    /// Forwards off the dock, to try again.
    Off,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Walk {
    leg: Leg,
    goal: [f64; 3],
    /// Stand this long first: the walking gait's twist fades out rather than stops, and a twist
    /// cancels a footstep goal; and feet that were blocked a moment ago are still moving.
    hold: Duration,
    since: Instant,
    sent: bool,
    taken: bool,
    began: bool,
}

#[derive(Debug, Clone, PartialEq)]
enum Phase {
    Finding {
        look: usize,
        look_since: Instant,
    },
    Walking(Walk),
    /// Standing in front of the dock, looking at it.
    Measuring {
        since: Instant,
    },
    /// Turned round in front of the ramps, looking back between the legs for the small tag.
    Peeking {
        since: Instant,
    },
    /// Backing up on the walking gait; how far along it was, and when, for telling a stall.
    Backing {
        mark: (Instant, f64),
    },
    /// Standing on the deck, looking down at the tag.
    Checking {
        since: Instant,
        look: usize,
    },
    Sitting {
        since: Instant,
        asked: bool,
    },
    /// In the seat, finding out where.
    Seated {
        since: Instant,
        look: usize,
    },
    /// Getting up to correct.
    Standing {
        since: Instant,
        asked: bool,
    },
    Ended {
        at: Instant,
    },
}

pub struct Dock {
    setup: Option<Setup>,
    phase: Option<Phase>,
    started: Instant,
    /// When the search that is running began: the time it has is all its looks and turns.
    searching: Instant,
    stop: Option<String>,
    /// The stance relative to the trunk, as last measured standing.
    standing: Stance,
    /// The dock in the odometry's world, and when it was last seen.
    dock: Option<[f64; 3]>,
    seen: Option<Instant>,
    fit_m: Option<f64>,
    /// The looks of the measurement being made.
    sights: Vec<[f64; 3]>,
    on_deck: bool,
    tries: u32,
    walks: u32,
    turns: u32,
    backs: u32,
    creeps: u32,
    /// Went forwards to line up again, with no tag seen since.
    lost: bool,
    /// Since when it has been too far to the side, backing.
    aside: Option<Instant>,
    /// The nearest it has got in this walk backwards, and when.
    nearest: Option<(Instant, f64)>,
    peeked: bool,
    corrections: u32,
    reason: Option<String>,
    detail: String,
    goal: Option<[f64; 3]>,
    seat: Option<[f64; 2]>,
    /// How it ended: one of the last three of [`proto::DOCK_PHASES`].
    ending: &'static str,
}

/// A world pose in the frame of `dock`.
fn within(dock: [f64; 3], pose: [f64; 3]) -> [f64; 3] {
    let [x, y] = rot([pose[0] - dock[0], pose[1] - dock[1]], -dock[2]);
    [x, y, wrap(pose[2] - dock[2])]
}

/// [`within`], backwards.
fn outward(dock: [f64; 3], rel: [f64; 3]) -> [f64; 3] {
    let [x, y] = rot([rel[0], rel[1]], dock[2]);
    [dock[0] + x, dock[1] + y, wrap(dock[2] + rel[2])]
}

/// The middle of several measurements, each number on its own: one bad look does not move it.
fn middle(sights: &[[f64; 3]]) -> Option<[f64; 3]> {
    let first = *sights.first()?;
    let median = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        let n = v.len();
        (v[(n - 1) / 2] + v[n / 2]) / 2.0
    };
    let of = |f: &dyn Fn(&[f64; 3]) -> f64| median(sights.iter().map(f).collect());
    Some([
        of(&|s| s[0]),
        of(&|s| s[1]),
        // Round the first one, so that headings either side of half a turn are neighbours.
        wrap(first[2] + of(&|s| wrap(s[2] - first[2]))),
    ])
}

fn in_keep_out([x, y]: [f64; 2]) -> bool {
    (KEEP_X[0]..KEEP_X[1]).contains(&x) && y.abs() < KEEP_Y
}

/// Whether the straight way from `a` to `b` crosses the dock.
fn crosses(a: [f64; 2], b: [f64; 2]) -> bool {
    let steps = (dist(a, b) / 0.01).ceil().max(1.0) as usize;
    (0..=steps).any(|i| {
        let k = i as f64 / steps as f64;
        in_keep_out([a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1])])
    })
}

/// The next footstep goal on the way to facing the dock from `stage` in front of it, for a stance
/// at `at` — all in the dock's frame.
fn route(at: [f64; 3], stage: f64) -> [f64; 3] {
    use std::f64::consts::{FRAC_PI_2, PI};
    let here = [at[0], at[1]];
    let target = [stage, 0.0];
    // Standing on the dock or against it: straight off it first, as little turned as can be.
    if in_keep_out(here) {
        return if at[0] > 0.0 && at[1].abs() < 0.09 {
            let heading = if at[2].abs() < FRAC_PI_2 { 0.0 } else { PI };
            [KEEP_X[1] + 0.03, 0.0, heading]
        } else {
            [at[0], PASS_Y.copysign(at[1]), at[2]]
        };
    }
    let corner = [stage, PASS_Y.copysign(at[1])];
    let next = if !crosses(here, target) {
        target
    } else if !crosses(here, corner) {
        corner
    } else {
        // Behind it: out to the side first.
        [at[0], PASS_Y.copysign(at[1])]
    };
    let away = dist(here, next);
    if next == target && away <= LEG_M {
        return [target[0], target[1], PI];
    }
    let heading = (next[1] - here[1]).atan2(next[0] - here[0]);
    let k = (LEG_M / away.max(1e-6)).min(1.0);
    [
        here[0] + k * (next[0] - here[0]),
        here[1] + k * (next[1] - here[1]),
        heading,
    ]
}

/// The twist that backs along the dock's middle line at `speed`, for a stance at `at` in its
/// frame: the robot faces along x, so its left is the dock's left.
fn back_twist(at: [f64; 3], speed: f64) -> [f64; 3] {
    [
        -speed,
        (-BACK_KY * at[1]).clamp(-BACK_VY, BACK_VY),
        (-BACK_KYAW * at[2]).clamp(-BACK_WZ, BACK_WZ),
    ]
}

/// What to do about where the feet are on the deck.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    Sit,
    Correct,
    /// Too far off, and no corrections left.
    GiveUp,
}

fn judge(at: [f64; 3], p: &DockParams, corrections: u32) -> Verdict {
    let off = ((at[0] - p.stand_m).abs() / p.accept_x_m)
        .max((at[1] - p.stand_left_m).abs() / p.accept_y_m)
        .max(at[2].abs().to_degrees() / p.accept_yaw_deg);
    if off <= 1.0 {
        Verdict::Sit
    } else if corrections < p.max_corrections {
        Verdict::Correct
    } else if off <= LAST_CALL {
        Verdict::Sit
    } else {
        Verdict::GiveUp
    }
}

impl Dock {
    pub fn new() -> Self {
        let now = Instant::now();
        Self {
            setup: None,
            phase: None,
            started: now,
            searching: now,
            stop: None,
            standing: STANCE_DEFAULT,
            dock: None,
            seen: None,
            fit_m: None,
            sights: Vec::new(),
            on_deck: false,
            tries: 0,
            walks: 0,
            turns: 0,
            backs: 0,
            creeps: 0,
            lost: false,
            aside: None,
            nearest: None,
            peeked: false,
            corrections: 0,
            reason: None,
            detail: String::new(),
            goal: None,
            seat: None,
            ending: "aborted",
        }
    }

    /// Something is published: a docking runs, or ended a moment ago.
    pub fn active(&self) -> bool {
        self.phase.is_some()
    }

    pub fn running(&self) -> bool {
        matches!(&self.phase, Some(phase) if !matches!(phase, Phase::Ended { .. }))
    }

    /// The setup of the docking that is running, and whether the robot stands on the dock: what
    /// [`crate::dock_eye::Eye::tick`] needs.
    pub fn looking(&self) -> Option<(&Setup, bool)> {
        self.setup
            .as_ref()
            .filter(|_| self.running())
            .map(|setup| (setup, self.on_deck))
    }

    /// Start one. One already running starts over.
    pub fn start(&mut self, setup: Setup, now: Instant) {
        tracing::warn!(tag = setup.dock.tag_id, "dock: started");
        *self = Self {
            setup: Some(setup),
            phase: Some(Phase::Finding {
                look: 0,
                look_since: now,
            }),
            started: now,
            searching: now,
            tries: 1,
            ..Self::new()
        };
    }

    /// End it at the next tick, for `why`. Nothing to do with none running.
    pub fn stop(&mut self, why: &str) {
        if self.running() {
            self.stop = Some(why.to_owned());
        }
    }

    /// What became of the footstep goal [`Drive::goal`] asked for.
    pub fn goal_outcome(&mut self, outcome: Result<(), String>) {
        if let Some(Phase::Walking(walk)) = self.phase.as_mut() {
            match outcome {
                Ok(()) => walk.taken = true,
                Err(why) => self.stop = Some(format!("the footstep goal was refused: {why}")),
            }
        }
    }

    fn end(&mut self, how: &'static str, why: Option<String>, now: Instant) {
        tracing::warn!(
            how,
            why = why.as_deref().unwrap_or(""),
            tries = self.tries,
            corrections = self.corrections,
            seat = ?self.seat,
            seconds = now.saturating_duration_since(self.started).as_secs_f64().round(),
            "dock: ended"
        );
        self.ending = how;
        // Docked, whatever an earlier try failed for is over.
        self.reason = why;
        self.detail.clear();
        self.phase = Some(Phase::Ended { at: now });
    }

    fn walk(&mut self, leg: Leg, goal: [f64; 3], now: Instant) {
        self.walks += 1;
        self.goal = Some(goal);
        self.phase = Some(Phase::Walking(Walk {
            leg,
            goal,
            hold: Duration::ZERO,
            since: now,
            sent: false,
            taken: false,
            began: false,
        }));
    }

    /// [`Self::walk`], after standing for `hold`.
    fn walk_after(&mut self, hold: Duration, leg: Leg, goal: [f64; 3], now: Instant) {
        self.walk(leg, goal, now);
        if let Some(Phase::Walking(walk)) = self.phase.as_mut() {
            walk.hold = hold;
        }
    }

    fn find(&mut self, now: Instant) {
        self.sights.clear();
        self.phase = Some(Phase::Finding {
            look: 0,
            look_since: now,
        });
    }

    /// What to look at for a stance `along` the dock from it: the tag that is in sight from there,
    /// or the `other`, and `off` metres past it.
    fn gaze(&self, along: f64, off: f64, other: bool, p: &DockParams) -> Option<Gaze> {
        let dock = self.dock?;
        let near = p.near_tag_size_m > 0.0 && ((along > NEAR_FROM_M) != other);
        let (ahead, neck) = if near {
            let neck = if along > NEAR_FROM_M {
                NECK_BACK
            } else {
                NECK_DOWN
            };
            (p.near_tag_ahead_m, neck)
        } else {
            (p.tag_ahead_m, NECK_DOWN)
        };
        let at = outward(dock, [ahead + off, 0.0, 0.0]);
        Some(Gaze {
            at: [at[0], at[1]],
            neck: Some(neck),
        })
    }

    /// Backing, with the dock seen from wherever the feet are: believe it, when it is near where
    /// it was.
    fn seen_backing(&mut self, sight: Option<Sight>, here: [f64; 3], now: Instant) {
        if let (Some(sight), Some(dock)) = (sight, self.dock)
            && dist([sight.dock[0], sight.dock[1]], [dock[0], dock[1]]) < JUMP_M
        {
            self.dock = Some(sight.dock);
        }
        self.on_deck = self
            .dock
            .is_some_and(|dock| within(dock, here)[0] < DECK_FROM_M);
        let along = self.dock.map(|dock| within(dock, here)[0]);
        if let Some(along) = along
            && self.nearest.is_none_or(|(_, best)| along < best - STALL_M)
        {
            self.nearest = Some((now, along));
        }
        let aside = self.dock.is_some_and(|dock| {
            let at = within(dock, here);
            at[0] < RAMPS_M && at[1].abs() > BACK_OFF_M
        });
        self.aside = aside.then(|| self.aside.unwrap_or(now));
    }

    /// Not getting up, on footsteps.
    fn stuck(&self, now: Instant, p: &DockParams) -> bool {
        self.nearest.is_some_and(|(at, along)| {
            along > p.land_m + UP_M && now.saturating_duration_since(at) >= STUCK
        })
    }

    /// Too far to the side for too long.
    fn crooked(&self, now: Instant) -> bool {
        self.aside
            .is_some_and(|since| now.saturating_duration_since(since) >= BACK_OFF_FOR)
    }

    fn check(&mut self, now: Instant) {
        self.sights.clear();
        self.on_deck = true;
        self.phase = Some(Phase::Checking {
            since: now,
            look: 0,
        });
    }

    /// This try is over: another, or the end.
    fn again(&mut self, why: &str, p: &DockParams, now: Instant) {
        tracing::warn!(try_ = self.tries, why, "dock: this try failed");
        if self.tries >= p.max_tries {
            self.end("failed", Some(why.to_owned()), now);
            return;
        }
        self.reason = Some(why.to_owned());
        self.tries += 1;
        (self.walks, self.turns, self.backs) = (0, 0, 0);
        (self.creeps, self.corrections) = (0, 0);
        self.searching = now;
        match self.dock.filter(|_| self.on_deck) {
            Some(dock) => {
                let goal = outward(dock, [p.stage_m, 0.0, 0.0]);
                self.walk_after(BACK_HOLD, Leg::Off, goal, now);
            }
            None => self.find(now),
        }
        self.on_deck = false;
    }

    /// The next walk towards facing the dock, or the measurement once there.
    fn approach(&mut self, here: [f64; 3], p: &DockParams, now: Instant) {
        let Some(dock) = self.dock else {
            self.find(now);
            return;
        };
        let at = within(dock, here);
        let facing = wrap(at[2] - std::f64::consts::PI).abs();
        if dist([at[0], at[1]], [p.stage_m, 0.0]) < STAGE_M && facing < STAGE_YAW {
            self.sights.clear();
            self.phase = Some(Phase::Measuring { since: now });
        } else if self.walks >= WALKS_MAX {
            self.again("could not get to the front of the dock", p, now);
        } else {
            self.walk(Leg::Approach, outward(dock, route(at, p.stage_m)), now);
        }
    }

    /// Turned round in front of the ramps, or not yet.
    fn turn(&mut self, here: [f64; 3], p: &DockParams, now: Instant) {
        let Some(dock) = self.dock else {
            self.find(now);
            return;
        };
        let at = within(dock, here);
        let there = (at[0] - p.turn_m).abs() < TURNED_X_M
            && at[1].abs() < TURNED_Y_M
            && at[2].abs() < TURNED_YAW;
        if there && !self.peeked && p.near_tag_size_m > 0.0 {
            self.peeked = true;
            self.sights.clear();
            self.phase = Some(Phase::Peeking { since: now });
        } else if there && self.lost {
            tracing::info!("dock: no tag since the last try at the ramps, measuring again");
            self.lost = false;
            (self.walks, self.turns) = (0, 0);
            let goal = outward(dock, [p.stage_m + CLEAR_M, 0.0, 0.0]);
            self.walk(Leg::Off, goal, now);
        } else if there {
            self.back(here, p, now);
        } else if self.turns >= TURNS_MAX {
            self.again("could not line up with the ramps", p, now);
        } else {
            self.turns += 1;
            self.peeked = false;
            self.walk(Leg::Turn, outward(dock, [p.turn_m, 0.0, 0.0]), now);
        }
    }

    fn back(&mut self, here: [f64; 3], p: &DockParams, now: Instant) {
        let Some(dock) = self.dock else {
            self.find(now);
            return;
        };
        if p.back_speed > 0.0 && self.backs == 0 {
            self.backs += 1;
            self.phase = Some(Phase::Backing {
                mark: (now, within(dock, here)[0]),
            });
        } else {
            self.back_on_footsteps(dock, p.land_m, now);
        }
    }

    /// Not up, or going up crooked: a heel against the edge of a ramp has no swing to get over it,
    /// and shuffles sideways. Forwards to where the backing starts, and again from there.
    fn line_up_again(&mut self, dock: [f64; 3], p: &DockParams, now: Instant) {
        if self.backs >= BACKS_MAX {
            self.again("could not back up onto the dock", p, now);
            return;
        }
        self.turns = 1;
        self.on_deck = false;
        self.peeked = false;
        self.aside = None;
        self.lost = true;
        let goal = outward(dock, [p.turn_m, 0.0, 0.0]);
        self.walk_after(BACK_HOLD, Leg::Turn, goal, now);
    }

    /// Stopped while backing, `at` in the dock's frame: up, to be measured and corrected there, or
    /// not.
    fn backed(&mut self, at: [f64; 3], p: &DockParams, now: Instant) {
        match self.dock {
            Some(dock)
                if at[0] > p.land_m + UP_M && (self.stuck(now, p) || at[1].abs() > BACK_OFF_M) =>
            {
                tracing::info!(at = ?at, "dock: not getting up, or crooked");
                self.line_up_again(dock, p, now);
            }
            _ => self.check(now),
        }
    }

    /// Back to `to` metres from the docked trunk, placing the feet.
    fn back_on_footsteps(&mut self, dock: [f64; 3], to: f64, now: Instant) {
        (self.aside, self.nearest) = (None, None);
        self.backs += 1;
        let goal = outward(dock, [to, 0.0, 0.0]);
        self.walk_after(BACK_HOLD, Leg::Back, goal, now);
    }

    /// One tick. `None` with no docking running and none just ended.
    pub fn tick(&mut self, i: &Inputs<'_>) -> Option<Drive> {
        let now = i.now;
        let phase = self.phase.clone()?;
        let setup = self.setup.clone()?;
        let p = &setup.dock;
        if let Phase::Ended { at } = phase {
            if now.saturating_duration_since(at) >= LINGER {
                self.phase = None;
                return None;
            }
            return Some(self.drive(i, Drive::default()));
        }
        if !i.walking
            && !matches!(phase, Phase::Backing { .. })
            && let Some(stance) = i.stance
        {
            self.standing = Stance::measured(stance, i.trunk, i.yaw);
        }
        // Standing, where the feet are; stepping, where they would be under this trunk: the
        // middle of two feet of which one is in the air swings half a step either way.
        let here = self.standing.goal(i.trunk, i.yaw);

        let seated = matches!(
            phase,
            Phase::Sitting { .. } | Phase::Seated { .. } | Phase::Standing { .. }
        );
        let over = if let Some(why) = self.stop.take() {
            Some(why)
        } else if i.fallen {
            Some("the robot fell".to_owned())
        } else if !i.driving {
            Some("the policy stopped driving".to_owned())
        } else if i.stick {
            Some("a stick took over".to_owned())
        } else if let Some(other) = i.other {
            Some(format!("{other} took over"))
        } else if i.sitting && !seated {
            Some("the robot was sat down".to_owned())
        } else if now.saturating_duration_since(self.started) >= Duration::from_millis(p.timeout_ms)
        {
            Some(format!("not docked after {} s", p.timeout_ms / 1000))
        } else {
            None
        };
        if let Some(why) = over {
            let out = Drive {
                stop_walk: matches!(phase, Phase::Walking(walk) if walk.sent),
                ..Default::default()
            };
            self.end("aborted", Some(why), now);
            return Some(self.drive(i, out));
        }

        if let Some(sight) = i.sight {
            self.seen = Some(now);
            self.fit_m = Some(sight.fit_m);
            self.lost = false;
        }
        let waited = |since: Instant| now.saturating_duration_since(since);
        let settle = Duration::from_millis(p.settle_ms);
        let look_for = Duration::from_millis(p.look_ms);
        let mut out = Drive::default();
        // Where the tag is believed to be, for the head.
        let tag = |dock: [f64; 3]| {
            let at = outward(dock, [p.tag_ahead_m, 0.0, 0.0]);
            [at[0], at[1]]
        };

        let was = phase.clone();
        match phase {
            Phase::Finding { look, look_since } => {
                self.sights.extend(i.sight.map(|s| s.dock));
                if self.sights.len() >= FIND_SIGHTS {
                    self.dock = self.sights.last().copied();
                    tracing::info!(dock = ?self.dock, "dock: found it");
                    self.approach(here, p, now);
                } else if waited(self.searching) >= Duration::from_millis(p.find_timeout_ms) {
                    self.end(
                        "failed",
                        Some(format!(
                            "no tag {} in sight — camera: {}",
                            p.tag_id, i.camera
                        )),
                        now,
                    );
                } else if waited(look_since) < FIND_LOOK {
                    let (left, ahead) = FIND_LOOKS[look];
                    let way = i.yaw + left.to_radians();
                    out.gaze = Some(Gaze {
                        at: [
                            i.trunk[0] + ahead * way.cos(),
                            i.trunk[1] + ahead * way.sin(),
                        ],
                        neck: None,
                    });
                    self.detail = format!("looking {}", side(left));
                } else if look + 1 < FIND_LOOKS.len() {
                    self.phase = Some(Phase::Finding {
                        look: look + 1,
                        look_since: now,
                    });
                } else if p.turn_deg != 0.0 {
                    let turn = p.turn_deg.to_radians();
                    self.walk(Leg::Search, [here[0], here[1], wrap(here[2] + turn)], now);
                } else {
                    self.find(now);
                }
            }

            Phase::Walking(mut walk) => {
                // On the way there the tag may well be in view, and a nearer look is a better one.
                if walk.leg == Leg::Approach
                    && let Some(sight) = i.sight
                {
                    self.dock = Some(sight.dock);
                }
                let at = self.dock.map_or([0.0; 3], |dock| within(dock, here));
                let along = at[0];
                match walk.leg {
                    Leg::Approach => {
                        out.gaze = self.dock.map(|dock| Gaze {
                            at: tag(dock),
                            neck: None,
                        });
                    }
                    Leg::Back => {
                        self.seen_backing(i.sight, here, now);
                        out.gaze = self.gaze(along, 0.0, false, p);
                    }
                    Leg::Correct => out.gaze = self.gaze(along, 0.0, false, p),
                    Leg::Search | Leg::Turn | Leg::Off => {}
                }
                self.detail = match walk.leg {
                    Leg::Search => "turning to look elsewhere",
                    Leg::Approach => "walking to the front of it",
                    Leg::Turn => "turning round",
                    Leg::Back => "on footsteps",
                    Leg::Correct => "moving the feet",
                    Leg::Off => "stepping off to try again",
                }
                .to_owned();
                if !walk.sent && waited(walk.since) < walk.hold {
                    return Some(self.drive(i, out));
                }
                if !walk.sent {
                    walk.sent = true;
                    walk.since = now;
                    out.goal = Some(proto::FootstepGoalParams {
                        x: walk.goal[0],
                        y: walk.goal[1],
                        yaw: walk.goal[2],
                        foot: None,
                        odom: true,
                    });
                    self.phase = Some(Phase::Walking(walk));
                    return Some(self.drive(i, out));
                }
                walk.began |= i.walking;
                self.phase = Some(Phase::Walking(walk));
                let done = if !walk.taken {
                    if waited(walk.since) >= GOAL_ANSWER {
                        self.stop = Some("the footstep goal was not taken".to_owned());
                    }
                    false
                } else if waited(walk.since) >= WALK_MAX
                    // Slipped farther back than it was sent, or off to the side: the pedestal is
                    // next, or the edge of the deck.
                    || (walk.leg == Leg::Back
                        && walk.began
                        && (along < p.stand_m || self.crooked(now) || self.stuck(now, p)))
                {
                    out.stop_walk = true;
                    true
                } else {
                    !i.walking && (walk.began || waited(walk.since) >= WALK_STARTS)
                };
                if done {
                    match walk.leg {
                        Leg::Search => self.find(now),
                        Leg::Approach | Leg::Off => self.approach(here, p, now),
                        Leg::Turn => self.turn(here, p, now),
                        Leg::Back => self.backed(at, p, now),
                        Leg::Correct => self.check(now),
                    }
                }
            }

            Phase::Measuring { since } => {
                self.detail = "standing still".to_owned();
                out.gaze = self.dock.map(|dock| Gaze {
                    at: tag(dock),
                    neck: None,
                });
                if waited(since) >= settle {
                    self.sights.extend(i.sight.map(|s| s.dock));
                    self.detail = format!("look {} of {}", self.sights.len(), p.looks_min);
                    if self.sights.len() >= p.looks_min as usize {
                        self.dock = middle(&self.sights);
                        tracing::info!(dock = ?self.dock, "dock: measured from in front");
                        self.turn(here, p, now);
                    } else if waited(since) >= settle + look_for {
                        self.again(
                            "the tag could not be read from in front of the dock",
                            p,
                            now,
                        );
                    }
                }
            }

            Phase::Peeking { since } => {
                self.detail = "looking back between the legs".to_owned();
                out.gaze = self.gaze(p.turn_m, 0.0, false, p);
                if waited(since) >= settle {
                    self.sights.extend(i.sight.map(|s| s.dock));
                }
                let enough = self.sights.len() >= PEEK_SIGHTS;
                if enough || waited(since) >= settle + PEEK {
                    if enough
                        && let (Some(seen), Some(dock)) = (middle(&self.sights), self.dock)
                        && dist([seen[0], seen[1]], [dock[0], dock[1]]) < JUMP_M
                    {
                        self.dock = Some(seen);
                        tracing::info!(dock = ?seen, "dock: measured again, looking back");
                    }
                    self.turn(here, p, now);
                }
            }

            Phase::Backing { mark } => {
                self.detail = "up the ramps".to_owned();
                self.seen_backing(i.sight, here, now);
                let dock = self.dock?;
                let at = within(dock, here);
                out.gaze = self.gaze(at[0], 0.0, false, p);
                if at[0] <= p.land_m + BACK_EARLY_M {
                    self.check(now);
                } else if self.crooked(now) {
                    self.backed(at, p, now);
                } else if mark.1 - at[0] >= STALL_M {
                    self.phase = Some(Phase::Backing { mark: (now, at[0]) });
                    out.twist = Some(back_twist(at, p.back_speed));
                } else if waited(mark.0) >= STALL {
                    tracing::warn!(at = ?at, "dock: the walking gait is not backing up, on to footsteps");
                    self.back_on_footsteps(dock, p.land_m, now);
                } else {
                    out.twist = Some(back_twist(at, p.back_speed));
                }
            }

            Phase::Checking { since, look } => {
                let dock = self.dock?;
                let along = within(dock, here)[0];
                let (off, other) = DECK_LOOKS[look];
                out.gaze = self.gaze(along, off, other, p);
                self.detail = "looking down at the tags".to_owned();
                if waited(since) >= settle {
                    self.sights.extend(i.sight.map(|s| s.dock));
                }
                if self.sights.len() >= p.looks_min as usize {
                    let measured = middle(&self.sights)?;
                    if dist([measured[0], measured[1]], [dock[0], dock[1]]) > JUMP_M {
                        self.again(
                            "the dock is not where it was measured from in front",
                            p,
                            now,
                        );
                        return Some(self.drive(i, out));
                    }
                    self.dock = Some(measured);
                    let at = within(measured, here);
                    if at[0] > p.land_m + UP_M {
                        tracing::info!(at = ?at, "dock: still on the ramps");
                        self.line_up_again(measured, p, now);
                        return Some(self.drive(i, out));
                    }
                    let verdict = judge(at, p, self.corrections);
                    tracing::info!(
                        x_mm = (at[0] - p.stand_m) * 1e3,
                        y_mm = (at[1] - p.stand_left_m) * 1e3,
                        yaw_deg = at[2].to_degrees(),
                        ?verdict,
                        "dock: off by, standing on the deck"
                    );
                    match verdict {
                        Verdict::Sit => {
                            self.phase = Some(Phase::Sitting {
                                since: now,
                                asked: false,
                            });
                        }
                        Verdict::Correct => {
                            self.corrections += 1;
                            let goal = outward(measured, [p.stand_m, p.stand_left_m, 0.0]);
                            self.walk(Leg::Correct, goal, now);
                        }
                        Verdict::GiveUp => {
                            self.again("could not get its feet in the right place", p, now);
                        }
                    }
                } else if waited(since) >= settle + look_for
                    || (self.sights.is_empty() && waited(since) >= settle + DECK_LOOK)
                {
                    if look + 1 < DECK_LOOKS.len() {
                        self.phase = Some(Phase::Checking {
                            since: now,
                            look: look + 1,
                        });
                    } else {
                        self.unseen(dock, along, p, now);
                    }
                }
            }

            Phase::Sitting { since, asked } => {
                self.detail.clear();
                if !asked {
                    out.sit_toggle = true;
                    self.phase = Some(Phase::Sitting {
                        since: now,
                        asked: true,
                    });
                } else if waited(since) >= Duration::from_millis(p.sit_ms) {
                    if i.sitting {
                        self.sights.clear();
                        self.phase = Some(Phase::Seated {
                            since: now,
                            look: 0,
                        });
                    } else {
                        self.again("the robot would not sit down", p, now);
                    }
                }
            }

            Phase::Seated { since, look } => {
                self.detail = "checking the seat".to_owned();
                let dock = self.dock?;
                let (neck, near) = SEAT_LOOKS[look];
                let ahead = if near {
                    p.near_tag_ahead_m
                } else {
                    p.tag_ahead_m
                };
                let at = outward(dock, [ahead, 0.0, 0.0]);
                out.gaze = Some(Gaze {
                    at: [at[0], at[1]],
                    neck: Some(neck),
                });
                if waited(since) >= settle {
                    self.sights.extend(i.sight.map(|s| s.dock));
                }
                // Only a tag says the robot is in the seat. It can slide off to the side as it
                // sits, on feet the odometry believes are still; and from there it sees neither.
                let seen = middle(&self.sights)
                    .filter(|_| self.sights.len() >= SEAT_SIGHTS)
                    .filter(|d| dist([d[0], d[1]], [dock[0], dock[1]]) < JUMP_M);
                let missed = if let Some(dock) = seen {
                    self.dock = Some(dock);
                    let [x, y, yaw] = within(dock, [i.trunk[0], i.trunk[1], i.yaw]);
                    self.seat = Some([x, y]);
                    tracing::info!(
                        x_mm = x * 1e3,
                        y_mm = y * 1e3,
                        yaw_deg = yaw.to_degrees(),
                        "dock: sitting at"
                    );
                    if x.abs() <= p.seat_x_m && y.abs() <= p.seat_y_m {
                        self.end("docked", None, now);
                        None
                    } else {
                        Some(format!(
                            "sat {:.0} mm along and {:.0} mm across from the middle",
                            x * 1e3,
                            y * 1e3
                        ))
                    }
                } else if waited(since) < settle + SEAT_LOOK {
                    None
                } else if look + 1 < SEAT_LOOKS.len() {
                    self.sights.clear();
                    self.phase = Some(Phase::Seated {
                        since: now,
                        look: look + 1,
                    });
                    None
                } else {
                    Some("no tag in sight from the seat: it slid off, or sat crooked".to_owned())
                };
                if let Some(why) = missed {
                    tracing::info!(why, "dock: not in the seat");
                    self.reason = Some(why);
                    self.phase = Some(Phase::Standing {
                        since: now,
                        asked: false,
                    });
                }
            }

            Phase::Standing { since, asked } => {
                self.detail = "standing up to correct".to_owned();
                if !asked {
                    out.sit_toggle = true;
                    self.phase = Some(Phase::Standing {
                        since: now,
                        asked: true,
                    });
                } else if !i.sitting && !i.busy {
                    if self.corrections >= p.max_corrections {
                        self.again("could not sit in the middle", p, now);
                    } else {
                        // Standing up can leave the feet where they were: what counts as one
                        // correction is the sitting down that did not work.
                        self.corrections += 1;
                        self.check(now);
                    }
                } else if waited(since) >= Duration::from_millis(2 * p.sit_ms) {
                    self.end(
                        "failed",
                        Some("the robot would not stand up again".to_owned()),
                        now,
                    );
                }
            }

            Phase::Ended { .. } => {}
        }
        // What was said was about the phase this tick began in.
        if let Some(now_in) = self.phase.as_ref()
            && std::mem::discriminant(now_in) != std::mem::discriminant(&was)
        {
            self.detail.clear();
        }
        Some(self.drive(i, out))
    }

    /// Where the deck should be underfoot, and no tag in sight: once, a little farther back, for
    /// one to come out from under the feet. When that does not help the robot is not where it
    /// believes — a foot caught on the edge of a ramp, as like as not — and nothing more is done
    /// blind: forwards, and up again.
    fn unseen(&mut self, dock: [f64; 3], along: f64, p: &DockParams, now: Instant) {
        if self.creeps < CREEPS_MAX && along <= p.land_m + UP_M {
            self.creeps += 1;
            self.back_on_footsteps(dock, (along - CREEP_M).max(p.stand_m), now);
        } else {
            tracing::info!(along, "dock: no tag to be seen from here");
            self.reason = Some("no tag could be read from on the deck".to_owned());
            self.line_up_again(dock, p, now);
        }
    }

    /// `out`, with the state as it is after this tick.
    fn drive(&self, i: &Inputs<'_>, mut out: Drive) -> Drive {
        let p = self.setup.as_ref().map(|s| &s.dock);
        let phase = match self.phase.as_ref() {
            None | Some(Phase::Ended { .. }) => self.ending,
            Some(Phase::Finding { .. }) => "finding",
            Some(Phase::Measuring { .. }) => "measuring",
            Some(Phase::Peeking { .. }) => "turning",
            Some(Phase::Backing { .. }) => "backing",
            Some(Phase::Checking { .. }) => "checking",
            Some(Phase::Standing { .. }) => "correcting",
            Some(Phase::Sitting { .. } | Phase::Seated { .. }) => "sitting",
            Some(Phase::Walking(walk)) => match walk.leg {
                Leg::Search => "finding",
                Leg::Approach | Leg::Off => "approaching",
                Leg::Turn => "turning",
                Leg::Back => "backing",
                Leg::Correct => "correcting",
            },
        };
        let round = |v: f64, to: f64| (v * to).round() / to;
        let stance = self
            .dock
            .map(|dock| within(dock, self.standing.goal(i.trunk, i.yaw)));
        out.state = proto::DockState {
            phase: phase.to_owned(),
            running: self.running(),
            detail: self.detail.clone(),
            tries: self.tries,
            max_tries: p.map_or(0, |p| p.max_tries),
            reason: self.reason.clone(),
            camera: i.camera.to_owned(),
            dock_odom: self.dock.map(|d| d.map(|v| round(v, 1e4))),
            tag_age_ms: self
                .seen
                .map(|at| i.now.saturating_duration_since(at).as_millis() as u64),
            tag_fit_m: self.fit_m.map(|v| round(v, 1e5)),
            stance_m: stance.map(|s| [round(s[0], 1e4), round(s[1], 1e4)]),
            stance_yaw_deg: stance.map(|s| round(s[2].to_degrees(), 10.0)),
            seat_m: self.seat.map(|s| s.map(|v| round(v, 1e4))),
            goal: self.goal.filter(|_| self.running()),
            gait: if out.twist.is_some() {
                "velstand".to_owned()
            } else if i.walking {
                "footsteps".to_owned()
            } else {
                String::new()
            },
            corrections: self.corrections,
        };
        out
    }
}

fn side(left_deg: f64) -> &'static str {
    if left_deg > 0.0 {
        "to the left"
    } else if left_deg < 0.0 {
        "to the right"
    } else {
        "ahead"
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use std::path::PathBuf;

    const TICK: Duration = Duration::from_millis(20);

    fn setup(edit: impl FnOnce(&mut DockParams)) -> Setup {
        let mut dock = DockParams::default();
        edit(&mut dock);
        Setup {
            dock,
            socket: PathBuf::new(),
            camera_deg: [0.0; 2],
            latency: Duration::ZERO,
        }
    }

    /// A robot that does what it is told, a little wrong, and a dock it sees only when it could.
    struct World {
        now: Instant,
        dock: Dock,
        /// Where the dock really is, and the stance.
        truth: [f64; 3],
        at: [f64; 3],
        goal: Option<([f64; 3], u32)>,
        sitting: bool,
        fallen: bool,
        stick: bool,
        /// How far each footstep walk lands from its goal, dock frame, used up in order.
        misses: Vec<[f64; 3]>,
        /// The walking gait moves.
        gait: bool,
        no_small_tag: bool,
        /// Where sitting puts the trunk, from the feet.
        seat_off: Vec<[f64; 2]>,
        seat: Option<[f64; 2]>,
        phases: Vec<String>,
    }

    impl World {
        fn new(at: [f64; 3], setup: Setup) -> Self {
            let now = Instant::now();
            let mut dock = Dock::new();
            dock.start(setup, now);
            let truth = [0.8, 0.3, 2.0];
            Self {
                now,
                dock,
                truth,
                at: outward(truth, at),
                goal: None,
                sitting: false,
                fallen: false,
                stick: false,
                misses: Vec::new(),
                gait: true,
                no_small_tag: false,
                seat_off: Vec::new(),
                seat: None,
                phases: Vec::new(),
            }
        }

        /// The big tag, 12 cm ahead of the dock: within 80 cm and in front of the robot. Or the
        /// small one, between its legs.
        fn sees(&self) -> bool {
            let tag = outward(self.truth, [0.12, 0.0, 0.0]);
            let d = [tag[0] - self.at[0], tag[1] - self.at[1]];
            let ahead = rot(d, -self.at[2]);
            let at = within(self.truth, self.at);
            let between = (0.06..0.2).contains(&at[0]) && at[1].abs() < 0.015 && at[2].abs() < 0.2;
            let in_front =
                ahead[0] > 0.03 && dist(d, [0.0; 2]) < 0.8 && ahead[1].atan2(ahead[0]).abs() < 1.9;
            in_front || (between && !self.no_small_tag)
        }

        fn tick(&mut self) -> Option<Drive> {
            self.now += TICK;
            if let Some((goal, left)) = self.goal.as_mut() {
                *left -= 1;
                if *left == 0 {
                    let miss = if self.misses.is_empty() {
                        [0.0; 3]
                    } else {
                        self.misses.remove(0)
                    };
                    self.at = outward(*goal, miss);
                    self.goal = None;
                }
            }
            let stance = STANCE_DEFAULT;
            let standing = {
                // The trunk over those feet: Stance::goal backwards.
                let heading = wrap(self.at[2] - stance.yaw);
                let off = rot(stance.offset, heading);
                [self.at[0] - off[0], self.at[1] - off[1]]
            };
            let sight = self.sees().then_some(Sight {
                dock: self.truth,
                fit_m: 0.001,
            });
            let drive = self.dock.tick(&Inputs {
                now: self.now,
                trunk: self.seat.unwrap_or(standing),
                yaw: self.at[2],
                stance: Some(self.at),
                sight,
                camera: "looking",
                walking: self.goal.is_some(),
                driving: true,
                fallen: self.fallen,
                stick: self.stick,
                other: None,
                sitting: self.sitting,
                busy: false,
            })?;
            if let Some(goal) = drive.goal.as_ref() {
                self.goal = Some(([goal.x, goal.y, goal.yaw], 50));
                self.dock.goal_outcome(Ok(()));
            }
            if drive.stop_walk {
                self.goal = None;
            }
            if let Some([vx, vy, wz]) = drive.twist.filter(|_| self.gait) {
                let dt = TICK.as_secs_f64();
                self.at = outward(self.at, [vx * dt, vy * dt, wz * dt]);
            }
            if drive.sit_toggle {
                self.sitting = !self.sitting;
                self.seat = self.sitting.then(|| {
                    let off = if self.seat_off.is_empty() {
                        [0.0; 2]
                    } else {
                        self.seat_off.remove(0)
                    };
                    let p = DockParams::default();
                    let at = outward(self.at, [off[0] - p.stand_m, off[1], 0.0]);
                    [at[0], at[1]]
                });
            }
            if self.phases.last() != Some(&drive.state.phase) {
                self.phases.push(drive.state.phase.clone());
            }
            Some(drive)
        }

        fn run(&mut self) -> proto::DockState {
            for _ in 0..20_000 {
                let drive = self.tick().expect("running");
                if !drive.state.running {
                    return drive.state;
                }
            }
            panic!("never ended: {:?}", self.phases);
        }
    }

    #[test]
    fn it_docks_from_in_front() {
        let mut world = World::new([0.7, 0.1, PI], setup(|_| {}));
        let end = world.run();
        assert_eq!(end.phase, "docked", "{end:?}");
        assert_eq!(
            world.phases,
            [
                "finding",
                "approaching",
                "measuring",
                "turning",
                "backing",
                "checking",
                "correcting",
                "checking",
                "sitting",
                "docked"
            ]
        );
        assert!(world.sitting);
        // And it lets go of the state a while after.
        for _ in 0..600 {
            world.tick();
        }
        assert!(!world.dock.active());
    }

    #[test]
    fn it_walks_round_a_dock_seen_from_behind_and_never_across_it() {
        for at in [[-0.4, 0.05, 0.0], [-0.1, 0.5, -1.6], [0.1, -0.4, 1.5]] {
            let mut world = World::new(at, setup(|_| {}));
            loop {
                let before = within(world.truth, world.at);
                let drive = world.tick().unwrap();
                if drive.state.phase == "approaching"
                    && let Some(goal) = drive.goal.as_ref()
                {
                    let to = within(world.truth, [goal.x, goal.y, goal.yaw]);
                    assert!(
                        !crosses([before[0], before[1]], [to[0], to[1]]),
                        "{before:?} to {to:?}"
                    );
                }
                if !drive.state.running {
                    assert_eq!(
                        drive.state.phase, "docked",
                        "from {at:?}: {:?}",
                        drive.state
                    );
                    break;
                }
            }
        }
    }

    #[test]
    fn a_walking_gait_that_gets_nowhere_is_replaced_by_footsteps() {
        let mut world = World::new([0.5, 0.0, PI], setup(|_| {}));
        world.gait = false;
        let end = world.run();
        assert_eq!(end.phase, "docked", "{end:?}");
    }

    #[test]
    fn feet_in_the_wrong_place_are_corrected_before_sitting() {
        let mut world = World::new([0.32, 0.0, PI], setup(|p| p.back_speed = 0.0));
        // The turn is right; the backing lands 3 cm to the side and 5 cm deep, the first correction 1 cm.
        world.misses = vec![[0.0; 3], [-0.05, 0.03, 0.2], [0.0, -0.012, 0.0]];
        let end = world.run();
        assert_eq!(end.phase, "docked", "{end:?}");
        assert_eq!(end.corrections, 2, "{:?} {:?}", world.phases, world.misses);
    }

    /// Up with its feet over the big tag and no small one: it creeps back until a tag shows.
    #[test]
    fn with_no_small_tag_it_creeps_back_until_it_sees_the_big_one() {
        let mut world = World::new([0.5, 0.0, PI], setup(|p| p.near_tag_size_m = 0.0));
        world.no_small_tag = true;
        let end = world.run();
        assert_eq!(end.phase, "docked", "{end:?}");
        assert!(world.phases.iter().filter(|p| *p == "backing").count() > 1);
    }

    #[test]
    fn a_seat_missed_is_stood_up_from_and_tried_again() {
        let mut world = World::new([0.5, 0.0, PI], setup(|_| {}));
        world.seat_off = vec![[0.0, 0.03]];
        let end = world.run();
        assert_eq!(end.phase, "docked", "{end:?}");
        assert!(world.phases.iter().filter(|p| *p == "sitting").count() == 2);
    }

    #[test]
    fn no_tag_is_a_failure_that_says_so() {
        let mut world = World::new([3.0, 0.0, 0.0], setup(|_| {}));
        let end = world.run();
        assert_eq!(end.phase, "failed");
        assert!(end.reason.unwrap().contains("no tag 42"));
    }

    #[test]
    fn a_stick_a_fall_and_a_stop_end_it() {
        for (how, why) in [(0, "stick"), (1, "fell"), (2, "stopped")] {
            let mut world = World::new([0.6, 0.0, PI], setup(|_| {}));
            while world.goal.is_none() {
                world.tick();
            }
            match how {
                0 => world.stick = true,
                1 => world.fallen = true,
                _ => world.dock.stop("stopped"),
            }
            let drive = world.tick().unwrap();
            assert_eq!(drive.state.phase, "aborted");
            assert!(drive.stop_walk, "the walk it started is ended too");
            assert!(drive.state.reason.unwrap().contains(why));
        }
    }

    #[test]
    fn the_twist_steers_back_to_the_middle_line() {
        let [vx, vy, wz] = back_twist([0.2, 0.02, -0.1], 0.15);
        assert!(vx < 0.0 && vy < 0.0 && wz > 0.0);
    }

    #[test]
    fn the_middle_of_headings_either_side_of_half_a_turn_is_half_a_turn() {
        let [.., yaw] = middle(&[[0.0, 0.0, 3.1], [0.0, 0.0, -3.1], [0.0, 0.0, PI]]).unwrap();
        assert!(wrap(yaw - PI).abs() < 0.01);
    }
}
