//! Turning sensors and a command into joint targets — and scheduling the skills.
//!
//! Everything here is pure computation between [`duck_control::io::RobotIo::read`] and the
//! safety layer's `apply`. It holds no IO handle — by construction it cannot command a
//! motor, only propose targets.
//!
//! The tick, in order:
//!
//! ```text
//! skill windows ← advance / expire (roulade window, kick timer, ground-pick phase, sit↔stand rise)
//! command      ← the caller's smoothed command, re-encoded for the active skill
//! net          ← roulade > kick > ground pick > sit/rise > stand-by-magnitude > walk
//! action       ← ONNX, in the layout of the network's own family (61-D or 65-D)
//! targets      ← home pose + action_scale × action — the mouth too, under a mouth-family net
//! filters      ← optional first-order low-pass on head and legs
//! ```
//!
//! The priority chain and every numeric default come from `microduck_runtime`'s
//! `control_step`, which this replaces. Two of its subtleties are worth naming because they
//! are easy to "fix" by accident:
//!
//!  - **A kick window runs at standing tuning.** The kick's observation carries an all-zero
//!    command, and in the prototype the standing transition fires on exactly that — so a
//!    kick runs at `standing_action_scale` and the softened standing gain. Kept, because
//!    the kicks were tuned against it.
//!  - **The sitstand *rise* also runs at the standing gain** (its command is all-zero),
//!    while the *sit* does not (its posture flag makes the twist magnitude 1). Same
//!    mechanism, same reason.
//!
//! One deliberate divergence: the prototype tracks the standing action scale by
//! saving/restoring `action_scale` on transitions, which can leave a stale value behind
//! after a sit→stand cycle until the next walk. Here scale and gain are recomputed from
//! the active state every tick — same values on every path that matters, no leftovers.
//!
//! A second: **one move at a time, and none from the seat** ([`Controller::move_blocked`]). The
//! prototype let a pick preempt a kick's tail and a chaining skill roll out of a kick or the seat;
//! here each is refused, and a seated robot accepts only standing up — and a skill whose
//! `entry_pose` is seated, which runs in the seat's place and hands the seat back when it ends.

use duck_control::model::{DEFAULT_POSITION, MOUTH_INDEX, NUM_JOINTS};
use duck_control::obs::{Action, Command, Observation};
use duck_control::policy::{Net, Policy, PolicyError};
use duck_footstep_control::{Foot, PlannerOptions, Pose2};
use duck_ipc_proto as proto;
use robotd_params::EntryPose;

use crate::footsteps::Footsteps;

/// Where the robot is in the sit↔stand cycle, from outside the controller.
///
/// [`Sit`] with the two things that change what may start folded in: the glide down
/// (`sit_settle`) and a seat about to rise by itself (`auto_rise`). Published by the loop as a
/// byte, so `robot.do` refuses exactly what the loop would drop — see [`pose_blocks`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Seat {
    Up = 0,
    /// Sat down and still gliding into the seat.
    SittingDown = 1,
    /// In the seat, settled.
    Seated = 2,
    /// Standing up, by request or by itself.
    Rising = 3,
}

impl Seat {
    /// The byte [`Self::from_u8`] reads back.
    pub fn as_u8(self) -> u8 {
        self as u8
    }

    pub fn from_u8(value: u8) -> Seat {
        match value {
            1 => Seat::SittingDown,
            2 => Seat::Seated,
            3 => Seat::Rising,
            _ => Seat::Up,
        }
    }

    /// In the seat or on the way into it: what `robot.state`'s `sitting` says, and what tells a
    /// client that standing up is `sit_toggle` rather than `robot.init`.
    pub fn is_sitting(self) -> bool {
        matches!(self, Seat::SittingDown | Seat::Seated)
    }
}

/// Why a move that starts from `entry` cannot start with the robot at `seat`, or `None` when it
/// can. **The one rule**, read by the loop ([`Controller::start_skill`] and the ground pick) and
/// by `robot.do` at the door, so the two cannot drift apart into "queued" followed by nothing.
pub fn pose_blocks(seat: Seat, entry: EntryPose) -> Option<&'static str> {
    match (seat, entry) {
        (Seat::Rising, _) => Some("the robot is standing up"),
        (Seat::SittingDown, EntryPose::Seated) => Some("still sitting down"),
        (Seat::SittingDown | Seat::Seated, EntryPose::Standing) => Some(SITTING),
        (Seat::Up, EntryPose::Seated) => Some(STANDING),
        (Seat::Seated, EntryPose::Seated) | (Seat::Up, EntryPose::Standing) => None,
    }
}

/// Why a standing move is refused from the seat, and a seated one standing. `robot.do` answers
/// with the same words before the request reaches the loop.
pub const SITTING: &str = "the robot is sitting — stand it up first";
pub const STANDING: &str = "this skill starts from the seat — sit the robot down first";

/// Why a roller does not sit: the seat is the sitstand network's, trained on feet, and on wheels
/// the robot cannot take it. `robot.do sit_toggle` answers this, and the loop refuses it too.
pub const ROLLER_NO_SIT: &str = "roller mode does not sit — the wheels cannot take the seat";

/// A skill's scale and gain: its own overrides, falling back to the tuning of the pose it runs in.
///
/// Standing, that is the gait's — at standing tuning while the twist is inside the standing
/// threshold, which is how a kick keeps running at the tuning it was tuned against while a roulade
/// can ask for something else. **Seated, it is the seat's**: scale 1.0 and full gain, what the
/// sitstand network holds the seat at, so a seated skill takes the seat over and hands it back
/// with no jump in stiffness, whatever its twist.
fn skill_tuning(
    tuning: &Tuning,
    overrides: Option<&robotd_params::SkillOverrides>,
    seated: bool,
    standing_tuned: bool,
) -> (f64, u16) {
    let (scale, ratio) = if seated {
        (1.0, 1.0)
    } else if standing_tuned {
        (tuning.standing_action_scale, tuning.standing_gain_ratio)
    } else {
        (tuning.action_scale, 1.0)
    };
    let scale = overrides.and_then(|o| o.action_scale).unwrap_or(scale);
    let ratio = overrides.and_then(|o| o.gain_ratio).unwrap_or(ratio);
    (scale, (tuning.gain as f64 * ratio).round() as u16)
}

/// Joint indices the head low-pass covers: neck_pitch, head_pitch, head_yaw, head_roll.
const HEAD_JOINTS: std::ops::Range<usize> = 5..9;

/// How recently a request must have arrived, at the end of a chaining skill's window, for
/// another to start. The prototype chains roulade on "X still held at the window boundary";
/// here the client holds the button by re-sending the request every tick, so "held" is "a
/// request landed within the last few ticks". 150 ms is seven ticks — generous against a
/// dropped packet, far too short to mistake a fresh press for a hold.
const CHAIN_WINDOW: f64 = 0.15;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    /// Scales raw policy output before it becomes a joint offset. The prototype's current
    /// alpha default.
    pub action_scale: f64,
    /// The standing policy is trained to be applied whole.
    pub standing_action_scale: f64,
    /// Standing runs softer, at this fraction of the running gain. `--standing-kp-ratio`.
    pub standing_gain_ratio: f64,
    pub gain: u16,
    /// First-order low-pass on the head joints. `None` is no filtering. The alpha policies
    /// are trained with 0.5 — it must match training or transfer degrades.
    pub head_lowpass: Option<f64>,
    /// Same, for the ten leg joints. Trained with 0.7.
    pub legs_lowpass: Option<f64>,
    /// The footstep policy's output scale. 1.0: it is trained to be applied whole, and a foot
    /// sent 10 % short of every joint offset lands short of every target.
    pub footsteps_action_scale: f64,
    /// The leg low-pass while the footstep policy drives. `None`, because it is trained on
    /// unfiltered actions and placement is what it is for; the head keeps `head_lowpass`.
    pub footsteps_legs_lowpass: Option<f64>,
    /// The scale a get-up runs at ([`Controller::set_getup`]): the walking gait's own.
    pub getup_action_scale: f64,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            action_scale: 0.9,
            standing_action_scale: 1.0,
            standing_gain_ratio: 0.8,
            gain: 200,
            head_lowpass: Some(0.5),
            legs_lowpass: Some(0.7),
            footsteps_action_scale: 1.0,
            footsteps_legs_lowpass: None,
            getup_action_scale: 0.9,
        }
    }
}

/// The scripted-skill numbers, resolved per mode by `params` — from the installed set's
/// manifest where it says, and from the prototype's literals where it does not.
#[derive(Debug, Clone, PartialEq)]
pub struct SkillTuning {
    /// One ground-pick cycle, seconds.
    pub ground_pick_period: f64,
    /// The ground pick hands back at this fraction of its cycle — the prototype's cutoff is
    /// 0.7. Ending at 1.0 replays the reach on the way out.
    pub ground_pick_end_phase: f64,
    pub ground_pick_action_scale: f64,
    /// Gain multiplier while the pick runs.
    pub ground_pick_gain_ratio: f64,
    /// How long the sitstand network rises (posture flag 0) before the main policy takes over.
    /// 1 s is enough on the robot — velstand owns the tail of the rise fine.
    pub sitstand_rise_s: f64,
    /// How long the seat takes to settle after the posture flag flips: the ~2 s glide the
    /// network is trained on. The shutdown sit waits this plus a second before easing into the
    /// rest pose.
    pub sitstand_ramp_s: f64,
    /// The one-shot skills, in priority order — name, duration, whether holding chains, and
    /// what each changes about the robot while it runs. Config, resolved over the built-ins.
    pub skills: Vec<robotd_params::SkillDef>,
}

impl Default for SkillTuning {
    fn default() -> Self {
        Self {
            ground_pick_period: 4.0,
            ground_pick_end_phase: robotd_params::DEFAULT_GROUND_PICK_END_PHASE,
            ground_pick_action_scale: 1.0,
            ground_pick_gain_ratio: 1.0,
            sitstand_rise_s: robotd_params::DEFAULT_SITSTAND_RISE_S,
            sitstand_ramp_s: robotd_params::DEFAULT_SITSTAND_RAMP_S,
            skills: Vec::new(),
        }
    }
}

/// One tick's worth of decisions, for the caller to act on and report.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    pub targets: [f64; NUM_JOINTS],
    /// Which network drove, as the wire label: `walk`, `stand`, `ground_pick`, `sit`, `rise`,
    /// or a configured skill's own name.
    ///
    /// Borrowed for the fixed set and owned for a skill, whose name comes from config rather
    /// than from this build — which is the whole point of a skill being config.
    pub label: std::borrow::Cow<'static, str>,
    /// What the gain should be for this tick.
    pub gain: u16,
    /// A scripted move is mid-flight — the robot is moving regardless of the twist, so
    /// restarting the daemon now would put it on the floor.
    pub busy: bool,
    /// The footstep policy drove: the robot is walking although the twist command is zero, and
    /// the footstep target is in the twist slots instead.
    pub walking: bool,
    /// The network that drove owns the mouth — mouth family, and declared so in its export
    /// (`duck_control::obs::MouthOwner`) — so `targets[MOUTH_INDEX]` is its output and the caller
    /// must not overwrite it. `false` is any other network, legacy or a mouth-family one without
    /// the claim: the caller drives the mouth directly, as it always has, and `targets[MOUTH_INDEX]`
    /// is not to reach the servo.
    pub drives_mouth: bool,
}

/// Where the robot is in the sit↔stand cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Sit {
    Up,
    /// The sitstand network holds the seat (posture flag 1).
    Sitting,
    /// The sitstand network rises (posture flag 0) for the remaining seconds, then the
    /// main policy takes over.
    Rising {
        remaining: f64,
    },
}

/// [`Controller::start_skill`]'s refusal of a twist the skill does not take.
pub const AIM_REFUSED: &str = "its command is not one this skill takes";
/// [`Controller::start_skill`]'s refusal of a new twist for a chaining skill already running.
pub const AIM_MID_RUN: &str =
    "it is already running; a command is given when a move starts, not while it runs";

/// A one-shot skill mid-flight.
#[derive(Debug, Clone, Copy)]
struct ActiveSkill {
    /// Index into the resolved skill list, which is also [`Net::Skill`]'s index.
    index: usize,
    /// Whether it is doing the thing or coming back from it.
    phase: SkillPhase,
    /// Seconds left in this phase.
    remaining: f64,
    /// Seconds left during which another request still counts as the button being held.
    /// Roulade's chaining, generalised: counted down every tick, refreshed by each request
    /// that lands while the skill runs, and positive at the end of a window means start
    /// another.
    chain: f64,
    /// The twist this run was asked to hold on, in place of the definition's `command` —
    /// `robot.do`'s `command`. `None` is the stored constant, which is every button press.
    ///
    /// It lives exactly as long as the run: a chained replay is the same held button and keeps
    /// it, and the next start is a new [`ActiveSkill`] that says its own.
    command: Option<[f64; 3]>,
}

impl ActiveSkill {
    /// The twist to feed `def`'s network on this tick.
    ///
    /// The hold is the request's twist when it gave one and the definition's otherwise. The
    /// unwind is always the definition's: it is the daemon's "stop doing the thing", which is the
    /// same wherever the thing was aimed.
    /// What follows this phase's window: the skill's next phase or `None` for done, and whether
    /// that is a chained replay — a new episode of the same skill.
    ///
    /// The end of a window is a fork, as the prototype forks a roll: the button still held — a
    /// request landed within the chain window — restarts it, and released hands back. Only a
    /// chaining skill can take that branch, so a kick still ends when it ends, and a skill that
    /// unwound is finished either way. **A replay keeps the run's twist**: it is the same held
    /// button, so it is aimed where the run was.
    fn after_window(self, def: Option<&robotd_params::SkillDef>) -> (Option<Self>, bool) {
        match self.phase {
            // A skill that does not end itself comes back first, so walk never inherits a
            // robot mid-pose. `unwind_s` of zero — the common case — skips straight past.
            SkillPhase::Holding if def.is_some_and(|d| d.unwind_s > 0.0) => (
                Some(Self {
                    phase: SkillPhase::Unwinding,
                    remaining: def.map_or(0.0, |d| d.unwind_s),
                    ..self
                }),
                false,
            ),
            SkillPhase::Holding | SkillPhase::Unwinding => {
                let chains = self.phase == SkillPhase::Holding
                    && def.is_some_and(|d| d.chain)
                    && self.chain > 0.0;
                (
                    chains.then(|| Self {
                        phase: SkillPhase::Holding,
                        remaining: def.map_or(0.0, |d| d.duration),
                        chain: 0.0,
                        ..self
                    }),
                    chains,
                )
            }
        }
    }

    fn twist(&self, def: &robotd_params::SkillDef) -> [f64; 3] {
        match self.phase {
            SkillPhase::Holding => self.command.unwrap_or(def.command),
            SkillPhase::Unwinding => def.unwind,
        }
    }
}

/// Which half of a skill is running.
///
/// Most skills only ever have the first. The second exists for a policy that does not end
/// itself — one that holds until told otherwise — where handing straight back to walk would
/// give it a robot mid-pose.
#[derive(Debug, Clone, Copy, PartialEq)]
enum SkillPhase {
    /// Driving `command`, for `duration`.
    Holding,
    /// Driving `unwind`, for `unwind_s`, before handing back.
    Unwinding,
}

/// Which network drove the robot on the last step, as a policy change needs to know it.
///
/// [`Net`] with the skill index replaced by the skill's name, because an index is only meaningful
/// against one skill list and a change may be about to install another.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Driving {
    Walk,
    Stand,
    /// The sitstand network, in motion: rising, or the tick the flag flipped.
    SitStand,
    /// The sitstand network holding the seat. Parked, not travelling — the one driving state a
    /// network can be swapped under without the robot noticing, which is why it is its own
    /// variant rather than a flag beside `SitStand`.
    Seated,
    GroundPick,
    /// The footstep policy, walking a goal or a pattern.
    Footsteps,
    /// A one-shot skill, by its config name.
    Skill(String),
}

impl std::fmt::Display for Driving {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Driving::Walk => f.write_str("walk"),
            Driving::Stand => f.write_str("stand"),
            Driving::SitStand => f.write_str("sitstand"),
            Driving::Seated => f.write_str("seated"),
            Driving::GroundPick => f.write_str("ground_pick"),
            Driving::Footsteps => f.write_str("footsteps"),
            Driving::Skill(name) => f.write_str(name),
        }
    }
}

pub struct Controller {
    policy: Policy,
    tuning: Tuning,
    skills: SkillTuning,
    /// Raw previous policy output, which the observation feeds back. Raw, not scaled: the
    /// policy was trained observing its own output, not the actuator command derived from
    /// it. Shared across every network, as the prototype shares it — in joint order, all 15,
    /// so it carries across a switch between families: a legacy network reads 14 of them, a
    /// mouth-family one all 15.
    last_action: [f32; NUM_JOINTS],
    /// Previous filtered targets, kept only for the low-pass. `None` until the first tick,
    /// so the filter starts from reality rather than dragging up from zero.
    previous: Option<[f64; NUM_JOINTS]>,
    /// Ground-pick phase, 0..`skills.ground_pick_end_phase`. `None` when inactive.
    ground_pick: Option<f64>,
    /// **A running skill switches the fall reflex off**, because `busy()` is what gates the
    /// limp-fall predictor and any active skill makes it true. That was uncontroversial when
    /// every one-shot was under a second; a skill configured to hold for ten is a robot with no
    /// fall reflex for ten seconds, which wants deciding rather than inheriting.
    ///
    /// The one-shot skill driving right now: which one, and how long it has left.
    ///
    /// One field where there were three, because a kick and a roulade were the same thing
    /// with different numbers.
    active: Option<ActiveSkill>,
    sit: Sit,
    /// Seconds left of the glide down into the seat after a sit was asked for. The seat is
    /// `Sit::Sitting` from the first tick, but the robot is still travelling, and standing it
    /// back up halfway down is one move cut into another.
    sit_settle: f64,
    /// Stand up by itself once `sit_settle` runs out — [`Self::settle_then_rise`].
    auto_rise: bool,
    /// The network the last [`Self::step`] ran. `None` before the first.
    last_net: Option<Net>,
    /// Walking on planned footsteps — see [`crate::footsteps`].
    footsteps: Footsteps,
    /// The standing network is here only to get up after a fall — roller mode, where it is the
    /// walking gait. Body pose does not reach it, and only [`Self::set_getup`] does.
    stand_for_getup: bool,
    /// Getting up: the standing network drives at zero command, whatever the client sends.
    getup: bool,
    /// Roller mode: asked to sit, a standing robot refuses ([`ROLLER_NO_SIT`]). The shutdown
    /// and rest sits are not asked through here and are unchanged.
    no_sit: bool,
}

impl Controller {
    pub fn new(policy: Policy, tuning: Tuning, skills: SkillTuning) -> Self {
        Self {
            policy,
            tuning,
            skills,
            last_action: [0.0; NUM_JOINTS],
            previous: None,
            ground_pick: None,
            active: None,
            sit: Sit::Up,
            sit_settle: 0.0,
            auto_rise: false,
            last_net: None,
            footsteps: Footsteps::default(),
            stand_for_getup: false,
            getup: false,
            no_sit: false,
        }
    }

    /// This tick's contact odometry: the support (anchor) foot, 0 = left, the left and right
    /// sole-centre poses `[x, y, yaw]`, and the trunk's heading. `None` while the estimator is
    /// not running.
    pub fn set_odometry(&mut self, odometry: Option<(usize, [Pose2; 2], f64)>) {
        self.footsteps.set_odometry(odometry);
    }

    /// The footstep policy and its planner are loaded.
    pub fn has_footsteps(&self) -> bool {
        self.policy.has_footsteps()
    }

    /// A goal or a pattern is being walked.
    pub fn footstepping(&self) -> bool {
        self.footsteps.walking()
    }

    /// Walk to `goal` — `[x, y, yaw]` in the stance frame now, or in the odometry's world with
    /// `in_world` — FootstepNet replanning at every touchdown; `foot` puts that sole centre on
    /// it, `None` the stance centre. A walk already in progress is replaced at its next
    /// touchdown. See [`Footsteps::start_goal`] for what is refused.
    pub fn start_goal(
        &mut self,
        goal: Pose2,
        foot: Option<Foot>,
        in_world: bool,
    ) -> Result<(), String> {
        let options = self.footsteps_may_start()?;
        let started = self.footsteps.start_goal(&options, goal, foot, in_world)?;
        tracing::info!(
            x = goal[0],
            y = goal[1],
            yaw_deg = goal[2].to_degrees(),
            ?foot,
            in_world,
            at_next_touchdown = !started,
            "footstep goal"
        );
        Ok(())
    }

    /// Walk a scripted pattern from where the robot stands: landings in the start stance frame
    /// (see [`duck_footstep_control::PatternRun`]). Replaces a walk in progress at its next touchdown.
    pub fn start_pattern(&mut self, steps: Vec<(Pose2, Foot)>) -> Result<(), String> {
        let options = self.footsteps_may_start()?;
        let marks = steps.len();
        let started = self.footsteps.start_pattern(&options, steps)?;
        tracing::info!(
            steps = marks,
            at_next_touchdown = !started,
            "footstep pattern"
        );
        Ok(())
    }

    /// The footsteps FootstepNet plans from where the feet are to `goal` — the stance centre's
    /// pose in the odometry's world — without walking any of them: each landing's sole-centre
    /// pose and its foot (0 left, 1 right). `None` without a planner, or when it fails. For
    /// whoever steers the walking policy along the plan (the fetch's approach).
    pub fn plan_footsteps(
        &mut self,
        support: usize,
        soles: [Pose2; 2],
        goal: Pose2,
        max_steps: usize,
    ) -> Option<Vec<(Pose2, usize)>> {
        let obstacle = self.footsteps.obstacle();
        let planner = self.policy.planner_mut()?;
        // The stance centre on the goal is the left sole half a spacing to its left, as a
        // footstep goal with no foot named puts it.
        let half = planner.options().feet_spacing / 2.0;
        let left = duck_footstep_control::compose(goal, [0.0, half, 0.0]);
        let support = Foot::from_index(support);
        match planner.plan(
            soles[support.index()],
            support,
            left,
            Foot::Left,
            obstacle,
            max_steps,
        ) {
            Ok(plan) => Some(
                plan.steps
                    .into_iter()
                    .map(|(pose, foot)| (pose, foot.index()))
                    .collect(),
            ),
            Err(e) => {
                tracing::debug!(error = %e, "footstep plan for the approach failed");
                None
            }
        }
    }

    /// What footstep plans keep the feet out of from now on — the walk's and
    /// [`Self::plan_footsteps`]'s: a disc `[x, y, radius]` in the odometry's world, no larger
    /// than FootstepNet was trained with. `None` for nothing. Whoever sets one sets it every
    /// tick, and nothing keeps it for them.
    pub fn set_footstep_obstacle(&mut self, disc: Option<[f64; 3]>) {
        let most = self
            .policy
            .planner_mut()
            .map_or(0.0, |planner| planner.options().obstacle_max_radius);
        self.footsteps.set_obstacle(disc.and_then(|[x, y, radius]| {
            let radius = radius.min(most);
            (radius > 0.0).then_some(duck_footstep_control::Obstacle { x, y, radius })
        }));
    }

    /// End the walk now (`robot.footstepStop`) — see [`Footsteps::stop`].
    pub fn stop_footsteps(&mut self) {
        self.footsteps.stop();
    }

    /// Drop the walk now, whatever the feet are doing — for when the footstep policy has already
    /// lost the robot: another move started, the policy stopped driving, a fall.
    pub fn drop_footsteps(&mut self, why: &str) {
        self.footsteps.drop(why);
    }

    /// `dt` seconds went by: the last walk's ending settles and expires. Every loop tick,
    /// whoever has the robot — see [`Footsteps::elapsed`].
    pub fn footsteps_elapsed(&mut self, dt: f64) {
        self.footsteps.elapsed(dt);
    }

    /// Why a walk on footsteps cannot start now, or the planner's geometry when it can. The
    /// loop's rule, which `robot.footstepGoal` asks first: networks loaded, on its feet, nothing
    /// else in flight.
    fn footsteps_may_start(&mut self) -> Result<PlannerOptions, String> {
        if !self.policy.has_footsteps() {
            return Err("no footstep policy is loaded".to_owned());
        }
        if !self.footsteps.has_odometry() {
            return Err("the odometry is not running yet".to_owned());
        }
        if let Some(why) = self.move_blocked(EntryPose::Standing) {
            return Err(why.to_owned());
        }
        match self.policy.planner_mut() {
            Some(planner) => Ok(planner.options().clone()),
            None => Err("no footstep planner is loaded".to_owned()),
        }
    }

    /// The footstep policy's command for this tick, or `None` to let the gait drive — see
    /// [`Footsteps::command`], which decides everything; this only finds it its planner.
    fn footstep_command(&mut self, twist: [f64; 3], dt: f64) -> Option<[f64; 3]> {
        if !self.footsteps.walking() {
            return None;
        }
        let Some(planner) = self.policy.planner_mut() else {
            self.footsteps.drop("no footstep planner");
            return None;
        };
        let twist_over = twist.iter().map(|v| v * v).sum::<f64>().sqrt()
            > duck_control::policy::DEFAULT_STANDING_THRESHOLD;
        self.footsteps.command(planner, twist_over, dt)
    }

    /// What walking on footsteps is doing, for `robot.state` — see [`Footsteps::state`].
    pub fn footsteps_state(&self) -> Option<proto::FootstepsState> {
        self.footsteps.state()
    }

    /// Take over what `from` has to say about a walk that is over — see [`Footsteps::inherit`].
    /// For the controller a policy load built, whatever the load changed.
    pub fn inherit_footsteps(&mut self, from: &Controller) {
        self.footsteps.inherit(&from.footsteps);
    }

    /// Roller mode: refuse to sit when asked ([`ROLLER_NO_SIT`]). A seated robot may still stand.
    pub fn forbid_sitting(&mut self) {
        self.no_sit = true;
    }

    /// Keep the standing network for getting up and nothing else — roller mode, where it is
    /// the walking gait. Command magnitude does not select it either: that is the policy's
    /// `standing_disabled`, which the caller sets beside this.
    pub fn reserve_stand_for_getup(&mut self) {
        self.stand_for_getup = true;
    }

    /// Whether [`Self::set_getup`] has a network to run.
    pub fn can_get_up(&self) -> bool {
        self.stand_for_getup && self.policy.has_standing()
    }

    /// Get up, or stop. While on, the standing network drives at a zero command — the client's
    /// twist, head and body are not passed on, because the walking gait asked to move on wheels
    /// would try to walk — at the walking gait's scale and full gain. The mouth stays live.
    /// No-op without [`Self::can_get_up`].
    pub fn set_getup(&mut self, on: bool) {
        self.getup = on && self.can_get_up();
    }

    /// The network that drove on the last step, or `None` before there was one.
    pub fn driving(&self) -> Option<Driving> {
        Some(match self.last_net? {
            Net::Walk => Driving::Walk,
            Net::Stand => Driving::Stand,
            Net::SitStand if self.sit == Sit::Sitting => Driving::Seated,
            Net::SitStand => Driving::SitStand,
            Net::GroundPick => Driving::GroundPick,
            Net::Footsteps => Driving::Footsteps,
            Net::Skill(index) => Driving::Skill(
                self.skills
                    .skills
                    .get(index)
                    .map_or_else(|| index.to_string(), |d| d.name.clone()),
            ),
        })
    }

    /// Pick up where `from` left off.
    ///
    /// For a controller built to replace one whose driving network it has *not* changed — a new
    /// `walk` under a robot that is sitting, a new `stand` under one that is walking. The seat,
    /// the skill mid-flight, the ground-pick phase, the last action the observation feeds back
    /// and the low-pass anchor all carry across, so the swap is invisible: the next tick runs the
    /// same network from the same state, and the replaced one is simply there when it is next
    /// selected. A fresh controller in its place would start `Sit::Up`, which under a seated
    /// robot is a stand-up nobody asked for.
    ///
    /// The caller has checked that the network driving is unchanged, and that the skill list is
    /// unchanged if a skill is what is driving — `active` addresses that list by index. The one
    /// exception is a seated robot, which carries across whatever changed: the seat is a static
    /// pose on a constant flag, and any sitstand network asked to hold it holds it.
    pub fn carry_over(&mut self, from: &Controller) {
        self.policy.carry_over(&from.policy);
        self.last_action = from.last_action;
        self.previous = from.previous;
        self.ground_pick = from.ground_pick;
        self.active = from.active;
        self.sit = from.sit;
        self.sit_settle = from.sit_settle;
        self.auto_rise = from.auto_rise;
        self.last_net = from.last_net;
        self.getup = from.getup && self.can_get_up();
    }

    /// Reset the feedback state.
    ///
    /// Called when the policy is re-enabled, so a robot that sat disabled for a minute does
    /// not resume with a stale action in its observation and a filter anchored to wherever
    /// it was before. Recurrent networks also discard their episode memory.
    pub fn reset(&mut self) {
        self.policy.reset();
        self.last_action = [0.0; NUM_JOINTS];
        self.previous = None;
    }

    /// The policy was stopped on purpose: end whatever move is in flight, and keep the seat.
    ///
    /// A move cut short is not resumed on the next Start — its window would pick up mid-way, on
    /// a robot that has been standing at home in between. A rise cut short counts as standing,
    /// since that is where it was going. The seat is kept because the robot is still sitting:
    /// the caller holds it there, and the next Start hands it back to the sitstand network
    /// rather than to a gait that would try to walk out of a chair.
    pub fn stop_moves(&mut self) {
        self.ground_pick = None;
        self.active = None;
        self.drop_footsteps("the policy was stopped");
        self.sit_settle = 0.0;
        self.auto_rise = false;
        if matches!(self.sit, Sit::Rising { .. }) {
            self.sit = Sit::Up;
        }
    }

    /// Forget everything about where the robot was: the seat, any move in flight, and the
    /// feedback state. For when torque went away — a relax, a servo reboot — and whatever the
    /// robot was doing before is no longer what it is doing. The next bring-up starts from a
    /// standing robot's state, as after a boot.
    pub fn forget(&mut self) {
        self.reset();
        self.ground_pick = None;
        self.active = None;
        self.drop_footsteps("torque went away");
        self.sit = Sit::Up;
        self.sit_settle = 0.0;
        self.auto_rise = false;
    }

    /// Why a new move cannot start now, or `None` when it can.
    ///
    /// One move at a time, and none from the seat: a kick or a pick from a sitting robot
    /// throws it over, and one move started inside another hands the second network a robot
    /// mid-pose it was never trained from.
    ///
    /// Each move starts only from the pose it was trained from ([`EntryPose`]). A seated one
    /// only from a *settled* seat: on the way down the robot is still travelling, and a seat about
    /// to rise by itself is about to be a stand.
    fn move_blocked(&self, entry: EntryPose) -> Option<&'static str> {
        if self.ground_pick.is_some() {
            return Some("a ground pick is running");
        }
        if self.active.is_some() {
            return Some("a scripted move is already running");
        }
        pose_blocks(self.seat(), entry)
    }

    /// Where the robot is in the sit↔stand cycle, as [`pose_blocks`] needs it — and as the loop
    /// publishes it, so `robot.do` asks the same question of the same answer.
    pub fn seat(&self) -> Seat {
        match self.sit {
            Sit::Up => Seat::Up,
            Sit::Rising { .. } => Seat::Rising,
            // A seat about to rise by itself is already a stand.
            Sit::Sitting if self.auto_rise => Seat::Rising,
            Sit::Sitting if self.sit_settle > 0.0 => Seat::SittingDown,
            Sit::Sitting => Seat::Seated,
        }
    }

    pub fn has_sitstand(&self) -> bool {
        self.policy.has_sitstand()
    }

    /// How long the policy holds the shutdown sit before the joints ease into the rest pose:
    /// the seat's settle time, then a second sitting still.
    pub fn shutdown_sit_secs(&self) -> f64 {
        self.skills.sitstand_ramp_s + 1.0
    }

    pub fn is_sitting(&self) -> bool {
        self.sit == Sit::Sitting
    }

    /// A scripted move is mid-flight. Sitting itself is not busy — a seated robot is
    /// parked, not travelling.
    pub fn busy(&self) -> bool {
        self.ground_pick.is_some()
            || self.active.is_some()
            || matches!(self.sit, Sit::Rising { .. })
    }

    /// Start a one-shot ground pick. Refused while any other move runs or the robot is
    /// sitting — see [`Self::move_blocked`]. The prototype let a pick preempt a kick's tail;
    /// that was a pick starting from a robot on one leg.
    pub fn start_ground_pick(&mut self) -> Result<(), &'static str> {
        if !self.policy.has_ground_pick() {
            return Err("no ground-pick policy loaded");
        }
        if let Some(reason) = self.move_blocked(EntryPose::Standing) {
            return Err(reason);
        }
        self.ground_pick = Some(0.0);
        Ok(())
    }

    /// Every one-shot skill this robot has, in priority order — what a client may ask for.
    pub fn skill_names(&self) -> Vec<String> {
        self.skills
            .skills
            .iter()
            .take(self.policy.skill_count())
            .map(|skill| skill.name.clone())
            .collect()
    }

    /// Start a one-shot skill, or — for a chaining one already running — keep the chain alive.
    ///
    /// `Ok(true)` started it; `Ok(false)` refreshed a running one, and the caller should stay
    /// quiet about that, because a held button lands here fifty times a second.
    ///
    /// One move at a time and none from the seat — see [`Self::move_blocked`]. The one thing a
    /// running skill accepts is a request for itself when it chains: that is the button being
    /// held, not a second move. The prototype also let a chaining skill preempt a kick's tail or
    /// roll out of the seat; both were a move started from a pose it was not trained from.
    ///
    /// A seated skill starts only from a settled seat, and a standing one only standing. Nothing
    /// about the seat changes under a seated one: the skill outranks the sitstand network while it
    /// runs, and when it ends the seat is still the seat, so the sitstand network holds it again.
    ///
    /// `command` is the twist to hold on for this one run instead of the definition's constant —
    /// `robot.do`'s `command` — and `None`, which is every button press, is the constant.
    ///
    /// **A request that came with a twist runs on that twist or does not run.** Two ways it
    /// could otherwise run on something else, both refused here:
    ///
    /// - The twist is not one this skill takes ([`Self::aim_refusal`]). `robot.do` asked the
    ///   same question at the door, but of the configuration published then; a reload between
    ///   the answer and this tick can have narrowed the range or put another skill at this
    ///   index. This is the check that counts, because it is against the definition that is
    ///   about to run.
    /// - The skill is already running and chains. A refresh does not re-aim a move in flight —
    ///   the twist is written once, when it starts, which is what a policy reading it as a place
    ///   was trained on — so a request aimed somewhere else is refused rather than counted as
    ///   the held button and its twist dropped. The same twist again is the held button.
    pub fn start_skill(
        &mut self,
        index: usize,
        command: Option<[f64; 3]>,
    ) -> Result<bool, &'static str> {
        let Some(def) = self.skills.skills.get(index) else {
            return Err("no such skill on this robot");
        };
        let (duration, chains, entry) = (def.duration, def.chain, def.entry_pose);

        if command.is_some_and(|command| def.command_refusal(command).is_some()) {
            return Err(AIM_REFUSED);
        }
        if let Some(active) = &mut self.active
            && active.index == index
            && chains
        {
            if command.is_some() && command != active.command {
                return Err(AIM_MID_RUN);
            }
            active.chain = CHAIN_WINDOW;
            return Ok(false);
        }
        if let Some(reason) = self.move_blocked(entry) {
            return Err(reason);
        }
        self.active = Some(ActiveSkill {
            index,
            phase: SkillPhase::Holding,
            remaining: duration,
            chain: 0.0,
            command,
        });
        Ok(true)
    }

    /// Why skill `index` would not start on `command`, in full — [`Self::start_skill`] refuses
    /// with a fixed word, and this is the sentence for the journal.
    pub fn aim_refusal(&self, index: usize, command: [f64; 3]) -> Option<String> {
        self.skills.skills.get(index)?.command_refusal(command)
    }

    /// Sit if standing, stand if sitting. Refused while any other move runs, mid-rise as the
    /// prototype refuses it, and on the way down into the seat.
    pub fn sit_toggle(&mut self) -> Result<&'static str, &'static str> {
        if self.ground_pick.is_some() {
            return Err("a ground pick is running");
        }
        if self.active.is_some() {
            return Err("a scripted move is already running");
        }
        match self.sit {
            Sit::Up => {
                if self.no_sit {
                    return Err(ROLLER_NO_SIT);
                }
                if !self.policy.has_sitstand() {
                    return Err("no sitstand policy loaded");
                }
                self.sit = Sit::Sitting;
                self.sit_settle = self.skills.sitstand_ramp_s;
                Ok("sit")
            }
            Sit::Sitting if self.sit_settle > 0.0 => Err("still sitting down"),
            Sit::Sitting => {
                self.sit = Sit::Rising {
                    remaining: self.skills.sitstand_rise_s,
                };
                Ok("stand")
            }
            Sit::Rising { .. } => Err("already standing up"),
        }
    }

    /// Engage the sit for the shutdown sequence. The caller owns the timing (sit for a few
    /// seconds, then cut torque and power off); this just puts the sitstand network in
    /// charge with the posture flag at 1.
    pub fn begin_shutdown_sit(&mut self) {
        self.sit = Sit::Sitting;
    }

    /// The robot was found sitting as torque came on: it is held where it is, and this is the seat
    /// it is in. Already settled — it did not just sit down, so standing up is not refused as
    /// "still sitting down".
    pub fn enter_seat(&mut self) {
        self.sit = Sit::Sitting;
        self.sit_settle = 0.0;
    }

    /// The robot is not in a seat after all — measured standing as the policy took over: forget
    /// the one this controller believed in, so the gait rather than the sitstand network drives.
    pub fn leave_seat(&mut self) {
        if self.sit == Sit::Sitting {
            self.sit = Sit::Up;
        }
        self.sit_settle = 0.0;
        self.auto_rise = false;
    }

    /// The robot was found sitting as the policy took over: settle into the seat with the
    /// sitstand network for the seat's settle time, then rise, then the gait.
    ///
    /// The same sequence as a rise while the robot runs, which is the one that works: there the
    /// network has held the seat for a while and rises from *its* seat with a warm history. Rising
    /// on the first tick instead started it cold, from a seat it had not chosen.
    pub fn settle_then_rise(&mut self) {
        self.sit = Sit::Sitting;
        self.sit_settle = self.skills.sitstand_ramp_s;
        self.auto_rise = true;
    }

    /// Start the feedback state from a pose the robot is holding rather than from zero.
    ///
    /// [`Self::reset`] zeroes the previous action and drops the low-pass anchor, which is right
    /// for a robot standing at home — a zero action *is* the home pose — and wrong for one held
    /// anywhere else: the network would observe "I just commanded home" from a seat, and its
    /// first targets would go out unfiltered. Here the previous action is the offset that would
    /// have produced `pose` (the sitstand network runs at action scale 1), and the filter starts
    /// from it.
    pub fn seed_from_pose(&mut self, pose: &[f64; NUM_JOINTS]) {
        self.last_action = std::array::from_fn(|j| (pose[j] - DEFAULT_POSITION[j]) as f32);
        self.previous = Some(*pose);
    }

    /// Re-encode the command for whatever is active and pick the network: which net runs this
    /// tick, the command it is fed, and the wire label.
    ///
    /// The priority chain is the prototype's, with its three one-shots now one entry: skill >
    /// ground pick > sit/rise > stand-by-magnitude > walk, and the skills themselves ordered by
    /// config. Reads the state and changes none of it, so a test can ask what a network would be
    /// fed without having one that reports it.
    fn route(
        &self,
        command: &Command,
        body_active: bool,
    ) -> (Net, Command, std::borrow::Cow<'static, str>) {
        if let Some(active) = self.active {
            // Head and body are zeroed whatever the phase — every one-shot published so far
            // declares them unused, and a policy trained with `zero_command_padding` expects
            // exactly that. Only the twist differs, and for most skills it is zero too, which is
            // what made the kick and roulade arms the same arm. The mouth command stays live:
            // every mouth-family env, tricks included, trains on a random mouth command, so a
            // skill follows `robot.mouth` like the gait does.
            let def = self.skills.skills.get(active.index);
            let twist = def.map_or([0.0; 3], |d| active.twist(d));
            let label = def.map_or(std::borrow::Cow::Borrowed("skill"), |d| {
                std::borrow::Cow::Owned(match active.phase {
                    SkillPhase::Holding => d.name.clone(),
                    SkillPhase::Unwinding => format!("{}:unwind", d.name),
                })
            });
            let c = Command {
                twist,
                mouth: command.mouth,
                ..Command::default()
            };
            (Net::Skill(active.index), c, label)
        } else if let Some(phase) = self.ground_pick {
            // The twist slots carry the phase encoding; head and body are zero-padded,
            // mirroring the training env's `zero_command_padding`. The mouth stays live, so a
            // client can close the beak on what the pick is reaching for.
            let angle = std::f64::consts::TAU * phase;
            let c = Command {
                twist: [angle.cos(), angle.sin(), 0.0],
                mouth: command.mouth,
                ..Command::default()
            };
            (Net::GroundPick, c, "ground_pick".into())
        } else {
            let mut c = *command;
            match self.sit {
                // The posture flag rides the twist vx slot: 1 = sit, 0 = stand. Head and
                // body slots stay live — the prototype keeps them in the buffer too.
                Sit::Sitting => {
                    c.twist = [1.0, 0.0, 0.0];
                    (Net::SitStand, c, "sit".into())
                }
                Sit::Rising { .. } => {
                    c.twist = [0.0; 3];
                    (Net::SitStand, c, "rise".into())
                }
                Sit::Up if self.getup => {
                    let c = Command {
                        mouth: command.mouth,
                        ..Command::default()
                    };
                    (Net::Stand, c, "stand".into())
                }
                Sit::Up => {
                    if body_active {
                        c.twist = [0.0; 3];
                    }
                    let standing = self.policy.will_stand(c.twist_magnitude())
                        || (body_active && self.policy.has_standing() && !self.stand_for_getup);
                    if standing {
                        (Net::Stand, c, "stand".into())
                    } else {
                        (Net::Walk, c, "walk".into())
                    }
                }
            }
        }
    }

    /// One tick.
    ///
    /// `body_active` says a client is holding the body-pose mode: the twist is zeroed and
    /// the standing network drives (by magnitude where it is selectable, forced where it is
    /// reserved), exactly as the prototype's B-button mode behaves.
    ///
    /// `scale_mult` multiplies the action scale — voltage adaptation, 1.0 when off.
    pub fn step(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        body_active: bool,
        dt: f64,
        scale_mult: f64,
    ) -> Result<Step, PolicyError> {
        // Expire windows first, so a tick after the deadline runs the next thing rather
        // than one more frame of a finished move — the prototype checks its timers at the
        // same point relative to inference.
        // The end of a window is a fork, as the prototype forks a roll: the button still held
        // — a request landed within the chain window — restarts it, and released hands back.
        // Only a chaining skill can take the first branch, so a kick still ends when it ends.
        if let Some(active) = self.active
            && active.remaining <= 0.0
        {
            let def = self.skills.skills.get(active.index);
            let (next, replay) = active.after_window(def);
            if replay {
                // A chained replay is a new episode even though Net is unchanged.
                self.policy.reset();
            }
            self.active = next;
        }
        if let Sit::Rising { remaining } = self.sit
            && remaining <= 0.0
        {
            self.sit = Sit::Up;
        }
        if self.auto_rise && self.sit == Sit::Sitting && self.sit_settle <= 0.0 {
            self.auto_rise = false;
            self.sit = Sit::Rising {
                remaining: self.skills.sitstand_rise_s,
            };
        }

        // A walk on footsteps is outranked by everything a gait is outranked by. Whatever starts
        // over it takes the robot as it is, like a skill started mid-stride.
        if self.active.is_some() || self.ground_pick.is_some() || self.sit != Sit::Up {
            self.drop_footsteps("another move started");
        } else if body_active {
            self.drop_footsteps("body-pose mode");
        }

        // Footsteps sit between the sit/rise and stand-by-magnitude in [`Self::route`]'s chain,
        // and are decided here because following a plan changes state and `route` changes none:
        // the drops above have already ended a walk that anything ranked higher took over, so
        // one still running is the gait's turn. The footstep target rides the twist slots; head,
        // body and mouth slots stay live, as under the gait.
        let (net, effective, label) = match self.footstep_command(command.twist, dt) {
            Some(target) => {
                let c = Command {
                    twist: target,
                    ..*command
                };
                (Net::Footsteps, c, "footsteps".into())
            }
            None => self.route(command, body_active),
        };

        let net_before = self.last_net;
        self.last_net = Some(net);

        // The layout is the network's, asked of the network about to run, so a legacy gait and a
        // mouth-family skill each see their own.
        let family = self.policy.family(net);
        let observation = Observation::build(
            family,
            &sensors.imu,
            &sensors.positions,
            &sensors.velocities,
            &DEFAULT_POSITION,
            &self.last_action,
            &effective,
        );

        let action = self.policy.infer(&observation, net)?;

        // Scale and gain follow the active state, recomputed every tick. "Standing tuning"
        // applies whenever the *effective* command is inside the standing threshold and the
        // standing network exists — which is how a kick window and the sitstand rise end up
        // at standing gain in the prototype, so they do here too.
        //
        // **Never in the seat.** The heuristic is about a robot on its feet; a seated skill's
        // slow twist (the scoot's 0.05) is not a robot standing still, and without this its gain
        // would flip with the speed someone typed and jump at the hand-over either way.
        let seated = self.sit == Sit::Sitting;
        let footstepping = matches!(net, Net::Footsteps);
        let standing_tuned = matches!(net, Net::Stand)
            || (matches!(net, Net::Skill(_) | Net::SitStand)
                && !seated
                && self.policy.will_stand(effective.twist_magnitude()));
        let (scale, gain) = match net {
            Net::Skill(index) => skill_tuning(
                &self.tuning,
                self.skills.skills.get(index).map(|d| &d.params),
                seated,
                standing_tuned,
            ),
            Net::GroundPick => (
                self.skills.ground_pick_action_scale,
                (self.tuning.gain as f64 * self.skills.ground_pick_gain_ratio).round() as u16,
            ),
            Net::SitStand => (
                // The prototype's `start_sit_toggle` pins the scale at 1.0 for the whole
                // sit/rise cycle.
                1.0,
                if standing_tuned {
                    (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16
                } else {
                    self.tuning.gain
                },
            ),
            // Never by the magnitude of its command, which is a foot placement, not a speed: a
            // step in place is inside the standing threshold and is not a robot standing still.
            Net::Footsteps => (self.tuning.footsteps_action_scale, self.tuning.gain),
            // The walking gait getting up, at the tuning it gets up at in walking mode.
            Net::Stand if self.getup => (self.tuning.getup_action_scale, self.tuning.gain),
            _ if standing_tuned => (
                self.tuning.standing_action_scale,
                (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16,
            ),
            _ => (self.tuning.action_scale, self.tuning.gain),
        };
        let scale = scale * scale_mult;

        let (mut targets, drives_mouth) = apply_action(&action, scale);
        self.last_action = feedback(&action, effective.mouth, scale);

        if let Some(previous) = self.previous {
            if let Some(alpha) = self.tuning.head_lowpass {
                for joint in HEAD_JOINTS {
                    targets[joint] = alpha * targets[joint] + (1.0 - alpha) * previous[joint];
                }
            }
            let legs_lowpass = if footstepping {
                self.tuning.footsteps_legs_lowpass
            } else {
                self.tuning.legs_lowpass
            };
            if let Some(alpha) = legs_lowpass {
                for (joint, target) in targets.iter_mut().enumerate() {
                    if HEAD_JOINTS.contains(&joint) || joint == MOUTH_INDEX {
                        continue;
                    }
                    *target = alpha * *target + (1.0 - alpha) * previous[joint];
                }
            }
        }
        // A change of network, measured: how fast the legs were moving when the robot was handed
        // over, and how far the new network's first targets are from the old one's last and from
        // where the legs are. A hand-over made standing still shows a few degrees a second. The
        // target jump is the new network's own first move, not the switch's: a footstep walk
        // starts some 40° away on an ankle from any standing robot.
        if let (Some(before), Some(previous)) = (net_before, self.previous)
            && before != net
        {
            let (joint, jump) = targets
                .iter()
                .zip(previous)
                .enumerate()
                .filter(|(joint, _)| !HEAD_JOINTS.contains(joint) && *joint != MOUTH_INDEX)
                .map(|(joint, (now, was))| (joint, (now - was).abs()))
                .fold((0, 0.0f64), |a, b| if b.1 > a.1 { b } else { a });
            // The same, against where the legs are: a target is where a joint is sent, and the
            // old network's last one may not be where it stands.
            let off = targets
                .iter()
                .zip(sensors.positions)
                .enumerate()
                .filter(|(joint, _)| !HEAD_JOINTS.contains(joint) && *joint != MOUTH_INDEX)
                .map(|(_, (now, at))| (now - at).abs())
                .fold(0.0f64, f64::max);
            let speed = sensors
                .velocities
                .iter()
                .enumerate()
                .filter(|(joint, _)| !HEAD_JOINTS.contains(joint) && *joint != MOUTH_INDEX)
                .map(|(_, v)| v.abs())
                .fold(0.0f64, f64::max);
            tracing::info!(
                from = ?before,
                to = ?net,
                leg_jump_deg = (jump.to_degrees() * 100.0).round() / 100.0,
                joint,
                from_measured_deg = (off.to_degrees() * 100.0).round() / 100.0,
                leg_speed_dps = speed.to_degrees().round(),
                "policy network switched"
            );
        }
        self.previous = Some(targets);

        // Advance the windows, after the tick that used them — the prototype advances its
        // phase after the motor write.
        if let Some(phase) = self.ground_pick.as_mut() {
            *phase += dt / self.skills.ground_pick_period;
            if *phase >= self.skills.ground_pick_end_phase {
                self.ground_pick = None;
            }
        }
        if let Some(active) = self.active.as_mut() {
            active.remaining -= dt;
            active.chain = (active.chain - dt).max(0.0);
        }
        if let Sit::Rising { remaining } = &mut self.sit {
            *remaining -= dt;
        }
        self.sit_settle = (self.sit_settle - dt).max(0.0);

        Ok(Step {
            targets,
            label,
            gain,
            busy: self.busy(),
            walking: footstepping,
            drives_mouth,
        })
    }
}

/// Targets from one policy output: home pose plus `scale` times the action, joint by joint, and
/// whether the mouth's target is the policy's.
///
/// A mouth-family action covers all 15 joints, and drives the mouth like any other when its
/// network owns it. A legacy action covers 14: the mouth stays at home here, untouched by any
/// output. Either way a mouth the policy does not own is the caller's to drive directly.
pub fn apply_action(action: &Action, scale: f64) -> ([f64; NUM_JOINTS], bool) {
    let (offsets, drives_mouth) = action.joints();
    (
        std::array::from_fn(|j| DEFAULT_POSITION[j] + scale * offsets[j] as f64),
        drives_mouth,
    )
}

/// The previous action the next observation feeds back, in joint order.
///
/// The policy's own output wherever it drives. The mouth, when the policy does not own it, gets
/// the action that would have put the mouth where it was being asked to be: `mouth` (radians from
/// home, the command this tick observed) over the scale. A legacy network has no mouth output at
/// all, and the slot matters if a mouth-family network takes over next. A mouth-family network
/// that does not own the mouth reads it every tick: the loop writes the commanded target to the
/// servo and discards the network's action 9, so the network sees its command, its mouth and its
/// own last action agree — what tracking it perfectly would look like, which is in its training
/// distribution, where a mouth the observation says nothing about would not be.
fn feedback(action: &Action, mouth: f64, scale: f64) -> [f32; NUM_JOINTS] {
    let (mut joints, drives_mouth) = action.joints();
    if !drives_mouth {
        joints[MOUTH_INDEX] = if scale.abs() > 1e-6 {
            (mouth / scale) as f32
        } else {
            0.0
        };
    }
    joints
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_control::obs::MouthOwner;

    fn footstep_controller(footsteps: &str) -> Controller {
        let fixtures =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../duck-control/tests/fixtures");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: fixtures.join("feedforward_mouth.onnx"),
                footsteps: Some(fixtures.join(footsteps)),
                footstep_planner: Some(fixtures.join("footstepnet.onnx")),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        Controller::new(policy, Tuning::default(), SkillTuning::default())
    }

    /// Feet side by side at the origin, 95 mm apart, facing +x.
    const SOLES: [Pose2; 2] = [[0.0, 0.0475, 0.0], [0.0, -0.0475, 0.0]];

    fn footstep_tick(controller: &mut Controller, twist: [f64; 3]) {
        let command = Command {
            twist,
            ..Default::default()
        };
        // As the loop does: the clock, then the policy.
        controller.footsteps_elapsed(0.02);
        controller
            .step(
                &duck_control::Sensors::default(),
                &command,
                false,
                0.02,
                1.0,
            )
            .unwrap();
    }

    /// A goal runs the footstep net with a target in the twist slot, publishes what the console
    /// draws, and a touchdown on the goal ends it: the walk a robot test starts with.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_goal_is_walked_on_the_footstep_net_and_ends_at_a_touchdown() {
        let mut controller = footstep_controller("feedforward_mouth.onnx");
        assert!(controller.has_footsteps());
        assert!(
            controller.footsteps_state().is_none(),
            "nothing to draw at rest"
        );

        // One step ahead for the stance: within reach of a single swing and its squaring.
        controller.set_odometry(Some((0, SOLES, 0.0)));
        controller
            .start_goal([0.04, 0.0, 0.0], None, false)
            .unwrap();
        footstep_tick(&mut controller, [0.0; 3]);
        assert!(controller.footstepping());
        let view = controller.footsteps_state().unwrap();
        assert_eq!(view.mode, "goal");
        assert_eq!(view.support, proto::FootSide::Left);
        assert!(view.goal.is_some() && view.done.is_none());
        assert!(view.target[0] > 0.0, "the swing foot is sent forward");

        // Land every swing where it was sent. The walk ends, and says so.
        let mut soles = SOLES;
        let mut support = 0;
        for _ in 0..40 {
            let Some(view) = controller.footsteps_state().filter(|v| v.done.is_none()) else {
                break;
            };
            soles[1 - support] = view.target;
            support = 1 - support;
            controller.set_odometry(Some((support, soles, 0.0)));
            footstep_tick(&mut controller, [0.0; 3]);
        }
        assert!(!controller.footstepping());
        let done = controller.footsteps_state().unwrap().done.unwrap();
        assert_eq!(done.outcome, "reached");
        assert!(done.miss_mm.unwrap() < 25.0, "{done:?}");
        // The heading is read once the trunk has stopped swaying, and the block then goes away.
        assert!(done.settling);
        for _ in 0..(crate::footsteps::SETTLE_S / 0.02) as usize + 2 {
            footstep_tick(&mut controller, [0.0; 3]);
        }
        assert!(!controller.footsteps_state().unwrap().done.unwrap().settling);
        for _ in 0..(crate::footsteps::LINGER_S / 0.02) as usize {
            footstep_tick(&mut controller, [0.0; 3]);
        }
        assert!(controller.footsteps_state().is_none());
    }

    /// The stick is the way out, and so is losing the estimate: a walk on footsteps never
    /// outlives either.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_stick_or_a_lost_estimate_ends_the_walk() {
        let mut controller = footstep_controller("feedforward_mouth.onnx");
        controller.set_odometry(Some((0, SOLES, 0.0)));
        controller.start_goal([0.3, 0.0, 0.0], None, false).unwrap();
        footstep_tick(&mut controller, [0.0; 3]);
        assert!(controller.footstepping());
        footstep_tick(&mut controller, [0.2, 0.0, 0.0]);
        assert!(!controller.footstepping());
        let done = controller.footsteps_state().unwrap().done.unwrap();
        assert_eq!(done.outcome, "cancelled");

        controller.start_goal([0.3, 0.0, 0.0], None, false).unwrap();
        footstep_tick(&mut controller, [0.0; 3]);
        assert!(controller.footstepping());
        controller.set_odometry(None);
        footstep_tick(&mut controller, [0.0; 3]);
        assert!(!controller.footstepping());
    }

    /// **An aimed skill and a walk on footsteps, both ways.** A skill asked for with a twist ends
    /// the walk and runs on that twist — the footstep target that was riding the twist slots is
    /// not what it reads. A walk asked for while the skill runs is refused. And when the skill is
    /// over nothing resumes and nothing is left of the aim: the next walk plans its own target.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn an_aimed_skill_ends_a_walk_and_a_walk_never_reads_its_aim() {
        let fixtures =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../duck-control/tests/fixtures");
        let net = fixtures.join("feedforward_mouth.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net.clone(),
                skills: vec![net.clone()],
                footsteps: Some(net),
                footstep_planner: Some(fixtures.join("footstepnet.onnx")),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let mut c = Controller::new(
            policy,
            Tuning::default(),
            SkillTuning {
                skills: vec![robotd_params::SkillDef {
                    name: "object-grasp".into(),
                    duration: 0.1,
                    command: STORED,
                    command_min: Some(RANGE.0),
                    command_max: Some(RANGE.1),
                    ..Default::default()
                }],
                ..SkillTuning::default()
            },
        );
        c.set_odometry(Some((0, SOLES, 0.0)));
        c.start_goal([0.3, 0.0, 0.0], None, false).unwrap();
        footstep_tick(&mut c, [0.0; 3]);
        assert!(c.footstepping());

        assert_eq!(c.start_skill(0, Some(AIM)), Ok(true));
        footstep_tick(&mut c, [0.0; 3]);
        assert!(!c.footstepping(), "the skill took the robot");
        assert_eq!(
            c.footsteps_state().unwrap().done.unwrap().outcome,
            "cancelled"
        );
        let (net, fed, _) = c.route(&Command::default(), false);
        assert_eq!((net, fed.twist), (Net::Skill(0), AIM));
        assert!(c.start_goal([0.3, 0.0, 0.0], None, false).is_err());

        for _ in 0..10 {
            footstep_tick(&mut c, [0.0; 3]);
        }
        assert!(
            c.active.is_none() && !c.footstepping(),
            "the walk does not resume"
        );
        c.start_goal([0.3, 0.0, 0.0], None, false).unwrap();
        footstep_tick(&mut c, [0.0; 3]);
        assert_eq!(c.last_net, Some(Net::Footsteps));
        let target = c.footsteps_state().unwrap().target;
        assert!((target[0] - AIM[0]).abs() > 1e-6 || (target[1] - AIM[1]).abs() > 1e-6);
        // And the skill, asked for again without a twist, is back on its stored constant.
        assert_eq!(c.start_skill(0, None), Ok(true));
        footstep_tick(&mut c, [0.0; 3]);
        assert_eq!(c.route(&Command::default(), false).1.twist, STORED);
    }

    /// October's footstep policy is still what the Hub repo serves under the same file name: a
    /// 61 -> 14 network for the pre-CAD robot. It is refused at load and the robot walks
    /// without footsteps, rather than run on a body it was not trained for.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_legacy_footstep_policy_is_not_loaded() {
        let controller = footstep_controller("feedforward.onnx");
        assert!(!controller.has_footsteps());
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn recurrent_memory_resets_with_controller_feedback() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/lstm.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: path,
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let mut controller = Controller::new(policy, Tuning::default(), SkillTuning::default());
        let sensors = duck_control::Sensors::default();
        let command = Command::default();
        let first = controller
            .step(&sensors, &command, false, 0.02, 1.0)
            .unwrap()
            .targets;
        let next = controller
            .step(&sensors, &command, false, 0.02, 1.0)
            .unwrap()
            .targets;
        assert_ne!(first, next);
        controller.reset();
        assert_eq!(
            first,
            controller
                .step(&sensors, &command, false, 0.02, 1.0)
                .unwrap()
                .targets
        );
    }

    /// **The pose rule, every case**, without a network — so CI covers what the ignored
    /// controller tests cover on a machine with ONNX Runtime.
    #[test]
    fn pose_blocks_every_seat_and_entry() {
        use EntryPose::{Seated, Standing};
        let cases = [
            (Seat::Up, Standing, None),
            (Seat::Up, Seated, Some(STANDING)),
            (Seat::SittingDown, Standing, Some(SITTING)),
            (Seat::SittingDown, Seated, Some("still sitting down")),
            (Seat::Seated, Standing, Some(SITTING)),
            (Seat::Seated, Seated, None),
            (Seat::Rising, Standing, Some("the robot is standing up")),
            (Seat::Rising, Seated, Some("the robot is standing up")),
        ];
        for (seat, entry, expected) in cases {
            assert_eq!(pose_blocks(seat, entry), expected, "{seat:?} / {entry:?}");
        }
    }

    /// The byte the loop publishes reads back as the seat it was, and `sitting` on the wire is
    /// the seat or the way into it.
    #[test]
    fn a_seat_survives_the_byte_and_says_whether_it_sits() {
        for seat in [Seat::Up, Seat::SittingDown, Seat::Seated, Seat::Rising] {
            assert_eq!(Seat::from_u8(seat.as_u8()), seat);
        }
        assert!(Seat::SittingDown.is_sitting() && Seat::Seated.is_sitting());
        assert!(!Seat::Up.is_sitting() && !Seat::Rising.is_sitting());
    }

    /// **A seated skill runs at the seat's tuning, whatever its twist**: scale 1.0 and full gain,
    /// what the sitstand network holds the seat at — not the standing heuristic, which would make
    /// the scoot's gain depend on the speed someone typed. Its own overrides still win.
    #[test]
    fn a_seated_skill_runs_at_the_seats_tuning() {
        let t = Tuning::default();
        assert_eq!(skill_tuning(&t, None, true, false), (1.0, 200));
        // Standing, unchanged: standing tuning inside the threshold, the gait's outside it.
        assert_eq!(skill_tuning(&t, None, false, true), (1.0, 160));
        assert_eq!(skill_tuning(&t, None, false, false), (0.9, 200));
        let own = robotd_params::SkillOverrides {
            action_scale: Some(0.8),
            gain_ratio: Some(0.5),
        };
        assert_eq!(skill_tuning(&t, Some(&own), true, false), (0.8, 100));
        assert_eq!(skill_tuning(&t, Some(&own), false, true), (0.8, 100));
    }

    /// The prototype's **current alpha configuration** — its built-in defaults, which the
    /// installer deliberately passes no flags to override. The filters are ON at the values
    /// the policies are trained with; changing any of these silently changes how the robot
    /// moves relative to the thing it replaces.
    #[test]
    fn the_defaults_match_the_prototype() {
        let t = Tuning::default();
        assert_eq!(t.action_scale, 0.9);
        assert_eq!(t.standing_action_scale, 1.0);
        assert_eq!(t.standing_gain_ratio, 0.8);
        assert_eq!(
            t.head_lowpass,
            Some(0.5),
            "trained with ACTION_LOW_PASS_HEAD_ALPHA"
        );
        assert_eq!(
            t.legs_lowpass,
            Some(0.7),
            "trained with ACTION_LOW_PASS_LEG_ALPHA"
        );

        let s = SkillTuning::default();
        assert_eq!(s.ground_pick_period, 4.0);
        assert_eq!(s.ground_pick_end_phase, 0.7);
        assert_eq!(s.ground_pick_action_scale, 1.0);
        assert_eq!(s.ground_pick_gain_ratio, 1.0);
        assert_eq!(s.sitstand_rise_s, 1.0);
        assert_eq!(s.sitstand_ramp_s, 2.0);
        // The one-shots' numbers live with the skills now — `robotd_params` owns the built-in
        // three and asserts their durations, and this struct simply carries the resolved list.
        assert!(
            s.skills.is_empty(),
            "a bare tuning has no skills of its own"
        );
    }

    /// Standing must drop the gain. Running the standing policy at walking stiffness is a
    /// visibly different robot, and the ratio is the prototype's.
    #[test]
    fn standing_softens_the_gain() {
        let t = Tuning::default();
        let standing_gain = (t.gain as f64 * t.standing_gain_ratio).round() as u16;
        assert_eq!(standing_gain, 160);
        assert!(standing_gain < t.gain);
    }

    /// The ground pick ends at 70% of its cycle — ending at 100% replays the reach on the
    /// way out, which is the prototype bug the 0.7 cutoff fixed there. The cutoff and the rise
    /// come from the set's manifest now; these are what a board with no manifest gets.
    #[test]
    fn the_ground_pick_cutoff_is_the_prototypes() {
        assert_eq!(robotd_params::DEFAULT_GROUND_PICK_END_PHASE, 0.7);
        assert_eq!(robotd_params::DEFAULT_SITSTAND_RISE_S, 1.0);
    }

    /// A controller with every slot loaded — the feedforward fixture stands in for each net, which
    /// is all the gating needs — and three skills: a kick that does not chain, a roll that does,
    /// and a scoot that starts seated.
    fn full_controller() -> Controller {
        let net = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/feedforward.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net.clone(),
                sitstand: Some(net.clone()),
                ground_pick: Some(net.clone()),
                skills: vec![net.clone(), net.clone(), net],
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let skill = |name: &str, duration: f64, chain: bool| robotd_params::SkillDef {
            name: name.to_owned(),
            duration,
            chain,
            ..Default::default()
        };
        Controller::new(
            policy,
            Tuning::default(),
            SkillTuning {
                skills: vec![
                    skill("kick_left", 0.5, false),
                    skill("roulade", 1.0, true),
                    robotd_params::SkillDef {
                        entry_pose: EntryPose::Seated,
                        ..skill("scoot", 1.0, false)
                    },
                ],
                ..SkillTuning::default()
            },
        )
    }

    /// A roller controller as `robotd` builds one with `roller_getup`: a standing network kept
    /// for getting up, reserved from command magnitude and from body pose.
    fn roller_controller(with_getup: bool) -> Controller {
        let net = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/feedforward.onnx");
        let mut policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net.clone(),
                stand: with_getup.then(|| net.clone()),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        policy.set_standing_disabled(true);
        let mut c = Controller::new(
            policy,
            Tuning {
                action_scale: 0.8,
                getup_action_scale: 0.9,
                ..Tuning::default()
            },
            SkillTuning::default(),
        );
        c.reserve_stand_for_getup();
        c
    }

    /// **A roller getting up runs the walking gait at a zero command**, whatever the client
    /// sends — the gait asked to move on wheels would try to walk — and the roller network has
    /// the robot back, with the client's command, the moment the get-up ends.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_roller_getting_up_runs_the_standing_network_at_zero_command() {
        let mut c = roller_controller(true);
        let client = Command {
            twist: [0.3, 0.0, 0.2],
            head: [0.3; 4],
            mouth: 0.5,
            ..Command::default()
        };
        assert_eq!(c.route(&client, false).0, Net::Walk);

        c.set_getup(true);
        let (net, command, label) = c.route(&client, false);
        assert_eq!((net, label.as_ref()), (Net::Stand, "stand"));
        assert_eq!(command.twist, [0.0; 3]);
        assert_eq!(command.head, [0.0; 4]);
        assert_eq!(command.mouth, 0.5, "the mouth stays live");

        c.set_getup(false);
        let (net, command, _) = c.route(&client, false);
        assert_eq!((net, command.twist), (Net::Walk, client.twist));
    }

    /// Body pose on a roller is the roller network at zero twist, as it was before the roller
    /// carried a standing network: the get-up network is for getting up only.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn body_pose_on_a_roller_does_not_reach_the_getup_network() {
        let c = roller_controller(true);
        assert_eq!(c.route(&Command::default(), true).0, Net::Walk);
        assert_eq!(
            c.route(
                &Command {
                    twist: [0.0; 3],
                    ..Command::default()
                },
                false
            )
            .0,
            Net::Walk,
            "nor does a zero twist"
        );
    }

    /// A roller asked to sit refuses, in the words `robot.do` uses — the loop's own guard, for
    /// what does not go through `robot.do` (an emotion that sits).
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_roller_controller_refuses_to_sit() {
        let mut c = roller_controller(true);
        c.forbid_sitting();
        assert_eq!(c.sit_toggle(), Err(ROLLER_NO_SIT));
        assert!(!c.is_sitting());
    }

    /// Without a network to get up with, asking to get up changes nothing.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn getup_without_a_standing_network_is_a_no_op() {
        let mut c = roller_controller(false);
        assert!(!c.can_get_up());
        c.set_getup(true);
        assert_eq!(c.route(&Command::default(), false).0, Net::Walk);
    }

    fn tick(controller: &mut Controller, seconds: f64) {
        let sensors = duck_control::Sensors::default();
        for _ in 0..(seconds / 0.02).round() as usize {
            controller
                .step(&sensors, &Command::default(), false, 0.02, 1.0)
                .unwrap();
        }
    }

    /// **Nothing starts from the seat but standing up.** A kick or a pick from a sitting robot
    /// throws it over.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_seated_robot_refuses_every_move_but_standing_up() {
        let mut c = full_controller();
        assert_eq!(c.sit_toggle(), Ok("sit"));
        tick(&mut c, 3.0);
        assert!(c.is_sitting());

        assert!(c.start_ground_pick().is_err());
        assert!(c.start_skill(0, None).is_err(), "no kick from the seat");
        assert!(
            c.start_skill(1, None).is_err(),
            "no roll out of the seat either"
        );
        assert!(c.is_sitting() && !c.busy(), "and the seat is untouched");

        assert_eq!(c.sit_toggle(), Ok("stand"));
        assert!(c.start_ground_pick().is_err(), "not while it rises");
        tick(&mut c, 1.1);
        assert_eq!(c.start_ground_pick(), Ok(()), "standing again, it may");
    }

    /// **A seated skill starts from a settled seat and ends in it.** Not on the way down, and the
    /// seat is the seat again afterwards — the sitstand network holds it, and standing up is still
    /// the sit toggle's.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_seated_skill_runs_from_the_seat_and_hands_it_back() {
        let mut c = full_controller();
        assert_eq!(c.sit_toggle(), Ok("sit"));
        tick(&mut c, 1.0);
        assert!(
            c.start_skill(2, None).is_err(),
            "not while still sitting down"
        );
        tick(&mut c, 2.0);

        assert_eq!(c.start_skill(2, None), Ok(true), "from the settled seat");
        assert!(
            c.start_skill(0, None).is_err(),
            "and it is still one move at a time"
        );
        assert!(c.sit_toggle().is_err(), "no standing up out of it");
        tick(&mut c, 0.1);
        assert_eq!(c.driving(), Some(Driving::Skill("scoot".into())));
        assert!(c.is_sitting() && c.busy());

        tick(&mut c, 1.0);
        assert!(!c.busy(), "it has ended");
        assert_eq!(c.driving(), Some(Driving::Seated), "back in the seat");
        assert!(
            c.start_skill(0, None).is_err(),
            "which still refuses a kick"
        );
        assert_eq!(c.sit_toggle(), Ok("stand"));
    }

    /// **A seated skill is refused standing**, the mirror of a kick refused from the seat: a
    /// standing robot is the pose it was never trained from. Mid-rise too.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_seated_skill_is_refused_standing() {
        let mut c = full_controller();
        assert_eq!(c.start_skill(2, None), Err(STANDING));
        assert!(!c.busy());

        c.enter_seat();
        assert_eq!(c.sit_toggle(), Ok("stand"));
        assert!(c.start_skill(2, None).is_err(), "not while it rises");
    }

    /// The glide down into the seat is a move too: standing up halfway down is refused.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn sitting_down_cannot_be_cut_short() {
        let mut c = full_controller();
        assert_eq!(c.sit_toggle(), Ok("sit"));
        tick(&mut c, 1.0);
        assert!(c.sit_toggle().is_err());
        tick(&mut c, 1.1);
        assert_eq!(c.sit_toggle(), Ok("stand"));
    }

    /// The twist a run holds on is the request's when it gave one and the definition's when it
    /// did not; the unwind is the definition's either way. No network needed to say so.
    #[test]
    fn a_skill_holds_on_the_requested_twist_and_unwinds_on_its_own() {
        let def = robotd_params::SkillDef {
            name: "object-grasp".into(),
            duration: 3.0,
            command: [0.10, 0.0, 0.0],
            unwind: [0.0, 0.0, 0.5],
            unwind_s: 1.0,
            ..Default::default()
        };
        let run = |phase, command| ActiveSkill {
            index: 0,
            phase,
            remaining: 1.0,
            chain: 0.0,
            command,
        };
        let aim = [0.11, -0.02, 0.0];
        assert_eq!(run(SkillPhase::Holding, Some(aim)).twist(&def), aim);
        assert_eq!(run(SkillPhase::Holding, None).twist(&def), def.command);
        assert_eq!(
            run(SkillPhase::Unwinding, Some(aim)).twist(&def),
            def.unwind
        );
        assert_eq!(run(SkillPhase::Unwinding, None).twist(&def), def.unwind);
    }

    /// **A chained replay keeps the run's twist, and the window logic needs no network to say
    /// so.** Hold → replay while the button is held, aimed where the run was; hold → unwind →
    /// done for a skill that unwinds; and a skill that does not chain simply ends.
    #[test]
    fn a_chained_replay_keeps_the_aim_and_an_unwind_ends_the_run() {
        let def = |chain: bool, unwind_s: f64| robotd_params::SkillDef {
            name: "aimed".into(),
            duration: 1.0,
            chain,
            unwind_s,
            ..Default::default()
        };
        let aim = Some([0.11, -0.02, 0.0]);
        let held = ActiveSkill {
            index: 0,
            phase: SkillPhase::Holding,
            remaining: 0.0,
            chain: CHAIN_WINDOW,
            command: aim,
        };

        let (next, replay) = held.after_window(Some(&def(true, 0.0)));
        let next = next.expect("the button is held");
        assert!(replay, "a new episode");
        assert_eq!((next.phase, next.remaining), (SkillPhase::Holding, 1.0));
        assert_eq!(next.command, aim, "aimed where the run was");
        assert_eq!(
            next.chain, 0.0,
            "and it takes another press to go round again"
        );

        // Released, or not a chaining skill: it ends, and nothing is replayed.
        let released = ActiveSkill { chain: 0.0, ..held };
        assert!(matches!(
            released.after_window(Some(&def(true, 0.0))),
            (None, false)
        ));
        assert!(matches!(
            held.after_window(Some(&def(false, 0.0))),
            (None, false)
        ));

        // A skill that unwinds comes back first — still carrying the aim, which the unwind
        // twist ignores — and is finished after, held button or not.
        let (unwinding, replay) = held.after_window(Some(&def(true, 0.5)));
        let unwinding = unwinding.expect("it unwinds");
        assert!(!replay);
        assert_eq!(
            (unwinding.phase, unwinding.remaining),
            (SkillPhase::Unwinding, 0.5)
        );
        assert!(matches!(
            unwinding.after_window(Some(&def(true, 0.5))),
            (None, false)
        ));
    }

    /// **The check at the start is the one that counts.** `robot.do` asks the published
    /// configuration; a reload can land before the loop takes the request, narrowing the range,
    /// removing it, or putting another skill at that index. Whatever the door said, a twist the
    /// skill now in front of the loop does not take is not started on — and not started on the
    /// stored constant instead either.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_command_the_skill_no_longer_takes_is_refused_at_the_start() {
        let mut c = aimed_controller();
        for outside in [[1.0, 0.0, 0.0], [0.10, 0.5, 0.0], [0.10, 0.0, 0.2]] {
            assert_eq!(c.start_skill(0, Some(outside)), Err(AIM_REFUSED));
            assert!(c.aim_refusal(0, outside).is_some());
            assert!(!c.busy(), "nothing started: {outside:?}");
        }
        // The reload that took the range away: no range, no command.
        c.skills.skills[0].command_min = None;
        c.skills.skills[0].command_max = None;
        assert_eq!(c.start_skill(0, Some(AIM)), Err(AIM_REFUSED));
        assert!(
            c.aim_refusal(0, AIM)
                .unwrap()
                .contains("declares no command range")
        );
        assert!(!c.busy());
        assert_eq!(c.start_skill(0, None), Ok(true), "plainly, it still runs");
    }

    /// **A chaining skill in flight is not re-aimed, and does not swallow the attempt.** The
    /// same twist again is the held button; a different one is refused, so it is neither run nor
    /// counted as a refresh that would replay the old aim under a new request's name.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_running_chain_refuses_a_different_aim_and_takes_the_same_one() {
        let mut c = aimed_controller();
        c.skills.skills[0].chain = true;
        assert_eq!(c.start_skill(0, Some(AIM)), Ok(true));
        assert_eq!(c.start_skill(0, Some(AIM)), Ok(false), "held");
        assert_eq!(c.start_skill(0, None), Ok(false), "a pad holding it");

        c.active.as_mut().unwrap().chain = 0.0;
        assert_eq!(c.start_skill(0, Some([0.07, 0.01, 0.0])), Err(AIM_MID_RUN));
        assert_eq!(c.active.unwrap().chain, 0.0, "not a refresh");
        assert_eq!(fed(&c).0, AIM, "and the run in flight keeps its own");
    }

    /// A controller with one skill that reads its twist as a place — the object grasp's shape:
    /// a stored constant, and an unwind that is neither it nor zero, so each is recognisable.
    fn aimed_controller() -> Controller {
        let net = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/feedforward.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net.clone(),
                skills: vec![net],
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        Controller::new(
            policy,
            Tuning::default(),
            SkillTuning {
                skills: vec![robotd_params::SkillDef {
                    name: "object-grasp".into(),
                    duration: 0.5,
                    command: STORED,
                    command_min: Some(RANGE.0),
                    command_max: Some(RANGE.1),
                    unwind: UNWIND,
                    unwind_s: 0.2,
                    ..Default::default()
                }],
                ..SkillTuning::default()
            },
        )
    }

    const STORED: [f64; 3] = [0.10, 0.0, 0.0];
    const UNWIND: [f64; 3] = [0.0, 0.0, 0.5];
    const AIM: [f64; 3] = [0.11, -0.02, 0.0];
    const RANGE: ([f64; 3], [f64; 3]) = ([0.05, -0.05, 0.0], [0.15, 0.05, 0.0]);

    /// What the network about to run would be fed, and under which label — the command
    /// [`Controller::step`] builds its observation from. A client twist that is none of the
    /// skill's, and a head command, so that a pass means the skill's command replaced them.
    fn fed(c: &Controller) -> ([f64; 3], String, [f64; 4]) {
        let client = Command {
            twist: [0.3, 0.3, 0.3],
            head: [0.3; 4],
            ..Command::default()
        };
        let (net, command, label) = c.route(&client, false);
        assert_eq!(net, Net::Skill(0));
        (command.twist, label.into_owned(), command.head)
    }

    /// **A twist given with the request is what the skill's network reads while it holds** —
    /// every tick of the hold, in the observation's twist slots — and it is gone when the run is.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_requested_command_replaces_the_stored_one_for_that_run_only() {
        let mut c = aimed_controller();
        let sensors = duck_control::Sensors::default();

        assert_eq!(c.start_skill(0, Some(AIM)), Ok(true));
        let (twist, label, head) = fed(&c);
        assert_eq!((twist, label.as_str()), (AIM, "object-grasp"));
        assert_eq!(
            head, [0.0; 4],
            "head and body stay zeroed, as for any skill"
        );
        // The whole hold, not its first tick — and what `route` says is what `step` ran on.
        for _ in 0..20 {
            let step = c
                .step(&sensors, &Command::default(), false, 0.02, 1.0)
                .unwrap();
            assert_eq!(step.label, "object-grasp");
            assert_eq!(fed(&c).0, AIM);
        }
        // The observation itself, built as `step` builds it: the aim is in its command block,
        // where the stored constant would otherwise be.
        let (net, command, _) = c.route(&Command::default(), false);
        let observation = Observation::build(
            c.policy.family(net),
            &sensors.imu,
            &sensors.positions,
            &sensors.velocities,
            &DEFAULT_POSITION,
            &c.last_action,
            &command,
        );
        let holds = |twist: [f64; 3]| {
            let twist = twist.map(|v| v as f32);
            observation.as_slice().windows(3).any(|w| w == twist)
        };
        assert!(holds(AIM), "the observation carries the aim");
        assert!(!holds(STORED), "and not the stored constant");

        // The unwind is the definition's, wherever the hold was aimed.
        tick(&mut c, 0.12);
        let (twist, label, _) = fed(&c);
        assert_eq!((twist, label.as_str()), (UNWIND, "object-grasp:unwind"));
        tick(&mut c, 0.3);
        assert!(!c.busy(), "the run has ended");

        // The next run, asked for without one, is back on the stored constant.
        assert_eq!(c.start_skill(0, None), Ok(true));
        assert_eq!(fed(&c).0, STORED);
    }

    /// No twist with the request is the stored constant, hold and unwind — what every button
    /// press is, and what every run was before a request could carry one.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn without_a_requested_command_a_skill_holds_on_its_stored_one() {
        let mut c = aimed_controller();
        assert_eq!(c.start_skill(0, None), Ok(true));
        assert_eq!(fed(&c).0, STORED);
        tick(&mut c, 0.3);
        assert_eq!(fed(&c).0, STORED);
        tick(&mut c, 0.3);
        let (twist, label, _) = fed(&c);
        assert_eq!((twist, label.as_str()), (UNWIND, "object-grasp:unwind"));
    }

    /// **One move at a time.** No kick inside a pick, no pick inside a kick, no sit inside
    /// either, and a chaining skill no longer preempts a kick's tail.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_move_in_flight_blocks_every_other() {
        let mut c = full_controller();
        assert_eq!(c.start_ground_pick(), Ok(()));
        assert!(c.start_skill(0, None).is_err(), "no kick during a pick");
        assert!(c.sit_toggle().is_err(), "no sit during a pick");
        tick(&mut c, 3.0);
        assert!(!c.busy(), "the pick has ended");

        assert_eq!(c.start_skill(0, None), Ok(true));
        assert!(c.start_ground_pick().is_err(), "no pick during a kick");
        assert!(
            c.start_skill(1, None).is_err(),
            "no roll cutting into a kick"
        );
        assert!(c.sit_toggle().is_err(), "no sit during a kick");
        tick(&mut c, 0.6);

        // The held button is still the held button: a chaining skill refreshes itself.
        assert_eq!(c.start_skill(1, None), Ok(true));
        assert_eq!(
            c.start_skill(1, None),
            Ok(false),
            "a hold, not a second move"
        );
    }

    /// A seat found at torque-on is already settled: it refuses moves like any seat, and stands
    /// up at once rather than as "still sitting down".
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_seat_found_at_torque_on_is_settled() {
        let mut c = full_controller();
        c.enter_seat();
        assert!(c.is_sitting());
        assert!(c.start_ground_pick().is_err(), "no pick from it");
        assert_eq!(c.sit_toggle(), Ok("stand"), "no settle to wait out");
    }

    /// Found sitting at the start: it sits (settles) first, refusing everything meanwhile, then
    /// rises by itself and ends standing.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_seat_found_at_the_start_settles_then_rises_by_itself() {
        let mut c = full_controller();
        c.settle_then_rise();
        tick(&mut c, 1.0);
        assert!(c.is_sitting(), "still settling");
        assert!(c.sit_toggle().is_err(), "no toggling mid-settle");
        tick(&mut c, 1.1);
        assert!(!c.is_sitting() && c.busy(), "rising by itself");
        tick(&mut c, 1.1);
        assert!(!c.is_sitting() && !c.busy(), "standing: the gait has it");
    }

    /// **The applier follows the action's family.** Fifteen outputs drive every joint, the mouth
    /// at index 9 among them — the mouth only if the network owns it; fourteen skip the mouth —
    /// every joint after it moves up one — and leave it at home, whatever the outputs say, for the
    /// loop to drive directly.
    #[test]
    fn the_applier_maps_15_actions_with_the_mouth_and_14_around_it() {
        let scale = 0.5;
        let mouth: [f32; 15] = std::array::from_fn(|i| i as f32 + 1.0);
        let (_, drives_mouth) = apply_action(&Action::from(mouth), scale);
        assert!(!drives_mouth, "undeclared: the loop's");
        let owned = Action::from(mouth).with_mouth_owner(MouthOwner::Policy);
        let (targets, drives_mouth) = apply_action(&owned, scale);
        assert!(drives_mouth);
        for j in 0..NUM_JOINTS {
            let want = DEFAULT_POSITION[j] + scale * (j as f64 + 1.0);
            assert!((targets[j] - want).abs() < 1e-9, "joint {j}");
        }
        assert!(
            (targets[MOUTH_INDEX] - 5.0).abs() < 1e-9,
            "the mouth is applied"
        );

        let legacy: [f32; 14] = std::array::from_fn(|i| i as f32 + 1.0);
        let (targets, drives_mouth) = apply_action(&Action::from(legacy), scale);
        assert!(!drives_mouth);
        assert_eq!(
            targets[MOUTH_INDEX], DEFAULT_POSITION[MOUTH_INDEX],
            "no output reaches the mouth"
        );
        assert!((targets[8] - (DEFAULT_POSITION[8] + scale * 9.0)).abs() < 1e-9);
        assert!((targets[10] - (DEFAULT_POSITION[10] + scale * 10.0)).abs() < 1e-9);
        assert!((targets[14] - (DEFAULT_POSITION[14] + scale * 14.0)).abs() < 1e-9);
    }

    /// The previous action fed back is the policy's own output wherever it drives. A legacy
    /// network has none for the mouth, and a mouth-family one that does not own it has its action
    /// 9 discarded; either way the slot carries the action that would have put the mouth where it
    /// was asked to be — the mouth the loop actually wrote.
    #[test]
    fn the_feedback_carries_the_mouth_across_a_family_switch() {
        let legacy = Action::from([1.0f32; 14]);
        let fed = feedback(&legacy, 0.3, 0.5);
        assert!((fed[MOUTH_INDEX] - 0.6).abs() < 1e-6);
        assert!(
            fed.iter()
                .enumerate()
                .all(|(j, v)| j == MOUTH_INDEX || *v == 1.0)
        );
        assert_eq!(
            feedback(&legacy, 0.3, 0.0)[MOUTH_INDEX],
            0.0,
            "no scale, no division"
        );

        let mouth: [f32; 15] = std::array::from_fn(|i| i as f32);
        assert_eq!(
            feedback(
                &Action::from(mouth).with_mouth_owner(MouthOwner::Policy),
                0.3,
                0.5
            ),
            mouth,
            "its own output"
        );
        let fed = feedback(&Action::from(mouth), 0.3, 0.5);
        assert!(
            (fed[MOUTH_INDEX] - 0.6).abs() < 1e-6,
            "not its mouth: the commanded one, not its action 9"
        );
        assert!(
            fed.iter()
                .enumerate()
                .all(|(j, v)| j == MOUTH_INDEX || *v == mouth[j])
        );
    }

    /// A legacy walk and a mouth-owning stand in one controller — the swap the runtime does every
    /// time the stick returns to zero. The mouth command reaches `obs[64]` only for the mouth
    /// network (its fixture's action 9 *is* `obs[64]`), that network drives the mouth servo, and
    /// the legacy one hands the mouth back to the loop: the same command, only who applies it
    /// changes.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn each_family_applies_the_mouth_its_own_way_and_a_switch_keeps_the_command() {
        let fixture = |name: &str| {
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join(format!("../duck-control/tests/fixtures/{name}.onnx"))
        };
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: fixture("feedforward"),
                stand: Some(fixture("mouth_policy_owned")),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let tuning = Tuning {
            head_lowpass: None,
            legs_lowpass: None,
            ..Tuning::default()
        };
        let mut c = Controller::new(policy, tuning, SkillTuning::default());
        let sensors = duck_control::Sensors::default();
        let walking = Command {
            twist: [0.3, 0.0, 0.0],
            mouth: 0.4,
            ..Command::default()
        };
        let standing = Command {
            twist: [0.0; 3],
            ..walking
        };

        let step = c.step(&sensors, &walking, false, 0.02, 1.0).unwrap();
        assert!(
            !step.drives_mouth,
            "the legacy walk leaves the mouth to the loop"
        );
        assert_eq!(step.targets[MOUTH_INDEX], DEFAULT_POSITION[MOUTH_INDEX]);

        let step = c.step(&sensors, &standing, false, 0.02, 1.0).unwrap();
        assert_eq!(step.label, "stand");
        assert!(step.drives_mouth, "the mouth-owning stand drives it");
        let want = DEFAULT_POSITION[MOUTH_INDEX] + tuning.standing_action_scale * 0.4;
        assert!(
            (step.targets[MOUTH_INDEX] - want).abs() < 1e-6,
            "the command reached obs[64] and action 9 reached the servo: {}",
            step.targets[MOUTH_INDEX]
        );

        // Out of range, the command the network sees is clamped to the mouth's travel.
        let wide = Command {
            mouth: 5.0,
            ..standing
        };
        let step = c.step(&sensors, &wide, false, 0.02, 1.0).unwrap();
        let want = tuning.standing_action_scale * duck_control::model::MOUTH_OPEN;
        assert!((step.targets[MOUTH_INDEX] - want).abs() < 1e-6);

        let step = c.step(&sensors, &walking, false, 0.02, 1.0).unwrap();
        assert!(!step.drives_mouth, "and back: the loop has the mouth again");
    }

    /// **A mouth-family network that does not claim the mouth only observes it** — every export
    /// to date. The loop has the servo; the network sees the command it is given, and the mouth
    /// fed back as its last action is the commanded one, not its own action 9.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn an_undeclared_mouth_family_network_leaves_the_mouth_to_the_loop() {
        let net = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/mouth_v1_tagged.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net,
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let tuning = Tuning {
            head_lowpass: None,
            legs_lowpass: None,
            ..Tuning::default()
        };
        let mut c = Controller::new(policy, tuning, SkillTuning::default());
        let sensors = duck_control::Sensors::default();
        let command = Command {
            twist: [0.3, 0.0, 0.0],
            mouth: 0.4,
            ..Command::default()
        };
        let step = c.step(&sensors, &command, false, 0.02, 1.0).unwrap();
        assert_eq!(step.label, "walk");
        assert!(!step.drives_mouth, "the loop writes the mouth");
        let fed = c.last_action[MOUTH_INDEX] as f64 * tuning.action_scale;
        assert!(
            (fed - 0.4).abs() < 1e-6,
            "the commanded mouth is fed back: {fed}"
        );
    }

    /// **Skills and the ground pick follow the live mouth command.** Every mouth-family env,
    /// tricks and the pick included, trains on a random mouth command — and a pick has to be able
    /// to close the beak on what it reaches for. Head and body stay zero-padded; only the mouth
    /// passes through. The fixture's action 9 is `obs[64]`, so the mouth target moves with the
    /// command, in proportion, at whatever scale the move runs at.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn skills_and_the_ground_pick_follow_the_live_mouth_command() {
        let net = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../duck-control/tests/fixtures/mouth_policy_owned.onnx");
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: net.clone(),
                ground_pick: Some(net.clone()),
                skills: vec![net],
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let tuning = Tuning {
            head_lowpass: None,
            legs_lowpass: None,
            ..Tuning::default()
        };
        let mut c = Controller::new(
            policy,
            tuning,
            SkillTuning {
                skills: vec![robotd_params::SkillDef {
                    name: "trick".into(),
                    duration: 1.0,
                    ..Default::default()
                }],
                ..SkillTuning::default()
            },
        );
        let sensors = duck_control::Sensors::default();
        let with_mouth = |mouth: f64| Command {
            head: [0.3; 4],
            mouth,
            ..Command::default()
        };
        let check = |c: &mut Controller, label: &str| {
            let open = c
                .step(&sensors, &with_mouth(0.3), false, 0.02, 1.0)
                .unwrap();
            let shut = c
                .step(&sensors, &with_mouth(-0.05), false, 0.02, 1.0)
                .unwrap();
            assert!(open.label.starts_with(label) && shut.label.starts_with(label));
            assert!(open.drives_mouth && shut.drives_mouth);
            let (a, b) = (open.targets[MOUTH_INDEX], shut.targets[MOUTH_INDEX]);
            assert!(
                a > 0.0 && b < 0.0,
                "{label}: the mouth follows the command: {a}, {b}"
            );
            assert!((a / 0.3 - b / -0.05).abs() < 1e-6, "{label}: in proportion");
        };
        c.start_ground_pick().unwrap();
        check(&mut c, "ground_pick");
        c.forget();
        assert_eq!(c.start_skill(0, None), Ok(true));
        check(&mut c, "trick");
    }

    /// Seeding from a pose makes the previous action the offset that pose is from home.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn seeding_from_a_pose_sets_the_previous_action() {
        let mut c = full_controller();
        let mut pose = DEFAULT_POSITION;
        pose[3] += 1.0;
        c.seed_from_pose(&pose);
        assert_eq!(c.previous, Some(pose));
        assert!((c.last_action[3] - 1.0).abs() < 1e-6);
        assert!(
            c.last_action
                .iter()
                .enumerate()
                .all(|(i, a)| i == 3 || *a == 0.0)
        );
    }

    /// A deliberate stop keeps the seat and drops the move in flight; a reset forgets both.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_stop_keeps_the_seat_and_a_reset_forgets_it() {
        let mut c = full_controller();
        assert_eq!(c.sit_toggle(), Ok("sit"));
        tick(&mut c, 3.0);
        c.stop_moves();
        assert!(c.is_sitting(), "still sitting after a stop");

        c.forget();
        assert!(!c.is_sitting(), "a reset forgets the seat");
        assert_eq!(c.start_ground_pick(), Ok(()), "and moves are allowed again");

        c.stop_moves();
        assert!(
            !c.busy(),
            "a stop ends the pick rather than resuming it later"
        );
    }
}
