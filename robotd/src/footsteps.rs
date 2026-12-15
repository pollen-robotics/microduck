//! A walk on planned footsteps: a goal (`robot.footstepGoal`) or a scripted pattern
//! (`robot.footsteps`), one at a time, and what the state stream says about it.
//!
//! [`crate::control::Controller`] owns one of these and asks it, every tick the gait would
//! otherwise drive, for the footstep policy's command. It is apart from the controller, and
//! generic over the planner's network, so that everything that decides *when a walk ends* runs
//! in a test with no ONNX Runtime: a robot whose support never changes, a stop, a second goal,
//! a reload.
//!
//! The footstep policy drives only while a walk runs. Standing and ordinary walking stay the
//! gait's: the footstep policy always steps (its gait terms gate on a command that is never
//! zero), so it has no way to stand still.
//!
//! **Every way out is on a clock or on a request, never only on a touchdown.** A touchdown is a
//! change of the odometry's anchor foot, and a robot with a foot held, or standing flat on both,
//! may never produce one. So: a stop ends the walk on the tick it arrives; a swing that has
//! lasted [`SWING_TIMEOUT_S`] ends it; and no walk lasts longer than [`WALK_MAX_S`]. Ending
//! mid-swing hands a robot on one foot to the gait, which is what a stick does to a walk
//! already, and is a robot the gait catches. One left to a policy with a target it cannot reach
//! is not.

use std::collections::VecDeque;

use duck_footstep_control::{
    Follower, Foot, GoalOutcome, GoalRun, Obstacle, PatternRun, Planner, PlannerOptions, Pose2,
    StepEnvelope, StepNet, out_of_reach, stance_frame, wrap,
};
use duck_ipc_proto as proto;

/// How long `robot.state` keeps saying how a walk ended, after it ended. Long enough for a
/// console at 2 Hz and a `robotctl robot goto` that is waiting to both see it.
pub const LINGER_S: f64 = 3.0;

/// How long after a goal's last touchdown its heading miss is read. The trunk yaws a few degrees
/// with every step, so at the touchdown that ends the walk it is mid-sway; in duck-sim the
/// reading there is 2° to 5° off where the robot comes to rest, and half a second later it is
/// the resting one.
pub const SETTLE_S: f64 = 0.6;

/// The longest a swing may last, seconds. The policy steps about every 0.2 s; five times that
/// with no change of support is a foot that is not coming down — blocked, held, or both soles
/// flat with the weight between them.
pub const SWING_TIMEOUT_S: f64 = 1.0;

/// The longest a walk may last, seconds, whatever its touchdowns say. A goal at the planner's
/// range is about 25 steps and a full pattern 64: both under 20 s.
pub const WALK_MAX_S: f64 = 30.0;

/// The farthest a goal may be from where the robot stands, metres, in either frame. FootstepNet
/// was trained on starts and goals within ±1 m of each other.
pub const GOAL_MAX_M: f64 = 1.0;

/// How far past the policy's trained envelope a pattern's mark may be and still be taken: 2 mm,
/// 2 mm, about 1°. A pattern generated at the limits should not be refused over a rounding; the
/// target is clipped to the envelope either way.
pub const PATTERN_SLACK: [f64; 3] = [0.002, 0.002, 0.02];

/// A walk that was asked for while another was mid-swing, kept for the next touchdown.
enum Request {
    Goal {
        goal: Pose2,
        foot: Option<Foot>,
        in_world: bool,
    },
    Pattern(Vec<(Pose2, Foot)>),
}

#[derive(Default)]
pub struct Footsteps {
    /// Support foot and both sole poses from the contact odometry, set every tick by the caller;
    /// `None` while the estimator is not running.
    odometry: Option<(Foot, [Pose2; 2])>,
    /// The trunk's heading from the same estimate, and the heading the goal asks of it: the
    /// trunk's at the start plus the goal's turn, or the goal's own in the world. What the
    /// final heading miss is measured on — see [`Self::command`].
    trunk_yaw: f64,
    goal_turn: Option<(f64, bool)>,
    want_trunk_yaw: Option<f64>,
    /// Seconds since the last change of support, and since the walk began.
    swing_s: f64,
    walk_s: f64,
    follower: Follower,
    goal: Option<GoalRun>,
    pattern: Option<PatternRun>,
    /// Asked for mid-walk: started at the next touchdown, in place of the walk in progress.
    pending: Option<Request>,
    touchdowns: u32,
    /// What the state stream draws, refreshed at each touchdown. Kept through the linger.
    view: Option<View>,
    trail: VecDeque<proto::Footfall>,
    /// How the last walk ended, and for how long that has been said.
    done: Option<(proto::FootstepsDone, f64)>,
    /// What a goal walk's plans keep the feet out of, in the odometry's world — FootstepNet's
    /// one obstacle. Set every tick by whoever knows of one (the fetch: the object).
    obstacle: Option<Obstacle>,
}

/// The part of [`proto::FootstepsState`] that only changes at a touchdown.
#[derive(Clone)]
struct View {
    mode: &'static str,
    target: Pose2,
    plan: Vec<proto::PlannedStep>,
    reaches: bool,
    goal: Option<proto::PlannedStep>,
    sole: [f64; 2],
}

fn side_of(foot: Foot) -> proto::FootSide {
    match foot {
        Foot::Left => proto::FootSide::Left,
        Foot::Right => proto::FootSide::Right,
    }
}

/// A pose for the wire: a tenth of a millimetre, a tenth of a milliradian.
fn rounded(pose: Pose2) -> [f64; 3] {
    pose.map(|v| (v * 1e4).round() / 1e4)
}

impl Footsteps {
    /// This tick's contact odometry: the support (anchor) foot, 0 = left, the left and right
    /// sole-centre poses `[x, y, yaw]`, and the trunk's heading. `None` while the estimator is
    /// not running.
    pub fn set_odometry(&mut self, odometry: Option<(usize, [Pose2; 2], f64)>) {
        self.odometry = odometry.map(|(foot, soles, _)| (Foot::from_index(foot), soles));
        if let Some((_, _, trunk_yaw)) = odometry {
            self.trunk_yaw = trunk_yaw;
        }
    }

    /// The disc the next plans go round, or none.
    pub fn set_obstacle(&mut self, obstacle: Option<Obstacle>) {
        self.obstacle = obstacle;
    }

    pub fn obstacle(&self) -> Option<Obstacle> {
        self.obstacle
    }

    pub fn has_odometry(&self) -> bool {
        self.odometry.is_some()
    }

    /// A goal or a pattern is being walked.
    pub fn walking(&self) -> bool {
        self.goal.is_some() || self.pattern.is_some()
    }

    /// Walk to `goal` — `[x, y, yaw]` in the stance frame now, or in the odometry's world with
    /// `in_world` — replanning at every touchdown; `foot` puts that sole centre on it, `None`
    /// the stance centre.
    ///
    /// `Ok(true)` started it. `Ok(false)` kept it for the next touchdown, because a walk is
    /// mid-swing: the swing foot's target is fixed for the whole swing, in training and here,
    /// and a goal that replaced it in the air would move it. Refused when it is farther than
    /// [`GOAL_MAX_M`] from where the robot stands — in the world too, where the goal's own
    /// coordinates say nothing about how far that is.
    pub fn start_goal(
        &mut self,
        options: &PlannerOptions,
        goal: Pose2,
        foot: Option<Foot>,
        in_world: bool,
    ) -> Result<bool, String> {
        let Some((_, soles)) = self.odometry else {
            return Err("the odometry is not running yet".to_owned());
        };
        if !goal.iter().all(|v| v.is_finite()) {
            return Err("the goal is not three numbers".to_owned());
        }
        let away = if in_world {
            let stance = stance_frame(soles);
            (goal[0] - stance[0]).hypot(goal[1] - stance[1])
        } else {
            goal[0].hypot(goal[1])
        };
        if away > GOAL_MAX_M {
            return Err(format!(
                "the goal is {away:.2} m from the robot; FootstepNet plans up to {GOAL_MAX_M} m"
            ));
        }
        let request = Request::Goal {
            goal,
            foot,
            in_world,
        };
        Ok(self.take(options, request))
    }

    /// Walk a scripted pattern from where the robot stands: landings in the start stance frame
    /// (see [`PatternRun`]). Started or kept for the next touchdown, as [`Self::start_goal`].
    /// Refused for the first mark that is more than a step from the one before it.
    pub fn start_pattern(
        &mut self,
        options: &PlannerOptions,
        steps: Vec<(Pose2, Foot)>,
    ) -> Result<bool, String> {
        if self.odometry.is_none() {
            return Err("the odometry is not running yet".to_owned());
        }
        if let Some(refusal) = pattern_refusal(&steps, options.feet_spacing) {
            return Err(refusal);
        }
        Ok(self.take(options, Request::Pattern(steps)))
    }

    fn take(&mut self, options: &PlannerOptions, request: Request) -> bool {
        if self.walking() {
            self.pending = Some(request);
            false
        } else {
            self.begin(options, request);
            true
        }
    }

    fn begin(&mut self, options: &PlannerOptions, request: Request) {
        self.goal = None;
        self.pattern = None;
        self.pending = None;
        self.goal_turn = None;
        self.want_trunk_yaw = None;
        self.swing_s = 0.0;
        self.walk_s = 0.0;
        self.touchdowns = 0;
        // Every target, planned or scripted, is held to what the policy was trained on.
        self.follower
            .set_envelope(Some(StepEnvelope::trained(options.feet_spacing)));
        self.follower.reset();
        self.view = None;
        self.trail.clear();
        self.done = None;
        match request {
            Request::Goal {
                goal,
                foot,
                in_world,
            } => {
                self.goal_turn = Some((goal[2], in_world));
                self.goal = Some(if in_world {
                    GoalRun::in_world(goal, foot)
                } else {
                    GoalRun::new(goal, foot)
                });
            }
            Request::Pattern(steps) => self.pattern = Some(PatternRun::new(steps)),
        }
    }

    /// `robot.footstepStop`: end the walk now, and forget one that was waiting its turn.
    ///
    /// Now and not at the next touchdown, because the next touchdown is exactly what a robot
    /// that needs stopping may not produce.
    pub fn stop(&mut self) {
        if self.walking() {
            self.end("cancelled", "stopped on request", None);
        }
    }

    /// Drop the walk now, whatever the feet are doing — for when the footstep policy has already
    /// lost the robot: another move started, the policy stopped driving, a fall, a reload.
    pub fn drop(&mut self, why: &str) {
        if self.walking() {
            self.end("cancelled", why, None);
        }
    }

    fn end(&mut self, outcome: &'static str, why: &str, miss: Option<(f64, f64)>) {
        if let Some(run) = self.pattern.take() {
            for &(k, distance, heading) in run.misses() {
                tracing::info!(
                    step = k + 1,
                    miss_mm = distance * 1000.0,
                    miss_deg = heading.to_degrees(),
                    "footstep mark"
                );
            }
            tracing::info!(
                landed = run.misses().len(),
                of = run.len(),
                "footstep pattern {outcome}: {why}"
            );
        } else if outcome != "reached" {
            tracing::warn!("footstep goal {outcome}: {why}");
        }
        if self.pending.take().is_some() {
            tracing::warn!("the walk asked for after it is dropped with it");
        }
        self.goal = None;
        self.follower.reset();
        self.done = Some((
            proto::FootstepsDone {
                outcome: outcome.to_owned(),
                reason: (!why.is_empty()).then(|| why.to_owned()),
                miss_mm: miss.map(|m| (m.0 * 1e4).round() / 10.0),
                miss_deg: miss.map(|m| (m.1.to_degrees() * 10.0).round() / 10.0),
                // The first replan is the start, not a touchdown.
                touchdowns: self.touchdowns.saturating_sub(1),
                settling: outcome == "reached" && self.want_trunk_yaw.is_some(),
            },
            0.0,
        ));
    }

    /// `dt` seconds went by, whoever has the robot: the ending of the last walk settles its
    /// heading at [`SETTLE_S`] and leaves the state stream at [`LINGER_S`].
    ///
    /// Called every tick of the loop and not from the policy step, so that a robot the policy
    /// stopped driving — Start, a fall, a pick-up — does not go on saying a walk just ended.
    pub fn elapsed(&mut self, dt: f64) {
        let (trunk_yaw, want) = (self.trunk_yaw, self.want_trunk_yaw);
        let Some((done, age)) = self.done.as_mut() else {
            return;
        };
        *age += dt;
        if let (true, true, Some(want)) = (done.settling, *age >= SETTLE_S, want) {
            let miss = wrap(trunk_yaw - want).to_degrees();
            tracing::info!(
                miss_mm = done.miss_mm,
                miss_deg = miss.abs(),
                signed_deg = miss,
                "footstep goal settled"
            );
            done.miss_deg = Some((miss.abs() * 10.0).round() / 10.0);
            done.settling = false;
        }
        if *age >= LINGER_S {
            self.done = None;
            self.view = None;
        }
    }

    /// The footstep policy's command for this tick — the swing foot's target `(dx, dy, dyaw)` in
    /// the support sole frame, exactly what microduck_rl's follower (`infer_policy.py
    /// --footsteps`) writes in the twist slot — or `None` to let the gait drive.
    ///
    /// The support foot is the odometry's anchor foot at this tick, from the first tick on, and
    /// the first target is planned from it on that tick: the follower's start, and the training
    /// command term's. A switch of anchor is a touchdown; the target is replanned there and
    /// nowhere else, and clipped to the policy's trained envelope
    /// ([`duck_footstep_control::POLICY_STEP_RANGE`]). `twist_over` is a twist command above the
    /// gait's deadband, from any driver: it takes the robot at once.
    ///
    /// **The heading a goal is judged on is the trunk's, not a foot's.** The gait this policy
    /// grew out of toes out, and it still does: a foot lands on its target's heading within a
    /// couple of degrees and then pivots outward under the robot while it is the support — in
    /// duck-sim, 3° to 10° within one 0.16 s stance, its centre not moving 2 mm. So the goal
    /// foot's heading read one stance after it landed (which is when the walk ends, and what
    /// October's "goal reached" line printed: 12° to 23° on the robots) says how far that foot
    /// toed out while the other squared up, not where the robot faces. The trunk's heading
    /// against the turn that was asked says that, and in duck-sim agrees with MuJoCo's own to a
    /// degree or two. Both foot readings stay in the journal line for telling the two apart on a
    /// robot.
    pub fn command<N: StepNet>(
        &mut self,
        planner: &mut Planner<N>,
        twist_over: bool,
        dt: f64,
    ) -> Option<[f64; 3]> {
        if !self.walking() {
            return None;
        }
        let Some((support, soles)) = self.odometry else {
            self.drop("the odometry stopped");
            return None;
        };
        if twist_over {
            self.drop("a twist command took over");
            return None;
        }
        let options = planner.options().clone();
        // A walk asked for mid-swing starts on the touchdown that ends the swing: this tick is
        // then its first, planned from the foot that just came down.
        if self.pending.is_some()
            && self.follower.support().is_some_and(|foot| foot != support)
            && let Some(request) = self.pending.take()
        {
            self.begin(&options, request);
        }
        self.swing_s += dt;
        self.walk_s += dt;
        if self.swing_s > SWING_TIMEOUT_S {
            self.end(
                "timed_out",
                "no touchdown for a second: a foot is blocked, or both are down",
                None,
            );
            return None;
        }
        if self.walk_s > WALK_MAX_S {
            self.end("timed_out", "still walking after 30 s", None);
            return None;
        }
        if let (None, Some((turn, in_world))) = (self.want_trunk_yaw, self.goal_turn) {
            self.want_trunk_yaw = Some(if in_world {
                turn
            } else {
                wrap(self.trunk_yaw + turn)
            });
        }
        let command = if let Some(run) = self.goal.as_mut() {
            match run.tick(&mut self.follower, planner, support, soles, self.obstacle) {
                Ok(command) => command,
                Err(e) => {
                    tracing::warn!(error = %e, "footstep planner failed");
                    self.drop("the planner failed");
                    return None;
                }
            }
        } else {
            let run = self.pattern.as_mut().expect("walking without a goal");
            run.tick(
                &mut self.follower,
                support,
                soles,
                options.feet_spacing,
                self.swing_s,
            )
        };
        if self.follower.switched() {
            // A touchdown, or the first tick: record the landing, refresh what is drawn.
            if let Some(landing) = self.follower.last_landing().filter(|_| self.touchdowns > 0) {
                if self.trail.len() == proto::FootstepsState::TRAIL_MAX {
                    self.trail.pop_front();
                }
                self.trail.push_back(proto::Footfall {
                    foot: side_of(landing.foot),
                    target: rounded(landing.target),
                    landed: rounded(landing.landed),
                    swing_s: (self.swing_s * 100.0).round() / 100.0,
                });
                if let Some((distance, heading)) = self.follower.last_error() {
                    tracing::debug!(
                        foot = ?landing.foot,
                        miss_mm = distance * 1000.0,
                        miss_deg = heading.to_degrees(),
                        "footstep touchdown"
                    );
                }
            }
            self.touchdowns += 1;
            self.swing_s = 0.0;
            let plan = self.follower.plan();
            self.view = Some(View {
                mode: if self.goal.is_some() {
                    "goal"
                } else {
                    "pattern"
                },
                target: self.follower.target(),
                plan: plan
                    .steps
                    .iter()
                    .skip(1)
                    .take(proto::FootstepsState::PLAN_MAX)
                    .map(|(pose, foot)| proto::PlannedStep {
                        foot: side_of(*foot),
                        pose: rounded(*pose),
                    })
                    .collect(),
                reaches: plan.reached,
                goal: self
                    .goal
                    .as_ref()
                    .and_then(GoalRun::world_goal)
                    .map(|(pose, foot)| proto::PlannedStep {
                        foot: side_of(foot),
                        pose: rounded(pose),
                    }),
                sole: [options.foot_length, options.foot_width],
            });
        }
        if command.is_some() {
            return command;
        }
        match self.goal.as_ref().and_then(GoalRun::outcome) {
            Some(GoalOutcome::Reached {
                distance,
                heading,
                landed_distance,
                landed_heading,
                stance_distance,
                stance_heading,
                touchdowns,
            }) => {
                // The goal foot's miss twice — when it landed on the goal and after the other
                // squared up — because the difference is what the foot did while standing
                // there, which is where October's 12-23° heading misses on the robot have to be
                // looked for.
                let trunk_heading = self
                    .want_trunk_yaw
                    .map_or(stance_heading, |want| wrap(self.trunk_yaw - want).abs());
                tracing::info!(
                    miss_mm = stance_distance * 1000.0,
                    trunk_miss_deg = trunk_heading.to_degrees(),
                    stance_miss_deg = stance_heading.to_degrees(),
                    foot_miss_mm = distance * 1000.0,
                    foot_miss_deg = heading.to_degrees(),
                    foot_landed_miss_mm = landed_distance * 1000.0,
                    foot_landed_miss_deg = landed_heading.to_degrees(),
                    touchdowns,
                    "footstep goal reached"
                );
                self.end("reached", "", Some((stance_distance, trunk_heading)));
            }
            Some(GoalOutcome::GaveUp { .. }) => {
                self.end("gave_up", "too many touchdowns without reaching it", None)
            }
            None => self.end("done", "", None),
        }
        None
    }

    /// What the walk is doing, for `robot.state`: `None` unless one runs, or one ended within
    /// [`LINGER_S`]. Allocates; the loop asks only when somebody is subscribed.
    pub fn state(&self) -> Option<proto::FootstepsState> {
        let view = self.view.as_ref()?;
        if !self.walking() && self.done.is_none() {
            return None;
        }
        let (support, soles) = self.odometry?;
        Some(proto::FootstepsState {
            mode: view.mode.to_owned(),
            support: side_of(support),
            soles: soles.map(rounded),
            target: rounded(view.target),
            plan: view.plan.clone(),
            reaches: view.reaches,
            goal: view.goal,
            sole: view.sole,
            trail: self.trail.iter().copied().collect(),
            done: self.done.as_ref().map(|(done, _)| done.clone()),
            object: None,
        })
    }

    /// Take over what `from` has to say about a walk that is over: how it ended and what was
    /// drawn. For a controller built to replace another — a policy load — whose walk the caller
    /// has just ended ([`Self::drop`]): the walk does not carry across, since the networks under
    /// it may be other networks, but a client waiting on it still gets its ending.
    pub fn inherit(&mut self, from: &Footsteps) {
        self.odometry = from.odometry;
        self.trunk_yaw = from.trunk_yaw;
        self.want_trunk_yaw = from.want_trunk_yaw;
        self.view = from.view.clone();
        self.trail = from.trail.clone();
        self.done = from.done.clone();
    }
}

/// Why `steps` cannot be walked as a pattern, if it cannot: a mark more than a step from the one
/// before it. `robot.footsteps` asks at the door with the contract's feet spacing; the loop asks
/// again with the planner's own.
pub fn pattern_refusal(steps: &[(Pose2, Foot)], feet_spacing: f64) -> Option<String> {
    let envelope = StepEnvelope::trained(feet_spacing);
    let (k, step) = out_of_reach(steps, &envelope, PATTERN_SLACK)?;
    let [(x0, x1), (y0, y1), (t0, t1)] = envelope.range;
    Some(format!(
        "mark {} is out of reach of the one before it: a step of {:.0} mm forward, {:.0} mm \
         outward and {:.0}° toe-out, where the policy takes {:.0}..{:.0} mm, {:.0}..{:.0} mm and \
         {:.0}..{:.0}°",
        k + 1,
        step[0] * 1e3,
        step[1] * 1e3,
        step[2].to_degrees(),
        x0 * 1e3,
        x1 * 1e3,
        y0 * 1e3,
        y1 * 1e3,
        t0.to_degrees(),
        t1.to_degrees(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use duck_footstep_control::{FEET_SPACING, PlannerError, compose, relative};

    fn options() -> PlannerOptions {
        PlannerOptions {
            max_dx_forward: 0.05,
            max_dx_backward: 0.05,
            max_dy: 0.02,
            max_dtheta: 30f64.to_radians(),
            tolerance_distance: 0.02,
            tolerance_angle: 5f64.to_radians(),
            obstacle_max_radius: 0.25,
            foot_length: 0.054,
            foot_width: 0.041,
            feet_spacing: FEET_SPACING,
        }
    }

    /// Heads straight for the goal in FootstepNet's convention — a planner with no network, so
    /// these run in CI, where there is no ONNX Runtime.
    struct Greedy;
    impl StepNet for Greedy {
        fn step(&mut self, o: &[f32; 8]) -> Result<[f32; 3], PlannerError> {
            let lateral = if o[4] > 0.5 {
                o[1]
            } else {
                o[1] - FEET_SPACING as f32
            };
            Ok([o[0], lateral, o[3].atan2(o[2])])
        }
    }

    const DT: f64 = 0.02;
    /// Ticks per step of the simulated walker: 0.2 s, the policy's cadence.
    const STEP_TICKS: usize = 10;

    /// A robot whose swing foot lands exactly on its target every [`STEP_TICKS`], or never.
    struct Rig {
        fs: Footsteps,
        planner: Planner<Greedy>,
        soles: [Pose2; 2],
        support: usize,
        ticks_in_swing: usize,
        /// The swing foot never comes down: a blocked foot.
        blocked: bool,
        /// The targets the policy was handed, as neutral-convention steps.
        steps: Vec<[f64; 3]>,
    }

    impl Rig {
        fn new() -> Self {
            let mut rig = Self {
                fs: Footsteps::default(),
                planner: Planner::new(Greedy, options()),
                soles: [
                    [0.0, FEET_SPACING / 2.0, 0.0],
                    [0.0, -FEET_SPACING / 2.0, 0.0],
                ],
                support: 1,
                ticks_in_swing: 0,
                blocked: false,
                steps: Vec::new(),
            };
            rig.sense();
            rig
        }

        fn sense(&mut self) {
            let yaw = stance_frame(self.soles)[2];
            self.fs.set_odometry(Some((self.support, self.soles, yaw)));
        }

        /// One loop tick: time passes, the policy is asked, the foot may land.
        fn tick(&mut self) -> Option<[f64; 3]> {
            self.sense();
            self.fs.elapsed(DT);
            let command = self.fs.command(&mut self.planner, false, DT)?;
            let support = Foot::from_index(self.support);
            let envelope = StepEnvelope::trained(FEET_SPACING);
            let target = compose(self.soles[self.support], command);
            self.steps
                .push(envelope.step(self.soles[self.support], support, target));
            self.ticks_in_swing += 1;
            if !self.blocked && self.ticks_in_swing >= STEP_TICKS {
                self.soles[1 - self.support] = target;
                self.support = 1 - self.support;
                self.ticks_in_swing = 0;
            }
            Some(command)
        }

        /// Tick until the walk ends; how many ticks that took.
        fn run(&mut self) -> usize {
            (0..5000)
                .find(|_| self.tick().is_none())
                .expect("the walk never ended")
        }

        fn goal(&mut self, goal: Pose2) -> Result<bool, String> {
            self.fs.start_goal(&options(), goal, None, false)
        }

        fn done(&self) -> proto::FootstepsDone {
            self.fs
                .state()
                .expect("a state block")
                .done
                .expect("an ending")
        }
    }

    /// The whole walk, with no network in sight: started, drawn, reached, settled, gone.
    #[test]
    fn a_goal_is_walked_drawn_and_reported() {
        let mut rig = Rig::new();
        assert!(rig.fs.state().is_none(), "nothing to draw at rest");
        assert_eq!(rig.goal([0.2, 0.05, 0.4]), Ok(true));
        rig.tick();
        let view = rig.fs.state().unwrap();
        assert_eq!(view.mode, "goal");
        assert_eq!(view.support, proto::FootSide::Right);
        assert!(view.goal.is_some() && view.done.is_none() && view.reaches);
        rig.run();
        let done = rig.done();
        assert_eq!(done.outcome, "reached");
        assert!(done.miss_mm.unwrap() < 20.0 && done.settling, "{done:?}");
        let stance = relative([0.2, 0.05, 0.4], stance_frame(rig.soles));
        assert!(stance[0].hypot(stance[1]) < 0.02, "{stance:?}");
        assert!(!rig.fs.state().unwrap().trail.is_empty());
        // The heading is final once the trunk has had time to stop swaying; the block then goes.
        for _ in 0..(SETTLE_S / DT) as usize + 1 {
            rig.fs.elapsed(DT);
        }
        assert!(!rig.done().settling);
        for _ in 0..(LINGER_S / DT) as usize {
            rig.fs.elapsed(DT);
        }
        assert!(rig.fs.state().is_none());
    }

    /// **Every target the policy is handed is inside what it was trained on**, whoever chose
    /// it. A sidestep is where it bites: the planner asks for 20 mm inward and the policy takes
    /// 15, and the walk still gets there.
    #[test]
    fn every_target_is_within_the_trained_envelope() {
        for goal in [
            [0.0, 0.15, 0.0],
            [0.0, -0.15, 0.0],
            [0.3, 0.0, 0.0],
            [0.0, 0.0, 1.5],
        ] {
            let mut rig = Rig::new();
            rig.goal(goal).unwrap();
            rig.run();
            assert_eq!(rig.done().outcome, "reached", "{goal:?}");
            let envelope = StepEnvelope::trained(FEET_SPACING);
            for step in &rig.steps {
                // Within the envelope, give or take the support foot's own heading moving
                // nothing here: the rig's feet do not pivot.
                assert!(
                    envelope.excess(*step).iter().all(|e| *e < 1e-9),
                    "{goal:?}: {step:?}"
                );
            }
        }
    }

    /// **A foot that never comes down does not keep the robot.** No change of support for
    /// [`SWING_TIMEOUT_S`] ends the walk and says why — the case a give-up counted in touchdowns
    /// can never reach.
    #[test]
    fn a_blocked_foot_times_the_walk_out() {
        let mut rig = Rig::new();
        rig.blocked = true;
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        let ticks = rig.run();
        assert!(
            (ticks as f64 * DT - SWING_TIMEOUT_S).abs() < 2.0 * DT,
            "{ticks}"
        );
        let done = rig.done();
        assert_eq!(done.outcome, "timed_out");
        assert!(done.reason.unwrap().contains("no touchdown"));
        assert!(!rig.fs.walking());
    }

    /// And a walk that keeps stepping without arriving ends on the clock too.
    #[test]
    fn no_walk_outlasts_the_wall_clock() {
        let mut rig = Rig::new();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        rig.tick();
        rig.fs.walk_s = WALK_MAX_S;
        assert!(rig.tick().is_none());
        assert_eq!(rig.done().outcome, "timed_out");
    }

    /// **A stop is honoured on the tick it arrives**, touchdown or not: with a foot blocked
    /// there is no touchdown to wait for.
    #[test]
    fn a_stop_does_not_wait_for_a_touchdown() {
        let mut rig = Rig::new();
        rig.blocked = true;
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        for _ in 0..3 {
            assert!(rig.tick().is_some());
        }
        rig.fs.stop();
        assert!(
            rig.tick().is_none(),
            "the gait has the robot on the next tick"
        );
        let done = rig.done();
        assert_eq!(done.outcome, "cancelled");
        assert_eq!(done.reason.as_deref(), Some("stopped on request"));
        // A stop with nothing walking is nothing.
        rig.fs.stop();
        assert_eq!(rig.done().reason.as_deref(), Some("stopped on request"));
    }

    /// **A second goal waits for the touchdown.** The swing in progress keeps its target, and
    /// the new walk is planned from the foot that comes down. A stop and then a goal on the same
    /// tick is the new goal, not nothing.
    #[test]
    fn a_second_goal_starts_at_the_next_touchdown() {
        let mut rig = Rig::new();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        for _ in 0..3 {
            rig.tick();
        }
        let before = rig.fs.state().unwrap().target;
        assert_eq!(rig.goal([0.0, 0.0, 1.0]), Ok(false), "kept, not started");
        rig.tick();
        assert_eq!(
            rig.fs.state().unwrap().target,
            before,
            "the swing keeps its target"
        );
        // The touchdown: the turn is now what is walked, from a clean slate.
        for _ in 0..STEP_TICKS {
            rig.tick();
        }
        let view = rig.fs.state().unwrap();
        assert!(view.trail.is_empty() && view.done.is_none());
        rig.run();
        assert_eq!(rig.done().outcome, "reached");
        let stance = stance_frame(rig.soles);
        assert!(stance[2] > 0.8, "it turned: {stance:?}");

        let mut rig = Rig::new();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        rig.tick();
        rig.fs.stop();
        assert_eq!(rig.goal([0.1, 0.0, 0.0]), Ok(true), "started at once");
        assert!(rig.tick().is_some());
        assert!(rig.fs.state().unwrap().done.is_none());
    }

    /// The ways a walk is dropped that this side decides: a twist from any driver, the estimate
    /// going away, and whatever the controller names. Each says why, and takes a waiting walk
    /// with it.
    #[test]
    fn a_dropped_walk_says_why() {
        let mut rig = Rig::new();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        rig.tick();
        rig.goal([0.1, 0.0, 0.0]).unwrap();
        rig.sense();
        assert!(rig.fs.command(&mut rig.planner, true, DT).is_none());
        assert_eq!(
            rig.done().reason.as_deref(),
            Some("a twist command took over")
        );
        rig.tick();
        assert!(!rig.fs.walking(), "the waiting walk went with it");

        rig.goal([0.3, 0.0, 0.0]).unwrap();
        rig.tick();
        rig.fs.set_odometry(None);
        assert!(rig.fs.command(&mut rig.planner, false, DT).is_none());
        assert!(!rig.fs.walking());

        rig.sense();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        rig.tick();
        rig.fs.drop("the robot fell");
        assert_eq!(rig.done().reason.as_deref(), Some("the robot fell"));
    }

    /// **A goal is bounded by its distance from the robot, in the world too.** The world's
    /// origin is wherever the robot booted; a robot that has walked 3 m from it takes a goal
    /// 20 cm ahead of itself and refuses one back at the origin.
    #[test]
    fn a_goal_is_bounded_from_where_the_robot_stands() {
        let mut rig = Rig::new();
        assert!(rig.goal([1.2, 0.0, 0.0]).unwrap_err().contains("1.20 m"));
        assert!(rig.goal([f64::NAN, 0.0, 0.0]).is_err());
        assert!(!rig.fs.walking());
        let far: Pose2 = [3.0, 1.0, 0.0];
        rig.soles = rig.soles.map(|sole| compose(far, sole));
        rig.sense();
        let o = options();
        assert!(rig.fs.start_goal(&o, [0.0, 0.0, 0.0], None, true).is_err());
        assert_eq!(rig.fs.start_goal(&o, [3.2, 1.0, 0.0], None, true), Ok(true));
        // Without an estimate there is nothing to measure from, or to plan from.
        let mut blind = Footsteps::default();
        assert!(blind.start_goal(&o, [0.1, 0.0, 0.0], None, false).is_err());
    }

    /// A pattern with a mark out of reach is refused with the mark named; one that is walkable
    /// is walked, and a first change of support that is not a step does not cost it a mark.
    #[test]
    fn a_pattern_is_checked_then_walked() {
        let half = FEET_SPACING / 2.0;
        let marks: Vec<(Pose2, Foot)> = vec![
            ([0.05, half, 0.0], Foot::Left),
            ([0.10, -half, 0.0], Foot::Right),
            ([0.10, half, 0.0], Foot::Left),
        ];
        let mut far = marks.clone();
        far[1].0[0] = 0.25;
        let mut rig = Rig::new();
        let refusal = rig.fs.start_pattern(&options(), far).unwrap_err();
        assert!(refusal.starts_with("mark 2 is out of reach"), "{refusal}");
        assert!(!rig.fs.walking());

        assert_eq!(rig.fs.start_pattern(&options(), marks), Ok(true));
        // The weight shifts 0.1 s in, the left foot not having moved.
        for _ in 0..5 {
            rig.tick();
        }
        rig.support = 0;
        rig.ticks_in_swing = 0;
        rig.run();
        let done = rig.done();
        assert_eq!(done.outcome, "done");
        assert!((rig.soles[0][0] - 0.10).abs() < 1e-6 && (rig.soles[1][0] - 0.10).abs() < 1e-6);
        let envelope = StepEnvelope::trained(FEET_SPACING);
        assert!(
            rig.steps
                .iter()
                .all(|s| envelope.excess(*s).iter().all(|e| *e < 1e-9))
        );
    }

    /// **The ending outlives the controller that walked.** A policy load builds a new one; the
    /// walk is dropped first, with a reason, and the new one says so for the rest of the linger.
    #[test]
    fn a_reload_ends_the_walk_and_the_ending_carries_over() {
        let mut rig = Rig::new();
        rig.goal([0.3, 0.0, 0.0]).unwrap();
        for _ in 0..25 {
            rig.tick();
        }
        rig.fs.drop("a policy was loaded");
        let mut fresh = Footsteps::default();
        fresh.inherit(&rig.fs);
        assert!(!fresh.walking());
        let state = fresh.state().expect("the block carries over");
        let done = state.done.unwrap();
        assert_eq!(
            (done.outcome.as_str(), done.reason.as_deref()),
            ("cancelled", Some("a policy was loaded"))
        );
        assert!(!state.trail.is_empty());
        // And it expires by time, with nobody stepping the policy.
        for _ in 0..(LINGER_S / DT) as usize + 1 {
            fresh.elapsed(DT);
        }
        assert!(fresh.state().is_none());
    }
}
