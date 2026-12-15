//! Walk to a goal pose: FootstepNet replanned at every touchdown, from wherever the feet actually landed.

use crate::follower::Follower;
use crate::pattern::stance_frame;
use crate::planner::{Obstacle, Planner, PlannerError, StepNet};
use crate::pose::{Foot, Pose2, compose, relative};

/// Touchdowns before a goal is given up on. FootstepNet reaches ±1 m goals in ~22 steps (99–100 % in training);
/// three times that is a plan going round in circles, not a long walk.
const MAX_TOUCHDOWNS: u32 = 70;

/// Changes of support, the start included, before the goal foot can be *on* the goal. A walk from
/// rest starts on one foot and first shifts its weight to the other, which is a change of support
/// and no step. A goal foot already within tolerance at the start, or put there by that shift,
/// would have the walk end on the next change: mid-sway, with nothing squared up. The robot then
/// turned by up to 30° in the gait's hands (`goto 0 -0.02 0`, robot .146).
const FIRST_ARRIVAL: u32 = 3;

/// How the goal ended: reached, or given up.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GoalOutcome {
    Reached {
        /// The goal foot's miss (m, rad) once the other foot has squared up beside it.
        distance: f64,
        heading: f64,
        /// The same foot's miss on the touchdown that put it on the goal, one step earlier. The
        /// difference between the two is what the foot did *while standing on the goal* — a pivot
        /// under the squaring step, or an odometry that moved a foot that did not move — as
        /// opposed to a landing that missed.
        landed_distance: f64,
        landed_heading: f64,
        /// The stance's miss: its centre and mean heading ([`stance_frame`]) against where the
        /// goal puts them. What "the robot is at the goal" means to whoever asked.
        stance_distance: f64,
        stance_heading: f64,
        touchdowns: u32,
    },
    GaveUp {
        touchdowns: u32,
    },
}

/// A goal in the robot's frame at the time it was asked: the stance frame (midway between the sole centres,
/// their mean heading — the pattern frame). `foot` places that foot's sole centre on the goal; `None` places the
/// stance centre there (the left foot beside it, then the right squares up).
#[derive(Debug, Clone)]
pub struct GoalRun {
    goal: Pose2,
    foot: Option<Foot>,
    /// `goal` is already in the odometry's world frame, not the stance frame at the start.
    in_world: bool,
    world: Option<(Pose2, Foot)>,
    touchdowns: u32,
    /// The goal foot landed on the goal; the other is stepping up beside it. Holds the goal
    /// foot's miss at that landing.
    squaring: Option<(f64, f64)>,
    outcome: Option<GoalOutcome>,
}

impl GoalRun {
    pub fn new(goal: Pose2, foot: Option<Foot>) -> Self {
        Self {
            goal,
            foot,
            in_world: false,
            world: None,
            touchdowns: 0,
            squaring: None,
            outcome: None,
        }
    }

    /// A goal given in the odometry's world frame (where the soles are), e.g. a tag the camera located.
    pub fn in_world(goal: Pose2, foot: Option<Foot>) -> Self {
        Self {
            in_world: true,
            ..Self::new(goal, foot)
        }
    }

    /// How it ended, once [`Self::tick`] has returned `Ok(None)`.
    pub fn outcome(&self) -> Option<GoalOutcome> {
        self.outcome
    }

    /// The goal (world pose, foot), once anchored.
    pub fn world_goal(&self) -> Option<(Pose2, Foot)> {
        self.world
    }

    /// One control tick: the policy command, or `Ok(None)` when done (at a touchdown). Anchors on the first tick.
    ///
    /// At each touchdown FootstepNet plans from the support sole to the goal and the swing foot gets the plan's
    /// first step. A plan with no step means the goal foot is standing on the goal: the follower then steps the
    /// other foot to its neutral place beside it, and that touchdown ends the run — from [`FIRST_ARRIVAL`] on.
    /// Before it, the same step is taken and the run goes on.
    pub fn tick<N: StepNet>(
        &mut self,
        follower: &mut Follower,
        planner: &mut Planner<N>,
        support: Foot,
        soles: [Pose2; 2],
        obstacle: Option<Obstacle>,
    ) -> Result<Option<[f64; 3]>, PlannerError> {
        let (goal, goal_foot) = *self.world.get_or_insert_with(|| {
            let anchor = if self.in_world {
                [0.0; 3]
            } else {
                stance_frame(soles)
            };
            follower.reset();
            match self.foot {
                Some(foot) => (compose(anchor, self.goal), foot),
                None => {
                    let half = planner.options().feet_spacing / 2.0;
                    (
                        compose(compose(anchor, self.goal), [0.0, half, 0.0]),
                        Foot::Left,
                    )
                }
            }
        });
        let command = follower.update(
            planner,
            support,
            soles,
            |_, _| (goal, goal_foot),
            obstacle,
            50,
        )?;
        if !follower.switched() {
            return Ok(Some(command));
        }
        self.touchdowns += 1;
        let miss = relative(goal, soles[goal_foot.index()]);
        if let Some((landed_distance, landed_heading)) = self.squaring {
            let half = planner.options().feet_spacing / 2.0;
            let centre = compose(goal, [0.0, -goal_foot.side() * half, 0.0]);
            let stance = relative(centre, stance_frame(soles));
            self.outcome = Some(GoalOutcome::Reached {
                distance: miss[0].hypot(miss[1]),
                heading: miss[2].abs(),
                landed_distance,
                landed_heading,
                stance_distance: stance[0].hypot(stance[1]),
                stance_heading: stance[2].abs(),
                touchdowns: self.touchdowns,
            });
            return Ok(None);
        }
        if follower.plan().steps.is_empty() {
            // The goal foot is on the goal; the swing foot is going to its neutral place.
            if self.touchdowns >= FIRST_ARRIVAL {
                self.squaring = Some((miss[0].hypot(miss[1]), miss[2].abs()));
            }
        } else if self.touchdowns > MAX_TOUCHDOWNS {
            self.outcome = Some(GoalOutcome::GaveUp {
                touchdowns: self.touchdowns,
            });
            return Ok(None);
        }
        Ok(Some(command))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::planner::PlannerOptions;
    use crate::pose::{FEET_SPACING, StepEnvelope};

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

    /// A planner that heads straight for the goal, in FootstepNet's own convention (the
    /// observation is a right support's view, the step relative to neutral): no network, so
    /// this runs wherever the tests do.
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

    /// A planner that never gets anywhere.
    struct Stuck;
    impl StepNet for Stuck {
        fn step(&mut self, _: &[f32; 8]) -> Result<[f32; 3], PlannerError> {
            Ok([0.0; 3])
        }
    }

    const START: Pose2 = [1.0, -2.0, 0.6];

    fn soles_at(stance: Pose2) -> [Pose2; 2] {
        [
            compose(stance, [0.0, FEET_SPACING / 2.0, 0.0]),
            compose(stance, [0.0, -FEET_SPACING / 2.0, 0.0]),
        ]
    }

    /// Walk `run` with feet that land exactly where they are sent; the outcome and the stance.
    fn walk<N: StepNet>(mut run: GoalRun, net: N, clip: bool) -> (GoalOutcome, [Pose2; 2], u32) {
        let mut planner = Planner::new(net, options());
        let mut follower = Follower::new();
        if clip {
            follower.set_envelope(Some(StepEnvelope::trained(FEET_SPACING)));
        }
        let mut soles = soles_at(START);
        let mut support = Foot::Right;
        for ticks in 0..500 {
            match run
                .tick(&mut follower, &mut planner, support, soles, None)
                .unwrap()
            {
                Some(command) => {
                    let swing = support.other();
                    soles[swing.index()] = compose(soles[support.index()], command);
                    support = swing;
                }
                None => return (run.outcome().unwrap(), soles, ticks),
            }
        }
        panic!("the walk never ended");
    }

    /// **A goal is anchored where the robot stands when it is asked, and ends squared up on
    /// it.** The stance centre comes to the goal pose in the start stance frame, both feet
    /// `feet_spacing` apart on its heading — with the policy's envelope clipping every target
    /// and without, which only costs steps.
    #[test]
    fn a_robot_frame_goal_ends_squared_up_on_it() {
        for goal in [
            [0.3, 0.0, 0.0],
            [0.0, 0.15, 0.0],
            [0.0, -0.15, 0.0],
            [0.2, 0.1, 1.2],
        ] {
            for clip in [false, true] {
                let (outcome, soles, _) = walk(GoalRun::new(goal, None), Greedy, clip);
                let GoalOutcome::Reached {
                    stance_distance,
                    stance_heading,
                    ..
                } = outcome
                else {
                    panic!("{goal:?} clip {clip}: {outcome:?}");
                };
                assert!(
                    stance_distance < 0.02 && stance_heading < 0.09,
                    "{outcome:?}"
                );
                let stance = relative(compose(START, goal), stance_frame(soles));
                assert!(stance[0].hypot(stance[1]) < 0.02, "{goal:?}: {stance:?}");
                let apart = relative(soles[1], soles[0]);
                assert!(
                    apart[0].abs() < 1e-6 && (apart[1] - FEET_SPACING).abs() < 1e-6,
                    "squared up: {apart:?}"
                );
            }
        }
    }

    /// **The weight shift a walk starts with is not a step, and does not end one.** The first
    /// change of support moves no foot here, as on the robot; a goal within the planner's
    /// tolerance of the goal foot — at once, or after that shift — still gets a landing of the
    /// goal foot and then one of the other.
    #[test]
    fn a_goal_already_underfoot_is_still_stepped_to() {
        for start in [Foot::Left, Foot::Right] {
            for goal in [[0.0, -0.015, 0.0], [0.0, 0.0, 0.0], [0.0, 0.015, 0.05]] {
                let mut run = GoalRun::new(goal, None);
                let mut planner = Planner::new(Greedy, options());
                let mut follower = Follower::new();
                let (mut soles, mut support) = (soles_at(START), start);
                let mut steps = [0, 0];
                let mut changes = 0;
                while let Some(command) = run
                    .tick(&mut follower, &mut planner, support, soles, None)
                    .unwrap()
                {
                    let swing = support.other();
                    if changes > 0 {
                        soles[swing.index()] = compose(soles[support.index()], command);
                        steps[swing.index()] += 1;
                    }
                    support = swing;
                    changes += 1;
                    assert!(changes < 6, "{start:?} {goal:?}: still walking");
                }
                assert!(
                    matches!(run.outcome(), Some(GoalOutcome::Reached { .. })),
                    "{start:?} {goal:?}"
                );
                assert!(
                    steps[0] >= 1 && steps[1] >= 1,
                    "{start:?} {goal:?}: {steps:?}"
                );
            }
        }
    }

    /// A goal given in the world is not moved by where the robot stands, and `foot` puts that
    /// sole's centre on it rather than the stance's.
    #[test]
    fn a_world_goal_for_one_foot_puts_that_sole_on_it() {
        let goal = compose(START, [0.25, -0.05, -0.5]);
        let (outcome, soles, _) = walk(GoalRun::in_world(goal, Some(Foot::Right)), Greedy, true);
        assert!(
            matches!(outcome, GoalOutcome::Reached { .. }),
            "{outcome:?}"
        );
        let miss = relative(goal, soles[1]);
        assert!(
            miss[0].hypot(miss[1]) < 0.02 && miss[2].abs() < 0.09,
            "{miss:?}"
        );
    }

    /// A plan that goes nowhere is given up on after [`MAX_TOUCHDOWNS`], not walked for ever.
    #[test]
    fn a_plan_going_nowhere_is_given_up() {
        let (outcome, _, ticks) = walk(GoalRun::new([0.5, 0.0, 0.0], None), Stuck, true);
        assert_eq!(
            outcome,
            GoalOutcome::GaveUp {
                touchdowns: MAX_TOUCHDOWNS + 1
            }
        );
        assert_eq!(ticks, MAX_TOUCHDOWNS);
    }
}
