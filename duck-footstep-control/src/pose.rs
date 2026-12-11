//! Planar poses and the two feet.

use std::f64::consts::PI;

/// `[x, y, yaw]`: metres, metres, radians.
pub type Pose2 = [f64; 3];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Foot {
    Left,
    Right,
}

impl Foot {
    /// The odometry's numbering: 0 = left, 1 = right.
    pub fn from_index(index: usize) -> Self {
        if index == 0 { Foot::Left } else { Foot::Right }
    }

    pub fn index(self) -> usize {
        match self {
            Foot::Left => 0,
            Foot::Right => 1,
        }
    }

    pub fn other(self) -> Self {
        match self {
            Foot::Left => Foot::Right,
            Foot::Right => Foot::Left,
        }
    }

    /// Which side of the other foot this one stands on: +1 left, −1 right.
    pub fn side(self) -> f64 {
        match self {
            Foot::Left => 1.0,
            Foot::Right => -1.0,
        }
    }
}

/// Angle wrapped to [−π, π).
pub fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

/// `a ∘ b`: the pose `b`, given in `a`'s frame, expressed in `a`'s parent frame.
pub fn compose(a: Pose2, b: Pose2) -> Pose2 {
    let (s, c) = a[2].sin_cos();
    [
        a[0] + c * b[0] - s * b[1],
        a[1] + s * b[0] + c * b[1],
        wrap(a[2] + b[2]),
    ]
}

/// `a⁻¹ ∘ b`: the pose `b` expressed in `a`'s frame.
pub fn relative(a: Pose2, b: Pose2) -> Pose2 {
    let (s, c) = a[2].sin_cos();
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    [c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relative_undoes_compose() {
        let a = [0.3, -0.2, 2.9];
        let b = [0.05, 0.095, 0.4];
        let back = relative(a, compose(a, b));
        for i in 0..3 {
            assert!((back[i] - b[i]).abs() < 1e-12, "{back:?} vs {b:?}");
        }
    }

    #[test]
    fn wrap_stays_in_range() {
        for a in [-7.0, -PI, 0.0, PI, 4.0, 13.0] {
            let w = wrap(a);
            assert!((-PI..PI).contains(&w), "{a} → {w}");
            let turns = (a - w) / (2.0 * PI);
            assert!((turns - turns.round()).abs() < 1e-9, "{a} → {w}");
        }
    }
}

/// Distance between the two sole centres in the neutral stance, metres. microduck_rl
/// `src/mjlab_microduck/footsteps.py`, `FEET_SPACING`; the planner's metadata carries the same
/// number as `feet_spacing`, and that copy is the one a walk uses. This one is for whoever has
/// to judge a request before there is a planner to ask.
pub const FEET_SPACING: f64 = 0.095;

/// The shortest swing that is a step, seconds: microduck_rl `FootstepCommandCfg.min_step_time`.
/// A change of support sooner than this after the previous one is weight moving between two
/// feet on the floor — the first one of a walk from rest usually is — and training pays nothing
/// for it.
pub const MIN_STEP_TIME_S: f64 = 0.125;

/// The steps the footstep policy was trained to take, as `(lo, hi)` for dx (m), dy (m) and dθ
/// (rad) in FootstepNet's neutral convention: relative to the neutral landing (feet parallel,
/// [`FEET_SPACING`] apart), + dy outward, + dθ toe-out, whichever foot swings.
///
/// microduck_rl `src/mjlab_microduck/tasks/microduck_footsteps_env_cfg.py`, `FOOTSTEP_RANGE_END`.
/// Not the planner's limits: FootstepNet's box is ±5 cm, ±2 cm, ±30°, so it asks for up to 2 cm
/// *inward* where the policy has only ever been asked for 1.5.
pub const POLICY_STEP_RANGE: [(f64, f64); 3] = [(-0.06, 0.06), (-0.015, 0.030), (-0.52, 0.52)];

/// The envelope every target handed to the footstep policy is clipped to: [`POLICY_STEP_RANGE`]
/// around the neutral landing for a given feet spacing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepEnvelope {
    pub feet_spacing: f64,
    pub range: [(f64, f64); 3],
}

impl StepEnvelope {
    /// What the policy was trained on, for a planner's `feet_spacing`.
    pub fn trained(feet_spacing: f64) -> Self {
        Self {
            feet_spacing,
            range: POLICY_STEP_RANGE,
        }
    }

    /// `target` (world) for the foot swinging past `support`, as a neutral-convention step.
    pub fn step(&self, support: Pose2, support_foot: Foot, target: Pose2) -> [f64; 3] {
        let side = support_foot.other().side();
        let r = relative(support, target);
        [r[0], side * r[1] - self.feet_spacing, side * r[2]]
    }

    /// The world landing a neutral-convention `step` is, for the foot swinging past `support`.
    pub fn landing(&self, support: Pose2, support_foot: Foot, step: [f64; 3]) -> Pose2 {
        let side = support_foot.other().side();
        compose(
            support,
            [
                step[0],
                side * (step[1] + self.feet_spacing),
                side * step[2],
            ],
        )
    }

    /// How far outside the envelope `step` is on its worst axis, in that axis's unit; 0 inside.
    pub fn excess(&self, step: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| {
            let (lo, hi) = self.range[i];
            (lo - step[i]).max(step[i] - hi).max(0.0)
        })
    }

    /// `target` moved into the envelope: each axis of its step clamped, the rest kept.
    pub fn clip(&self, support: Pose2, support_foot: Foot, target: Pose2) -> Pose2 {
        let step = self.step(support, support_foot, target);
        if self.excess(step) == [0.0; 3] {
            return target;
        }
        let clipped = std::array::from_fn(|i| step[i].clamp(self.range[i].0, self.range[i].1));
        self.landing(support, support_foot, clipped)
    }
}

#[cfg(test)]
mod envelope_tests {
    use super::*;

    /// **One clip, for whoever chose the target.** Inside the trained range a target is
    /// untouched, bit for bit; outside it comes back on the edge, on the swing foot's own side:
    /// outward is +y for a left foot and −y for a right one, and 15 mm inward is the limit for
    /// both.
    #[test]
    fn a_target_is_clipped_to_what_the_policy_was_trained_on() {
        let e = StepEnvelope::trained(FEET_SPACING);
        for (support_foot, side) in [(Foot::Right, 1.0), (Foot::Left, -1.0)] {
            let support = [0.3, -0.2, 0.7];
            let at = |dx: f64, dy: f64, dth: f64| {
                compose(support, [dx, side * (FEET_SPACING + dy), side * dth])
            };
            let inside = at(0.05, 0.02, 0.3);
            assert_eq!(e.clip(support, support_foot, inside), inside);
            let step = |t: Pose2| e.step(support, support_foot, e.clip(support, support_foot, t));
            let close =
                |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9);
            // A pattern mark two steps away, the planner's 2 cm inward, a turn past 30°.
            assert!(close(step(at(0.12, 0.0, 0.0)), [0.06, 0.0, 0.0]));
            assert!(close(step(at(-0.12, 0.0, 0.0)), [-0.06, 0.0, 0.0]));
            assert!(close(step(at(0.0, -0.02, 0.0)), [0.0, -0.015, 0.0]));
            assert!(close(step(at(0.0, 0.05, 0.0)), [0.0, 0.030, 0.0]));
            assert!(close(step(at(0.01, 0.0, 0.9)), [0.01, 0.0, 0.52]));
        }
    }
}
