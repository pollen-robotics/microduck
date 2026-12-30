//! Playing dead: over backwards on purpose, on its back with its feet in the air, then handed to
//! the fall sequence to get up. `docs/design/robotd-design.md` §2.4.1.
//!
//! A scripted move, not a network: the legs fold and the ankles throw the trunk back, the chin
//! tucked so the robot rolls down its back rather than hitting the floor with its head. The poses
//! and times were searched for in the simulator, from the stance the walking policy really stands
//! in (it leans 2° forward; a throw tuned from the home pose goes over on its beak), over gains of
//! 0.85 to 1.15, slippery and grippy floors and nudges at the start. Every run went backwards, the
//! head meeting the floor at under 10 N where an ordinary fall is about 55.
//!
//! Pure: it is fed the clock and the sensors, and says where the joints go. Once down it lies there
//! for [`LIE_S`], the head and the beak following the client, and then it is over by itself: a
//! client that died meanwhile leaves no robot on the floor.

use duck_control::model::{DEFAULT_POSITION, MOUTH_INDEX, NUM_JOINTS, mouth_target};

/// How long it lies there, from the landing, seconds.
pub const LIE_S: f64 = 7.0;

/// The skill's name, for `robot.do` and as the driving label while it runs.
pub const NAME: &str = "play_dead";

/// The neck and the head pitch in a pose; the four head joints are contiguous from here.
const NECK: usize = 5;

/// The crouch, then the throw: seconds each takes.
const CROUCH_S: f64 = 0.10;
const THROW_S: f64 = 0.15;
/// Gravity's z past which the legs let go: 45° over, and nothing would bring it back.
const LET_GO_Z: f64 = -0.70;
/// Still up after this long: it is not going over. Give up rather than stand there straining.
const TIP_MAX_S: f64 = 1.5;
/// Quiet for this long is landed, below this rate; and landed anyway after this long.
const STILL_S: f64 = 0.2;
const STILL_RATE: f64 = 1.0;
const LAND_MAX_S: f64 = 1.5;
/// Gravity's x past which it is on its back: feet in the air is for a robot lying on it.
const ON_ITS_BACK_X: f64 = -0.7;
/// The gains, of the policy's 200: soft while it lands, enough to lift the head after.
const LAND_GAIN: u16 = 80;
const LIE_GAIN: u16 = 90;
/// How long the feet take to come up.
const FEET_UP_S: f64 = 0.8;
/// The last twitch of the legs, seconds after the landing, how long, and how far the knees go.
pub const TWITCH_AT_S: f64 = 2.2;
const TWITCH_S: f64 = 0.4;
const TWITCH_RAD: f64 = 0.5;

/// A pose from the home one: the legs moved by this much, mirrored, the neck and the head put there.
struct Pose {
    hip: f64,
    knee: f64,
    ankle: f64,
    neck: f64,
    head: f64,
}

const CROUCH: Pose = Pose {
    hip: 0.72,
    knee: 0.20,
    ankle: 0.53,
    neck: 1.0,
    head: 0.41,
};
const THROW: Pose = Pose {
    hip: 1.2,
    knee: 0.0,
    ankle: -0.8,
    neck: 1.0,
    head: 0.02,
};
const FEET_UP: Pose = Pose {
    hip: -1.0,
    knee: 0.7,
    ankle: -0.45,
    neck: DEFAULT_POSITION[NECK],
    head: DEFAULT_POSITION[NECK + 1],
};

impl Pose {
    fn joints(&self) -> [f64; NUM_JOINTS] {
        let mut p = DEFAULT_POSITION;
        for (hip, sign) in [(2, 1.0), (12, -1.0)] {
            p[hip] += sign * self.hip;
            p[hip + 1] += sign * self.knee;
            p[hip + 2] += sign * self.ankle;
        }
        p[NECK] = self.neck;
        p[NECK + 1] = self.head;
        p
    }
}

fn between(from: &[f64; NUM_JOINTS], to: &[f64; NUM_JOINTS], t: f64) -> [f64; NUM_JOINTS] {
    let t = t.clamp(0.0, 1.0);
    std::array::from_fn(|i| from[i] + (to[i] - from[i]) * t)
}

/// This tick's sensors, and what the client asks of the head and the beak.
#[derive(Debug, Clone, Copy)]
pub struct Look {
    pub positions: [f64; NUM_JOINTS],
    /// Projected gravity and the gyro's magnitude; `None` on a tick with no fresh sample.
    pub imu: Option<([f64; 3], f64)>,
    pub head: [f64; 4],
    pub mouth: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Step {
    Drive {
        targets: [f64; NUM_JOINTS],
        gain: u16,
    },
    /// Over: the fall sequence poses it back to standing and hands it to the policy.
    Done { why: &'static str },
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Phase {
    Tipping { from: [f64; NUM_JOINTS] },
    Landing { still_s: f64 },
    Lying { from: [f64; NUM_JOINTS] },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlayDead {
    phase: Phase,
    /// Seconds into the phase.
    t: f64,
}

impl PlayDead {
    /// From a standing robot, its joints at `from`.
    pub fn new(from: [f64; NUM_JOINTS]) -> Self {
        Self {
            phase: Phase::Tipping { from },
            t: 0.0,
        }
    }

    pub fn tick(&mut self, dt: f64, now: &Look, running_gain: u16) -> Step {
        self.t += dt;
        let gravity = now.imu.map(|(g, _)| g);
        match self.phase {
            Phase::Tipping { from } => {
                if gravity.is_some_and(|g| g[2] > LET_GO_Z) {
                    self.enter(Phase::Landing { still_s: 0.0 });
                    return self.land(now);
                }
                if self.t > TIP_MAX_S {
                    return Step::Done {
                        why: "it would not go over",
                    };
                }
                let crouch = CROUCH.joints();
                let targets = if self.t < CROUCH_S {
                    between(&from, &crouch, self.t / CROUCH_S)
                } else {
                    between(&crouch, &THROW.joints(), (self.t - CROUCH_S) / THROW_S)
                };
                Step::Drive {
                    targets: beak(targets, now.mouth),
                    gain: running_gain,
                }
            }
            Phase::Landing { still_s } => {
                let still_s = match now.imu {
                    Some((_, rate)) if rate < STILL_RATE => still_s + dt,
                    _ => 0.0,
                };
                if still_s < STILL_S && self.t < LAND_MAX_S {
                    self.phase = Phase::Landing { still_s };
                    return self.land(now);
                }
                if gravity.is_some_and(|g| g[0] > ON_ITS_BACK_X) {
                    return Step::Done {
                        why: "it did not land on its back",
                    };
                }
                self.enter(Phase::Lying {
                    from: now.positions,
                });
                self.lie(now.positions, now)
            }
            Phase::Lying { from } => {
                if self.t >= LIE_S {
                    return Step::Done {
                        why: "back to life",
                    };
                }
                self.lie(from, now)
            }
        }
    }

    fn enter(&mut self, phase: Phase) {
        self.phase = phase;
        self.t = 0.0;
    }

    /// The legs go where the floor takes them; the chin stays tucked.
    fn land(&self, now: &Look) -> Step {
        let mut targets = now.positions;
        targets[NECK..MOUTH_INDEX].copy_from_slice(&THROW.joints()[NECK..MOUTH_INDEX]);
        Step::Drive {
            targets: beak(targets, now.mouth),
            gain: LAND_GAIN,
        }
    }

    fn lie(&self, from: [f64; NUM_JOINTS], now: &Look) -> Step {
        let mut dead = FEET_UP.joints();
        for (joint, asked) in dead[NECK..MOUTH_INDEX].iter_mut().zip(now.head) {
            *joint += asked;
        }
        let into = self.t - TWITCH_AT_S;
        if (0.0..TWITCH_S).contains(&into) {
            let kick = TWITCH_RAD * (into / TWITCH_S * std::f64::consts::TAU * 2.0).sin();
            dead[3] += kick;
            dead[13] += kick;
        }
        Step::Drive {
            targets: beak(between(&from, &dead, self.t / FEET_UP_S), now.mouth),
            gain: LIE_GAIN,
        }
    }
}

fn beak(mut targets: [f64; NUM_JOINTS], open: f64) -> [f64; NUM_JOINTS] {
    targets[MOUTH_INDEX] = mouth_target(open);
    targets
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.02;
    const UP: [f64; 3] = [0.0, 0.0, -1.0];
    const BACK: [f64; 3] = [-1.0, 0.0, 0.05];

    fn look(gravity: [f64; 3], rate: f64) -> Look {
        Look {
            positions: DEFAULT_POSITION,
            imu: Some((gravity, rate)),
            head: [0.0; 4],
            mouth: 0.0,
        }
    }

    fn run(dead: &mut PlayDead, secs: f64, now: &Look) -> Step {
        let mut last = dead.tick(DT, now, 200);
        for _ in 1..(secs / DT).round() as usize {
            if matches!(last, Step::Done { .. }) {
                break;
            }
            last = dead.tick(DT, now, 200);
        }
        last
    }

    fn driven(step: Step) -> ([f64; NUM_JOINTS], u16) {
        match step {
            Step::Drive { targets, gain } => (targets, gain),
            Step::Done { why } => panic!("over: {why}"),
        }
    }

    #[test]
    fn it_throws_itself_back_lands_soft_and_lies_there_with_its_feet_up() {
        let mut dead = PlayDead::new(DEFAULT_POSITION);
        let (first, gain) = driven(dead.tick(DT, &look(UP, 0.0), 200));
        assert_eq!(gain, 200);
        for (a, b) in first.iter().zip(DEFAULT_POSITION) {
            assert!((a - b).abs() < 0.2, "it starts with a jump");
        }
        let (thrown, _) = driven(run(&mut dead, 0.5, &look(UP, 0.5)));
        assert!((thrown[4] - (DEFAULT_POSITION[4] + THROW.ankle)).abs() < 1e-9);
        assert!((thrown[14] - (DEFAULT_POSITION[14] - THROW.ankle)).abs() < 1e-9);

        // Going over: soft at once, the legs wherever they are.
        let (falling, gain) = driven(dead.tick(DT, &look([-0.9, 0.0, -0.4], 6.0), 200));
        assert_eq!(gain, LAND_GAIN);
        assert_eq!(falling[2], DEFAULT_POSITION[2]);

        let (lying, gain) = driven(run(&mut dead, 1.8, &look(BACK, 0.1)));
        assert_eq!(gain, LIE_GAIN);
        assert!((lying[2] - (DEFAULT_POSITION[2] + FEET_UP.hip)).abs() < 1e-9);
        assert!(matches!(
            run(&mut dead, LIE_S, &look(BACK, 0.1)),
            Step::Done {
                why: "back to life"
            }
        ));
    }

    /// The client has the head and the beak while it lies there: the peek.
    #[test]
    fn a_dead_duck_can_still_peek() {
        let mut dead = PlayDead::new(DEFAULT_POSITION);
        dead.tick(DT, &look([-0.9, 0.0, -0.4], 6.0), 200);
        let mut now = look(BACK, 0.1);
        run(&mut dead, 1.5, &now);
        now.head = [-1.0, 1.0, 0.2, 0.0];
        now.mouth = 1.0;
        let (peek, _) = driven(dead.tick(DT, &now, 200));
        assert!((peek[NECK] - (DEFAULT_POSITION[NECK] - 1.0)).abs() < 1e-9);
        assert!((peek[NECK + 2] - 0.2).abs() < 1e-9);
        assert_eq!(peek[MOUTH_INDEX], mouth_target(1.0));
    }

    #[test]
    fn it_gives_up_when_it_does_not_go_over_or_lands_on_its_front() {
        let mut held = PlayDead::new(DEFAULT_POSITION);
        assert!(matches!(
            run(&mut held, 3.0, &look(UP, 0.0)),
            Step::Done { .. }
        ));
        let mut front = PlayDead::new(DEFAULT_POSITION);
        front.tick(DT, &look([0.9, 0.0, -0.4], 6.0), 200);
        assert!(matches!(
            run(&mut front, 1.0, &look([1.0, 0.0, 0.05], 0.1)),
            Step::Done { .. }
        ));
    }

    /// Every pose is inside what the servos do.
    #[test]
    fn the_poses_are_within_reach() {
        for pose in [CROUCH, THROW, FEET_UP] {
            for (i, v) in pose.joints().iter().enumerate() {
                assert!(v.abs() < 1.57, "joint {i} at {v}");
            }
        }
    }
}
