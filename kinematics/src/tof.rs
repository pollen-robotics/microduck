//! ToF reprojection: an 8×8 grid of distances becomes points in the trunk.
//!
//! `tofd` publishes what the sensor sees — slant ranges along fixed beams in
//! the sensor's own frame. What a consumer wants is geometry the robot can act
//! on: where each return sits in the trunk frame, with the two systematic
//! nuisances filtered the way the prototype runtime settled on:
//!
//!   - **Floor returns.** A head looking down sees the floor at every range;
//!     a beam whose slant range times its downward component reaches the
//!     sensor's height above the floor (times a safety factor, for pose error)
//!     hit the floor, not an obstacle.
//!   - **Too-close returns.** Below ~10 cm the sensor's readings stop being
//!     trustworthy — cover-glass crosstalk and pulse pile-up produce phantom
//!     short returns — so a reading in that band is discarded as noise.
//!   - **Drops.** A steep beam returning from well below the floor went over
//!     an edge, and is a drop rather than floor.
//!
//! The sensor pose comes from [`HeadFk::tof_in_trunk`] per frame, and the
//! trunk's height above the floor from the MJCF itself
//! ([`Model::trunk_height_m`]) — no transcribed constants.
//!
//! This lives in `kinematics`, not the `tof` crate, on purpose: it is pure
//! geometry, and the `tof` crate carries the vendored ST C driver that clients
//! like `robotctl` must never have to link.

use crate::head::HeadFk;
use crate::{Model, Pose, Quat};

/// The grid every VL53L5CX/L8CX ranges in 8×8 mode.
pub const ROWS: usize = 8;
pub const COLS: usize = 8;
const N_ZONES: usize = ROWS * COLS;

/// The sensor's square field of view, degrees per axis — 45°×45° per ST's
/// datasheet for both generations, the value the prototype's beam table used.
pub const FOV_DEG: f64 = 45.0;

/// What one zone's return turned out to be, once it has a place in the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Zone {
    /// No usable return — nothing in range, or the sensor said the
    /// measurement is not to be trusted.
    Empty,
    /// A return inside the short-range noise band ([`Reprojector::MIN_RANGE_M`]).
    TooClose,
    /// The beam reached the floor before anything stood in its way.
    Floor {
        /// Where it touched, in the trunk frame — for drawing the ground the
        /// robot has actually confirmed, not for avoiding.
        point: [f64; 3],
    },
    /// The beam went over an edge, returning from well below the floor
    /// ([`Reprojector::DROP_M`]).
    Drop {
        /// Where it landed, in the trunk frame.
        point: [f64; 3],
        /// Where it passed the floor's height, in the trunk frame: the edge
        /// is no further.
        edge: [f64; 3],
        /// How far below the floor it landed, metres.
        depth: f64,
    },
    /// Something is there.
    Hit {
        /// The return, in the trunk frame, metres.
        point: [f64; 3],
        /// Horizontal distance from the *sensor*, in the gravity-levelled
        /// frame — what [`Reprojector::MIN_RANGE_M`] is compared against. Not
        /// a distance from the trunk: avoidance that wants one measures it
        /// from `point`.
        range: f64,
        /// Height above the floor, metres, in the gravity-levelled frame. It
        /// is what tells a chair leg from a table top the robot can walk
        /// under.
        height: f64,
    },
}

/// What the trunk itself is doing — the half of the geometry the head joints
/// cannot know. The floor filter reasons about *world* down; a trunk pitched
/// forward carries the whole head chain with it, and ignoring that labels the
/// floor an obstacle exactly when the robot leans at it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Posture {
    /// Projected gravity in the trunk frame, as `robot.state` reports it.
    /// Upright is about `[0, 0, -1]`.
    pub gravity: [f64; 3],
    /// Measured trunk height above the floor, metres — contact odometry's Z is
    /// exactly this. `None` falls back to the model's standing rest height.
    pub trunk_height_m: Option<f64>,
}

impl Default for Posture {
    /// A robot standing upright at its rest height.
    fn default() -> Self {
        Self {
            gravity: [0.0, 0.0, -1.0],
            trunk_height_m: None,
        }
    }
}

pub struct Reprojector {
    fk: HeadFk,
    /// Unit beam directions in the sensor frame (+x forward, +y left, +z up),
    /// row-major like the wire frame.
    beams: [[f64; 3]; N_ZONES],
    /// What a zone's reading is multiplied by to be the distance along its beam.
    slant: [f64; N_ZONES],
    trunk_height_m: f64,
}

impl Reprojector {
    /// Fraction of the sensor's height above the floor a downward beam must
    /// cover before it counts as a floor hit. Below 1.0 so FK and posture
    /// error make returns *near* the floor read as floor, not as obstacles —
    /// the prototype's tuned value.
    pub const FLOOR_SAFETY: f64 = 0.85;

    /// Returns closer than this (horizontally) are discarded: under ~10 cm the
    /// sensor's own crosstalk produces phantom short readings.
    pub const MIN_RANGE_M: f64 = 0.10;

    /// A return this far below the floor, plus [`Self::DROP_PER_M`] per metre
    /// it landed out, went over an edge. The slope allows for pitch error.
    pub const DROP_M: f64 = 0.05;
    /// See [`Self::DROP_M`].
    pub const DROP_PER_M: f64 = 0.03;

    /// Only beams at least this steep (sine of the angle below the horizon)
    /// are judged: a shallow one lands too far out to tell.
    pub const DROP_MIN_DOWNWARD: f64 = 0.26;

    pub fn new(model: &'static Model) -> Self {
        // Zone centres, evenly spread over the FOV with a half-zone inset at
        // the edges (an 8-zone row has 8 centres, not 9 fenceposts). Row 0 is
        // the top of the grid, column 0 the sensor's left — matching how the
        // prototype's streamer ordered the very same ULD buffer.
        let half = (FOV_DEG / 2.0 - FOV_DEG / (COLS as f64) / 2.0).to_radians();
        let step = 2.0 * half / (COLS as f64 - 1.0);
        let mut beams = [[0.0; 3]; N_ZONES];
        for (i, beam) in beams.iter_mut().enumerate() {
            let elevation = ((i / COLS) as f64).mul_add(-step, half);
            let azimuth = ((i % COLS) as f64).mul_add(-step, half);
            *beam = [
                elevation.cos() * azimuth.cos(),
                elevation.cos() * azimuth.sin(),
                elevation.sin(),
            ];
        }
        Self {
            fk: HeadFk::new(model),
            beams,
            slant: [1.0; N_ZONES],
            trunk_height_m: model.trunk_height_m(),
        }
    }

    /// The real sensor: it reports the distance along its own axis, not along each beam. Measured
    /// for the map against a scanned room (`mapping-design.md` §7), and again on a DVT's floor on
    /// 2026-12-16: read along the beams, the floor is nearly 3 cm too high and gets taken for an
    /// obstacle.
    pub fn measured() -> Self {
        let mut rp = Self::alpha();
        rp.slant = std::array::from_fn(|i| 1.0 / rp.beams[i][0]);
        rp
    }

    pub fn alpha() -> Self {
        Self::new(Model::alpha())
    }

    /// The unit beam directions, in the sensor's own frame, row-major like the wire's
    /// zones. Exposed for geometry that reasons about the beams themselves rather than
    /// about where they landed — [`crate::hand`]'s plane fit, which needs the direction a
    /// slant range was measured along.
    pub fn beams(&self) -> &[[f64; 3]; N_ZONES] {
        &self.beams
    }

    /// The sensor's pose in the trunk frame at these head joints — for a
    /// consumer that wants the raw geometry (a point-cloud view, a map).
    pub fn sensor_in_trunk(&self, head_joints: [f64; 4]) -> Pose {
        self.fk.tof_in_trunk(head_joints)
    }

    /// Which beams are steep enough to be judged for a drop at this head pose and posture.
    pub fn judged(&self, head_joints: [f64; 4], posture: &Posture) -> [bool; N_ZONES] {
        let sensor = self.fk.tof_in_trunk(head_joints);
        let level = level_from_gravity(posture.gravity);
        std::array::from_fn(|i| {
            -level.rotate(sensor.quat.rotate(self.beams[i]))[2] >= Self::DROP_MIN_DOWNWARD
        })
    }

    /// Where each judged beam would meet the floor, at this head pose and posture: its slant
    /// range and the point, in the trunk frame. `None` for a beam not steep enough to judge.
    ///
    /// For a beam that came back with nothing: a steep beam that should have met the floor
    /// within reach and saw no target went over an edge too high to return from — the table.
    pub fn floor_reach(
        &self,
        head_joints: [f64; 4],
        posture: &Posture,
    ) -> [Option<(f64, [f64; 3])>; N_ZONES] {
        let sensor = self.fk.tof_in_trunk(head_joints);
        let level = level_from_gravity(posture.gravity);
        let trunk_height = posture.trunk_height_m.unwrap_or(self.trunk_height_m);
        let above_floor = level.rotate(sensor.pos)[2] + trunk_height;
        std::array::from_fn(|i| {
            let dir = sensor.quat.rotate(self.beams[i]);
            let downward = -level.rotate(dir)[2];
            if above_floor <= 0.0 || downward < Self::DROP_MIN_DOWNWARD {
                return None;
            }
            let r = above_floor / downward;
            Some((
                r,
                [
                    r.mul_add(dir[0], sensor.pos[0]),
                    r.mul_add(dir[1], sensor.pos[1]),
                    r.mul_add(dir[2], sensor.pos[2]),
                ],
            ))
        })
    }

    /// Reproject one frame.
    ///
    /// `ranges_m` is the frame's 64 slant ranges in row-major order, `None`
    /// where the sensor reported nothing usable (the caller interprets the
    /// wire's status codes — that contract lives with the protocol, not here).
    /// `head_joints` = `[neck_pitch, head_pitch, head_yaw, head_roll]`,
    /// measured, from the same `robot.state` tick as near the frame as the
    /// caller has; `posture` is the trunk's own tilt and height from the same
    /// state. Points come out in the trunk frame; the floor and range
    /// *verdicts* are computed in the gravity-levelled frame, because "down"
    /// is the IMU's to say, not the trunk's.
    pub fn project(
        &self,
        ranges_m: &[Option<f64>; N_ZONES],
        head_joints: [f64; 4],
        posture: &Posture,
    ) -> [Zone; N_ZONES] {
        let sensor = self.fk.tof_in_trunk(head_joints);
        // Trunk → levelled: the rotation that takes the measured gravity to
        // straight down, so the filter's Z axis is the world's.
        let level = level_from_gravity(posture.gravity);
        let sensor_level = level.rotate(sensor.pos);
        let trunk_height = posture.trunk_height_m.unwrap_or(self.trunk_height_m);
        let above_floor = sensor_level[2] + trunk_height;
        let floor_threshold = above_floor * Self::FLOOR_SAFETY;

        let mut zones = [Zone::Empty; N_ZONES];
        for (i, range) in ranges_m.iter().enumerate() {
            let Some(r) = range.map(|r| r * self.slant[i]) else {
                continue;
            };
            let dir = sensor.quat.rotate(self.beams[i]);
            let dir_level = level.rotate(dir);
            // Positive when the beam looks below the *world* horizon.
            let downward = -dir_level[2];
            let point = [
                r.mul_add(dir[0], sensor.pos[0]),
                r.mul_add(dir[1], sensor.pos[1]),
                r.mul_add(dir[2], sensor.pos[2]),
            ];
            let horizontal = r * (dir_level[0] * dir_level[0] + dir_level[1] * dir_level[1]).sqrt();
            if above_floor > 0.0 && downward > 0.0 && r * downward >= floor_threshold {
                let below = r.mul_add(downward, -above_floor);
                if downward >= Self::DROP_MIN_DOWNWARD
                    && below >= Self::DROP_PER_M.mul_add(horizontal, Self::DROP_M)
                {
                    // Along the beam to the floor's height.
                    let t = above_floor / downward;
                    let edge = [
                        t.mul_add(dir[0], sensor.pos[0]),
                        t.mul_add(dir[1], sensor.pos[1]),
                        t.mul_add(dir[2], sensor.pos[2]),
                    ];
                    zones[i] = Zone::Drop {
                        point,
                        edge,
                        depth: below,
                    };
                } else {
                    zones[i] = Zone::Floor { point };
                }
                continue;
            }
            if horizontal < Self::MIN_RANGE_M {
                zones[i] = Zone::TooClose;
                continue;
            }
            zones[i] = Zone::Hit {
                point,
                range: horizontal,
                height: level.rotate(point)[2] + trunk_height,
            };
        }
        zones
    }
}

/// The rotation taking the trunk-frame gravity to straight down. Identity for
/// a gravity too small to trust — an IMU that has not converged should level
/// nothing rather than something random.
/// The rotation taking the trunk frame to the gravity-levelled one: measured `gravity` (trunk
/// frame, as [`Posture::gravity`]) to straight down. Identity for a reading too weak to trust.
pub fn level_from_gravity(gravity: [f64; 3]) -> Quat {
    let n = gravity[2]
        .mul_add(
            gravity[2],
            gravity[1].mul_add(gravity[1], gravity[0] * gravity[0]),
        )
        .sqrt();
    if n < 0.5 {
        return Quat::IDENTITY;
    }
    let g = [gravity[0] / n, gravity[1] / n, gravity[2] / n];
    let down = [0.0, 0.0, -1.0f64];
    let axis = [
        g[2].mul_add(-down[1], g[1] * down[2]),
        g[0].mul_add(-down[2], g[2] * down[0]),
        g[1].mul_add(-down[0], g[0] * down[1]),
    ];
    let s = axis[2]
        .mul_add(axis[2], axis[1].mul_add(axis[1], axis[0] * axis[0]))
        .sqrt();
    let c = g[2].mul_add(down[2], g[1].mul_add(down[1], g[0] * down[0]));
    if s < 1e-9 {
        return if c > 0.0 {
            Quat::IDENTITY
        } else {
            // Hanging exactly upside down: any horizontal axis will do.
            Quat::from_axis_angle([1.0, 0.0, 0.0], std::f64::consts::PI)
        };
    }
    Quat::from_axis_angle([axis[0] / s, axis[1] / s, axis[2] / s], s.atan2(c))
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEVEL: [f64; 4] = [0.0; 4];
    /// Centre-ish zone: row 3, column 3 — slightly up-left of the optical axis.
    const CENTRE: usize = 3 * COLS + 3;

    fn one_return(zone: usize, r: f64) -> [Option<f64>; N_ZONES] {
        let mut ranges = [None; N_ZONES];
        ranges[zone] = Some(r);
        ranges
    }

    /// A metre-out return near the optical axis of a level head lands about a
    /// metre forward of the trunk, at roughly the sensor's height — the sanity
    /// anchor for every convention in the pipeline at once.
    #[test]
    fn a_forward_return_lands_a_metre_ahead() {
        let rp = Reprojector::alpha();
        let zones = rp.project(&one_return(CENTRE, 1.0), LEVEL, &Posture::default());
        let Zone::Hit { point, range, .. } = zones[CENTRE] else {
            panic!("expected a hit, got {:?}", zones[CENTRE]);
        };
        let sensor = rp.sensor_in_trunk(LEVEL);
        assert!((0.8..=1.2).contains(&point[0]), "x: {point:?}");
        assert!(point[1].abs() < 0.3, "y: {point:?}");
        assert!((point[2] - sensor.pos[2]).abs() < 0.3, "z: {point:?}");
        assert!((0.8..=1.05).contains(&range), "range: {range}");
    }

    /// A hit's height is measured from the floor, not from the trunk: obstacle avoidance drops
    /// returns above the duck (a table it can walk under), and a height in the trunk frame would
    /// be off by the whole trunk height.
    #[test]
    fn a_hit_knows_its_height_above_the_floor() {
        let rp = Reprojector::alpha();
        let posture = Posture {
            gravity: [0.0, 0.0, -1.0],
            trunk_height_m: Some(0.2),
        };
        let zones = rp.project(&one_return(CENTRE, 1.0), LEVEL, &posture);
        let Zone::Hit { point, height, .. } = zones[CENTRE] else {
            panic!("expected a hit, got {:?}", zones[CENTRE]);
        };
        assert!(
            (height - (point[2] + 0.2)).abs() < 1e-9,
            "upright: height {height} for a point at z {} in the trunk",
            point[2]
        );
        assert!(height > 0.1, "above the floor: {height}");
    }

    /// Head pitched down: a bottom-row beam at floor distance is the floor;
    /// the same beam interrupted early is an obstacle. This is the filter's
    /// whole job in two returns.
    #[test]
    fn the_floor_is_floor_and_a_thing_before_it_is_not() {
        let rp = Reprojector::alpha();
        let looking_down = [0.0, 0.3, 0.0, 0.0];
        // A low row, centre column: a beam that reaches the floor at a
        // walking-relevant distance rather than at the robot's own feet.
        let zone = 6 * COLS + 3;

        let sensor = rp.sensor_in_trunk(looking_down);
        let above_floor = sensor.pos[2] + Model::alpha().trunk_height_m();
        let dir = sensor.quat.rotate(rp.beams[zone]);
        assert!(
            dir[2] < -0.3,
            "the test beam must look well below the horizon"
        );
        let to_floor = above_floor / -dir[2];

        let at_floor = rp.project(
            &one_return(zone, to_floor),
            looking_down,
            &Posture::default(),
        );
        let Zone::Floor { point } = at_floor[zone] else {
            panic!("expected the floor, got {:?}", at_floor[zone]);
        };
        assert!(
            (point[2] + Model::alpha().trunk_height_m()).abs() < 0.02,
            "a floor touch sits at floor height: z = {}",
            point[2]
        );

        let interrupted = rp.project(
            &one_return(zone, to_floor * 0.75),
            looking_down,
            &Posture::default(),
        );
        assert!(
            matches!(interrupted[zone], Zone::Hit { .. }),
            "three quarters of the way to the floor is an obstacle: {:?}",
            interrupted[zone]
        );
    }

    /// A return a stair below the floor is a drop, not floor.
    #[test]
    fn a_return_below_the_floor_is_not_the_floor() {
        let rp = Reprojector::alpha();
        let looking_down = [0.0, 0.3, 0.0, 0.0];
        let zone = 6 * COLS + 3;
        let sensor = rp.sensor_in_trunk(looking_down);
        let above_floor = sensor.pos[2] + Model::alpha().trunk_height_m();
        let down = -sensor.quat.rotate(rp.beams[zone])[2];
        let past_the_edge = (above_floor + 0.10) / down;
        let zones = rp.project(
            &one_return(zone, past_the_edge),
            looking_down,
            &Posture::default(),
        );
        let Zone::Drop { point, edge, depth } = zones[zone] else {
            panic!("10 cm below the floor is not the floor: {:?}", zones[zone]);
        };
        assert!((depth - 0.10).abs() < 0.01, "depth {depth}");
        let floor_z = -Model::alpha().trunk_height_m();
        assert!(
            (edge[2] - floor_z).abs() < 0.01,
            "the edge point is at floor height: {edge:?}"
        );
        assert!(
            edge[0] < point[0],
            "and before where the beam landed: {edge:?} {point:?}"
        );
    }

    /// A return a few cm low is still floor.
    #[test]
    fn a_return_a_little_below_the_floor_is_still_the_floor() {
        let rp = Reprojector::alpha();
        let looking_down = [0.0, 0.3, 0.0, 0.0];
        let zone = 6 * COLS + 3;
        let sensor = rp.sensor_in_trunk(looking_down);
        let above_floor = sensor.pos[2] + Model::alpha().trunk_height_m();
        let down = -sensor.quat.rotate(rp.beams[zone])[2];
        let zones = rp.project(
            &one_return(zone, (above_floor + 0.03) / down),
            looking_down,
            &Posture::default(),
        );
        assert!(
            matches!(zones[zone], Zone::Floor { .. }),
            "{:?}",
            zones[zone]
        );
    }

    /// `judged` is the beams `project` judges, with the trunk tilted too.
    #[test]
    fn judged_beams_are_the_ones_project_calls_drops() {
        let rp = Reprojector::alpha();
        let head = [0.0, -0.05, 0.0, 0.0];
        let posture = Posture {
            gravity: [0.05, 0.0, -1.0],
            trunk_height_m: None,
        };
        let zones = rp.project(&[Some(3.0); N_ZONES], head, &posture);
        let judged = rp.judged(head, &posture);
        for i in 0..N_ZONES {
            assert_eq!(judged[i], matches!(zones[i], Zone::Drop { .. }), "zone {i}");
        }
        assert!(judged.iter().any(|&j| j), "some beam is judged");
    }

    /// A shallow beam is not judged for a drop, however deep.
    #[test]
    fn a_shallow_beam_is_not_judged_for_a_drop() {
        let rp = Reprojector::alpha();
        let level = [0.0; 4];
        let sensor = rp.sensor_in_trunk(level);
        let above_floor = sensor.pos[2] + Model::alpha().trunk_height_m();
        let zone = (0..N_ZONES)
            .find(|&z| {
                let down = -sensor.quat.rotate(rp.beams[z])[2];
                (0.05..Reprojector::DROP_MIN_DOWNWARD).contains(&down)
            })
            .expect("a level head has shallow downward beams");
        let down = -sensor.quat.rotate(rp.beams[zone])[2];
        let zones = rp.project(
            &one_return(zone, (above_floor + 0.20) / down),
            level,
            &Posture::default(),
        );
        assert!(
            matches!(zones[zone], Zone::Floor { .. }),
            "{:?}",
            zones[zone]
        );
    }

    /// A level head's top-row beams look *up*: however far the return, it can
    /// never be called floor.
    #[test]
    fn an_upward_beam_is_never_the_floor() {
        let rp = Reprojector::alpha();
        let zones = rp.project(&one_return(3, 4.0), LEVEL, &Posture::default());
        assert!(
            matches!(zones[3], Zone::Hit { .. }),
            "an upward 4 m return must be a hit: {:?}",
            zones[3]
        );
    }

    #[test]
    fn the_noise_band_and_the_silence_are_named() {
        let rp = Reprojector::alpha();
        let zones = rp.project(&one_return(CENTRE, 0.05), LEVEL, &Posture::default());
        assert_eq!(zones[CENTRE], Zone::TooClose);
        assert_eq!(zones[0], Zone::Empty, "no return is no zone");
    }

    /// A level head on a trunk *leaned* forward stares at the floor even
    /// though its joints say otherwise — the IMU is the only witness, and the
    /// filter must believe it. This is the hold-the-robot-tilted-by-hand case.
    #[test]
    fn a_leaning_trunk_makes_a_forward_beam_floor() {
        let rp = Reprojector::alpha();

        // Pitch the trunk 0.6 rad nose-down: gravity as the IMU would project it.
        let lean = Quat::from_axis_angle([0.0, 1.0, 0.0], 0.6);
        let gravity = lean.conjugate().rotate([0.0, 0.0, -1.0]);
        let leaned = Posture {
            gravity,
            trunk_height_m: None,
        };

        // A centre beam return at roughly where the floor now is.
        let sensor = rp.sensor_in_trunk(LEVEL);
        let dir = level_from_gravity(gravity).rotate(sensor.quat.rotate(rp.beams[CENTRE]));
        assert!(dir[2] < -0.3, "the leaned beam must point at the floor");
        let above =
            level_from_gravity(gravity).rotate(sensor.pos)[2] + Model::alpha().trunk_height_m();
        let to_floor = above / -dir[2];

        let leaned_zones = rp.project(&one_return(CENTRE, to_floor), LEVEL, &leaned);
        assert!(
            matches!(leaned_zones[CENTRE], Zone::Floor { .. }),
            "the IMU says this is the floor: {:?}",
            leaned_zones[CENTRE]
        );

        // The same return on an upright trunk is a thing ahead, not floor.
        let upright = rp.project(&one_return(CENTRE, to_floor), LEVEL, &Posture::default());
        assert!(
            matches!(upright[CENTRE], Zone::Hit { .. }),
            "upright, the same range is an obstacle: {:?}",
            upright[CENTRE]
        );
    }

    /// Yawing the head left must swing the reprojected point left (+y) in the
    /// trunk frame — the FK is actually in the loop, not a fixed mount.
    #[test]
    fn the_head_pose_steers_the_points() {
        let rp = Reprojector::alpha();
        let ahead = rp.project(&one_return(CENTRE, 1.0), LEVEL, &Posture::default());
        let left = rp.project(
            &one_return(CENTRE, 1.0),
            [0.0, 0.0, 0.8, 0.0],
            &Posture::default(),
        );
        let (Zone::Hit { point: a, .. }, Zone::Hit { point: l, .. }) =
            (ahead[CENTRE], left[CENTRE])
        else {
            panic!("both should hit");
        };
        assert!(
            l[1] > a[1] + 0.3,
            "a yawed-left head must place the return further left: {a:?} vs {l:?}"
        );
    }
}
