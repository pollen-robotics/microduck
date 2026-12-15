//! Where the robot is, estimated from its own legs and IMU.
//!
//! A port of the prototype runtime's contact-based odometry, itself derived
//! from Rhoban's humanoid `model_service`. The idea: at any moment one point of
//! one sole is the robot's contact with the ground. Anchor that point to the
//! world (it is on flat ground, so its world Z is 0 and its world X/Y are
//! wherever it was when it became the anchor), orient the trunk by the IMU, and
//! the trunk's world position follows by forward kinematics. When some other
//! sole corner drops below the anchor — a step — the anchor moves there, at
//! that corner's current world X/Y, so the estimate never jumps.
//!
//! Two changes from the prototype:
//!   - The foot chains come from the `kinematics` crate's MJCF model instead of
//!     hand-transcribed segment tables — the geometry has one source of truth.
//!   - Each foot's chain is evaluated once per tick and its four corners are
//!     transformed through the result; the prototype re-walked a full leg chain
//!     per corner (9 chain evaluations per tick, now 2).
//!
//! Heading is whatever the IMU's integrated yaw says — there is no
//! magnetometer, so the world frame is "wherever the robot was looking at
//! boot", which is all a relative-motion consumer needs.
//!
//! Alpha only, like the daemon: v1/v1.5 geometry stayed in the prototype.
//!
//! The candidate contact points — the "sole corners" — are an [`AnchorSet`],
//! sampled on the sole mesh by `microduck_rl/scripts/odom_anchor_points.py`
//! (see [`anchors`]). [`Odometry::alpha`] uses [`ALPHA16`], a 4x4 grid over
//! the whole sole on the mesh: in the MuJoCo twin over a 3.2 m walk it drifted
//! 9 mm where the legacy v1.5 bbox ([`V15`]) drifted 17 mm and the flat
//! patch's four corners ([`ALPHA4`]) 16 mm, and it stands at the true height
//! (V15 sat 3.7 mm high). The scan costs about half a microsecond more.
//!
//! **While a footstep walk drives, "lowest" is judged against the floor** and not the IMU's
//! vertical — see [`level`]: a few degrees between the two choose the wrong foot, and that walk
//! takes the anchor's foot for its support. Under every other policy the rule is the plain one,
//! to the last bit ([`Driver`]).

mod anchors;
mod level;

pub use anchors::{ALPHA4, ALPHA16, AnchorSet, V15};
use duck_ipc_proto::JOINT_NAMES;
use kinematics::{Model, Pose, Quat, SiteId};
use level::{Level, Stance, V3};

/// A candidate corner must sit below world Z = `-SWITCH_MARGIN` to bid for the
/// anchor. The anchor itself sits at Z = 0, so the margin is slack for FK and
/// IMU noise, not a physical depth.
const SWITCH_MARGIN: f64 = -0.010;

/// Ticks a candidate must stay the lowest point before the anchor moves. At
/// the control loop's 50 Hz this is 40 ms — well inside a stance phase, well
/// past a one-tick glitch.
const SWITCH_CONFIRM_TICKS: u32 = 2;

/// How much lower than the anchor's foot the other one must be to take the support of a footstep
/// walk, metres. Two feet standing on a levelled floor tie, and without this their noise hands
/// the support back and forth: 74 times in 20 s of robot recordings, against 5. From 0.5 mm the
/// same recordings start to lose real steps. Within a foot there is no margin, as in training.
const FOOT_MARGIN: f64 = 0.0003;

/// [`JOINT_NAMES`] positions of the legs: everything but the neck, the head and the mouth.
const LEG_JOINTS: [usize; 10] = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14];

/// What has the robot, as far as the choice of the support foot goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Driver {
    /// The gait, with nothing asking it to move: the robot is meant to be standing on both
    /// feet. The floor's tilt against the IMU is learnt, and changes nothing yet.
    Standing,
    /// A footstep walk. The support foot is chosen with the tilt last learnt, which is frozen.
    Footsteps,
    /// Anything else. The estimate is the plain one and nothing is learnt.
    Other,
}

const LEFT: usize = 0;
const RIGHT: usize = 1;

/// The sole centre in the `*_foot` site frame (x forward): the frame footsteps are planned and
/// tracked in. microduck_rl `src/mjlab_microduck/footsteps.py`, `SOLE_CENTER_IN_SITE`, re-measured
/// 2026-12-11 on the final-CAD model: (+7.0, 0.0) mm, sole 54.0 x 41.2 mm.
pub const SOLE_CENTRE_IN_SITE: [f64; 3] = [0.007, 0.0, 0.0];

pub struct Odometry {
    model: &'static Model,
    feet: [SiteId; 2],
    /// The candidate contact points on each sole.
    anchors: &'static AnchorSet,
    /// `JOINT_NAMES` position → model joint index. `None` for the mouth, which
    /// moves no leg.
    joint_map: [Option<usize>; JOINT_NAMES.len()],
    /// Scratch angle slice in model order, reused every tick.
    angles: Vec<f64>,
    /// Which foot the anchor is on.
    anchor_foot: usize,
    /// The contact point, in that foot's site frame.
    anchor_local: [f64; 3],
    /// The contact point's world X/Y. Its Z is 0 by definition: flat ground.
    anchor_xy: [f64; 2],
    position: [f64; 3],
    yaw: f64,
    /// A corner bidding to become the anchor: (foot, local point, world X/Y).
    pending: Option<(usize, [f64; 3], [f64; 2])>,
    pending_ticks: u32,
    /// True until the first update seeds `anchor_xy` from the actual startup
    /// pose, so the trunk starts at (0, 0) instead of offset by the foot.
    needs_init: bool,
    /// Planar sole-centre poses `[x, y, yaw]` of the left and right foot in the world frame.
    soles: [[f64; 3]; 2],
    /// The floor's vertical against the IMU's, for a footstep walk's support foot.
    level: Level,
    /// The last sample was a footstep walk's.
    levelled: bool,
    /// Every contact point of each sole in the trunk frame. Scratch, filled only for [`level`].
    points: [Vec<V3>; 2],
}

impl Odometry {
    pub fn new(model: &'static Model, anchors: &'static AnchorSet) -> Self {
        let feet = [
            model.site("left_foot").expect("model has a left_foot site"),
            model
                .site("right_foot")
                .expect("model has a right_foot site"),
        ];
        Self {
            feet,
            anchors,
            joint_map: JOINT_NAMES.map(|name| model.joint_index(name)),
            angles: vec![0.0; model.num_joints()],
            model,
            anchor_foot: LEFT,
            anchor_local: [0.0; 3],
            anchor_xy: [0.0; 2],
            position: [0.0; 3],
            yaw: 0.0,
            pending: None,
            pending_ticks: 0,
            needs_init: true,
            soles: [[0.0; 3]; 2],
            level: Level::default(),
            levelled: false,
            points: [Vec::new(), Vec::new()],
        }
    }

    /// The alpha robot with the [`ALPHA16`] grid — the production estimator.
    pub fn alpha() -> Self {
        Self::new(Model::alpha(), &ALPHA16)
    }

    /// The alpha robot with a chosen anchor set.
    pub fn alpha_with(anchors: &'static AnchorSet) -> Self {
        Self::new(Model::alpha(), anchors)
    }

    /// The anchor set this estimator picks its contact point from.
    pub fn anchors(&self) -> &'static AnchorSet {
        self.anchors
    }

    /// Advance the estimate by one sensor sample.
    ///
    /// `joints` are measured angles in [`JOINT_NAMES`] order (the mouth is
    /// ignored); `quat_wxyz` is the IMU's trunk-in-world orientation. Call it
    /// on fresh samples only — a coasted tick has nothing new to say.
    pub fn update(
        &mut self,
        joints: &[f64; JOINT_NAMES.len()],
        quat_wxyz: [f64; 4],
        driver: Driver,
    ) {
        for (angle, idx) in joints.iter().zip(self.joint_map) {
            if let Some(idx) = idx {
                self.angles[idx] = *angle;
            }
        }
        let [w, x, y, z] = quat_wxyz;
        let rot = Quat::new(w, x, y, z).normalized();

        // Both foot poses, once — everything below reads these.
        let feet = [
            self.model.site_pose(self.feet[LEFT], &self.angles),
            self.model.site_pose(self.feet[RIGHT], &self.angles),
        ];

        if self.needs_init {
            let anchor_world = rot.rotate(feet[self.anchor_foot].pos);
            self.anchor_xy = [anchor_world[0], anchor_world[1]];
            self.needs_init = false;
        }

        self.reproject(rot, &feet);

        let footsteps = driver == Driver::Footsteps;
        let up = rot.conjugate().rotate([0.0, 0.0, 1.0]);
        if driver != Driver::Other || self.levelled {
            self.place_points(&feet);
        }
        if driver == Driver::Standing {
            self.level.watch(&Stance {
                legs: &LEG_JOINTS.map(|i| joints[i]),
                up,
                points: [&self.points[LEFT], &self.points[RIGHT]],
                soles: feet.map(|f| f.quat.rotate([0.0, 0.0, 1.0])),
            });
        } else {
            self.level.interrupt();
        }
        if footsteps {
            self.position[2] = self.height(up);
        }
        if footsteps != self.levelled {
            self.levelled = footsteps;
            self.pending = None;
            self.pending_ticks = 0;
            // Back to the plain rule on the point it would hold, now: it would get there in two
            // samples anyway, with the trunk's height off by the feet's difference meanwhile.
            if !footsteps && let Some((foot, corner, xy)) = self.lowest_over(rot, &feet, up, 0.0) {
                self.anchor_foot = foot;
                self.anchor_local = corner;
                self.anchor_xy = xy;
                self.reproject(rot, &feet);
            }
        }
        let candidate = if footsteps {
            self.lowest_over(rot, &feet, self.level.up(up), FOOT_MARGIN)
        } else {
            self.lowest_corner(rot, &feet)
        };

        // A corner below the anchor is a step landing — but only after it holds
        // the claim for SWITCH_CONFIRM_TICKS, so FK jitter cannot walk the
        // anchor around mid-stance.
        match candidate {
            None => {
                self.pending = None;
                self.pending_ticks = 0;
            }
            Some((foot, local, world_xy)) => {
                if self.pending.is_some_and(|(pf, _, _)| pf == foot) {
                    self.pending_ticks += 1;
                } else {
                    self.pending = Some((foot, local, world_xy));
                    self.pending_ticks = 1;
                }
                if self.pending_ticks >= SWITCH_CONFIRM_TICKS {
                    let (foot, local, world_xy) = self.pending.take().expect("just matched");
                    self.anchor_foot = foot;
                    self.anchor_local = local;
                    // The corner keeps the world X/Y it already has, so the
                    // estimate is continuous across the switch.
                    self.anchor_xy = world_xy;
                    self.reproject(rot, &feet);
                    if footsteps {
                        self.position[2] = self.height(up);
                    }
                    self.pending_ticks = 0;
                }
            }
        }

        self.yaw = rot.yaw();
        for (sole, pose) in self.soles.iter_mut().zip(&feet) {
            let centre = rot.rotate(pose.transform_point(SOLE_CENTRE_IN_SITE));
            *sole = [
                self.position[0] + centre[0],
                self.position[1] + centre[1],
                (rot * pose.quat).yaw(),
            ];
        }
    }

    /// How far the floor is tilted against the IMU's vertical along the line between the feet,
    /// radians, as last learnt standing. Zero until the robot has stood still for half a second.
    pub fn floor_tilt(&self) -> f64 {
        self.level.angle()
    }

    /// Trunk position in the world frame, metres. Z is height above the ground
    /// plane the anchor defines.
    pub fn position(&self) -> [f64; 3] {
        self.position
    }

    /// Trunk heading, radians, in the IMU's boot-relative world frame.
    pub fn yaw(&self) -> f64 {
        self.yaw
    }

    /// The contact anchor's world X/Y — where the estimator believes the stance
    /// foot touches the ground. For telemetry; `position` is the answer.
    pub fn anchor_xy(&self) -> [f64; 2] {
        self.anchor_xy
    }

    /// Which foot carries the anchor: 0 = left, 1 = right.
    pub fn anchor_foot(&self) -> usize {
        self.anchor_foot
    }

    /// Planar pose `[x, y, yaw]` of each sole centre ([`SOLE_CENTRE_IN_SITE`]) in the world frame,
    /// left then right — what the footstep planner plans from and the footstep policy's targets
    /// are expressed against.
    pub fn sole_poses(&self) -> [[f64; 3]; 2] {
        self.soles
    }

    /// Trunk position from the anchor: the contact point sits at
    /// (`anchor_xy`, 0), the trunk is minus the world-rotated trunk→contact
    /// vector away from it.
    fn reproject(&mut self, rot: Quat, feet: &[Pose; 2]) {
        let contact_in_trunk = feet[self.anchor_foot].transform_point(self.anchor_local);
        let contact = rot.rotate(contact_in_trunk);
        self.position = [
            self.anchor_xy[0] - contact[0],
            self.anchor_xy[1] - contact[1],
            -contact[2],
        ];
    }

    /// The lowest sole corner below the switch threshold, if any, with its
    /// current world X/Y.
    fn lowest_corner(&self, rot: Quat, feet: &[Pose; 2]) -> Option<(usize, [f64; 3], [f64; 2])> {
        let mut lowest = -SWITCH_MARGIN;
        let mut best = None;
        for foot in [LEFT, RIGHT] {
            for &corner in self.anchors.foot(foot) {
                let in_world = rot.rotate(feet[foot].transform_point(corner));
                let world = [
                    self.position[0] + in_world[0],
                    self.position[1] + in_world[1],
                    self.position[2] + in_world[2],
                ];
                if world[2] < lowest {
                    lowest = world[2];
                    best = Some((foot, corner, [world[0], world[1]]));
                }
            }
        }
        best
    }

    fn place_points(&mut self, feet: &[Pose; 2]) {
        for (foot, points) in self.points.iter_mut().enumerate() {
            points.clear();
            points.extend(
                self.anchors
                    .foot(foot)
                    .iter()
                    .map(|p| feet[foot].transform_point(*p)),
            );
        }
    }

    /// The trunk's height over the lowest sole point by the IMU, for a footstep walk: its anchor
    /// may be on the foot the IMU has higher, and its own height would then move the trunk up
    /// and down at every change of support.
    fn height(&self, up: V3) -> f64 {
        let points = self.points.iter().flatten();
        -points.map(|p| level::dot(up, *p)).fold(f64::MAX, f64::min)
    }

    /// [`Self::lowest_corner`] along `up` (in the trunk's axes) instead of the IMU's vertical,
    /// the foot without the anchor having to be `margin` lower.
    fn lowest_over(
        &self,
        rot: Quat,
        feet: &[Pose; 2],
        up: V3,
        margin: f64,
    ) -> Option<(usize, [f64; 3], [f64; 2])> {
        let anchor = level::dot(
            up,
            feet[self.anchor_foot].transform_point(self.anchor_local),
        );
        let mut lowest = -SWITCH_MARGIN;
        let mut best = None;
        for (foot, points) in self.points.iter().enumerate() {
            let handicap = if foot == self.anchor_foot {
                0.0
            } else {
                margin
            };
            for (point, &corner) in points.iter().zip(self.anchors.foot(foot)) {
                let height = level::dot(up, *point) - anchor + handicap;
                if height < lowest {
                    lowest = height;
                    best = Some((foot, corner, *point));
                }
            }
        }
        best.map(|(foot, corner, point)| {
            let in_world = rot.rotate(point);
            let xy = [
                self.position[0] + in_world[0],
                self.position[1] + in_world[1],
            ];
            (foot, corner, xy)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn yaw_quat(yaw: f64) -> [f64; 4] {
        [(yaw / 2.0).cos(), 0.0, 0.0, (yaw / 2.0).sin()]
    }

    fn roll_quat(roll: f64) -> [f64; 4] {
        [(roll / 2.0).cos(), (roll / 2.0).sin(), 0.0, 0.0]
    }

    /// The generated alpha sets must be sole points: inside the sole's
    /// footprint in the site frame and within its thickness, with the right
    /// foot the mirror image of the left.
    #[test]
    fn alpha_anchor_sets_lie_on_the_sole() {
        for set in [&ALPHA4, &ALPHA16] {
            assert_eq!(set.left.len(), set.right.len(), "{}", set.name);
            for p in set.left.iter().chain(set.right) {
                assert!((-0.021..=0.035).contains(&p[0]), "{} x {p:?}", set.name);
                assert!((-0.022..=0.022).contains(&p[1]), "{} y {p:?}", set.name);
                assert!((-0.002..=0.012).contains(&p[2]), "{} z {p:?}", set.name);
            }
            // Each foot is sampled on its own mesh, so the order differs; the
            // right sole is the left one mirrored in Y (to the sampling step).
            for l in set.left {
                let twin = set.right.iter().any(|r| {
                    (l[0] - r[0]).abs() < 3e-4
                        && (l[1] + r[1]).abs() < 3e-4
                        && (l[2] - r[2]).abs() < 3e-4
                });
                assert!(twin, "{}: no mirror of {l:?} on the right sole", set.name);
            }
        }
        assert_eq!(ALPHA4.left.len(), 4);
        assert_eq!(ALPHA16.left.len(), 16);
    }

    /// The footstep policy was trained with the support foot chosen by this rule on these very
    /// points (microduck_rl `footsteps.py`: `ODOM_ANCHOR_SET = "alpha16"`, `SWITCH_CONFIRM_TICKS = 2`,
    /// `SOLE_CENTER_IN_SITE = (0.007, 0.0)`; `infer_policy.py` `PyOdometry.SWITCH_MARGIN = -0.010`).
    /// The fixture is a copy of microduck_rl `scripts/odom_anchor_sets.json` at 877e19a7
    /// (2026-12-11, final-CAD sole). A runtime whose points or thresholds drift from training
    /// switches support at another instant than the policy expects, and every target is then
    /// expressed in the wrong foot's frame for a few ticks.
    #[test]
    fn anchors_are_the_training_sides() {
        let fixture: serde_json::Value =
            serde_json::from_str(include_str!("../tests/fixtures/odom_anchor_sets.json")).unwrap();
        for set in [&V15, &ALPHA4, &ALPHA16] {
            for (side, ours) in [("left", set.left), ("right", set.right)] {
                let theirs: Vec<[f64; 3]> =
                    serde_json::from_value(fixture["sets"][set.name][side].clone()).unwrap();
                assert_eq!(ours.len(), theirs.len(), "{} {side}", set.name);
                for (a, b) in ours.iter().zip(&theirs) {
                    for k in 0..3 {
                        // The generated file keeps six decimals: a micrometre.
                        assert!(
                            (a[k] - b[k]).abs() < 1e-6,
                            "{} {side}: {a:?} vs {b:?}",
                            set.name
                        );
                    }
                }
            }
        }
        assert_eq!(Odometry::alpha().anchors().name, "alpha16");
        assert_eq!(SWITCH_CONFIRM_TICKS, 2);
        assert_eq!(SWITCH_MARGIN, -0.010);
        assert_eq!(SOLE_CENTRE_IN_SITE, [0.007, 0.0, 0.0]);
    }

    /// The footstep follower plans from these: at the zero pose the soles sit side by side (left
    /// on +y) under the trunk, heading where the trunk heads; a yawed IMU turns them with it. A
    /// wrong sign or frame here sends every footstep target sideways.
    #[test]
    fn sole_poses_follow_the_trunk_heading() {
        for yaw in [0.0, 0.5, -2.0] {
            let mut odo = Odometry::alpha();
            odo.update(&[0.0; JOINT_NAMES.len()], yaw_quat(yaw), Driver::Other);
            let [l, r] = odo.sole_poses();
            let [px, py, _] = odo.position();
            for s in [l, r] {
                assert!(
                    (s[2] - yaw).abs() < 1e-6,
                    "sole yaw {} vs trunk {yaw}",
                    s[2]
                );
            }
            let (dx, dy) = (l[0] - r[0], l[1] - r[1]);
            let (fwd, lat) = (
                dx * yaw.cos() + dy * yaw.sin(),
                -dx * yaw.sin() + dy * yaw.cos(),
            );
            // All-zero joints, not the home pose: 102 mm apart there (84.9 mm at home).
            assert!(
                fwd.abs() < 1e-6 && (lat - 0.102).abs() < 0.002,
                "fwd {fwd} lat {lat}"
            );
            let (mx, my) = ((l[0] + r[0]) / 2.0 - px, (l[1] + r[1]) / 2.0 - py);
            assert!(
                (mx * mx + my * my).sqrt() < 0.03,
                "soles {mx}, {my} from the trunk"
            );
        }
    }

    /// Reference trajectory for the Python replica in
    /// `microduck_rl/scripts/infer_policy.py` (`PyOdometry`): the same joint
    /// and IMU sequence fed to both must give the same positions.
    /// `cargo test -p odometry -- --ignored --nocapture dump_reference_trajectory`
    #[test]
    #[ignore = "reference dump for the Python replica, run by hand"]
    fn dump_reference_trajectory() {
        for set in [&V15, &ALPHA4, &ALPHA16] {
            let mut odo = Odometry::alpha_with(set);
            let mut joints = [0.0; JOINT_NAMES.len()];
            for i in 0..400 {
                let t = i as f64;
                joints[1] = 0.15 * (0.05 * t).sin(); // left_hip_roll
                joints[2] = 0.30 * (0.07 * t).sin(); // left_hip_pitch
                joints[3] = 0.20 * (0.07 * t).cos(); // left_knee
                joints[12] = 0.30 * (0.07 * t).cos(); // right_hip_pitch
                joints[13] = 0.20 * (0.07 * t).sin(); // right_knee
                odo.update(&joints, roll_quat(0.10 * (0.05 * t).sin()), Driver::Other);
                let [x, y, z] = odo.position();
                println!(
                    "REF {} {i} {x:.9} {y:.9} {z:.9} {}",
                    set.name,
                    odo.anchor_foot()
                );
            }
        }
    }

    /// Cost of one `update` per anchor set, for sizing the set the robot
    /// runs. `cargo test -p odometry --release -- --ignored --nocapture`.
    #[test]
    #[ignore = "timing, run by hand"]
    fn update_cost_per_anchor_set() {
        let mut joints = [0.0; JOINT_NAMES.len()];
        for set in [&V15, &ALPHA4, &ALPHA16] {
            let mut odo = Odometry::alpha_with(set);
            let iters = 200_000;
            let start = std::time::Instant::now();
            for i in 0..iters {
                // Wiggle the legs so the FK and corner scan see real data.
                let t = i as f64 * 0.02;
                joints[0] = 0.3 * t.sin();
                joints[5] = 0.3 * t.cos();
                odo.update(&joints, roll_quat(0.05 * t.sin()), Driver::Other);
            }
            let per = start.elapsed().as_nanos() as f64 / iters as f64;
            println!(
                "{:>8}: {} points/foot, {per:7.0} ns per update",
                set.name,
                set.left.len()
            );
        }
    }

    /// A robot standing still is at the origin and stays there — the first
    /// update seeds the anchor so the trunk starts at (0, 0), and constant
    /// inputs must not integrate into drift.
    #[test]
    fn standing_still_stays_at_the_origin() {
        let mut odo = Odometry::alpha();
        let joints = [0.0; JOINT_NAMES.len()];
        for _ in 0..200 {
            odo.update(&joints, [1.0, 0.0, 0.0, 0.0], Driver::Other);
        }
        let [x, y, z] = odo.position();
        assert!(x.abs() < 1e-9 && y.abs() < 1e-9, "drifted to ({x}, {y})");
        assert!(z > 0.02, "trunk should stand above the ground, z = {z}");
        assert_eq!(odo.yaw(), 0.0);
    }

    #[test]
    fn yaw_follows_the_imu() {
        let mut odo = Odometry::alpha();
        let joints = [0.0; JOINT_NAMES.len()];
        for _ in 0..10 {
            odo.update(&joints, yaw_quat(0.3), Driver::Other);
        }
        assert!((odo.yaw() - 0.3).abs() < 1e-9);
    }

    /// The mouth is a face, not a leg: index 9 must not reach the FK.
    #[test]
    fn the_mouth_moves_no_odometry() {
        let mut still = Odometry::alpha();
        let mut chatting = Odometry::alpha();
        let quiet = [0.0; JOINT_NAMES.len()];
        let mut open = quiet;
        open[9] = 42.0;
        for _ in 0..10 {
            still.update(&quiet, [1.0, 0.0, 0.0, 0.0], Driver::Other);
            chatting.update(&open, [1.0, 0.0, 0.0, 0.0], Driver::Other);
        }
        assert_eq!(still.position(), chatting.position());
    }

    /// A one-tick disturbance must not move the anchor; a held one must. This
    /// is the temporal confirmation doing its job against FK/IMU glitches.
    #[test]
    fn the_anchor_switches_only_after_the_claim_holds() {
        let mut odo = Odometry::alpha();
        let joints = [0.0; JOINT_NAMES.len()];
        for _ in 0..10 {
            odo.update(&joints, [1.0, 0.0, 0.0, 0.0], Driver::Other);
        }
        let settled_foot = odo.anchor_foot();

        // Roll the trunk so the OTHER foot is clearly lower — for one tick.
        // Positive roll about +x pushes -y (the right foot) down.
        let away = if settled_foot == LEFT { 0.35 } else { -0.35 };
        odo.update(&joints, roll_quat(away), Driver::Other);
        odo.update(&joints, [1.0, 0.0, 0.0, 0.0], Driver::Other);
        assert_eq!(
            odo.anchor_foot(),
            settled_foot,
            "one glitchy tick stole the anchor"
        );

        // Held for several ticks, the other foot takes it.
        for _ in 0..5 {
            odo.update(&joints, roll_quat(away), Driver::Other);
        }
        assert_ne!(odo.anchor_foot(), settled_foot, "a held claim must win");
    }

    /// Sweeping the stance hip moves the foot under the trunk, so the trunk
    /// must travel over the anchored foot — displacement with no teleporting:
    /// every tick's step stays small.
    #[test]
    fn stance_leg_motion_translates_the_trunk_continuously() {
        let mut odo = Odometry::alpha();
        let mut joints = [0.0; JOINT_NAMES.len()];
        for _ in 0..10 {
            odo.update(&joints, [1.0, 0.0, 0.0, 0.0], Driver::Other);
        }

        let hips = [
            JOINT_NAMES
                .iter()
                .position(|n| *n == "left_hip_pitch")
                .expect("exists"),
            JOINT_NAMES
                .iter()
                .position(|n| *n == "right_hip_pitch")
                .expect("exists"),
        ];
        let start = odo.position();
        let mut last = start;
        for i in 1..=50 {
            let angle = 0.2 * (i as f64 / 50.0);
            joints[hips[0]] = angle;
            joints[hips[1]] = angle;
            odo.update(&joints, [1.0, 0.0, 0.0, 0.0], Driver::Other);
            let now = odo.position();
            let step: f64 = (0..3)
                .map(|k| (now[k] - last[k]).powi(2))
                .sum::<f64>()
                .sqrt();
            assert!(step < 0.02, "tick {i} jumped {step} m");
            last = now;
        }
        let moved = ((last[0] - start[0]).powi(2) + (last[1] - start[1]).powi(2)).sqrt();
        assert!(
            moved > 0.005,
            "a 0.2 rad hip sweep moved the trunk only {moved} m"
        );
        assert!(last.iter().all(|v| v.is_finite()));
    }

    // ---- the support foot against the floor's vertical ----

    /// One recorded sample: seconds from the walk's first tick, the support the robot chose
    /// (`l`, `r`, or `-` before the walk), the joints and the IMU's attitude.
    type Sample = (f64, char, [f64; JOINT_NAMES.len()], [f64; 4]);

    /// `robot_*`: 17 walks of one production robot (footstep policy run 5, 2026-12-15); `sim_*`:
    /// five of the same policy in duck-sim. Each starts with a second of standing.
    fn recordings() -> Vec<(String, Vec<Sample>)> {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/walks");
        let mut all: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .map(|entry| {
                let path = entry.unwrap().path();
                let samples = std::fs::read_to_string(&path)
                    .unwrap()
                    .lines()
                    .map(|line| {
                        let v: Vec<&str> = line.split(',').collect();
                        let n = |i: usize| v[i].parse::<f64>().unwrap();
                        let mut joints = [0.0; JOINT_NAMES.len()];
                        for (k, j) in LEG_JOINTS.into_iter().enumerate() {
                            joints[j] = n(2 + k);
                        }
                        let quat = std::array::from_fn(|k| n(12 + k));
                        (n(0), v[1].chars().next().unwrap(), joints, quat)
                    })
                    .collect();
                (
                    path.file_stem().unwrap().to_str().unwrap().to_owned(),
                    samples,
                )
            })
            .collect();
        all.sort_by(|a, b| a.0.cmp(&b.0));
        all
    }

    /// When the support changed during the recorded walk, `(seconds, foot)`, and the tilt learnt.
    fn replayed(samples: &[Sample], learn: bool) -> (Vec<(f64, char)>, f64) {
        let mut odo = Odometry::alpha();
        let (mut switches, mut before) = (Vec::new(), None);
        for (t, support, joints, quat) in samples {
            let driver = match support {
                '-' if learn => Driver::Standing,
                '-' => Driver::Other,
                _ if learn => Driver::Footsteps,
                _ => Driver::Other,
            };
            odo.update(joints, *quat, driver);
            let foot = ['l', 'r'][odo.anchor_foot()];
            if *support != '-' && before.is_some_and(|b| b != foot) {
                switches.push((*t, foot));
            }
            before = Some(foot);
        }
        (switches, odo.floor_tilt().to_degrees())
    }

    #[test]
    #[ignore = "a table, for reading"]
    fn recorded_walks() {
        for (name, samples) in recordings() {
            let recorded: Vec<(f64, char)> = samples
                .windows(2)
                .filter(|w| w[0].1 != '-' && w[0].1 != w[1].1)
                .map(|w| (w[1].0, w[1].1))
                .collect();
            let (as_is, _) = replayed(&samples, false);
            let (levelled, tilt) = replayed(&samples, true);
            let say = |v: &[(f64, char)]| {
                v.iter()
                    .take(6)
                    .map(|(t, f)| format!("{t:.2}{f}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            };
            println!(
                "{name:16} tilt {tilt:4.1} | recorded {:34} | as is {:34} | levelled {}",
                say(&recorded),
                say(&as_is),
                say(&levelled)
            );
        }
    }

    /// The robot's first right-foot support comes when the simulator's does, not half a second
    /// late or never; and a robot whose IMU agrees with its floor walks as it did.
    #[test]
    fn recorded_walks_change_support_at_the_first_step() {
        let early = |switches: &[(f64, char)]| {
            switches
                .iter()
                .any(|(t, foot)| *foot == 'r' && (0.1..0.27).contains(t))
        };
        let (mut before, mut after, mut robot) = (0, 0, 0);
        for (name, samples) in recordings() {
            let (as_is, _) = replayed(&samples, false);
            let (levelled, tilt) = replayed(&samples, true);
            if name.starts_with("sim_") {
                assert!(tilt < 0.5, "{name}: learnt {tilt}° from a level stance");
                assert!(early(&as_is) && early(&levelled), "{name}");
                continue;
            }
            assert!((1.5..3.5).contains(&tilt), "{name}: learnt {tilt}°");
            let first = levelled.iter().find(|(_, foot)| *foot == 'r');
            assert!(first.is_some_and(|(t, _)| *t < 0.8), "{name}: {levelled:?}");
            robot += 1;
            before += usize::from(early(&as_is));
            after += usize::from(early(&levelled));
        }
        assert_eq!(robot, 17);
        assert!(
            before <= 1 && after >= 11,
            "{before} early before, {after} after"
        );
    }

    /// Levelled, two feet on the floor tie; the support must not go back and forth between them
    /// on the encoders' noise, or a walk would start on a touchdown that never was.
    #[test]
    fn standing_does_not_flicker_between_the_feet() {
        for (name, samples) in recordings() {
            let mut odo = Odometry::alpha();
            let mut feet = Vec::new();
            let standing = samples.iter().filter(|s| s.1 == '-');
            for (i, (_, _, joints, quat)) in standing.enumerate() {
                if i < level::STILL_TICKS as usize {
                    odo.update(joints, *quat, Driver::Standing);
                } else {
                    odo.update(joints, *quat, Driver::Footsteps);
                    feet.push(odo.anchor_foot());
                }
            }
            let changes = feet.windows(2).filter(|w| w[0] != w[1]).count();
            assert!(changes <= 1, "{name}: {changes} changes of support at rest");
        }
    }

    /// Everything the estimate says, to the bit.
    fn bits(odo: &Odometry) -> Vec<u64> {
        let mut all = odo.position().to_vec();
        all.push(odo.yaw());
        all.extend(odo.sole_poses().iter().flatten());
        all.push(odo.anchor_foot() as f64);
        all.into_iter().map(f64::to_bits).collect()
    }

    /// Outside a footstep walk the estimate is the plain rule's, whatever was learnt standing:
    /// the walking policies read it, and it works for them.
    #[test]
    fn learning_changes_nothing_under_any_other_policy() {
        let (mut plain, mut learning) = (Odometry::alpha(), Odometry::alpha());
        for (name, samples) in recordings() {
            for (t, support, joints, quat) in &samples {
                plain.update(joints, *quat, Driver::Other);
                let driver = if *support == '-' {
                    Driver::Standing
                } else {
                    Driver::Other
                };
                learning.update(joints, *quat, driver);
                assert_eq!(bits(&plain), bits(&learning), "{name} at {t}");
            }
        }
        assert!(learning.floor_tilt() > 0.0 && plain.floor_tilt() == 0.0);
    }

    /// The same sample again under another driver: whatever moves is a jump.
    #[test]
    fn a_footstep_walk_begins_and_ends_without_a_jump() {
        for (name, samples) in recordings() {
            for cut in (40..samples.len()).step_by(3) {
                let mut odo = Odometry::alpha();
                for (_, support, joints, quat) in &samples[..cut] {
                    let walking = *support != '-';
                    odo.update(
                        joints,
                        *quat,
                        if walking {
                            Driver::Footsteps
                        } else {
                            Driver::Standing
                        },
                    );
                }
                let (_, support, joints, quat) = &samples[cut - 1];
                let next = if *support == '-' {
                    Driver::Footsteps
                } else {
                    Driver::Other
                };
                // Again as it was, for what the same driver makes of it; then the change.
                let (before, yaw) = (odo.position(), odo.yaw());
                for _ in 0..5 {
                    odo.update(joints, *quat, next);
                    let now = odo.position();
                    assert_eq!(odo.yaw(), yaw);
                    for k in 0..2 {
                        assert!((now[k] - before[k]).abs() < 1e-9, "{name} at {cut}: {k}");
                    }
                    assert!(
                        (now[2] - before[2]).abs() < 0.001,
                        "{name} at {cut}: height"
                    );
                }
            }
        }
    }

    /// Straight legs, both soles on one floor, the IMU `roll` off: what is learnt in `ticks`.
    fn stood(odo: &mut Odometry, roll: f64, ticks: u32, driver: Driver) -> f64 {
        for _ in 0..ticks {
            odo.update(
                &[0.0; JOINT_NAMES.len()],
                roll_quat(roll.to_radians()),
                driver,
            );
        }
        odo.floor_tilt().to_degrees()
    }

    #[test]
    fn standing_learns_the_floors_tilt_and_only_standing() {
        for roll in [-5.0, -3.0, 3.0, 5.0] {
            let mut odo = Odometry::alpha();
            assert_eq!(
                stood(&mut odo, roll, 100, Driver::Other),
                0.0,
                "not standing"
            );
            assert_eq!(
                stood(&mut odo, roll, level::STILL_TICKS - 1, Driver::Standing),
                0.0
            );
            let learnt = stood(&mut odo, roll, 1, Driver::Standing);
            assert!((learnt - f64::abs(roll)).abs() < 0.3, "{roll}: {learnt}");
            // Frozen once it walks, whatever the IMU then says.
            assert_eq!(stood(&mut odo, 0.0, 100, Driver::Footsteps), learnt);
            // And learnt again at the next stand.
            assert!(stood(&mut odo, 0.0, level::STILL_TICKS, Driver::Standing) < 0.3);
        }
    }

    #[test]
    fn more_than_the_bound_is_not_a_floor() {
        let mut odo = Odometry::alpha();
        let bound = level::MAX_TILT.to_degrees();
        assert_eq!(stood(&mut odo, bound + 2.0, 100, Driver::Standing), 0.0);
        let learnt = stood(&mut odo, 4.0, 100, Driver::Standing);
        assert_eq!(
            stood(&mut odo, bound + 2.0, 100, Driver::Standing),
            learnt,
            "kept, not cleared"
        );
    }

    #[test]
    fn moving_legs_teach_nothing() {
        let mut odo = Odometry::alpha();
        for i in 0..200 {
            let mut joints = [0.0; JOINT_NAMES.len()];
            joints[3] = 0.05 * (f64::from(i) * 0.3).sin();
            odo.update(&joints, roll_quat(0.05), Driver::Standing);
        }
        assert_eq!(odo.floor_tilt(), 0.0);
    }

    /// The learnt tilt chooses the foot and nothing else: the heading and the height are the
    /// IMU's, and the trunk does not move when it is learnt.
    #[test]
    fn learning_does_not_move_the_robot() {
        let mut odo = Odometry::alpha();
        stood(&mut odo, 4.0, 20, Driver::Standing);
        let before = (odo.position(), odo.yaw());
        assert!(stood(&mut odo, 4.0, 100, Driver::Standing) > 3.0);
        for (now, then) in odo.position().iter().zip(before.0) {
            assert!((now - then).abs() < 1e-9);
        }
        assert_eq!(odo.yaw(), before.1);
    }
}
