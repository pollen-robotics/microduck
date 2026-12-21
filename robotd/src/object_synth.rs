//! A detector that is not one: the box a perfect `object` detector would draw, spoilt the way a
//! real one's is, for a robot that has no camera to run one on.
//!
//! Two things use it. The error map (`object_sim.rs`, tests only) puts objects at known places
//! in front of a robot that stands still. And [`SimObject`] is the `object` detector of a robot
//! in MuJoCo: `duck-sim` has no NPU and its scene has no object, so `DUCK_SIM_OBJECT` names a
//! file saying where one is in the simulator's world, and every look of it is computed from
//! where the simulated robot really is and handed to the estimator exactly as `mediad` would
//! hand it — a box and its rays. Everything after that is the code a robot runs: the estimator,
//! the odometry it leans on and its drift, the walk, the fetch.
//!
//! **What a simulated look is not**: the real detector's boxes, misses and false alarms; this
//! unit's lens; the beak in the picture; blur. `docs/design/object-position.md` §5 has the list.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::time::SystemTime;

use super::*;

/// The ray a point is seen along from `pose`.
pub(super) fn ray_to(pose: &Pose, world: [f64; 3]) -> [f64; 2] {
    let fk = HeadFk::alpha();
    let camera = fk.camera_in_trunk_cv2(pose.head);
    let origin = camera_origin(&fk, pose);
    let rel = [
        world[0] - origin[0],
        world[1] - origin[1],
        world[2] - origin[2],
    ];
    let seen = camera.quat.conjugate().rotate(in_trunk(pose, rel));
    [seen[0] / seen[2], seen[1] / seen[2]]
}

pub(super) const FRAME: [f64; 2] = [1280.0, 720.0];

/// `mediad::laser::Geometry::ray`, for an upright camera: a pixel back to a direction by the
/// same eight rounds of fixed-point undistortion.
pub(super) fn ray_of(k: &CameraIntrinsics, [u, v]: [f64; 2]) -> [f64; 2] {
    let (xd, yd) = ((u - k.cx) / k.fx, (v - k.cy) / k.fy);
    let d = &k.distortion;
    let (k1, k2, p1, p2, k3) = (d[0], d[1], d[2], d[3], d[4]);
    let (mut x, mut y) = (xd, yd);
    for _ in 0..8 {
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (xd - dx) / radial;
        y = (yd - dy) / radial;
    }
    [x, y]
}

/// A small deterministic generator: the table must be the same on every machine.
pub(super) struct Rng(pub(super) u64);

impl Rng {
    /// Uniform in `-1..1`.
    pub(super) fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
}

#[derive(Clone, Copy)]
pub(super) enum Shape {
    /// A bottle cap: a 3 cm disc, 1.2 cm tall.
    Cap,
    /// A 2.5 cm cube.
    Cube,
    /// A pen lying on the floor, 14 cm by 1 cm, at this angle to the robot's heading, radians.
    Pen(f64),
    /// A stubby block, 9.5 by 4 cm and 1.5 cm tall, at this angle: about as long over wide as
    /// what a robot measured for its pens (2 to 2.5), so on the edge of `[object] long_min` —
    /// the shape that makes the fetch's classification and its standing place waver.
    Stub(f64),
}

impl Shape {
    /// Points of its surface, with its footprint centred on `at`.
    fn surface(self, at: [f64; 2]) -> Vec<[f64; 3]> {
        let mut points = Vec::new();
        match self {
            Shape::Cap => {
                for i in 0..24 {
                    let a = f64::from(i) * std::f64::consts::TAU / 24.0;
                    for z in [0.0, 0.012] {
                        points.push([at[0] + 0.015 * a.cos(), at[1] + 0.015 * a.sin(), z]);
                    }
                }
            }
            Shape::Cube => {
                for dx in [-0.0125, 0.0125] {
                    for dy in [-0.0125, 0.0125] {
                        for z in [0.0, 0.025] {
                            points.push([at[0] + dx, at[1] + dy, z]);
                        }
                    }
                }
            }
            Shape::Stub(angle) => {
                let (s, c) = angle.sin_cos();
                for i in 0..=19 {
                    let along = -0.0475 + 0.005 * f64::from(i);
                    for j in 0..=8 {
                        let across = -0.02 + 0.005 * f64::from(j);
                        for z in [0.0, 0.015] {
                            points.push([
                                at[0] + along * c - across * s,
                                at[1] + along * s + across * c,
                                z,
                            ]);
                        }
                    }
                }
            }
            Shape::Pen(angle) => {
                let (s, c) = angle.sin_cos();
                for i in 0..=14 {
                    let along = -0.07 + 0.01 * f64::from(i);
                    for j in 0..8 {
                        let a = f64::from(j) * std::f64::consts::TAU / 8.0;
                        let (across, z) = (0.005 * a.cos(), 0.005 + 0.005 * a.sin());
                        points.push([
                            at[0] + along * c - across * s,
                            at[1] + along * s + across * c,
                            z,
                        ]);
                    }
                }
            }
        }
        points
    }
}

/// What is wrong with the look, beyond the object's own shape.
#[derive(Clone, Copy, Default)]
pub(super) struct Spoil {
    /// Every box edge moves by up to this, pixels, either way.
    pub(super) jitter_px: f64,
    /// Every box edge moves outward by up to this share of the box.
    pub(super) loose: f64,
    /// The real camera looks this far left / further down than the head model, degrees.
    pub(super) yaw_deg: f64,
    pub(super) pitch_deg: f64,
    /// The trunk is really this much higher than odometry says, metres.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(super) height_m: f64,
}

/// The box a detector draws for `shape` at `at` seen from `pose`, as `mediad` would send it —
/// or `None` when none of it is in the picture.
pub(super) fn look(
    k: &CameraIntrinsics,
    shape: Shape,
    at: [f64; 2],
    pose: &Pose,
    spoil: Spoil,
    rng: &mut Rng,
) -> Option<proto::SeenObject> {
    let limit = 0.98 * k.invertible_radius();
    let mut edges = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    let mut inside = 0;
    let mut pixels: Vec<[f64; 2]> = Vec::new();
    for point in shape.surface(at) {
        // The real camera: the model's, turned by the mount error.
        let model = ray_to(pose, point);
        let Some(real) = uncorrect(model, spoil.yaw_deg, spoil.pitch_deg) else {
            continue;
        };
        if real[0].hypot(real[1]) > limit {
            // Past what the lens model covers: out of the picture, on whichever side it is.
            if real[0].abs() > real[1].abs() {
                edges[if real[0] < 0.0 { 0 } else { 2 }] = real[0].signum() * 1e9;
            } else {
                edges[if real[1] < 0.0 { 1 } else { 3 }] = real[1].signum() * 1e9;
            }
            continue;
        }
        let [u, v] = k.pixel_of(real);
        if (0.0..FRAME[0]).contains(&u) && (0.0..FRAME[1]).contains(&v) {
            inside += 1;
        }
        pixels.push([u, v]);
        edges = [
            edges[0].min(u),
            edges[1].min(v),
            edges[2].max(u),
            edges[3].max(v),
        ];
    }
    if inside == 0 {
        return None;
    }
    let (w, h) = (edges[2] - edges[0], edges[3] - edges[1]);
    let mut out = |edge: f64, size: f64, outward: f64| {
        edge + outward * spoil.loose * size * (rng.unit() + 1.0) / 2.0
            + spoil.jitter_px * rng.unit()
    };
    let x0 = out(edges[0], w, -1.0).clamp(0.0, FRAME[0]);
    let y0 = out(edges[1], h, -1.0).clamp(0.0, FRAME[1]);
    let x1 = out(edges[2], w, 1.0).clamp(0.0, FRAME[0]);
    let y1 = out(edges[3], h, 1.0).clamp(0.0, FRAME[1]);
    let centre = [(x0 + x1) / 2.0, (y0 + y1) / 2.0];
    Some(proto::SeenObject {
        label: LABEL.into(),
        score: 0.8,
        box_px: [x0, y0, x1, y1],
        ray: ray_of(k, centre),
        foot_ray: ray_of(k, [centre[0], y1]),
        edge_rays: Some(
            [
                [x0, centre[1]],
                [centre[0], y0],
                [x1, centre[1]],
                [centre[0], y1],
            ]
            .map(|at| ray_of(k, at)),
        ),
        axis_rays: axes(&pixels, spoil.jitter_px, rng).map(|ends| ends.map(|at| ray_of(k, at))),
        colour: None,
        clipped: y1 >= FRAME[1] - 2.0,
        hand: None,
    })
}

/// The ends of the long and short axes of the patch a thing's surface points make in the
/// picture, as `uyvy::shape` finds them on real pixels: the direction of most spread, and
/// where the points stop along it and across it — each end moved by up to `jitter` pixels.
fn axes(pixels: &[[f64; 2]], jitter: f64, rng: &mut Rng) -> Option<[[f64; 2]; 4]> {
    if pixels.len() < 4 {
        return None;
    }
    let n = pixels.len() as f64;
    let centre = pixels
        .iter()
        .fold([0.0, 0.0], |c, p| [c[0] + p[0] / n, c[1] + p[1] / n]);
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in pixels {
        let (dx, dy) = (p[0] - centre[0], p[1] - centre[1]);
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
    }
    let angle = 0.5 * (2.0 * xy).atan2(xx - yy);
    let long = [angle.cos(), angle.sin()];
    let short = [-long[1], long[0]];
    let span = |axis: [f64; 2]| {
        pixels
            .iter()
            .map(|p| (p[0] - centre[0]) * axis[0] + (p[1] - centre[1]) * axis[1])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
                (low.min(v), high.max(v))
            })
    };
    let (a, b) = (span(long), span(short));
    let (am, bm) = ((a.0 + a.1) / 2.0, (b.0 + b.1) / 2.0);
    let mut at = |along: f64, across: f64| {
        [
            centre[0] + along * long[0] + across * short[0] + jitter * rng.unit(),
            centre[1] + along * long[1] + across * short[1] + jitter * rng.unit(),
        ]
    };
    Some([at(a.0, bm), at(a.1, bm), at(am, b.0), at(am, b.1)])
}

/// How often the simulated detector looks — `mediad`'s tracking rate — and how long its
/// inference is said to take.
const SIM_PERIOD: Duration = Duration::from_millis(125);
const SIM_TOOK_MS: f64 = 25.0;
/// How often the file is looked at again.
const SIM_RELOAD: Duration = Duration::from_millis(500);

/// The simulated robot's `object` detector — see the module header.
///
/// The file is one line, `X Y [YAW_DEG PITCH_DEG] [cap|cube|pen|penDEGREES]`: the object's
/// place in the simulator's world, metres; optionally how far the real camera points off the
/// head model, degrees (the fleet's, [`robotd_params::FLEET_CAMERA_YAW_DEG`] and 0, unless
/// said); and optionally its
/// shape, a 2.5 cm cube unless said. An empty or missing file is no object.
pub(super) struct SimObject {
    file: PathBuf,
    stamp: Option<SystemTime>,
    checked: Option<Instant>,
    /// The object in the simulator's world, and the camera's mount error.
    at: Option<([f64; 2], [f64; 2])>,
    shape: Shape,
    intrinsics: CameraIntrinsics,
    rng: Rng,
    looked: Option<Instant>,
    /// Looks on their way: when each arrives.
    late: VecDeque<(Instant, proto::ObjectsSeen)>,
}

impl SimObject {
    /// From `DUCK_SIM_OBJECT`, when it is set.
    pub(super) fn from_env(intrinsics: &CameraIntrinsics) -> Option<Self> {
        let file = PathBuf::from(std::env::var_os("DUCK_SIM_OBJECT")?);
        tracing::warn!(file = %file.display(), "object: a simulated object stands in for the detector");
        Some(Self {
            file,
            stamp: None,
            checked: None,
            at: None,
            shape: Shape::Cube,
            intrinsics: intrinsics.clone(),
            rng: Rng(0x9E37_79B9_7F4A_7C15),
            looked: None,
            late: VecDeque::new(),
        })
    }

    fn reload(&mut self, now: Instant) {
        if self
            .checked
            .is_some_and(|at| now.saturating_duration_since(at) < SIM_RELOAD)
        {
            return;
        }
        self.checked = Some(now);
        let stamp = std::fs::metadata(&self.file)
            .and_then(|m| m.modified())
            .ok();
        if stamp == self.stamp && stamp.is_some() {
            return;
        }
        self.stamp = stamp;
        let text = std::fs::read_to_string(&self.file).unwrap_or_default();
        let numbers: Vec<f64> = text
            .split_whitespace()
            .filter_map(|v| v.parse().ok())
            .collect();
        self.shape = match text.split_whitespace().find(|v| v.parse::<f64>().is_err()) {
            Some("cap") => Shape::Cap,
            None => Shape::Cube,
            // `pen`, or `pen` and the angle of its long axis to the world's x, degrees.
            // `stub` the same way.
            Some(word) => {
                let angled = |rest: &str| match rest {
                    "" => Some(0.0),
                    degrees => degrees.parse::<f64>().ok().map(f64::to_radians),
                };
                if let Some(a) = word.strip_prefix("pen").and_then(angled) {
                    Shape::Pen(a)
                } else if let Some(a) = word.strip_prefix("stub").and_then(angled) {
                    Shape::Stub(a)
                } else {
                    Shape::Cube
                }
            }
        };
        let at = match numbers[..] {
            // Unsaid, the camera is mounted like the fleet's, which the default correction
            // cancels: a simulated robot is a production one.
            [x, y] => Some(([x, y], [robotd_params::FLEET_CAMERA_YAW_DEG, 0.0])),
            [x, y, yaw, pitch] => Some(([x, y], [yaw, pitch])),
            _ => None,
        };
        if at != self.at {
            tracing::info!(?at, "object: the simulated object moved");
            self.at = at;
        }
    }

    /// One tick: take a look when one is due, and hand over the one that has arrived. `head`
    /// is the measured head. Returns the look to put in the slot, and where the object really
    /// is in the grasp frame, for [`proto::ObjectState::truth_m`].
    pub(super) fn tick(
        &mut self,
        head: [f64; 4],
        latency: Duration,
        now: Instant,
    ) -> (Option<proto::ObjectsSeen>, Option<[f64; 2]>) {
        self.reload(now);
        let (Some((at, mount)), Some(truth)) = (self.at, duck_control::sim::truth()) else {
            self.late.clear();
            return (None, None);
        };
        let [w, x, y, z] = truth.quat;
        let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
        let pose = Pose {
            head,
            imu: truth.quat,
            odom: truth.trunk,
            yaw,
        };
        let (dx, dy) = (at[0] - truth.trunk[0], at[1] - truth.trunk[1]);
        let (s, c) = yaw.sin_cos();
        let ahead = [dx * c + dy * s, -dx * s + dy * c];

        if self
            .looked
            .is_none_or(|t| now.saturating_duration_since(t) >= SIM_PERIOD)
        {
            self.looked = Some(now);
            let spoil = Spoil {
                jitter_px: 3.0,
                loose: 0.2,
                yaw_deg: mount[0],
                pitch_deg: mount[1],
                height_m: 0.0,
            };
            let seen = look(
                &self.intrinsics,
                self.shape,
                at,
                &pose,
                spoil,
                &mut self.rng,
            );
            // As late as the estimator believes a look is, so that it finds the pose this one
            // was taken from.
            let arrives = now + Duration::from_secs_f64(SIM_TOOK_MS / 1e3) + latency;
            self.late.push_back((
                arrives,
                proto::ObjectsSeen {
                    objects: seen.into_iter().collect(),
                    frame: [FRAME[0] as u32, FRAME[1] as u32],
                    hz: 1.0 / SIM_PERIOD.as_secs_f64(),
                    took_ms: SIM_TOOK_MS,
                    ..Default::default()
                },
            ));
        }
        let mut arrived = None;
        while self.late.front().is_some_and(|(at, _)| *at <= now) {
            arrived = self.late.pop_front().map(|(_, seen)| seen);
        }
        (arrived, Some(ahead))
    }
}
