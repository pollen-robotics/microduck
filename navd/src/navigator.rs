//! Navette, fed by the duck: one floor look and the robot state of its instant in, one navigator
//! step out. Pure — no sockets, no threads — so the tests drive it with synthetic looks.
//!
//! What this adds to `navette-core` is only what the duck has and the Reachy Mini did not:
//!
//! - **pairing**: a look is stepped with the robot state nearest its capture time
//!   ([`History::nearest`], `autod`'s ToF pairing), so the head pose, gravity and odometry are
//!   those of the instant the frame was exposed — Navette's `pose_at_capture`.
//! - **the frame**: the navigator's fixed frame is the odometry re-based where navigation was
//!   switched on, so `nav.goal [1, 0]` is a metre ahead of where the duck stood
//!   ([`duck_ipc_proto::NavPose`]).
//! - **the camera's place**: the navigator is given the pose of the camera's foot point, heading
//!   along the optical axis — Navette's runtime adds the camera's heading the same way, and the
//!   duck's camera sits far enough ahead of the trunk that leaving that offset out would smear the
//!   map by twice it every time the duck turned round.

use std::collections::VecDeque;

use duck_ipc_proto as proto;
use kinematics::head::HeadFk;
use navette_core::collision_monitor::SafetyParams;
use navette_core::controller::dwa::ExploreParams;
use navette_core::exploration::frontier::FrontierParams;
use navette_core::geometry::{Pose2, wrap_angle};
use navette_core::navigator::{Behaviour, NavOut, Navigator, NavigatorParams};
use navette_core::occupancy_grid::OccupancyGridParams;
use navette_core::scan::{FreeSpace, ScanParams};
use robotd_params::NavParams;

use crate::geometry::{self, Lens};
use crate::mask;

/// The robot at (nearly) one instant: what a look is paired with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// `CLOCK_MONOTONIC`, nanoseconds — [`proto::FloorSeen::t_ns`]'s clock.
    pub t_ns: u64,
    /// `[neck_pitch, head_pitch, head_yaw, head_roll]`, measured.
    pub head: [f64; 4],
    pub gravity: [f64; 3],
    /// `None` while odometry has no estimate.
    pub trunk_height_m: Option<f64>,
    /// Odometry `[x, y, yaw]`.
    pub pose: [f64; 3],
}

impl Sample {
    pub fn of(state: &proto::RobotState) -> Self {
        let joint = |name: &str| {
            proto::JOINT_NAMES
                .iter()
                .position(|n| *n == name)
                .and_then(|i| state.joints.get(i).copied())
                .unwrap_or(0.0)
        };
        Self {
            t_ns: state.t_ns,
            head: [
                joint("neck_pitch"),
                joint("head_pitch"),
                joint("head_yaw"),
                joint("head_roll"),
            ],
            gravity: state.safety.gravity,
            // Zero is "no estimate" (an unconverged estimator), not a buried trunk — autod's rule.
            trunk_height_m: (state.odom.position[2] > 0.02).then_some(state.odom.position[2]),
            pose: [
                state.odom.position[0],
                state.odom.position[1],
                state.odom.yaw,
            ],
        }
    }
}

/// The last two seconds of state, to pair each look with the sample nearest its capture. A look
/// reaches `navd` a model's inference and a socket after its exposure; the latest state is that
/// much later, and the head may have moved.
pub struct History(VecDeque<Sample>);

/// Two seconds at the 25 Hz `navd` subscribes at.
const HISTORY: usize = 50;

impl Default for History {
    fn default() -> Self {
        Self(VecDeque::with_capacity(HISTORY))
    }
}

impl History {
    pub fn push(&mut self, sample: Sample) {
        if self.0.len() == HISTORY {
            self.0.pop_front();
        }
        self.0.push_back(sample);
    }

    pub fn nearest(&self, t_ns: u64) -> Option<Sample> {
        self.0.iter().min_by_key(|s| s.t_ns.abs_diff(t_ns)).copied()
    }
}

/// Navette's parameters for the duck: `[nav]`'s robot numbers, the Reachy Mini's tuned behaviour
/// switches (`robots/reachy_poussah.toml`, where each is argued), and the core's defaults for the
/// rest. The one place they are put together, as `navigator_params` is upstream.
pub fn navigator_params(p: &NavParams) -> NavigatorParams {
    // Two speeds the gait really walks, both under the cap: a candidate above it would only mean
    // "as fast as allowed" and the arcs would choose among speeds the duck never drives.
    let v_set = vec![0.5 * p.v_max, p.v_max];
    let safety = SafetyParams {
        radius: p.radius_m,
        margin: p.margin_m,
        v_max: p.v_max,
        decel: p.decel,
        // The oldest perception allowed to drive, plus the gait's own lag: the stopping distance
        // planned at speed v is v × latency + v² / 2·decel.
        latency: p.stale_s + p.lag_s,
        reverse_max: 0.0,
        ..SafetyParams::default()
    };
    let explore = ExploreParams {
        moving_v: (0.5 * 0.5 * p.v_max).min(0.05),
        v_set,
        // The arcs plan the turn rates the duck will be sent, rather than the core's 1.2 rad/s
        // capped afterwards: a capped arc is a different arc.
        w_max: p.w_max,
        w_spin: p.w_max,
        spin_w_min: 0.3f64.min(p.w_max).max(0.05),
        rotate_in_place: true,
        // The Mini's switches, each argued in its robot file: the arcs use the collision monitor's
        // near rule, turns in place latch, blocked means no progress for 3 s, and a doorway marked
        // wrongly is looked at again before exploration gives up.
        near_known: true,
        spin_flip_deg: 45.0,
        spin_lead_s: 0.5,
        spin_accel: 0.5,
        blocked_s: 3.0,
        blocked_progress: true,
        progress_m: 0.05,
        progress_deg: 17.0,
        look_again_m: 1.2,
        ..ExploreParams::default()
    };
    NavigatorParams {
        safety,
        behaviour: Behaviour::Explore,
        odometry: true,
        // Not the Mini's 4 and 0.10 m: those absorb a balancing base rolling on after a stop. Legs
        // stop where they stand.
        resume_n: 2,
        resume_margin: 0.05,
        // The floor model flickers at the picture's bottom; a near sector counts when it is near in
        // 2 of the last 3 looks (the Mini's measured setting).
        near_k: 2,
        near_n: 3,
        grid: OccupancyGridParams {
            robot_radius: p.radius_m,
            size_m: p.map_size_m,
            max_obstacle_m: p.max_range_m,
            ..OccupancyGridParams::default()
        },
        frontier: FrontierParams {
            clear: p.radius_m + p.margin_m,
            blind: p.blind_m,
            gain_k: 2.0,
            give_up_bans: 2,
            ..FrontierParams::default()
        },
        explore,
        ..NavigatorParams::default()
    }
}

pub fn scan_params(p: &NavParams) -> ScanParams {
    ScanParams {
        max_range: p.max_range_m,
        ..ScanParams::default()
    }
}

/// One step's result.
#[derive(Debug, Clone, PartialEq)]
pub struct Stepped {
    pub out: NavOut,
    /// The trunk in navigation's frame.
    pub pose: proto::NavPose,
    /// Free range per sector, `-1` unseen ([`proto::NavStatusResult::scan`]).
    pub scan: Vec<f32>,
    /// The camera's foot point and heading, which the scan is measured from.
    pub scan_from: proto::NavPose,
    /// The head looks this far off the trunk's heading, degrees, past `[nav] max_head_yaw_deg`:
    /// mapped, but not driven.
    pub head_off_deg: Option<f64>,
    pub cam_h: f64,
}

/// The lens a [`FreeSpace`] was built for: rebuilt when the mask's size or the intrinsics change.
struct Camera {
    width: u32,
    height: u32,
    lens: Lens,
    fs: FreeSpace,
}

pub struct Core {
    params: NavParams,
    nav: Navigator,
    fk: HeadFk,
    trunk_rest_m: f64,
    camera: Option<Camera>,
    /// Odometry where navigation's frame starts: the first paired sample.
    base: Option<[f64; 3]>,
    /// The last step's capture time and odometry, for `dt` and the measured motion.
    last: Option<(u64, [f64; 3])>,
    /// The trunk in navigation's frame at the last step.
    pose: Option<proto::NavPose>,
    goal: Option<[f64; 2]>,
    goal_pending: bool,
}

impl Core {
    pub fn new(params: &NavParams) -> Result<Self, String> {
        let nav = Navigator::new(navigator_params(params)).map_err(|e| e.to_string())?;
        scan_params(params).validate().map_err(|e| e.to_string())?;
        Ok(Self {
            params: params.clone(),
            nav,
            fk: HeadFk::alpha(),
            trunk_rest_m: kinematics::Model::alpha().trunk_height_m(),
            camera: None,
            base: None,
            last: None,
            pose: None,
            goal: None,
            goal_pending: false,
        })
    }

    /// Walk to `goal` (navigation's frame), or explore with `None`. Taken at the next step; the
    /// duck turns to face the way it walked when it arrives, rather than back to some heading it
    /// was never asked for.
    pub fn set_goal(&mut self, goal: Option<[f64; 2]>) {
        if self.goal != goal {
            self.goal = goal;
            self.goal_pending = true;
        }
    }

    /// Navette's words: `none`, `going`, `arrived`, `unreachable`.
    pub fn goal_state(&self) -> &'static str {
        self.nav.goal_state()
    }

    #[cfg(test)]
    pub fn pose(&self) -> Option<proto::NavPose> {
        self.pose
    }

    /// The trunk's odometry pose in navigation's frame.
    fn to_nav(&self, odom: [f64; 3]) -> [f64; 3] {
        let b = self.base.unwrap_or(odom);
        let (s, c) = b[2].sin_cos();
        let (dx, dy) = (odom[0] - b[0], odom[1] - b[1]);
        [
            c * dx + s * dy,
            -s * dx + c * dy,
            wrap_angle(odom[2] - b[2]),
        ]
    }

    /// One look, paired with `at`. `v_prev` is the forward speed last sent to the legs. `Ok(None)`
    /// for a look older than the last one stepped (nothing to do); `Err` says why this look cannot
    /// be used, in words for `nav.status`.
    pub fn step(
        &mut self,
        look: &proto::FloorSeen,
        at: &Sample,
        v_prev: f64,
    ) -> Result<Option<Stepped>, String> {
        if self.last.is_some_and(|(t, _)| look.t_ns <= t) {
            return Ok(None);
        }
        let Some(k) = look.intrinsics.as_ref() else {
            return Err(
                "mediad sends the floor without the camera's intrinsics (a test pattern?) — \
                 nothing can be projected"
                    .to_owned(),
            );
        };
        let Some(lens) = Lens::of(k) else {
            return Err(format!("mediad's camera intrinsics are unusable: {k:?}"));
        };
        let floor = mask::decode(look.width, look.height, &look.runs)?;
        let trunk_h = at.trunk_height_m.unwrap_or(self.trunk_rest_m);
        let Some(att) = geometry::attitude(&self.fk, at.head, at.gravity, trunk_h) else {
            return Err(
                "no usable gravity or camera height in robot.state — the trunk IMU?".to_owned(),
            );
        };

        let rebuild = self
            .camera
            .as_ref()
            .is_none_or(|c| c.width != look.width || c.height != look.height || c.lens != lens);
        if rebuild {
            let (w, h) = (look.width as usize, look.height as usize);
            let fs = FreeSpace::new(
                lens.mask_rays(w, h, 0.0),
                lens.mask_rays(w, h, 0.5),
                (h, w),
                scan_params(&self.params),
            )
            .map_err(|e| e.to_string())?;
            tracing::info!(
                width = look.width,
                height = look.height,
                fx = lens.fx,
                fy = lens.fy,
                cx = lens.cx,
                cy = lens.cy,
                distortion = ?lens.d,
                "camera rays computed"
            );
            self.camera = Some(Camera {
                width: look.width,
                height: look.height,
                lens,
                fs,
            });
        }
        let camera = self.camera.as_mut().expect("built above");
        let scan = camera
            .fs
            .scan(&floor, &att.up_c, att.cam_h)
            .map_err(|e| e.to_string())?;

        if self.base.is_none() {
            self.base = Some(at.pose);
        }
        let trunk = self.to_nav(at.pose);
        let (s, c) = trunk[2].sin_cos();
        let foot = Pose2::new(
            trunk[0] + c * att.foot[0] - s * att.foot[1],
            trunk[1] + s * att.foot[0] + c * att.foot[1],
            wrap_angle(trunk[2] + att.heading),
        );

        let t = look.t_ns as f64 * 1e-9;
        // The measured motion, for Navette's tilt trust: from the odometry between two looks.
        // No acceleration — that term is for a balancing base pitching as it speeds up; the duck's
        // gravity is measured at the look's own instant.
        let (dt, v, w) = match self.last {
            Some((t0, p0)) => {
                let dt = ((look.t_ns - t0) as f64 * 1e-9).clamp(1e-3, 1.0);
                let (dx, dy) = (at.pose[0] - p0[0], at.pose[1] - p0[1]);
                let ahead = dx * p0[2].cos() + dy * p0[2].sin();
                (dt, ahead / dt, wrap_angle(at.pose[2] - p0[2]) / dt)
            }
            None => (0.1, 0.0, 0.0),
        };
        self.last = Some((look.t_ns, at.pose));

        if self.goal_pending {
            self.goal_pending = false;
            let goal = self.goal.map(|g| {
                let heading = (g[1] - trunk[1]).atan2(g[0] - trunk[0]);
                (g, heading)
            });
            self.nav.set_goal(goal);
        }
        let out = self
            .nav
            .step(t, dt, foot, &scan, att.cam_h, 0.0, v, w, v_prev);
        let pose = proto::NavPose {
            x: trunk[0],
            y: trunk[1],
            yaw: trunk[2],
        };
        self.pose = Some(pose);
        let head_deg = att.heading.to_degrees();
        Ok(Some(Stepped {
            out,
            pose,
            scan: scan
                .free()
                .into_iter()
                .map(|f| if f.is_finite() { f as f32 } else { -1.0 })
                .collect(),
            scan_from: proto::NavPose {
                x: foot.x,
                y: foot.y,
                yaw: foot.theta,
            },
            head_off_deg: (head_deg.abs() > self.params.max_head_yaw_deg).then_some(head_deg),
            cam_h: att.cam_h,
        }))
    }

    /// The map, cropped to what has been seen, with the plan on it.
    pub fn grid(&self) -> proto::NavGridResult {
        let g = self.nav.grid();
        let res = g.params().res;
        let mut out = proto::NavGridResult {
            res_m: res,
            goal: self.goal,
            pose: self.pose,
            frontier: self.nav.frontier().to_vec(),
            path: self.nav.path().map(<[_]>::to_vec).unwrap_or_default(),
            ..Default::default()
        };
        let Some(origin) = g.origin() else {
            return out;
        };
        let n = g.n();
        let thr = g.params().thr as f32;
        let l = g.log_odds();
        // Cell [i, j] is x index i, y index j, at l[i * n + j].
        let (mut i0, mut i1, mut j0, mut j1) = (n, 0, n, 0);
        for i in 0..n {
            for j in 0..n {
                if l[i * n + j].abs() > thr {
                    (i0, i1, j0, j1) = (i0.min(i), i1.max(i), j0.min(j), j1.max(j));
                }
            }
        }
        if i0 > i1 {
            return out;
        }
        let cell = |v: f32| {
            if v > thr {
                '#'
            } else if v < -thr {
                '.'
            } else {
                '?'
            }
        };
        let mut cells = String::with_capacity((i1 - i0 + 1) * (j1 - j0 + 1));
        for j in j0..=j1 {
            for i in i0..=i1 {
                cells.push(cell(l[i * n + j]));
            }
        }
        out.origin = [origin[0] + i0 as f64 * res, origin[1] + j0 as f64 * res];
        out.width = (i1 - i0 + 1) as u32;
        out.height = (j1 - j0 + 1) as u32;
        out.cells = cells;
        out
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use navette_core::geometry::rays_to_floor;

    pub const W: u32 = 160;
    pub const H: u32 = 96;

    pub fn intrinsics() -> proto::FloorIntrinsics {
        proto::FloorIntrinsics {
            fx: 90.0,
            fy: 90.0,
            cx: 79.5,
            cy: 47.5,
            distortion: Vec::new(),
        }
    }

    pub fn sample(t_ns: u64, pose: [f64; 3]) -> Sample {
        Sample {
            t_ns,
            head: [0.0, 0.5, 0.0, 0.0],
            gravity: [0.0, 0.0, -1.0],
            trunk_height_m: Some(0.2),
            pose,
        }
    }

    /// A look of a floor that ends in a wall `wall` metres ahead of the camera.
    pub fn look(t_ns: u64, at: &Sample, wall: f64) -> proto::FloorSeen {
        let att = geometry::attitude(&HeadFk::alpha(), at.head, at.gravity, 0.2).unwrap();
        let lens = Lens::of(&intrinsics()).unwrap();
        let rays = lens.mask_rays(W as usize, H as usize, 0.0);
        let pts = rays_to_floor(&rays, &att.up_c, att.cam_h);
        let mut runs = Vec::new();
        let (mut current, mut run) = (false, 0u32);
        for p in pts {
            let walkable = p[0].is_finite() && p[0] < wall;
            if walkable != current {
                runs.push(run);
                (current, run) = (walkable, 0);
            }
            run += 1;
        }
        runs.push(run);
        proto::FloorSeen {
            t_ns,
            width: W,
            height: H,
            runs,
            walkable: 0.5,
            took_ms: 10.0,
            intrinsics: Some(intrinsics()),
            rtp_ts: None,
        }
    }

    /// Replays a recording of `robot.subscribe` and `media.floorSubscribe` lines (`state.jsonl`,
    /// `floor.jsonl` in `$NAVD_REPLAY`) through the core, and writes what it saw to
    /// `$NAVD_REPLAY/replay.json`: each look's camera foot pose and free ranges, and the final grid.
    /// A debugging tool for a real robot's data, so ignored by default.
    #[test]
    #[ignore]
    fn replay_a_recording() {
        let Ok(dir) = std::env::var("NAVD_REPLAY") else {
            return;
        };
        let dir = std::path::PathBuf::from(dir);
        let lines = |f: &str| {
            std::fs::read_to_string(dir.join(f))
                .unwrap()
                .lines()
                .filter_map(|l| serde_json::from_str::<proto::Request>(l).ok())
                .collect::<Vec<_>>()
        };
        let samples: Vec<Sample> = lines("state.jsonl")
            .iter()
            .filter_map(|r| r.as_state())
            .map(|s| Sample::of(&s))
            .collect();
        let mut core = Core::new(&NavParams::default()).unwrap();
        let mut looks = Vec::new();
        for r in lines("floor.jsonl") {
            let Some(params) = r.params.clone() else {
                continue;
            };
            let Ok(look) = serde_json::from_value::<proto::FloorSeen>(params) else {
                continue;
            };
            let Some(at) = samples
                .iter()
                .min_by_key(|s| s.t_ns.abs_diff(look.t_ns))
                .cloned()
            else {
                continue;
            };
            let att = geometry::attitude(
                &core.fk,
                at.head,
                at.gravity,
                at.trunk_height_m.unwrap_or(core.trunk_rest_m),
            )
            .unwrap();
            let Ok(Some(s)) = core.step(&look, &at, 0.0) else {
                continue;
            };
            let trunk = core.to_nav(at.pose);
            let (sn, c) = trunk[2].sin_cos();
            looks.push(serde_json::json!({
                "t_ns": look.t_ns,
                "dt_ms": (at.t_ns as f64 - look.t_ns as f64) / 1e6,
                "head": at.head,
                "trunk": trunk,
                "foot": [trunk[0] + c * att.foot[0] - sn * att.foot[1],
                         trunk[1] + sn * att.foot[0] + c * att.foot[1],
                         trunk[2] + att.heading],
                "cam_h": att.cam_h,
                "up_c": att.up_c,
                "scan": s.scan,
            }));
        }
        let out = serde_json::json!({"looks": looks, "grid": core.grid()});
        std::fs::write(dir.join("replay.json"), out.to_string()).unwrap();
    }

    /// Open floor ahead: the explorer drives forward, the scan reads free range ahead, and the map
    /// fills in with floor — the loop end to end, with the duck's own kinematics.
    #[test]
    fn open_floor_is_mapped_and_driven() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        let mut last = None;
        let mut moved = false;
        for k in 0..20u64 {
            let t = 1_000_000_000 + k * 200_000_000;
            let at = sample(t, [0.0, 0.0, 0.0]);
            if let Some(s) = core.step(&look(t, &at, 5.0), &at, 0.0).unwrap() {
                moved |= s.out.v > 0.0;
                last = Some(s);
            }
        }
        assert!(moved, "the explorer never asked to walk on open floor");
        let s = last.unwrap();
        let ahead = s.scan.len() / 2;
        assert!(
            s.scan[ahead] > 1.0,
            "free ahead: {:?}",
            &s.scan[ahead - 2..ahead + 2]
        );
        assert!(s.scan[0] < 0.0, "nothing seen behind");
        let grid = core.grid();
        assert!(grid.width > 5 && grid.cells.len() == (grid.width * grid.height) as usize);
        assert!(grid.cells.contains('.'), "floor seen as free");
        assert!(s.head_off_deg.is_none());
        assert!(
            s.cam_h > 0.15 && s.cam_h < 0.45,
            "camera height {}",
            s.cam_h
        );
    }

    /// The scan is measured from the camera, so turning only the head turns `scan_from` and
    /// leaves the trunk's pose where it was: what a viewer draws the scan from.
    #[test]
    fn the_scan_turns_with_the_head() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        let mut at = sample(1_000_000_000, [0.0, 0.0, 0.0]);
        let straight = core
            .step(&look(at.t_ns, &at, 5.0), &at, 0.0)
            .unwrap()
            .unwrap();
        at.t_ns += 200_000_000;
        at.head[2] = 0.4;
        let turned = core
            .step(&look(at.t_ns, &at, 5.0), &at, 0.0)
            .unwrap()
            .unwrap();
        assert_eq!(straight.pose, turned.pose, "the trunk did not move");
        let turn = turned.scan_from.yaw - straight.scan_from.yaw;
        assert!(
            turn.abs() > 0.3,
            "the head turned 0.4 rad and the scan {turn}"
        );
        assert!(
            straight.scan_from.x > 0.0,
            "the camera is ahead of the trunk"
        );
    }

    /// A wall close ahead: whatever the explorer wants, the collision monitor does not let the duck
    /// walk into it.
    #[test]
    fn a_wall_close_ahead_is_not_walked_into() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        for k in 0..20u64 {
            let t = 1_000_000_000 + k * 200_000_000;
            let at = sample(t, [0.0, 0.0, 0.0]);
            if let Some(s) = core.step(&look(t, &at, 0.3), &at, 0.0).unwrap() {
                assert!(s.out.v <= 1e-9, "step {k}: v = {}", s.out.v);
            }
        }
        assert!(core.grid().cells.contains('#'), "the wall is in the map");
    }

    /// Navigation's frame starts where the duck stood: a goal is given relative to that, whatever
    /// odometry said at the time, and the trunk's pose is reported in it.
    #[test]
    fn the_frame_starts_where_navigation_did() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        let start = [2.0, 1.0, std::f64::consts::FRAC_PI_2];
        let at = sample(1_000_000_000, start);
        core.step(&look(at.t_ns, &at, 5.0), &at, 0.0).unwrap();
        assert_eq!(core.pose().unwrap(), proto::NavPose::default());
        // Odometry's heading was +90° at the start, so a step along odometry's +x is a step to
        // navigation's right, −y.
        let moved = sample(1_200_000_000, [2.3, 1.0, std::f64::consts::FRAC_PI_2]);
        core.step(&look(moved.t_ns, &moved, 5.0), &moved, 0.0)
            .unwrap();
        let p = core.pose().unwrap();
        assert!((p.x).abs() < 1e-9 && (p.y + 0.3).abs() < 1e-9, "{p:?}");
        core.set_goal(Some([1.0, 0.0]));
        let later = sample(1_400_000_000, [2.3, 1.0, std::f64::consts::FRAC_PI_2]);
        core.step(&look(later.t_ns, &later, 5.0), &later, 0.0)
            .unwrap();
        assert_ne!(core.goal_state(), "none");
    }

    /// A look older than the last one stepped is skipped, not stepped backwards in time; a look
    /// with no intrinsics, or a mask that does not add up, says why.
    #[test]
    fn bad_and_old_looks_are_refused() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        let at = sample(2_000_000_000, [0.0; 3]);
        assert!(
            core.step(&look(at.t_ns, &at, 5.0), &at, 0.0)
                .unwrap()
                .is_some()
        );
        assert!(
            core.step(&look(at.t_ns, &at, 5.0), &at, 0.0)
                .unwrap()
                .is_none()
        );
        let at = sample(2_200_000_000, [0.0; 3]);
        let mut blind = look(at.t_ns, &at, 5.0);
        blind.intrinsics = None;
        assert!(
            core.step(&blind, &at, 0.0)
                .unwrap_err()
                .contains("intrinsics")
        );
        let mut short = look(at.t_ns, &at, 5.0);
        short.runs.pop();
        assert!(core.step(&short, &at, 0.0).is_err());
    }

    /// The head turned well off the trunk: the look still maps, but the step says not to drive —
    /// Navette would walk towards what the camera looks at.
    #[test]
    fn a_turned_head_maps_but_does_not_drive() {
        let mut core = Core::new(&NavParams::default()).unwrap();
        let mut at = sample(1_000_000_000, [0.0; 3]);
        at.head[2] = 0.6;
        let s = core
            .step(&look(at.t_ns, &at, 5.0), &at, 0.0)
            .unwrap()
            .unwrap();
        assert!(
            s.head_off_deg.is_some_and(|d| d > 20.0),
            "{:?}",
            s.head_off_deg
        );
    }

    #[test]
    fn the_nearest_sample_is_paired() {
        let mut h = History::default();
        for k in 0..100u64 {
            h.push(sample(k * 40_000_000, [k as f64, 0.0, 0.0]));
        }
        // Only the last two seconds are kept: 2.00 s … 3.96 s.
        assert_eq!(h.nearest(3_990_000_000).unwrap().t_ns, 3_960_000_000);
        assert_eq!(h.nearest(0).unwrap().t_ns, 2_000_000_000);
    }
}
