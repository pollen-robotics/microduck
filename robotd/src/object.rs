//! Where the small object on the floor is, in the frame the grasp is asked in.
//!
//! `docs/design/object-position.md` is the design, the error budget and the measuring procedure;
//! this is the short version, for whoever reads the code.
//!
//! **It is the follower's projection with a different pixel and a filter behind it.** `mediad`'s
//! `media.detect` runs the `object` detector and sends every box as camera rays. A ray through the
//! head FK and the trunk's attitude meets a horizontal plane at a place ([`crate::laser::project`]);
//! the place is kept in the odometry frame, so the robot moving does not move it; and what goes out
//! is that place seen from the trunk — `[x ahead, y left]` of the trunk origin, in the trunk's
//! yaw-only frame, the frame `robot.do --command` takes for the grasp.
//!
//! **The box's edges, not its bottom and not its centre.** A low object seen from above is
//! boxed from the near edge of its base to the far edge of its top. So the *bottom* of the box
//! is half a footprint short — and a pen lying along the line of sight is seven centimetres of
//! footprint — and the *centre* of the box is half-way in bent pixels, which for that pen under
//! the beak is up to two centimetres from half-way on the floor. What is used is the bottom
//! edge projected onto the floor, the top edge onto the plane at `[object] height_m`, the sides
//! at half that, and the middle of each pair ([`place`]). Being wrong about the height costs
//! `Δh/2 · r/H`: nothing straight under the camera, a centimetre or two at arm's length.
//!
//! **The pose is the frame's, not this tick's.** A look arrives an inference and a pipeline late;
//! the loop keeps a second of head and trunk poses and projects each look with the pose from
//! `took_ms + [object] latency_ms` before it arrived. The head joints are the measured ones.
//!
//! **Several boxes**: the one nearest the estimate, within a gate, continues it. With no estimate,
//! the nearest to the trunk is taken. Three looks in a row with boxes and none in the gate means
//! the object was moved (or was never there): the estimate lets go and takes the nearest again.
//!
//! **The filter** is a constant-position Kalman filter on the two floor coordinates, with a
//! measurement covariance from the geometry — long along the line of sight, growing with range,
//! towards the picture's edge and on a box cut by it. It is never allowed to be surer than half of
//! one look, because what is wrong with a look is mostly the same thing wrong with the next one
//! (where the camera really points), and averaging does not remove that.
//!
//! **Under the beak the object leaves the picture**, exactly when the grasp needs it. Within
//! `close_m` the estimate is remembered for `close_memory_ms` and carried by odometry — soccer's
//! close memory — and its uncertainty grows with the distance walked since.
//!
//! **Nothing switches it on.** It runs while somebody keeps asking ([`Object::ask`], from
//! `robot.object`), and with nobody asking the reader holds no subscription and the NPU is idle.
//! It walks nothing; the most it moves is the head, in the modes [`HeadMode`] names, and only
//! while no client is posing the head (`main.rs` arbitrates, after the follower).

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use duck_ipc_proto as proto;
use kinematics::head::HeadFk;
use kinematics::{Model, SiteId};
use robotd_params::{CameraIntrinsics, ObjectParams};

use crate::laser::{Pose, floor_z, imu_quat, in_trunk, project};

const RECONNECT: Duration = Duration::from_secs(2);
const WAKE: Duration = Duration::from_millis(300);
const RELOAD: Duration = Duration::from_secs(1);
/// A look older than this is a stalled connection, not news — the follower's `LOOK_STALE`.
const LOOK_STALE: Duration = Duration::from_millis(1500);
const SUBSCRIBE_ID: u64 = 1;

/// The label the detector gives its boxes.
const LABEL: &str = "object";

/// Where the grasp works, metres in its own frame: x ahead of the trunk origin, y to its left.
/// Measured in simulation on `object-grasp-v2`; the skill's own declared command range
/// (`[[policy.skill]]`) is what `robot.do` enforces, and may be wider.
pub const GRASP_X: [f64; 2] = [0.07, 0.13];
pub const GRASP_Y: [f64; 2] = [-0.06, 0.04];

/// What one ask is good for when it does not say, and the most it may ask for.
const DEFAULT_HOLD: Duration = Duration::from_secs(3);
const MAX_HOLD: Duration = Duration::from_secs(60);

/// How much pose history is kept for projecting a look with the pose of its frame.
const HISTORY: Duration = Duration::from_millis(1500);

/// Three pixels of a 1280-wide picture as an angle, radians: what a box centre is good to.
const PIXEL_SIGMA: f64 = 3.0 / 696.0;

/// A ray this far off the optical axis (the radius of `[x, y]`) is at the picture's side edge.
/// The uncertainty doubles there: the lens model is an extrapolation at the edges.
const EDGE_RAY: f64 = 0.9;

/// A box edge whose ray is further off axis than this (45°) is where the lens model stops
/// being a measurement: the family solve was fitted on views that did not reach the picture's
/// sides, and `mediad`'s undistortion converges slowly out there. Such a box counts as cut.
const WIDE_RAY: f64 = 1.0;

/// A box edge within this of the picture's is cut by it, pixels.
const EDGE_PX: f64 = 2.0;

/// How much less a look is trusted when the picture cuts its box.
const CLIPPED: f64 = 3.0;

/// The filter is never surer than this fraction of one look's sigma — see the module header.
const MIN_TRUST: f64 = 0.5;

/// Variance the estimate gains per metre walked, m²/m: 5 mm of sigma after 10 cm, 9 mm after 30.
const DRIFT_VAR_PER_M: f64 = 2.5e-4;

/// And per second, m²/s — small, so an estimate left alone stays willing to move.
const TIME_VAR_PER_S: f64 = 4e-6;

/// Looks in a row with boxes and none near the estimate before it lets go.
const STRANGER_LOOKS: u32 = 3;

/// How fast the suggested camera correction follows a new look.
const SUGGEST_ALPHA: f64 = 0.2;

/// What the head does while the estimator runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HeadMode {
    /// Nothing: the head is whoever else's.
    #[default]
    Off,
    /// Look at the object; with none known, at the floor `[object] search_m` ahead.
    Track,
    /// Look at the floor `[object] down_m` ahead, whatever is seen.
    Down,
}

impl HeadMode {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "off" => Some(Self::Off),
            "track" => Some(Self::Track),
            "down" => Some(Self::Down),
            _ => None,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Track => "track",
            Self::Down => "down",
        }
    }
}

struct Sighting {
    seen: proto::ObjectsSeen,
    at: Instant,
    seq: u64,
}

struct Shared {
    active: AtomicBool,
    latest: ArcSwapOption<Sighting>,
    camera: ArcSwap<String>,
    params: ArcSwap<ObjectParams>,
    seq: AtomicU64,
    /// The looks come from a simulated object ([`synth::SimObject`]), not from `mediad`: the
    /// reader holds no subscription.
    simulated: AtomicBool,
}

/// A symmetric 2×2 matrix `[[a, b], [b, d]]` as `[a, b, d]`.
type Sym = [f64; 3];

/// The larger eigenvalue's square root: one sigma along the worse axis.
fn sigma(c: Sym) -> f64 {
    let mean = (c[0] + c[2]) / 2.0;
    let diff = (c[0] - c[2]) / 2.0;
    (mean + diff.hypot(c[1])).max(0.0).sqrt()
}

/// One box as a place on the floor.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Measure {
    /// World x/y of the object's centre.
    pub at: [f64; 2],
    pub cov: Sym,
    pub clipped: bool,
    /// How the thing lies, when the look says.
    pub lie: Option<Lie>,
    /// How much this look counts for the shape, 0 to 1: close looks more than far ones.
    pub weight: f64,
    /// The box as `mediad` sent it, for the camera fit.
    pub seen: proto::SeenObject,
}

/// How a thing lies on the floor, from one look: the direction of its long axis in the world
/// (radians from x, any multiple of π the same), and its length along that and width across it,
/// metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Lie {
    pub dir: f64,
    pub length: f64,
    pub width: f64,
}

/// [`Lie`] over the sightings. A direction is the same turned by π, so it is averaged as the
/// vector of twice its angle; `turn` is that vector's mean, short when the looks disagree or
/// the thing is round.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Lying {
    turn: [f64; 2],
    length: f64,
    width: f64,
    weight: f64,
    /// Said to be long: from when it is `long_min` long over wide until it is less than
    /// [`LONG_HYSTERESIS`] under that, so that a thing on the edge stays what it was first
    /// called rather than flipping with each look.
    long: bool,
}

/// What an older look still counts for when a new one arrives.
const LIE_KEEP: f64 = 0.85;

/// One look's colour, the older ones counting less.
fn add_colour(colours: &mut Vec<(String, f64)>, colour: &str, weight: f64) {
    for (_, w) in colours.iter_mut() {
        *w *= LIE_KEEP;
    }
    match colours.iter_mut().find(|(c, _)| c == colour) {
        Some((_, w)) => *w += weight,
        None => colours.push((colour.to_owned(), weight)),
    }
}

/// The colour the looks agree on: more than half of what they said.
fn colour_of(colours: &[(String, f64)]) -> Option<String> {
    let total: f64 = colours.iter().map(|(_, w)| w).sum();
    colours
        .iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .filter(|(_, w)| *w > total / 2.0)
        .map(|(c, _)| c.clone())
}
/// A width is never taken as less than this, metres, for the ratio: a pen seen edge-on.
const LIE_WIDTH_MIN: f64 = 0.004;
/// The mean of the doubled-angle vectors must be at least this long for a direction to be
/// said: looks that point every way average to nothing.
const LIE_AGREE: f64 = 0.5;
/// How far under `[object] long_min` a long thing must fall before it is compact again.
const LONG_HYSTERESIS: f64 = 0.5;

impl Lying {
    fn start(lie: Lie, weight: f64) -> Self {
        Self {
            turn: Self::turn_of(lie),
            length: lie.length,
            width: lie.width,
            weight,
            long: false,
        }
    }

    /// The doubled-angle vector of one look, shorter for a thing that is barely longer than
    /// wide: its direction is mostly noise.
    fn turn_of(lie: Lie) -> [f64; 2] {
        let sure = (lie.length / lie.width.max(LIE_WIDTH_MIN) - 1.0).clamp(0.0, 1.0);
        let (s, c) = (2.0 * lie.dir).sin_cos();
        [sure * c, sure * s]
    }

    fn add(&mut self, lie: Lie, weight: f64) {
        let kept = self.weight * LIE_KEEP;
        let k = weight / (kept + weight).max(1e-9);
        let turn = Self::turn_of(lie);
        self.turn = [
            self.turn[0] + k * (turn[0] - self.turn[0]),
            self.turn[1] + k * (turn[1] - self.turn[1]),
        ];
        self.length += k * (lie.length - self.length);
        self.width += k * (lie.width - self.width);
        self.weight = kept + weight;
    }

    fn elongation(&self) -> f64 {
        self.length / self.width.max(LIE_WIDTH_MIN)
    }

    /// The long axis's direction in the world, in [0, π), when the thing is long and the looks
    /// agree on it.
    fn dir(&mut self, long_min: f64) -> Option<f64> {
        let enough = if self.long {
            long_min - LONG_HYSTERESIS
        } else {
            long_min
        };
        self.long = self.elongation() >= enough && self.turn[0].hypot(self.turn[1]) >= LIE_AGREE;
        self.long
            .then(|| (0.5 * self.turn[1].atan2(self.turn[0])).rem_euclid(std::f64::consts::PI))
    }
}

/// A direction in the grasp frame as a grasp is told it: from the robot's lateral axis,
/// counter-clockwise, in [-π/2, π/2). `dir` is in the world, `yaw` the robot's heading.
pub fn grasp_angle(dir: f64, yaw: f64) -> f64 {
    use std::f64::consts::{FRAC_PI_2, PI};
    (dir - yaw).rem_euclid(PI) - FRAC_PI_2
}

/// The object being tracked.
#[derive(Debug, Clone)]
struct Track {
    at: [f64; 2],
    cov: Sym,
    /// When the look that last saw it arrived.
    seen: Instant,
    /// That look's [`Sighting::seq`].
    seq: u64,
    looks: u32,
    clipped: bool,
    score: f32,
    /// Looks in a row with boxes and none in the gate.
    strangers: u32,
    /// How it lies, over the looks that said.
    lying: Option<Lying>,
    /// What colour the looks said, each word's weight decaying as [`LIE_KEEP`].
    colours: Vec<(String, f64)>,
    /// The last look's box and the pose it was projected with, for the camera fit.
    last: (proto::SeenObject, Pose),
}

/// What the estimator asks of the loop this tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// A head pose, in the mode asked for.
    pub head: Option<[f64; 4]>,
    /// The block for `robot.state`. The loop sets `looking` once it knows whether it took the head.
    pub state: proto::ObjectState,
    /// The estimate in the odometry's world frame, `[x, y]` metres — where the footstep walk
    /// draws it ([`proto::FootstepsState::object`]). `None` with no track.
    pub world: Option<[f64; 2]>,
}

/// The legs, for the one thing this module wants of them: where the toes are.
struct Feet {
    model: &'static Model,
    sites: [SiteId; 2],
    /// `JOINT_NAMES` position → model joint index.
    joint_map: Vec<Option<usize>>,
}

impl Feet {
    fn new(model: &'static Model) -> Option<Self> {
        Some(Self {
            model,
            sites: [model.site("left_foot")?, model.site("right_foot")?],
            joint_map: proto::JOINT_NAMES
                .iter()
                .map(|name| model.joint_index(name))
                .collect(),
        })
    }

    /// `[x of the front of the toes, y of the midline between the feet]` in the grasp frame.
    fn toes(&self, joints: &[f64], pose: &Pose) -> [f64; 2] {
        let mut angles = vec![0.0; self.model.num_joints()];
        for (angle, idx) in joints.iter().zip(&self.joint_map) {
            if let Some(idx) = idx {
                angles[*idx] = *angle;
            }
        }
        let attitude = imu_quat(pose.imu);
        let (c, s) = (pose.yaw.cos(), pose.yaw.sin());
        let heading = |p: [f64; 3]| {
            let w = attitude.rotate(p);
            [w[0] * c + w[1] * s, -w[0] * s + w[1] * c]
        };
        let mut front = f64::NEG_INFINITY;
        let mut mid = 0.0;
        for (foot, site) in self.sites.into_iter().enumerate() {
            let sole = self.model.site_pose(site, &angles);
            mid += heading(sole.pos)[1] / 2.0;
            for corner in odometry::ALPHA16.foot(foot) {
                front = front.max(heading(sole.transform_point(*corner))[0]);
            }
        }
        [front, mid]
    }
}

pub struct Object {
    shared: Arc<Shared>,
    fk: HeadFk,
    feet: Option<Feet>,
    intrinsics: CameraIntrinsics,
    trunk_height: f64,
    /// Asked for until then. `None`: nobody is asking.
    until: Option<Instant>,
    head: HeadMode,
    truth: Option<[f64; 2]>,
    suggest: Option<[f64; 2]>,
    history: VecDeque<(Instant, Pose)>,
    track: Option<Track>,
    projected: u64,
    /// Where the trunk was last tick, for the distance walked.
    last_tick: Option<([f64; 2], Instant)>,
    /// The range `in_range` is judged against: x from/to and y from/to. The fetch's grasp
    /// skill's declared range when the loop knows one ([`Object::set_grasp_range`]), and
    /// [`GRASP_X`] / [`GRASP_Y`] otherwise.
    grasp: ([f64; 2], [f64; 2]),
    /// The detector of a robot in MuJoCo, when `DUCK_SIM_OBJECT` names one.
    sim: Option<synth::SimObject>,
}

impl Object {
    /// Start the reader thread. It holds no connection while nobody is asking.
    pub fn spawn(
        params: ObjectParams,
        intrinsics: Option<CameraIntrinsics>,
        config: PathBuf,
    ) -> Self {
        let mut object = Self::new(params, intrinsics);
        object.sim = synth::SimObject::from_env(&object.intrinsics);
        object
            .shared
            .simulated
            .store(object.sim.is_some(), Ordering::Relaxed);
        let shared = object.shared.clone();
        if std::thread::Builder::new()
            .name("object-reader".into())
            .spawn(move || read(&shared, &config))
            .is_err()
        {
            tracing::warn!("cannot spawn the object reader; no object position");
        }
        object
    }

    /// No reader behind it: looks are whatever is put in the slot. For the tests.
    fn new(params: ObjectParams, intrinsics: Option<CameraIntrinsics>) -> Self {
        Self {
            shared: Arc::new(Shared {
                active: AtomicBool::new(false),
                latest: ArcSwapOption::empty(),
                camera: ArcSwap::from_pointee("off".to_owned()),
                params: ArcSwap::from_pointee(params),
                seq: AtomicU64::new(0),
                simulated: AtomicBool::new(false),
            }),
            fk: HeadFk::alpha(),
            feet: Feet::new(Model::alpha()),
            // Only for drawing the estimate back into the picture: the rays themselves come
            // from `mediad`, which knows which camera it has.
            intrinsics: intrinsics.unwrap_or_else(CameraIntrinsics::beta),
            trunk_height: Model::alpha().trunk_height_m(),
            until: None,
            head: HeadMode::Off,
            truth: None,
            suggest: None,
            history: VecDeque::new(),
            track: None,
            projected: 0,
            last_tick: None,
            grasp: (GRASP_X, GRASP_Y),
            sim: None,
        }
    }

    /// The range `in_range` follows: what the grasp skill the fetch triggers declares for its
    /// command's x and y, or `None` for the range the grasp was trained on.
    pub fn set_grasp_range(&mut self, range: Option<([f64; 2], [f64; 2])>) {
        self.grasp = range.unwrap_or((GRASP_X, GRASP_Y));
    }

    /// Somebody asks: keep estimating for `hold` from `now` (`None` is the default, zero stops
    /// now), with the head in `head`, against `truth` when they have measured one.
    pub fn ask(
        &mut self,
        hold: Option<Duration>,
        head: HeadMode,
        truth: Option<[f64; 2]>,
        now: Instant,
    ) {
        let hold = hold.unwrap_or(DEFAULT_HOLD).min(MAX_HOLD);
        if hold.is_zero() {
            self.stop();
            return;
        }
        if !self.shared.active.swap(true, Ordering::Relaxed) {
            tracing::info!(head = head.name(), "object: somebody is asking, looking");
        }
        self.until = Some(now + hold);
        self.head = head;
        if truth != self.truth {
            self.suggest = None;
        }
        self.truth = truth;
    }

    fn stop(&mut self) {
        if self.shared.active.swap(false, Ordering::Relaxed) {
            tracing::info!("object: nobody is asking any more, letting go");
        }
        self.until = None;
        self.head = HeadMode::Off;
        self.truth = None;
        self.suggest = None;
        self.track = None;
        self.history.clear();
        self.last_tick = None;
    }

    /// One tick. Never blocks; `None` while nobody is asking. `joints` is the full measured
    /// joint vector in `JOINT_NAMES` order, for the toes; `neck_pitch` the posture the head IK
    /// keeps, as the follower's.
    pub fn tick(
        &mut self,
        pose: &Pose,
        joints: &[f64],
        neck_pitch: f64,
        now: Instant,
    ) -> Option<Drive> {
        match self.until {
            None => return None,
            Some(until) if now >= until => {
                self.stop();
                return None;
            }
            Some(_) => {}
        }
        let params = self.shared.params.load_full();

        self.history.push_back((now, *pose));
        while self
            .history
            .front()
            .is_some_and(|(at, _)| now.saturating_duration_since(*at) > HISTORY)
        {
            self.history.pop_front();
        }

        // The estimate ages with the time and with the distance walked: odometry is what carries
        // it, and odometry drifts.
        let here = [pose.odom[0], pose.odom[1]];
        if let (Some(track), Some((was, at))) = (self.track.as_mut(), self.last_tick) {
            let walked = (here[0] - was[0]).hypot(here[1] - was[1]);
            let grow = DRIFT_VAR_PER_M * walked
                + TIME_VAR_PER_S * now.saturating_duration_since(at).as_secs_f64();
            track.cov[0] += grow;
            track.cov[2] += grow;
        }
        self.last_tick = Some((here, now));

        // A robot in MuJoCo: its looks are computed, and it knows where the object really is.
        if let Some(sim) = self.sim.as_mut() {
            let latency = Duration::from_millis(params.latency_ms);
            let (seen, truth) = sim.tick(pose.head, latency, now);
            self.truth = truth;
            if let Some(seen) = seen {
                let seq = self.shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
                self.shared
                    .latest
                    .store(Some(Arc::new(Sighting { seen, at: now, seq })));
            }
        }

        let sighting = self.shared.latest.load_full();
        let fresh = sighting
            .as_ref()
            .filter(|s| now.saturating_duration_since(s.at) < LOOK_STALE);
        let floor = floor_z(pose, self.trunk_height) + params.floor_offset_m;
        let plane = floor + params.height_m / 2.0;

        if let Some(s) = fresh
            && s.seq != self.projected
        {
            self.projected = s.seq;
            // The pose the frame was taken with: an inference and a pipeline before it arrived.
            let late = Duration::from_secs_f64((s.seen.took_ms.max(0.0)) / 1e3)
                + Duration::from_millis(params.latency_ms);
            let then =
                s.at.checked_sub(late)
                    .map_or(*pose, |at| self.pose_at(at).unwrap_or(*pose));
            let then_floor = floor_z(&then, self.trunk_height) + params.floor_offset_m;
            let found: Vec<Measure> = s
                .seen
                .objects
                .iter()
                .filter(|o| o.label == LABEL)
                .filter_map(|o| measure(&self.fk, o, s.seen.frame, &then, then_floor, &params))
                .collect();
            self.fuse(&found, &then, s, &params);
            if let (Some(truth), Some(track)) = (self.truth, self.track.as_ref())
                && track.seq == s.seq
            {
                let (c, sn) = (pose.yaw.cos(), pose.yaw.sin());
                let world = [
                    pose.odom[0] + truth[0] * c - truth[1] * sn,
                    pose.odom[1] + truth[0] * sn + truth[1] * c,
                ];
                let (seen, then) = &track.last;
                if let Some(fit) = fit_camera(&self.fk, seen, then, then_floor, world, &params) {
                    self.suggest = Some(match self.suggest {
                        None => fit,
                        Some(was) => [
                            was[0] + SUGGEST_ALPHA * (fit[0] - was[0]),
                            was[1] + SUGGEST_ALPHA * (fit[1] - was[1]),
                        ],
                    });
                }
            }
        }

        // Out of sight for too long is gone — much longer close in, where out of sight is the
        // ordinary state of an object about to be picked up.
        if let Some(track) = self.track.as_ref() {
            let near = (track.at[0] - here[0]).hypot(track.at[1] - here[1]) <= params.close_m;
            let memory = Duration::from_millis(if near {
                params.close_memory_ms.max(params.memory_ms)
            } else {
                params.memory_ms
            });
            if now.saturating_duration_since(track.seen) >= memory {
                tracing::info!(near, "object: out of sight for too long, forgotten");
                self.track = None;
            }
        }

        let (c, s) = (pose.yaw.cos(), pose.yaw.sin());
        let ahead = |world: [f64; 2]| {
            let (wx, wy) = (world[0] - here[0], world[1] - here[1]);
            [wx * c + wy * s, -wx * s + wy * c]
        };
        let mut state = proto::ObjectState {
            camera: self.shared.camera.load().as_ref().clone(),
            head: self.head.name().to_owned(),
            grasp_x_m: self.grasp.0,
            grasp_y_m: self.grasp.1,
            boxes: fresh.map_or(0, |s| {
                s.seen.objects.iter().filter(|o| o.label == LABEL).count() as u32
            }),
            toes_m: self.feet.as_ref().map(|feet| feet.toes(joints, pose)),
            odom_m: self.track.as_ref().map(|track| track.at),
            truth_m: self.truth,
            ..Default::default()
        };
        let px = self
            .track
            .as_ref()
            .and_then(|track| self.pixel_of(track.at, plane, pose, &params));
        if let Some(track) = self.track.as_mut() {
            let target = ahead(track.at);
            state.target_m = Some(target);
            state.sigma_m = Some(sigma(track.cov));
            state.age_ms = Some(now.saturating_duration_since(track.seen).as_millis() as u64);
            state.seen = fresh.is_some_and(|s| s.seq == track.seq);
            state.in_range = in_range(target, self.grasp);
            state.clipped = track.clipped;
            state.score = Some(track.score);
            state.looks = track.looks;
            state.px = px;
            let round = |v: f64, to: f64| (v * to).round() / to;
            if let Some(lying) = track.lying.as_mut() {
                state.elongation = Some(round(lying.elongation(), 100.0));
                state.extent_m = Some([round(lying.length, 1e4), round(lying.width, 1e4)]);
                if let Some(dir) = lying.dir(params.long_min) {
                    state.axis_odom = Some(round(dir, 1e4));
                    state.angle = Some(round(grasp_angle(dir, pose.yaw), 1e4));
                }
            }
            state.colour = colour_of(&track.colours);
            if let Some(truth) = self.truth {
                state.error_m = Some([target[0] - truth[0], target[1] - truth[1]]);
                state.suggest_deg = self.suggest;
            }
        }

        // A floor point `ahead` metres in front of the trunk, as the head IK wants it.
        let look = |world: [f64; 2], z: f64| {
            let rel = [world[0] - here[0], world[1] - here[1], z - pose.odom[2]];
            self.fk.look_at(in_trunk(pose, rel), neck_pitch).joints
        };
        let in_front = |ahead_m: f64| [here[0] + ahead_m * c, here[1] + ahead_m * s];
        let head = match (self.head, self.track.as_ref()) {
            (HeadMode::Off, _) => None,
            (HeadMode::Down, _) => Some(look(in_front(params.down_m), floor)),
            (HeadMode::Track, Some(track)) => Some(look(track.at, plane)),
            (HeadMode::Track, None) => Some(look(in_front(params.search_m), floor)),
        };
        let world = self.track.as_ref().map(|track| track.at);
        Some(Drive { head, state, world })
    }

    /// The pose at `at`, between the two ticks either side of it. `None` with no history.
    fn pose_at(&self, at: Instant) -> Option<Pose> {
        let after = self.history.iter().position(|(t, _)| *t >= at);
        match after {
            // Older than everything kept: the oldest is the nearest there is.
            Some(0) => self.history.front().map(|(_, p)| *p),
            None => self.history.back().map(|(_, p)| *p),
            Some(i) => {
                let (t0, a) = self.history[i - 1];
                let (t1, b) = self.history[i];
                let span = t1.saturating_duration_since(t0).as_secs_f64();
                let k = if span > 0.0 {
                    at.saturating_duration_since(t0).as_secs_f64() / span
                } else {
                    1.0
                };
                Some(blend(&a, &b, k))
            }
        }
    }

    /// Put a look's boxes into the estimate: continue it, start it, or let it go.
    fn fuse(&mut self, found: &[Measure], then: &Pose, s: &Sighting, params: &ObjectParams) {
        let distance = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        let here = [then.odom[0], then.odom[1]];
        let nearest_to = |to: [f64; 2]| {
            found
                .iter()
                .min_by(|a, b| distance(a.at, to).total_cmp(&distance(b.at, to)))
        };
        let start = |m: &Measure| Track {
            at: m.at,
            cov: m.cov,
            seen: s.at,
            seq: s.seq,
            looks: 1,
            clipped: m.clipped,
            score: m.seen.score,
            strangers: 0,
            lying: m.lie.map(|lie| Lying::start(lie, m.weight)),
            colours: m
                .seen
                .colour
                .iter()
                .filter(|_| !m.clipped)
                .map(|c| (c.clone(), m.weight))
                .collect(),
            last: (m.seen.clone(), *then),
        };
        let Some(track) = self.track.as_mut() else {
            if let Some(m) = nearest_to(here) {
                tracing::info!(at = ?m.at, boxes = found.len(), "object: locked on");
                self.track = Some(start(m));
            }
            return;
        };
        let Some(m) = nearest_to(track.at) else {
            return;
        };
        let gate = params.gate_m + 2.0 * (sigma(track.cov) + sigma(m.cov));
        if distance(m.at, track.at) > gate {
            track.strangers += 1;
            if track.strangers >= STRANGER_LOOKS
                && let Some(m) = nearest_to(here)
            {
                tracing::info!(at = ?m.at, "object: it is somewhere else now, locked on again");
                self.track = Some(start(m));
            }
            return;
        }
        // The Kalman update, 2×2 written out: K = P (P + R)⁻¹.
        let p = track.cov;
        let sum = [p[0] + m.cov[0], p[1] + m.cov[1], p[2] + m.cov[2]];
        let det = sum[0] * sum[2] - sum[1] * sum[1];
        if det > 1e-18 {
            let inv = [sum[2] / det, -sum[1] / det, sum[0] / det];
            let k = [
                [p[0] * inv[0] + p[1] * inv[1], p[0] * inv[1] + p[1] * inv[2]],
                [p[1] * inv[0] + p[2] * inv[1], p[1] * inv[1] + p[2] * inv[2]],
            ];
            let innovation = [m.at[0] - track.at[0], m.at[1] - track.at[1]];
            track.at[0] += k[0][0] * innovation[0] + k[0][1] * innovation[1];
            track.at[1] += k[1][0] * innovation[0] + k[1][1] * innovation[1];
            track.cov = [
                p[0] - (k[0][0] * p[0] + k[0][1] * p[1]),
                p[1] - (k[0][0] * p[1] + k[0][1] * p[2]),
                p[2] - (k[1][0] * p[1] + k[1][1] * p[2]),
            ];
            // Never surer than a fraction of one look: see the module header.
            let floor = MIN_TRUST * MIN_TRUST * (m.cov[0] + m.cov[2]);
            let trace = track.cov[0] + track.cov[2];
            if trace < floor && trace > 0.0 {
                let up = floor / trace;
                track.cov = track.cov.map(|v| v * up);
            }
        }
        track.seen = s.at;
        track.seq = s.seq;
        track.looks = track.looks.saturating_add(1);
        track.clipped = m.clipped;
        track.score = m.seen.score;
        track.strangers = 0;
        // A box cut by the picture's edge shows part of the thing: no shape from it.
        if let Some(lie) = m.lie.filter(|_| !m.clipped) {
            match track.lying.as_mut() {
                Some(lying) => lying.add(lie, m.weight),
                None => track.lying = Some(Lying::start(lie, m.weight)),
            }
        }
        if let Some(colour) = m.seen.colour.as_ref().filter(|_| !m.clipped) {
            add_colour(&mut track.colours, colour, m.weight);
        }
        track.last = (m.seen.clone(), *then);
    }

    /// The camera as a projection of the odometry's world, through the head as it is now: what
    /// [`Object::pixel_of`] does, handed to a client to do for itself (`proto::CameraView`).
    /// Needs nobody to be asking for the object.
    pub fn view(&self, pose: &Pose) -> proto::CameraView {
        let params = self.shared.params.load_full();
        let camera = self.fk.camera_in_trunk_cv2(pose.head);
        // World → trunk → the model's camera → the real one, on each axis of the world: the
        // three are rotations, so what they do to the axes is the whole of what they do.
        let axis = |world: [f64; 3]| {
            uncorrect3(
                camera.quat.conjugate().rotate(in_trunk(pose, world)),
                params.camera_yaw_deg,
                params.camera_pitch_deg,
            )
        };
        let (x, y, z) = (
            axis([1.0, 0.0, 0.0]),
            axis([0.0, 1.0, 0.0]),
            axis([0.0, 0.0, 1.0]),
        );
        let fine = |v: f64| (v * 1e6).round() / 1e6;
        let radius = self.intrinsics.invertible_radius();
        proto::CameraView {
            width: self.intrinsics.width,
            height: self.intrinsics.height,
            fx: self.intrinsics.fx,
            fy: self.intrinsics.fy,
            cx: self.intrinsics.cx,
            cy: self.intrinsics.cy,
            distortion: self.intrinsics.distortion.clone(),
            max_radius: radius.is_finite().then(|| (radius * 100.0).round() / 100.0),
            eye: camera_origin(&self.fk, pose).map(|v| (v * 1e4).round() / 1e4),
            rot: [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]].map(fine),
            floor_z: floor_z(pose, self.trunk_height) + params.floor_offset_m,
        }
    }

    /// Where the world point `at`, on the plane at `plane`, is in the picture through the head
    /// as it is now — fractions of the picture's width and height.
    fn pixel_of(
        &self,
        at: [f64; 2],
        plane: f64,
        pose: &Pose,
        params: &ObjectParams,
    ) -> Option<[f64; 2]> {
        let camera = self.fk.camera_in_trunk_cv2(pose.head);
        let origin = camera_origin(&self.fk, pose);
        let rel = [at[0] - origin[0], at[1] - origin[1], plane - origin[2]];
        let seen = camera.quat.conjugate().rotate(in_trunk(pose, rel));
        if seen[2] < 0.01 {
            return None;
        }
        let ray = uncorrect(
            [seen[0] / seen[2], seen[1] / seen[2]],
            params.camera_yaw_deg,
            params.camera_pitch_deg,
        )?;
        if ray[0].hypot(ray[1]) >= self.intrinsics.invertible_radius() {
            return None;
        }
        let [u, v] = self.intrinsics.pixel_of(ray);
        let at = [
            u / f64::from(self.intrinsics.width),
            v / f64::from(self.intrinsics.height),
        ];
        at.iter().all(|f| (0.0..=1.0).contains(f)).then_some(at)
    }
}

/// Whether a place in the grasp frame is inside `range`, x from/to and y from/to.
fn in_range([x, y]: [f64; 2], range: ([f64; 2], [f64; 2])) -> bool {
    (range.0[0]..=range.0[1]).contains(&x) && (range.1[0]..=range.1[1]).contains(&y)
}

/// `k` of the way from `a` to `b`.
fn blend(a: &Pose, b: &Pose, k: f64) -> Pose {
    let lerp = |x: f64, y: f64| x + k * (y - x);
    let head = std::array::from_fn(|i| lerp(a.head[i], b.head[i]));
    let odom = std::array::from_fn(|i| lerp(a.odom[i], b.odom[i]));
    // The short way round, for the heading and for the attitude.
    let turn = (b.yaw - a.yaw + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
        - std::f64::consts::PI;
    let dot: f64 = a.imu.iter().zip(b.imu).map(|(x, y)| x * y).sum();
    let sign = if dot < 0.0 { -1.0 } else { 1.0 };
    let imu = std::array::from_fn(|i| lerp(a.imu[i], sign * b.imu[i]));
    Pose {
        head,
        imu,
        odom,
        yaw: a.yaw + k * turn,
    }
}

/// The camera's place in the world.
fn camera_origin(fk: &HeadFk, pose: &Pose) -> [f64; 3] {
    let offset = imu_quat(pose.imu).rotate(fk.camera_in_trunk_cv2(pose.head).pos);
    [
        pose.odom[0] + offset[0],
        pose.odom[1] + offset[1],
        pose.odom[2] + offset[2],
    ]
}

/// A ray the real camera saw, as the head model's camera would have seen it: the real camera
/// looks `yaw_deg` to the left and `pitch_deg` further down than the model's.
pub(crate) fn correct([x, y]: [f64; 2], yaw_deg: f64, pitch_deg: f64) -> Option<[f64; 2]> {
    let (sp, cp) = pitch_deg.to_radians().sin_cos();
    let (sy, cy) = yaw_deg.to_radians().sin_cos();
    // Pitch about the camera's x (down is +y in cv2), then yaw about its y.
    let (y1, z1) = (y * cp + sp, -y * sp + cp);
    let (x2, z2) = (x * cy - z1 * sy, x * sy + z1 * cy);
    (z2 > 1e-6).then_some([x2 / z2, y1 / z2])
}

/// [`correct`], undone: a ray in the model's camera, as the real camera sees it.
fn uncorrect([x, y]: [f64; 2], yaw_deg: f64, pitch_deg: f64) -> Option<[f64; 2]> {
    let [x, y, z] = uncorrect3([x, y, 1.0], yaw_deg, pitch_deg);
    (z > 1e-6).then_some([x / z, y / z])
}

/// [`uncorrect`] as the rotation it is: a direction in the model's camera, in the real one's
/// axes.
fn uncorrect3([x, y, z]: [f64; 3], yaw_deg: f64, pitch_deg: f64) -> [f64; 3] {
    let (sp, cp) = pitch_deg.to_radians().sin_cos();
    let (sy, cy) = yaw_deg.to_radians().sin_cos();
    let (x1, z1) = (x * cy + z * sy, -x * sy + z * cy);
    [x1, y * cp - z1 * sp, y * sp + z1 * cp]
}

/// Where the object a box is drawn round sits on the floor: world x/y of the middle of its
/// footprint, with the camera corrected by `yaw_deg` and `pitch_deg`.
///
/// **From the box's four edges, each on its own plane.** The bottom edge is the near edge of the
/// object's base, on the floor; the top edge is the far edge of its top, at its height; half-way
/// between where those two land is the middle of the object along the line of sight, whatever
/// its length and however the lens bends the picture between them. Across the line of sight
/// the same is done with the left and right edges, at half the height. (The box *centre* is
/// half-way in bent pixels, which for a pen under the beak is up to two centimetres from
/// half-way on the floor.) A `mediad` that sends no edges gets the centre ray on the plane at
/// half the height instead.
///
/// `None` for a box that does not land on the floor within `max_range_m` of the trunk.
fn place(
    fk: &HeadFk,
    object: &proto::SeenObject,
    pose: &Pose,
    floor: f64,
    params: &ObjectParams,
    [yaw_deg, pitch_deg]: [f64; 2],
) -> Option<[f64; 2]> {
    let onto = |ray: [f64; 2], plane: f64| {
        project(
            fk,
            correct(ray, yaw_deg, pitch_deg)?,
            pose,
            plane,
            params.max_range_m,
        )
    };
    let middle = floor + params.height_m / 2.0;
    if let Some([left, top, right, bottom]) = object.edge_rays
        && let Some(far) = onto(top, floor + params.height_m)
        && let Some(near) = onto(bottom, floor)
        && let Some(left) = onto(left, middle)
        && let Some(right) = onto(right, middle)
    {
        // The picture's sideways on the floor: the camera's own x axis, flattened.
        let x = imu_quat(pose.imu).rotate(
            fk.camera_in_trunk_cv2(pose.head)
                .quat
                .rotate([1.0, 0.0, 0.0]),
        );
        let norm = x[0].hypot(x[1]);
        if norm > 1e-6 {
            let across = [x[0] / norm, x[1] / norm];
            let along = [(near[0] + far[0]) / 2.0, (near[1] + far[1]) / 2.0];
            let side = [
                (left[0] + right[0]) / 2.0 - along[0],
                (left[1] + right[1]) / 2.0 - along[1],
            ];
            let shift = side[0] * across[0] + side[1] * across[1];
            return Some([along[0] + shift * across[0], along[1] + shift * across[1]]);
        }
    }
    onto(object.ray, middle)
}

/// One box as a place ([`place`]), and how far that can be trusted.
pub(crate) fn measure(
    fk: &HeadFk,
    object: &proto::SeenObject,
    frame: [u32; 2],
    pose: &Pose,
    floor: f64,
    params: &ObjectParams,
) -> Option<Measure> {
    let correction = [params.camera_yaw_deg, params.camera_pitch_deg];
    let at = place(fk, object, pose, floor, params, correction)?;
    let [x0, y0, x1, y1] = object.box_px;
    let (w, h) = (f64::from(frame[0]), f64::from(frame[1]));
    // Cut by any edge, not only the bottom one `mediad` flags: a box cut on the left has its
    // centre too far right. And a box that reaches the picture's far sides, where a pixel's
    // direction is a guess, is trusted no more than a cut one.
    let clipped = object.clipped
        || (w > 0.0
            && h > 0.0
            && (x0 <= EDGE_PX || y0 <= EDGE_PX || x1 >= w - EDGE_PX || y1 >= h - EDGE_PX))
        || object
            .edge_rays
            .is_some_and(|rays| rays.iter().any(|r| r[0].hypot(r[1]) > WIDE_RAY));

    let origin = camera_origin(fk, pose);
    let height = (origin[2] - floor - params.height_m / 2.0).max(1e-3);
    let line = [at[0] - origin[0], at[1] - origin[1]];
    let reach = line[0].hypot(line[1]);
    let slant2 = height * height + reach * reach;
    // Along the line of sight, and across it. Straight under the camera there is no line of
    // sight on the floor, and the two sigmas are equal, so any axis does.
    let along = if reach > 1e-6 {
        [line[0] / reach, line[1] / reach]
    } else {
        [pose.yaw.cos(), pose.yaw.sin()]
    };
    let off_axis = object.ray[0].hypot(object.ray[1]) / EDGE_RAY;
    let mut angle =
        params.angle_sigma_deg.to_radians().hypot(PIXEL_SIGMA) * (1.0 + off_axis * off_axis);
    if clipped {
        angle *= CLIPPED;
    }
    // The height is only assumed: a quarter of it is how wrong the middle's height may be.
    let radial = (angle * slant2 / height).hypot(params.height_m / 4.0 * reach / height);
    let lateral = angle * slant2.sqrt();
    let (r2, l2) = (radial * radial, lateral * lateral);
    let cov = [
        r2 * along[0] * along[0] + l2 * along[1] * along[1],
        (r2 - l2) * along[0] * along[1],
        r2 * along[1] * along[1] + l2 * along[0] * along[0],
    ];
    let lie = lie(fk, object, pose, floor, params, at, correction);
    // A look from 10 cm counts in full, one from half a metre for a tenth.
    let weight = (1e-4 / (cov[0] + cov[2]).max(1e-9)).clamp(0.05, 1.0);
    Some(Measure {
        at,
        cov,
        clipped,
        lie,
        weight,
        seen: object.clone(),
    })
}

/// How the thing in a box lies on the floor, from the ends of its two axes in the picture
/// ([`proto::SeenObject::axis_rays`]); `at` is where [`place`] put it.
///
/// **Which plane each end is on.** The ends of a thing lying across the line of sight are its
/// end caps, seen at half its height: there every end goes on the plane at half of `height_m`.
/// Along the line of sight it is different — the far end of the patch is the far edge of the
/// thing's *top*, the near end the near edge of its *base*, and a cube seen from half a metre
/// makes a patch twice as long that way as its footprint. So the farther an end is along the
/// line of sight, the higher its plane, by as much as the axis points along the line of sight:
/// a pen across it is not touched, a cube or a pen pointing at the camera is measured as it
/// lies.
///
/// The long axis's ends are the thing's ends, so they land where its ends are. The short axis
/// was square to it in the picture, not on the floor: the width is what of it lies across the
/// long axis.
fn lie(
    fk: &HeadFk,
    object: &proto::SeenObject,
    pose: &Pose,
    floor: f64,
    params: &ObjectParams,
    at: [f64; 2],
    [yaw_deg, pitch_deg]: [f64; 2],
) -> Option<Lie> {
    let rays = object.axis_rays?;
    let onto = |ray: [f64; 2], plane: f64| {
        project(
            fk,
            correct(ray, yaw_deg, pitch_deg)?,
            pose,
            plane,
            params.max_range_m + 0.5,
        )
    };
    let half = params.height_m / 2.0;
    let mut ends = [[0.0; 2]; 4];
    for (end, ray) in ends.iter_mut().zip(rays) {
        *end = onto(ray, floor + half)?;
    }
    let origin = camera_origin(fk, pose);
    let line = [at[0] - origin[0], at[1] - origin[1]];
    let reach = line[0].hypot(line[1]);
    if reach > 1e-6 {
        let along = [line[0] / reach, line[1] / reach];
        let far = ends.map(|p| (p[0] - at[0]) * along[0] + (p[1] - at[1]) * along[1]);
        let span = far.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        // How much each axis points along the line of sight.
        let pointing = |a: [f64; 2], b: [f64; 2]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let n = d[0].hypot(d[1]);
            if n > 1e-9 {
                ((d[0] * along[0] + d[1] * along[1]) / n).abs()
            } else {
                0.0
            }
        };
        let share = [
            pointing(ends[0], ends[1]),
            pointing(ends[0], ends[1]),
            pointing(ends[2], ends[3]),
            pointing(ends[2], ends[3]),
        ];
        if span > 1e-4 {
            for (k, (end, ray)) in ends.iter_mut().zip(rays).enumerate() {
                let rise = share[k] * (far[k] / span).clamp(-1.0, 1.0);
                *end = onto(ray, floor + half * (1.0 + rise))?;
            }
        }
    }
    let a = [ends[1][0] - ends[0][0], ends[1][1] - ends[0][1]];
    let b = [ends[3][0] - ends[2][0], ends[3][1] - ends[2][1]];
    let (la, lb) = (a[0].hypot(a[1]), b[0].hypot(b[1]));
    if !(la.is_finite() && lb.is_finite()) || la.max(lb) < 1e-4 {
        return None;
    }
    // Whichever is longer on the floor is the long axis, whatever the picture said.
    let (long, short, length) = if la >= lb { (a, b, la) } else { (b, a, lb) };
    let width = (long[0] * short[1] - long[1] * short[0]).abs() / length;
    Some(Lie {
        dir: long[1].atan2(long[0]).rem_euclid(std::f64::consts::PI),
        length,
        width,
    })
}

/// The camera correction `[yaw_deg, pitch_deg]` that puts a box, seen from `pose`, on the world
/// point `truth` — the values to write in `[object]`, whatever is there now.
///
/// Two unknowns and two equations, by Newton's method on finite differences from the running
/// correction. `None` when it does not converge, or wants more than `[object]` accepts.
fn fit_camera(
    fk: &HeadFk,
    seen: &proto::SeenObject,
    pose: &Pose,
    floor: f64,
    truth: [f64; 2],
    params: &ObjectParams,
) -> Option<[f64; 2]> {
    const STEP: f64 = 0.05;
    let miss = |c: [f64; 2]| -> Option<[f64; 2]> {
        let at = place(fk, seen, pose, floor, params, c)?;
        Some([at[0] - truth[0], at[1] - truth[1]])
    };
    let mut c = [params.camera_yaw_deg, params.camera_pitch_deg];
    for _ in 0..20 {
        let e = miss(c)?;
        if e[0].hypot(e[1]) < 1e-5 {
            return c.iter().all(|v| v.abs() <= 20.0).then_some(c);
        }
        let ey = miss([c[0] + STEP, c[1]])?;
        let ep = miss([c[0], c[1] + STEP])?;
        let j = [
            [(ey[0] - e[0]) / STEP, (ep[0] - e[0]) / STEP],
            [(ey[1] - e[1]) / STEP, (ep[1] - e[1]) / STEP],
        ];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if det.abs() < 1e-12 {
            return None;
        }
        let step = [
            (j[1][1] * e[0] - j[0][1] * e[1]) / det,
            (j[0][0] * e[1] - j[1][0] * e[0]) / det,
        ];
        let scale = (5.0 / step[0].hypot(step[1])).min(1.0);
        c = [c[0] - scale * step[0], c[1] - scale * step[1]];
    }
    None
}

/// The reader: while somebody is asking, hold a `media.detect` subscription for the `object`
/// detector and leave the newest look in the slot — the follower's, for one more label.
fn read(shared: &Shared, config: &Path) {
    let mut stamp = robotd_params::config_stamp(config);
    let mut checked = Instant::now();
    loop {
        reload(shared, config, &mut stamp, &mut checked);
        if shared.simulated.load(Ordering::Relaxed) {
            // The loop fills the slot itself; this thread only keeps `[object]` live.
            let line = if shared.active.load(Ordering::Relaxed) {
                "looking at a simulated object"
            } else {
                "off"
            };
            if **shared.camera.load() != line {
                shared.camera.store(Arc::new(line.to_owned()));
            }
            std::thread::sleep(WAKE);
            continue;
        }
        if !shared.active.load(Ordering::Relaxed) {
            shared.latest.store(None);
            shared.camera.store(Arc::new("off".to_owned()));
            std::thread::sleep(WAKE);
            continue;
        }
        let why = subscribe(shared, config, &mut stamp, &mut checked);
        shared.latest.store(None);
        tracing::info!(why, "object: the subscription ended");
        let retune = why.starts_with("retuning");
        shared.camera.store(Arc::new(why));
        if shared.active.load(Ordering::Relaxed) && !retune {
            std::thread::sleep(RECONNECT);
        }
    }
}

/// Pick up edits to `[object]`. A file that will not load keeps the params running and says so.
fn reload(
    shared: &Shared,
    config: &Path,
    stamp: &mut robotd_params::ConfigStamp,
    checked: &mut Instant,
) -> bool {
    if checked.elapsed() < RELOAD {
        return false;
    }
    *checked = Instant::now();
    let now = robotd_params::config_stamp(config);
    if now == *stamp {
        return false;
    }
    *stamp = now;
    match robotd_params::Params::load(config, false) {
        Ok(params) if params.object != **shared.params.load() => {
            tracing::warn!(object = ?params.object, "object: [object] changed, applying");
            shared.params.store(Arc::new(params.object));
            true
        }
        Ok(_) => false,
        Err(error) => {
            tracing::warn!(error = %error, "object: the config will not load; keeping the running [object]");
            false
        }
    }
}

/// One subscription, from the request to whatever ended it — returned as the line to show.
fn subscribe(
    shared: &Shared,
    config: &Path,
    stamp: &mut robotd_params::ConfigStamp,
    checked: &mut Instant,
) -> String {
    let params = shared.params.load_full();
    let detect = params.detect();
    let socket = &params.socket;
    let stream = match UnixStream::connect(socket) {
        Ok(stream) => stream,
        Err(e) => return format!("mediad is not answering on {}: {e}", socket.display()),
    };
    if let Err(e) = stream.set_read_timeout(Some(WAKE)) {
        return format!("socket: {e}");
    }
    let mut writer = match stream.try_clone() {
        Ok(w) => w,
        Err(e) => return format!("socket: {e}"),
    };
    let request = serde_json::json!({
        "jsonrpc": "2.0",
        "id": SUBSCRIBE_ID,
        "method": proto::method::MEDIA_DETECT,
        "params": detect,
    });
    if let Err(e) = writer.write_all(format!("{request}\n").as_bytes()) {
        return format!("subscribe: {e}");
    }

    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    let mut answered = false;
    loop {
        if !shared.active.load(Ordering::Relaxed) {
            return "off".to_owned();
        }
        if reload(shared, config, stamp, checked) && shared.params.load().detect() != detect {
            return "retuning: [object] changed".to_owned();
        }
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => return "mediad closed the subscription".to_owned(),
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return format!("read: {e}"),
        }
        if !answered {
            answered = true;
            if let Ok(response) = serde_json::from_str::<proto::Response>(&line)
                && let Some(error) = response.error
            {
                return if error.code == proto::code::METHOD_NOT_FOUND {
                    "this mediad has no media.detect — update the robot".to_owned()
                } else {
                    format!("mediad refused: {}", error.message)
                };
            }
            shared.camera.store(Arc::new(format!(
                "looking at {:.0}–{:.0} Hz",
                detect.search_hz, detect.track_hz
            )));
            continue;
        }
        let Ok(note) = serde_json::from_str::<proto::Request>(&line) else {
            continue;
        };
        if note.method != proto::method::MEDIA_DETECTED {
            continue;
        }
        let Some(Ok(seen)) = note
            .params
            .map(serde_json::from_value::<proto::ObjectsSeen>)
        else {
            continue;
        };
        // What is missing is the line to read first: "the object model is not installed" is why
        // nothing is ever seen.
        let line = if seen.missing.is_empty() {
            format!(
                "looking at {:.0} Hz, {:.0} ms a look",
                seen.hz, seen.took_ms
            )
        } else {
            format!(
                "looking at {:.0} Hz; not running: {}",
                seen.hz,
                seen.missing.join("; ")
            )
        };
        shared.camera.store(Arc::new(line));
        let seq = shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
        shared.latest.store(Some(Arc::new(Sighting {
            seen,
            at: Instant::now(),
            seq,
        })));
    }
}

#[path = "object_synth.rs"]
mod synth;

#[cfg(test)]
#[path = "object_sim.rs"]
mod sim;

/// The parameters with a camera mounted exactly as the head model says: the tests draw their
/// looks with a perfect camera, so the fleet's correction would put them 3° off.
#[cfg(test)]
fn ideal() -> ObjectParams {
    ObjectParams {
        camera_yaw_deg: 0.0,
        camera_pitch_deg: 0.0,
        ..ObjectParams::default()
    }
}

#[cfg(test)]
mod tests {
    use super::synth::ray_to;
    use super::*;

    /// The colour is what most recent looks said, and nothing while they disagree.
    #[test]
    fn the_colour_is_what_the_looks_agree_on() {
        let mut colours = Vec::new();
        for _ in 0..3 {
            add_colour(&mut colours, "red", 1.0);
        }
        add_colour(&mut colours, "orange", 1.0);
        assert_eq!(
            colour_of(&colours).as_deref(),
            Some("red"),
            "one stray look"
        );
        for _ in 0..4 {
            add_colour(&mut colours, "orange", 1.0);
        }
        assert_eq!(colour_of(&colours).as_deref(), Some("orange"));
        let mut torn = Vec::new();
        for c in ["red", "green", "blue"] {
            add_colour(&mut torn, c, 1.0);
        }
        assert_eq!(colour_of(&torn), None, "no colour most looks agree on");
    }

    fn trained(at: [f64; 2]) -> bool {
        in_range(at, (GRASP_X, GRASP_Y))
    }

    /// Asked for, and with no latency: a test's look is of the pose it is pushed with.
    pub(super) fn object() -> Object {
        let mut o = Object::new(
            ObjectParams {
                latency_ms: 0,
                ..ideal()
            },
            None,
        );
        o.ask(None, HeadMode::Off, None, Instant::now());
        o
    }

    /// Standing upright at the origin, heading +x, looking at the floor `ahead` metres in front.
    pub(super) fn looking_at(ahead: f64) -> Pose {
        let fk = HeadFk::alpha();
        let height = Model::alpha().trunk_height_m();
        Pose {
            head: fk.look_at([ahead, 0.0, -height], 0.0).joints,
            imu: [1.0, 0.0, 0.0, 0.0],
            odom: [0.0, 0.0, height],
            yaw: 0.0,
        }
    }

    fn seen_at(pose: &Pose, world: [f64; 2]) -> proto::SeenObject {
        let ray = ray_to(pose, [world[0], world[1], 0.01]);
        proto::SeenObject {
            label: LABEL.into(),
            score: 0.8,
            box_px: [600.0, 300.0, 680.0, 380.0],
            ray,
            foot_ray: ray,
            // No top edge: these tests are about the centre ray, the path an older `mediad`
            // gets; the simulation beside this covers the edges.
            edge_rays: None,
            axis_rays: None,
            colour: None,
            clipped: false,
            hand: None,
        }
    }

    /// What a client does with a `CameraView`, as `proto::CameraView` spells it out — and as
    /// the console's `floorPixel` does. Pixels of the frame, or `None` with no pixel.
    fn through(view: &proto::CameraView, p: [f64; 3]) -> Option<[f64; 2]> {
        let d = [p[0] - view.eye[0], p[1] - view.eye[1], p[2] - view.eye[2]];
        let c: [f64; 3] = std::array::from_fn(|r| (0..3).map(|k| view.rot[3 * r + k] * d[k]).sum());
        if c[2] <= 0.01 {
            return None;
        }
        let (x, y) = (c[0] / c[2], c[1] / c[2]);
        let r2 = x * x + y * y;
        if view.max_radius.is_some_and(|most| r2.sqrt() >= most) {
            return None;
        }
        let k = &view.distortion;
        let (xd, yd) = if k.len() < 4 {
            (x, y)
        } else {
            let k3 = k.get(4).copied().unwrap_or(0.0);
            let radial = 1.0 + r2 * (k[0] + r2 * (k[1] + r2 * k3));
            (
                x * radial + 2.0 * k[2] * x * y + k[3] * (r2 + 2.0 * x * x),
                y * radial + k[2] * (r2 + 2.0 * y * y) + 2.0 * k[3] * x * y,
            )
        };
        Some([view.fx * xd + view.cx, view.fy * yd + view.cy])
    }

    #[test]
    fn the_camera_view_puts_a_floor_point_where_the_estimator_does() {
        // A lens with distortion, a camera mounted a little off, a robot that is not at the
        // origin, not facing +x and not upright, a head turned and tilted.
        let mut o = Object::new(
            ObjectParams {
                latency_ms: 0,
                camera_yaw_deg: 1.5,
                camera_pitch_deg: -0.7,
                ..ideal()
            },
            None,
        );
        o.ask(None, HeadMode::Off, None, Instant::now());
        assert!(o.intrinsics.distortion.len() >= 4, "the beta lens model");
        let height = Model::alpha().trunk_height_m();
        let yaw = 0.6f64;
        let lean = 0.05f64;
        // Heading `yaw`, then pitched forward by `lean`.
        let imu = [
            (yaw / 2.0).cos() * (lean / 2.0).cos(),
            -(yaw / 2.0).sin() * (lean / 2.0).sin(),
            (yaw / 2.0).cos() * (lean / 2.0).sin(),
            (yaw / 2.0).sin() * (lean / 2.0).cos(),
        ];
        let mut head = HeadFk::alpha().look_at([0.35, 0.05, -height], 0.0).joints;
        head[2] += 0.2;
        let pose = Pose {
            head,
            imu,
            odom: [1.2, -0.4, height],
            yaw,
        };
        let params = o.shared.params.load_full();
        let view = o.view(&pose);
        assert_eq!(view.floor_z, 0.0);
        let (c, s) = (yaw.cos(), yaw.sin());
        let ahead = |x: f64, y: f64| [1.2 + x * c - y * s, -0.4 + x * s + y * c];
        let mut inside = 0;
        for (x, y) in [
            (0.30, 0.0),
            (0.45, 0.12),
            (0.25, -0.10),
            (0.80, 0.30),
            (0.15, 0.02),
            (1.50, -0.60),
        ] {
            let at = ahead(x, y);
            let px = through(&view, [at[0], at[1], 0.0]);
            let whole = [f64::from(view.width), f64::from(view.height)];
            match o.pixel_of(at, 0.0, &pose, &params) {
                Some(f) => {
                    inside += 1;
                    let px = px.expect("a pixel");
                    println!("floor ({x}, {y}) -> {px:?}");
                    assert!((px[0] - f[0] * whole[0]).abs() < 0.05, "{px:?} {f:?}");
                    assert!((px[1] - f[1] * whole[1]).abs() < 0.05, "{px:?} {f:?}");
                }
                // Outside the picture, or past where the lens model holds.
                None => assert!(px.is_none_or(|p| {
                    p[0] < 0.0 || p[1] < 0.0 || p[0] > whole[0] || p[1] > whole[1]
                })),
            }
        }
        assert!(inside >= 3, "{inside}");
        // Behind the camera there is no pixel, however the numbers would come out.
        let behind = ahead(-0.5, 0.0);
        assert_eq!(through(&view, [behind[0], behind[1], 0.0]), None);
        println!("view {}", serde_json::to_string(&view).unwrap());
        // And it is what goes on the wire: small.
        assert!(serde_json::to_string(&view).unwrap().len() < 450);
    }

    #[test]
    fn the_mount_correction_is_a_rotation() {
        for (x, y) in [(0.0, 0.0), (0.3, -0.2), (-0.5, 0.4)] {
            let [a, b, c] = uncorrect3([x, y, 1.0], 2.0, -1.5);
            assert!((a * a + b * b + c * c - (x * x + y * y + 1.0)).abs() < 1e-12);
            let back = correct([a / c, b / c], 2.0, -1.5).unwrap();
            assert!((back[0] - x).abs() < 1e-9 && (back[1] - y).abs() < 1e-9);
        }
    }

    fn push(o: &Object, objects: Vec<proto::SeenObject>, at: Instant) {
        let seq = o.shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
        o.shared.latest.store(Some(Arc::new(Sighting {
            seen: proto::ObjectsSeen {
                objects,
                frame: [1280, 720],
                ..Default::default()
            },
            at,
            seq,
        })));
    }

    const JOINTS: [f64; 15] = [0.0; 15];

    fn close(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
        (a[0] - b[0]).hypot(a[1] - b[1]) < tol
    }

    /// The whole path on a perfect look: a box centred on an object 10 cm ahead and 3 cm to the
    /// right comes out as `[0.10, -0.03]`, inside the grasp's range, with a sigma under a
    /// centimetre — and reprojected into the picture where the box was.
    #[test]
    fn a_box_becomes_a_place_in_the_grasp_frame() {
        let mut o = object();
        let pose = looking_at(0.10);
        let t = Instant::now();
        push(&o, vec![seen_at(&pose, [0.10, -0.03])], t);
        let drive = o.tick(&pose, &JOINTS, 0.0, t).expect("asked");
        let target = drive.state.target_m.expect("seen");
        assert!(close(target, [0.10, -0.03], 1e-4), "{target:?}");
        assert!(drive.state.seen && drive.state.in_range);
        let sigma = drive.state.sigma_m.unwrap();
        assert!(sigma > 0.002 && sigma < 0.01, "{sigma}");
        let [u, v] = drive.state.px.expect("in the picture");
        assert!(
            u > 0.5 && (0.2..0.8).contains(&v),
            "right of centre: {u},{v}"
        );
        assert_eq!(drive.head, None, "head mode off moves nothing");
    }

    /// Outside the trained range says so: too far, and too far left.
    #[test]
    fn the_range_flag_is_the_grasps_range() {
        assert!(trained([0.07, -0.06]) && trained([0.13, 0.04]));
        assert!(!trained([0.14, 0.0]) && !trained([0.10, 0.05]));
        assert!(!trained([0.06, 0.0]) && !trained([0.10, -0.07]));
    }

    /// **Nobody asking is nothing running.** The estimator starts off, an ask is good for its
    /// hold and no longer, and a zero hold stops at once.
    #[test]
    fn it_runs_only_while_somebody_asks() {
        let mut o = Object::new(ideal(), None);
        let t = Instant::now();
        let pose = looking_at(0.10);
        assert_eq!(o.tick(&pose, &JOINTS, 0.0, t), None);
        assert!(!o.shared.active.load(Ordering::Relaxed));

        o.ask(Some(Duration::from_secs(1)), HeadMode::Off, None, t);
        assert!(
            o.shared.active.load(Ordering::Relaxed),
            "the reader subscribes"
        );
        assert!(o.tick(&pose, &JOINTS, 0.0, t).is_some());
        let later = t + Duration::from_millis(1100);
        assert_eq!(o.tick(&pose, &JOINTS, 0.0, later), None, "the hold ran out");
        assert!(
            !o.shared.active.load(Ordering::Relaxed),
            "and the reader lets go"
        );

        o.ask(None, HeadMode::Track, None, later);
        o.ask(Some(Duration::ZERO), HeadMode::Track, None, later);
        assert!(o.until.is_none());
    }

    /// **The pose is the frame's.** The head swept while the look was on its way: projected with
    /// the pose of now the object lands centimetres off, with the pose of the frame it does not.
    #[test]
    fn a_look_is_projected_with_the_pose_of_its_frame() {
        let mut o = Object::new(ideal(), None);
        let t0 = Instant::now();
        o.ask(None, HeadMode::Off, None, t0);
        let then = looking_at(0.30);
        // The head pans half a radian a second, for 200 ms, ticking at 50 Hz.
        let mut pose = then;
        for i in 0..=10u32 {
            pose.head[2] = 0.5 * 0.02 * f64::from(i);
            o.tick(
                &pose,
                &JOINTS,
                0.0,
                t0 + Duration::from_millis(20 * u64::from(i)),
            );
        }
        // A look of the frame at t0, arriving 200 ms later: 140 ms of inference, 60 of pipeline.
        let arrives = t0 + Duration::from_millis(200);
        let mut look = proto::ObjectsSeen {
            objects: vec![seen_at(&then, [0.30, 0.0])],
            frame: [1280, 720],
            took_ms: 140.0,
            ..Default::default()
        };
        look.hz = 8.0;
        o.shared.latest.store(Some(Arc::new(Sighting {
            seen: look,
            at: arrives,
            seq: 99,
        })));
        let drive = o.tick(&pose, &JOINTS, 0.0, arrives).unwrap();
        let target = drive.state.target_m.unwrap();
        assert!(close(target, [0.30, 0.0], 2e-3), "{target:?}");
        // With the pose of now it would have been well off to the left.
        let wrong = measure(
            &o.fk,
            &seen_at(&then, [0.30, 0.0]),
            [1280, 720],
            &pose,
            0.0,
            &ideal(),
        )
        .unwrap();
        assert!(wrong.at[1] > 0.015, "{:?}", wrong.at);
    }

    /// **It stays on the same one.** Two objects in the picture: the estimate follows the one it
    /// had, though the other is nearer the robot — and takes the nearest only when it has none.
    #[test]
    fn the_nearest_to_the_estimate_continues_it() {
        let mut o = object();
        let pose = looking_at(0.25);
        let t = Instant::now();
        push(&o, vec![seen_at(&pose, [0.30, 0.05])], t);
        o.tick(&pose, &JOINTS, 0.0, t);
        let t1 = t + Duration::from_millis(125);
        push(
            &o,
            vec![
                seen_at(&pose, [0.18, -0.04]),
                seen_at(&pose, [0.302, 0.049]),
            ],
            t1,
        );
        let drive = o.tick(&pose, &JOINTS, 0.0, t1).unwrap();
        assert_eq!(drive.state.boxes, 2);
        assert!(close(drive.state.target_m.unwrap(), [0.30, 0.05], 5e-3));

        // With nothing tracked, the nearest to the trunk is the one taken.
        let mut o = object();
        push(
            &o,
            vec![seen_at(&pose, [0.30, 0.05]), seen_at(&pose, [0.18, -0.04])],
            t,
        );
        let drive = o.tick(&pose, &JOINTS, 0.0, t).unwrap();
        assert!(close(drive.state.target_m.unwrap(), [0.18, -0.04], 1e-3));
    }

    /// An object picked up and put down elsewhere is followed there — after three looks that
    /// agree it is not where it was, not on the first.
    #[test]
    fn a_moved_object_is_taken_again_after_three_looks() {
        let mut o = object();
        let pose = looking_at(0.25);
        let mut t = Instant::now();
        push(&o, vec![seen_at(&pose, [0.20, 0.0])], t);
        o.tick(&pose, &JOINTS, 0.0, t);
        for look in 1..=3 {
            t += Duration::from_millis(125);
            push(&o, vec![seen_at(&pose, [0.45, 0.15])], t);
            let target = o
                .tick(&pose, &JOINTS, 0.0, t)
                .unwrap()
                .state
                .target_m
                .unwrap();
            if look < 3 {
                assert!(close(target, [0.20, 0.0], 1e-3), "look {look}: {target:?}");
            } else {
                assert!(close(target, [0.45, 0.15], 1e-3), "look {look}: {target:?}");
            }
        }
    }

    /// **Under the beak, out of the picture, it is still there** — carried by odometry as the
    /// robot steps, less sure with every step, and forgotten only after the close memory. Far
    /// away the ordinary memory applies.
    #[test]
    fn close_in_it_is_remembered_and_carried_by_odometry() {
        let p = ideal();
        let mut o = object();
        let pose = looking_at(0.20);
        let t0 = Instant::now();
        push(&o, vec![seen_at(&pose, [0.20, 0.02])], t0);
        let first = o.tick(&pose, &JOINTS, 0.0, t0).unwrap();
        let sure = first.state.sigma_m.unwrap();

        // The robot walks 8 cm forward over two seconds, nothing seen meanwhile.
        let mut moved = pose;
        for i in 1..=100u32 {
            let t = t0 + Duration::from_millis(20 * u64::from(i));
            moved.odom[0] = 0.08 * f64::from(i) / 100.0;
            o.ask(None, HeadMode::Off, None, t);
            o.tick(&moved, &JOINTS, 0.0, t);
        }
        let later = t0 + Duration::from_millis(p.memory_ms + 500);
        o.ask(None, HeadMode::Off, None, later);
        let drive = o.tick(&moved, &JOINTS, 0.0, later).unwrap();
        let target = drive.state.target_m.expect("still remembered");
        assert!(close(target, [0.12, 0.02], 1e-6), "{target:?}");
        // In the odometry's frame it has not moved at all, and that is what a walk is aimed at.
        assert_eq!(drive.state.odom_m, first.state.odom_m);
        assert_eq!(drive.world, drive.state.odom_m);
        assert!(close(drive.state.odom_m.unwrap(), [0.20, 0.02], 1e-6));
        assert!(!drive.state.seen && drive.state.in_range);
        assert!(drive.state.age_ms.unwrap() >= p.memory_ms);
        assert!(
            drive.state.sigma_m.unwrap() > sure,
            "less sure after walking"
        );

        let gone = t0 + Duration::from_millis(p.close_memory_ms + 100);
        o.ask(None, HeadMode::Off, None, gone);
        assert_eq!(
            o.tick(&moved, &JOINTS, 0.0, gone).unwrap().state.target_m,
            None
        );

        // Far away, the ordinary memory.
        let mut o = object();
        let far = looking_at(0.60);
        push(&o, vec![seen_at(&far, [0.60, 0.0])], t0);
        o.tick(&far, &JOINTS, 0.0, t0);
        o.ask(None, HeadMode::Off, None, later);
        assert_eq!(
            o.tick(&far, &JOINTS, 0.0, later).unwrap().state.target_m,
            None
        );
    }

    /// The robot turning does not move the object, only where it is from the robot.
    #[test]
    fn the_estimate_is_a_place_not_a_direction() {
        let mut o = object();
        let pose = looking_at(0.20);
        let t = Instant::now();
        push(&o, vec![seen_at(&pose, [0.20, 0.0])], t);
        o.tick(&pose, &JOINTS, 0.0, t);
        let half = std::f64::consts::FRAC_PI_4;
        let turned = Pose {
            yaw: std::f64::consts::FRAC_PI_2,
            imu: [half.cos(), 0.0, 0.0, half.sin()],
            ..pose
        };
        let t1 = t + Duration::from_millis(20);
        let target = o
            .tick(&turned, &JOINTS, 0.0, t1)
            .unwrap()
            .state
            .target_m
            .unwrap();
        assert!(
            close(target, [0.0, -0.20], 1e-6),
            "now on the right: {target:?}"
        );
    }

    /// **Far is vaguer than near, and along the line of sight more than across it** — which is
    /// what lets the looks taken close in outweigh the ones taken on the way.
    #[test]
    fn the_uncertainty_grows_with_range_and_at_the_edge() {
        let fk = HeadFk::alpha();
        let p = ideal();
        let near = looking_at(0.10);
        let far = looking_at(0.60);
        let at = |pose: &Pose, world| {
            measure(&fk, &seen_at(pose, world), [1280, 720], pose, 0.0, &p).unwrap()
        };
        let (n, f) = (at(&near, [0.10, 0.0]), at(&far, [0.60, 0.0]));
        assert!(sigma(n.cov) < 0.008, "{}", sigma(n.cov));
        assert!(sigma(f.cov) > 4.0 * sigma(n.cov), "{}", sigma(f.cov));
        // Straight ahead, along the line of sight is x.
        assert!(f.cov[0] > 4.0 * f.cov[2], "{:?}", f.cov);

        // The same place seen at the picture's edge rather than its centre, and cut by it.
        let centred = at(&looking_at(0.30), [0.30, 0.0]);
        let mut off = seen_at(&looking_at(0.30), [0.30, 0.0]);
        off.ray = [0.8, off.ray[1]];
        let edge = measure(&fk, &off, [1280, 720], &looking_at(0.30), 0.0, &p).unwrap();
        assert!(sigma(edge.cov) > 1.5 * sigma(centred.cov));
        off.box_px = [1200.0, 300.0, 1279.5, 380.0];
        let cut = measure(&fk, &off, [1280, 720], &looking_at(0.30), 0.0, &p).unwrap();
        assert!(cut.clipped && sigma(cut.cov) > 2.5 * sigma(edge.cov));
    }

    /// The filter leans on the close looks: an estimate started with a look from afar that was
    /// 4 cm long is within a few millimetres after a handful of looks from close in.
    #[test]
    fn close_looks_outweigh_far_ones() {
        let mut o = object();
        let mut t = Instant::now();
        let far = looking_at(0.50);
        // Twenty looks from 50 cm, all 4 cm long: a bias, as a calibration error is.
        for _ in 0..20 {
            o.ask(None, HeadMode::Off, None, t);
            push(&o, vec![seen_at(&far, [0.54, 0.0])], t);
            o.tick(&far, &JOINTS, 0.0, t);
            t += Duration::from_millis(125);
        }
        // The robot is now 38 cm further on, and sees it where it is: 12 cm ahead.
        let mut near = looking_at(0.12);
        near.odom[0] = 0.38;
        for _ in 0..4 {
            o.ask(None, HeadMode::Off, None, t);
            push(&o, vec![seen_at(&near, [0.50, 0.0])], t);
            o.tick(&near, &JOINTS, 0.0, t);
            t += Duration::from_millis(125);
        }
        let drive = o.tick(&near, &JOINTS, 0.0, t).unwrap();
        let target = drive.state.target_m.unwrap();
        assert!(close(target, [0.12, 0.0], 0.004), "{target:?}");
    }

    /// **The correction's signs.** A camera that really looks 3° left of the model sees the
    /// object 3° to the right of where the model expects it, so uncorrected the estimate is to
    /// the right; `camera_yaw_deg = 3` puts it back. The same for looking further down, which
    /// uncorrected reads as further away.
    #[test]
    fn the_camera_correction_cancels_a_mount_error() {
        let fk = HeadFk::alpha();
        let pose = looking_at(0.12);
        let truth = [0.12, 0.0];
        let model_ray = ray_to(&pose, [truth[0], truth[1], 0.01]);
        for (yaw, pitch) in [(3.0, 0.0), (0.0, 3.0), (-4.0, 2.0)] {
            // What the real camera reports for the ray the model's camera would have seen.
            let real_ray = uncorrect(model_ray, yaw, pitch).unwrap();
            let seen = proto::SeenObject {
                ray: real_ray,
                ..seen_at(&pose, truth)
            };
            let raw = measure(&fk, &seen, [1280, 720], &pose, 0.0, &ideal()).unwrap();
            if yaw > 0.0 {
                assert!(raw.at[1] < truth[1] - 0.005, "reads right: {:?}", raw.at);
            }
            if pitch > 0.0 && yaw == 0.0 {
                assert!(raw.at[0] > truth[0] + 0.005, "reads far: {:?}", raw.at);
            }
            let fixed = ObjectParams {
                camera_yaw_deg: yaw,
                camera_pitch_deg: pitch,
                ..Default::default()
            };
            let at = measure(&fk, &seen, [1280, 720], &pose, 0.0, &fixed)
                .unwrap()
                .at;
            assert!(close(at, truth, 1e-6), "{yaw},{pitch}: {at:?}");
        }
    }

    /// **Measuring gives the number to write.** Told where the object really is, the estimator
    /// says which `camera_yaw_deg` and `camera_pitch_deg` would have put its looks there.
    #[test]
    fn a_measured_truth_suggests_the_correction() {
        let mut o = object();
        let pose = looking_at(0.10);
        let truth = [0.10, -0.02];
        let t = Instant::now();
        o.ask(None, HeadMode::Off, Some(truth), t);
        let model_ray = ray_to(&pose, [truth[0], truth[1], 0.01]);
        let seen = proto::SeenObject {
            ray: uncorrect(model_ray, 5.0, -2.0).unwrap(),
            ..seen_at(&pose, truth)
        };
        push(&o, vec![seen], t);
        let state = o.tick(&pose, &JOINTS, 0.0, t).unwrap().state;
        let error = state.error_m.expect("an error against the truth");
        assert!(error[1] < -0.005, "reads right of the truth: {error:?}");
        let [yaw, pitch] = state.suggest_deg.expect("a correction");
        assert!(
            (yaw - 5.0).abs() < 0.01 && (pitch + 2.0).abs() < 0.01,
            "{yaw},{pitch}"
        );
    }

    /// The head modes: `down` looks at the floor under the beak whatever is seen, `track` at the
    /// object — to its side when it is to the side — and ahead of the feet when there is none.
    #[test]
    fn the_head_modes_look_where_they_say() {
        let fk = HeadFk::alpha();
        let level = Pose {
            head: [0.0; 4],
            ..looking_at(0.10)
        };
        let t = Instant::now();
        let pitch_at = |ahead: f64| fk.look_at([ahead, 0.0, -0.12], 0.0).joints[1];

        let mut o = object();
        o.ask(None, HeadMode::Down, None, t);
        let head = o.tick(&level, &JOINTS, 0.0, t).unwrap().head.expect("down");
        assert!((head[1] - pitch_at(0.10)).abs() < 1e-3 && head[2].abs() < 1e-2);

        o.ask(None, HeadMode::Track, None, t);
        let head = o
            .tick(&level, &JOINTS, 0.0, t)
            .unwrap()
            .head
            .expect("searching");
        assert!((head[1] - pitch_at(0.35)).abs() < 1e-3);

        let pose = looking_at(0.25);
        let t = t + Duration::from_millis(20);
        push(&o, vec![seen_at(&pose, [0.25, -0.10])], t);
        let head = o
            .tick(&pose, &JOINTS, 0.0, t)
            .unwrap()
            .head
            .expect("tracking");
        assert!(head[2] < -0.2, "head yaw to the right: {head:?}");
        assert!(head[1] > 0.5, "and down: {head:?}");
    }

    /// The toes are a few millimetres ahead of the trunk origin on a robot standing straight,
    /// and the midline is the trunk's — the reference a tape measure starts from.
    #[test]
    fn the_toe_line_is_where_the_model_puts_it() {
        let mut o = object();
        let pose = looking_at(0.10);
        let state = o.tick(&pose, &JOINTS, 0.0, Instant::now()).unwrap().state;
        let [front, mid] = state.toes_m.expect("the model has feet");
        assert!((0.0..0.02).contains(&front), "{front}");
        assert!(mid.abs() < 1e-3, "{mid}");
    }

    /// A pen seen from where the fetch sees one, through the lens: its direction on the floor
    /// within a few degrees whichever way it lies, its length within a couple of centimetres,
    /// and a cube says it is compact and gives no direction.
    #[test]
    fn a_long_object_has_a_direction_and_a_compact_one_has_none() {
        use super::synth::{Rng, Shape, Spoil, look};
        let k = CameraIntrinsics::beta();
        let spoil = Spoil {
            jitter_px: 2.0,
            loose: 0.1,
            ..Default::default()
        };
        for (ahead, side) in [(0.25, 0.0), (0.4, 0.12), (0.15, -0.05)] {
            for degrees in [0.0f64, 30.0, 60.0, 90.0, 135.0] {
                let mut o = object();
                o.intrinsics = k.clone();
                let pose = looking_at(ahead);
                let mut rng = Rng(7);
                let t0 = Instant::now();
                let mut last = None;
                for n in 0..8u64 {
                    let at = t0 + Duration::from_millis(125 * n);
                    let seen = look(
                        &k,
                        Shape::Pen(degrees.to_radians()),
                        [ahead, side],
                        &pose,
                        spoil,
                        &mut rng,
                    )
                    .expect("in the picture");
                    push(&o, vec![seen], at);
                    last = o.tick(&pose, &JOINTS, 0.0, at);
                }
                let state = last.unwrap().state;
                let dir = state
                    .axis_odom
                    .unwrap_or_else(|| panic!("{ahead} {side} {degrees}: {state:?}"));
                let off = (dir.to_degrees() - degrees + 90.0).rem_euclid(180.0) - 90.0;
                assert!(
                    off.abs() < 6.0,
                    "{ahead} {side} {degrees}: {} deg",
                    dir.to_degrees()
                );
                let [length, width] = state.extent_m.unwrap();
                assert!(
                    (length - 0.14).abs() < 0.025,
                    "{ahead} {side} {degrees}: {length}"
                );
                assert!(width < 0.03, "{ahead} {side} {degrees}: {width}");
                let angle = state.angle.unwrap();
                assert!(
                    (angle - grasp_angle(degrees.to_radians(), 0.0)).abs() < 0.11
                        || (angle - grasp_angle(degrees.to_radians(), 0.0)).abs()
                            > std::f64::consts::PI - 0.11
                );
            }
        }
        let mut o = object();
        o.intrinsics = k.clone();
        let pose = looking_at(0.25);
        let mut rng = Rng(7);
        let t0 = Instant::now();
        let mut last = None;
        for n in 0..8u64 {
            let at = t0 + Duration::from_millis(125 * n);
            let seen = look(&k, Shape::Cube, [0.25, 0.03], &pose, spoil, &mut rng).unwrap();
            push(&o, vec![seen], at);
            last = o.tick(&pose, &JOINTS, 0.0, at);
        }
        let state = last.unwrap().state;
        assert_eq!(state.angle, None, "{state:?}");
        assert!(state.elongation.unwrap() < 1.6, "{state:?}");
        let [length, _] = state.extent_m.unwrap();
        assert!((0.015..0.05).contains(&length), "{length}");
    }

    /// The grasp command's third slot, as the v3 grasp is trained on it: the long axis's angle
    /// in the robot's heading frame, counter-clockwise from the robot's +y (left) axis seen from
    /// above, wrapped to [-π/2, π/2). A pen across the beak (along +y) is 0; one pointing
    /// straight ahead (along +x) is at the wrap, -π/2; one at +45° from +x (ahead-left) is
    /// -π/4, and one at -45° (ahead-right) +π/4. Through the camera: the pen's axis ends drawn
    /// into the picture by the lens model, as `mediad` would send them, and projected back on
    /// the floor by the estimator, as the fetch gets them.
    #[test]
    fn the_angle_convention_is_the_v3_grasps_through_the_camera() {
        use super::synth::{Rng, Shape, Spoil, look};
        use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
        let k = CameraIntrinsics::beta();
        let spoil = Spoil {
            jitter_px: 1.0,
            ..Default::default()
        };
        // (direction of the pen from the robot's +x, counter-clockwise; the angle expected)
        for (pen_deg, expected) in [
            (90.0f64, 0.0),
            (0.0, -FRAC_PI_2),
            (45.0, -FRAC_PI_4),
            (-45.0, FRAC_PI_4),
        ] {
            let mut o = object();
            o.intrinsics = k.clone();
            let pose = looking_at(0.25);
            let mut rng = Rng(11);
            let t0 = Instant::now();
            let mut last = None;
            for n in 0..8u64 {
                let at = t0 + Duration::from_millis(125 * n);
                let seen = look(
                    &k,
                    Shape::Pen(pen_deg.to_radians()),
                    [0.25, 0.0],
                    &pose,
                    spoil,
                    &mut rng,
                )
                .expect("in the picture");
                push(&o, vec![seen], at);
                last = o.tick(&pose, &JOINTS, 0.0, at);
            }
            let angle = last.unwrap().state.angle.expect("a long object");
            assert!(
                (-FRAC_PI_2..FRAC_PI_2).contains(&angle),
                "{pen_deg}: {angle}"
            );
            // Along +x is the wrap point: just above -π/2 or just below +π/2 are the same line.
            let off = (angle - expected + FRAC_PI_2).rem_euclid(std::f64::consts::PI) - FRAC_PI_2;
            assert!(
                off.abs() < 6f64.to_radians(),
                "pen at {pen_deg}° from +x: angle {:.1}°, expected {:.1}°",
                angle.to_degrees(),
                expected.to_degrees()
            );
        }
        // The function itself, exactly, and in a turned robot's frame.
        assert_eq!(grasp_angle(FRAC_PI_2, 0.0), 0.0);
        assert_eq!(grasp_angle(0.0, 0.0), -FRAC_PI_2);
        assert!((grasp_angle(FRAC_PI_4, 0.0) + FRAC_PI_4).abs() < 1e-12);
        assert!((grasp_angle(-FRAC_PI_4, 0.0) - FRAC_PI_4).abs() < 1e-12);
        assert!((grasp_angle(FRAC_PI_2 + 0.5, 0.5)).abs() < 1e-12);
    }

    /// Long from `long_min` up, compact again only half a unit under it: a thing measured on
    /// the edge stays what it was first called.
    #[test]
    fn a_long_thing_stays_long_until_it_is_clearly_not() {
        let lie = |length: f64| Lie {
            dir: 0.4,
            length,
            width: 0.04,
        };
        let mut lying = Lying::start(lie(0.088), 1.0);
        assert!(lying.dir(2.0).is_some(), "2.2 long over wide");
        for _ in 0..30 {
            lying.add(lie(0.074), 1.0);
        }
        assert!(lying.dir(2.0).is_some(), "1.85: still long");
        for _ in 0..30 {
            lying.add(lie(0.058), 1.0);
        }
        assert!(lying.dir(2.0).is_none(), "1.45: compact");
        for _ in 0..30 {
            lying.add(lie(0.076), 1.0);
        }
        assert!(lying.dir(2.0).is_none(), "1.9: still compact");
    }
}
