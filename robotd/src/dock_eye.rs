//! Where the charging dock is, from the tags on its deck.
//!
//! `mediad`'s `media.tag` sends each tag's four corners as camera rays. Through the head FK and the
//! trunk's attitude each ray meets the deck — a horizontal plane whose height is known — at a place
//! in the odometry's world, and the tags laid over those places as well as they go say where the
//! dock is and which way it faces ([`fit`]). Solving the pose from the picture alone would get the tag's tilt
//! from a pixel or two; here the tilt is known and only the place and the heading are measured.
//!
//! **Which plane.** The odometry's floor is whatever the feet stand on. From the floor the deck is
//! `[dock] deck_m` above it; standing on the deck it *is* the floor. [`crate::dock`] knows which,
//! and says so.
//!
//! As for the object (`object.rs`), a look is projected with the pose of its frame, not this
//! tick's, through the real camera's mount error (`[object] camera_yaw_deg`, `camera_pitch_deg`).
//!
//! A robot in MuJoCo has no tag detector: `DUCK_SIM_DOCK` names a file with the dock's place in the
//! simulator's world, `X Y YAW_DEG`, and the looks are computed ([`SimTag`]).

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use duck_ipc_proto as proto;
use kinematics::Model;
use kinematics::head::HeadFk;
use robotd_params::{CameraIntrinsics, DockParams};

use crate::laser::{Pose, floor_z, in_trunk, project};
use crate::object::synth::{FRAME, Rng, ray_of, ray_to};
use crate::object::{blend, correct, uncorrect};

const RECONNECT: Duration = Duration::from_secs(2);
const WAKE: Duration = Duration::from_millis(300);
const HISTORY: Duration = Duration::from_millis(1500);
const SUBSCRIBE_ID: u64 = 1;
/// A corner farther than this from the trunk is not the tag, metres.
const RANGE_M: f64 = 2.0;
/// Corners this far off the square, as a share of its side, are not the tag on the deck: another
/// size of tag, or one that is not lying down.
const FIT_MAX: f64 = 0.25;

/// What a docking is started with: `[dock]`, and what `[object]` knows about the camera.
#[derive(Debug, Clone, PartialEq)]
pub struct Setup {
    pub dock: DockParams,
    /// `mediad`'s local socket.
    pub socket: PathBuf,
    /// How far the real camera looks left of and below the head model's, degrees.
    pub camera_deg: [f64; 2],
    /// How old a frame is when the detector starts on it.
    pub latency: Duration,
}

/// The dock, from one look.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sight {
    /// The dock's frame in the odometry's world, `[x, y, yaw]` — see [`proto::DockState`].
    pub dock: [f64; 3],
    /// How far the corners were from the square, root mean square, metres.
    pub fit_m: f64,
}

struct Look {
    seen: proto::TagsSeen,
    at: Instant,
    seq: u64,
}

struct Shared {
    active: AtomicBool,
    latest: ArcSwapOption<Look>,
    camera: ArcSwap<String>,
    socket: ArcSwap<PathBuf>,
    seq: AtomicU64,
}

pub struct Eye {
    shared: Arc<Shared>,
    fk: HeadFk,
    trunk_height: f64,
    history: VecDeque<(Instant, Pose)>,
    used: u64,
    sim: Option<SimTag>,
}

/// One of the dock's tags: its number, the side of its black square and how far ahead of a docked
/// trunk its middle is.
#[derive(Debug, Clone, Copy)]
struct Tag {
    id: u32,
    size: f64,
    ahead: f64,
}

/// The tags `[dock]` says are on the deck.
fn tags(p: &DockParams) -> impl Iterator<Item = Tag> {
    [
        Tag {
            id: p.tag_id,
            size: p.tag_size_m,
            ahead: p.tag_ahead_m,
        },
        Tag {
            id: p.near_tag_id,
            size: p.near_tag_size_m,
            ahead: p.near_tag_ahead_m,
        },
    ]
    .into_iter()
    .filter(|tag| tag.size > 0.0)
}

impl Tag {
    /// Its corners in the dock's frame, in the detector's order: printed top left, top right,
    /// bottom right, bottom left. Its printed top points the way a docked robot faces, and seen
    /// from above its printed left is that robot's left.
    fn corners(self) -> [[f64; 2]; 4] {
        let h = self.size / 2.0;
        [[h, h], [h, -h], [-h, -h], [-h, h]].map(|[x, y]| [x + self.ahead, y])
    }
}

/// The frame that best takes `model`'s points to `seen`'s, turned and moved but not stretched:
/// `[x, y, yaw]`, and how far apart they are left, root mean square.
fn fit(model: &[[f64; 2]], seen: &[[f64; 2]]) -> ([f64; 3], f64) {
    let n = seen.len() as f64;
    let mean = |points: &[[f64; 2]]| {
        points
            .iter()
            .fold([0.0, 0.0], |m, c| [m[0] + c[0] / n, m[1] + c[1] / n])
    };
    let (from, to) = (mean(model), mean(seen));
    let (mut dot, mut cross) = (0.0, 0.0);
    for (m, s) in model.iter().zip(seen) {
        let (a, b) = (
            [m[0] - from[0], m[1] - from[1]],
            [s[0] - to[0], s[1] - to[1]],
        );
        dot += a[0] * b[0] + a[1] * b[1];
        cross += a[0] * b[1] - a[1] * b[0];
    }
    let yaw = cross.atan2(dot);
    let turned = |m: [f64; 2]| crate::fetch::rot(m, yaw);
    let origin = turned(from);
    let at = [to[0] - origin[0], to[1] - origin[1]];
    let left: f64 = model
        .iter()
        .zip(seen)
        .map(|(m, s)| {
            let m = turned(*m);
            (at[0] + m[0] - s[0]).powi(2) + (at[1] + m[1] - s[1]).powi(2)
        })
        .sum();
    ([at[0], at[1], yaw], (left / n).sqrt())
}

impl Eye {
    /// Start the reader thread. It holds no connection until [`Eye::watch`] says to.
    pub fn spawn(intrinsics: Option<CameraIntrinsics>) -> Self {
        let shared = Arc::new(Shared {
            active: AtomicBool::new(false),
            latest: ArcSwapOption::empty(),
            camera: ArcSwap::from_pointee("off".to_owned()),
            socket: ArcSwap::from_pointee(PathBuf::from(proto::socket::MEDIA)),
            seq: AtomicU64::new(0),
        });
        let sim = SimTag::from_env(intrinsics.unwrap_or_else(CameraIntrinsics::beta));
        if sim.is_none() {
            let shared = shared.clone();
            if std::thread::Builder::new()
                .name("dock-reader".into())
                .spawn(move || read(&shared))
                .is_err()
            {
                tracing::warn!("cannot spawn the dock tag's reader; the robot cannot dock");
            }
        }
        Self {
            shared,
            fk: HeadFk::alpha(),
            trunk_height: Model::alpha().trunk_height_m(),
            history: VecDeque::new(),
            used: 0,
            sim,
        }
    }

    /// The detector's side, as a line for `robot.state`.
    pub fn camera(&self) -> String {
        if self.sim.is_some() {
            "looking at a simulated tag".to_owned()
        } else {
            self.shared.camera.load().as_ref().clone()
        }
    }

    /// Nobody is docking: let the detector go.
    pub fn rest(&mut self) {
        if self.shared.active.swap(false, Ordering::Relaxed) {
            self.history.clear();
            self.shared.latest.store(None);
        }
    }

    /// One tick of a docking: the dock from a look that arrived since the last one. `on_deck` is
    /// whether the robot stands on the dock.
    pub fn tick(
        &mut self,
        pose: &Pose,
        soles: Option<[[f64; 3]; 2]>,
        on_deck: bool,
        setup: &Setup,
        now: Instant,
    ) -> Option<Sight> {
        if **self.shared.socket.load() != setup.socket {
            self.shared.socket.store(Arc::new(setup.socket.clone()));
        }
        self.shared.active.store(true, Ordering::Relaxed);
        self.history.push_back((now, *pose));
        while self
            .history
            .front()
            .is_some_and(|(at, _)| now.saturating_duration_since(*at) > HISTORY)
        {
            self.history.pop_front();
        }
        if let Some(sim) = self.sim.as_mut()
            && let Some(seen) = sim.tick(pose, soles, setup, now)
        {
            let seq = self.shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
            self.shared
                .latest
                .store(Some(Arc::new(Look { seen, at: now, seq })));
        }
        let look = self.shared.latest.load_full()?;
        if look.seq == self.used {
            return None;
        }
        self.used = look.seq;
        let late = Duration::from_secs_f64(look.seen.took_ms.max(0.0) / 1e3) + setup.latency;
        // Taken before this docking knew where the head was: it cannot be placed.
        let then = self.pose_at(look.at.checked_sub(late)?)?;
        self.place(&look.seen, &then, on_deck, setup)
    }

    fn place(
        &self,
        seen: &proto::TagsSeen,
        then: &Pose,
        on_deck: bool,
        setup: &Setup,
    ) -> Option<Sight> {
        let p = &setup.dock;
        let plane = self.deck_z(then, on_deck, p);
        let on_the_deck = |ray: [f64; 2]| {
            let ray = correct(ray, setup.camera_deg[0], setup.camera_deg[1])?;
            project(&self.fk, ray, then, plane, RANGE_M)
        };
        let (mut model, mut found) = (Vec::new(), Vec::new());
        for tag in tags(p) {
            let Some(seen) = seen.tags.iter().find(|seen| seen.id == tag.id) else {
                continue;
            };
            let corners: Vec<_> = seen.corners.into_iter().filter_map(on_the_deck).collect();
            if corners.len() < 4 {
                continue;
            }
            let (_, off) = fit(&tag.corners(), &corners);
            if off > FIT_MAX * tag.size {
                tracing::debug!(
                    id = tag.id,
                    off,
                    "dock: a tag's corners do not make its square"
                );
                continue;
            }
            model.extend(tag.corners());
            found.extend(corners);
        }
        // Both tags, when both are seen: the farther apart the corners, the surer the heading.
        (!model.is_empty()).then(|| {
            let (dock, fit_m) = fit(&model, &found);
            Sight { dock, fit_m }
        })
    }

    /// The deck's height in the odometry's world.
    fn deck_z(&self, pose: &Pose, on_deck: bool, p: &DockParams) -> f64 {
        floor_z(pose, self.trunk_height) + if on_deck { 0.0 } else { p.deck_m }
    }

    /// The head joints that look at a place on the deck, with the neck at `neck_pitch`.
    pub fn look_at(
        &self,
        pose: &Pose,
        at: [f64; 2],
        on_deck: bool,
        neck: f64,
        p: &DockParams,
    ) -> [f64; 4] {
        let rel = [
            at[0] - pose.odom[0],
            at[1] - pose.odom[1],
            self.deck_z(pose, on_deck, p) - pose.odom[2],
        ];
        self.fk.look_at(in_trunk(pose, rel), neck).joints
    }

    /// The pose at `at`. `None` when it is from before anything kept.
    fn pose_at(&self, at: Instant) -> Option<Pose> {
        match self.history.iter().position(|(t, _)| *t >= at) {
            Some(0) => None,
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
}

/// The reader: while a docking runs, hold a `media.tag` subscription and leave the newest look in
/// the slot.
fn read(shared: &Shared) {
    loop {
        if !shared.active.load(Ordering::Relaxed) {
            if **shared.camera.load() != "off" {
                shared.camera.store(Arc::new("off".to_owned()));
            }
            std::thread::sleep(WAKE);
            continue;
        }
        let why = subscribe(shared);
        shared.latest.store(None);
        tracing::info!(why, "dock: the subscription ended");
        shared.camera.store(Arc::new(why));
        if shared.active.load(Ordering::Relaxed) {
            std::thread::sleep(RECONNECT);
        }
    }
}

/// One subscription, to its end. Says why it ended.
fn subscribe(shared: &Shared) -> String {
    let socket = shared.socket.load_full();
    let stream = match UnixStream::connect(&**socket) {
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
        "method": proto::method::MEDIA_TAG,
        "params": proto::TagDetectParams::default(),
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
        // A timeout in the middle of a line keeps what was read: cleared only once it is whole.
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
        let whole = std::mem::take(&mut line);
        if !answered {
            answered = true;
            if let Ok(response) = serde_json::from_str::<proto::Response>(&whole)
                && let Some(error) = response.error
            {
                return if error.code == proto::code::METHOD_NOT_FOUND {
                    "this mediad has no media.tag — update the robot".to_owned()
                } else {
                    format!("mediad refused: {}", error.message)
                };
            }
            shared.camera.store(Arc::new("looking".to_owned()));
            continue;
        }
        let Some(seen) = serde_json::from_str::<proto::Request>(&whole)
            .ok()
            .filter(|note| note.method == proto::method::MEDIA_TAG_SEEN)
            .and_then(|note| note.params)
            .and_then(|params| serde_json::from_value::<proto::TagsSeen>(params).ok())
        else {
            continue;
        };
        shared.camera.store(Arc::new(format!(
            "looking at {:.0} Hz, {:.0} ms a look",
            seen.hz, seen.took_ms
        )));
        let seq = shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
        shared.latest.store(Some(Arc::new(Look {
            seen,
            at: Instant::now(),
            seq,
        })));
    }
}

const SIM_PERIOD: Duration = Duration::from_millis(125);
const SIM_TOOK: Duration = Duration::from_millis(25);
/// How far a corner is found from where it is, pixels, either way.
const SIM_JITTER_PX: f64 = 0.7;
/// The least side the tag is read at, pixels: what OpenCV managed on rendered pictures, 56 mm at
/// 0.8 m.
const SIM_SIDE_MIN_PX: f64 = 22.0;

/// The tag detector of a robot in MuJoCo: the corners a perfect one would find, a little off.
///
/// **What it is not**: more than a rough idea of the robot's own feet and legs in front of a tag,
/// glare, blur, this unit's lens. `docs/robot/dock.md` says what rendered pictures showed.
struct SimTag {
    file: PathBuf,
    intrinsics: CameraIntrinsics,
    rng: Rng,
    looked: Option<Instant>,
    late: VecDeque<(Instant, proto::TagsSeen)>,
}

/// A tag as the detector would send it, from `pose`. `None` when it is not all in the picture,
/// under a foot or behind a leg, or too small to read. `soles` are the two feet in the world.
#[allow(clippy::too_many_arguments)]
fn synthesize(
    k: &CameraIntrinsics,
    tag: Tag,
    dock: [f64; 3],
    deck_z: f64,
    pose: &Pose,
    soles: Option<[[f64; 3]; 2]>,
    mount_deg: [f64; 2],
    rng: &mut Rng,
) -> Option<proto::SeenTag> {
    let mut px = [[0.0; 2]; 4];
    for (out, corner) in px.iter_mut().zip(tag.corners()) {
        let at = crate::fetch::rot(corner, dock[2]);
        let (x, y) = (dock[0] + at[0], dock[1] + at[1]);
        if soles.is_some_and(|soles| hidden(soles, [x, y])) {
            return None;
        }
        // Behind the camera, a ray is nonsense: the tag is seen from above, so the test is that
        // the corner projects back to where it is.
        let ray = ray_to(pose, [x, y, deck_z]);
        let back = project(&HeadFk::alpha(), ray, pose, deck_z, RANGE_M)?;
        if (back[0] - x).hypot(back[1] - y) > 1e-3 {
            return None;
        }
        let ray = uncorrect(ray, mount_deg[0], mount_deg[1])?;
        if ray[0].hypot(ray[1]) > 0.98 * k.invertible_radius() {
            return None;
        }
        let [u, v] = k.pixel_of(ray);
        if !(0.0..FRAME[0]).contains(&u) || !(0.0..FRAME[1]).contains(&v) {
            return None;
        }
        *out = [
            u + SIM_JITTER_PX * rng.unit(),
            v + SIM_JITTER_PX * rng.unit(),
        ];
    }
    let side = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let least = (0..4)
        .map(|i| side(px[i], px[(i + 1) % 4]))
        .fold(f64::INFINITY, f64::min);
    (least >= SIM_SIDE_MIN_PX).then(|| proto::SeenTag {
        id: tag.id,
        corners: px.map(|at| ray_of(k, at)),
        px,
        margin: 60.0,
    })
}

/// Whether a place on the deck is under a sole, or beside the feet's middle line and behind
/// them, where a leg is in the way. Roughly what rendered pictures of it showed.
fn hidden(soles: [[f64; 3]; 2], at: [f64; 2]) -> bool {
    let under = soles.iter().any(|sole| {
        let [x, y] = crate::fetch::rot([at[0] - sole[0], at[1] - sole[1]], -sole[2]);
        x.abs() < 0.026 && y.abs() < 0.0185
    });
    let stance = duck_footstep_control::stance_frame(soles);
    let [x, y] = crate::fetch::rot([at[0] - stance[0], at[1] - stance[1]], -stance[2]);
    under || (x < 0.0 && y.abs() > 0.026)
}

impl SimTag {
    fn from_env(intrinsics: CameraIntrinsics) -> Option<Self> {
        let file = PathBuf::from(std::env::var_os("DUCK_SIM_DOCK")?);
        tracing::warn!(file = %file.display(), "dock: a simulated tag stands in for the detector");
        Some(Self {
            file,
            intrinsics,
            rng: Rng(0x2545_F491_4F6C_DD1D),
            looked: None,
            late: VecDeque::new(),
        })
    }

    /// `soles` are the feet as the odometry has them, about a trunk at `pose`.
    fn tick(
        &mut self,
        pose: &Pose,
        soles: Option<[[f64; 3]; 2]>,
        setup: &Setup,
        now: Instant,
    ) -> Option<proto::TagsSeen> {
        let due = self
            .looked
            .is_none_or(|at| now.saturating_duration_since(at) >= SIM_PERIOD);
        if due && let Some(truth) = duck_control::sim::truth() {
            self.looked = Some(now);
            let place: Vec<f64> = std::fs::read_to_string(&self.file)
                .unwrap_or_default()
                .split_whitespace()
                .filter_map(|v| v.parse().ok())
                .collect();
            let [w, x, y, z] = truth.quat;
            let real = Pose {
                head: pose.head,
                imu: truth.quat,
                odom: truth.trunk,
                yaw: (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)),
            };
            // The feet where they are about the trunk, about where the trunk really is.
            let soles = soles.map(|soles| {
                soles.map(|[x, y, yaw]| {
                    let rel = [x - pose.odom[0], y - pose.odom[1]];
                    let [x, y] = crate::fetch::rot(rel, real.yaw - pose.yaw);
                    [
                        real.odom[0] + x,
                        real.odom[1] + y,
                        yaw + real.yaw - pose.yaw,
                    ]
                })
            });
            let seen = match place[..] {
                [x, y, yaw] => tags(&setup.dock)
                    .filter_map(|tag| {
                        synthesize(
                            &self.intrinsics,
                            tag,
                            [x, y, yaw.to_radians()],
                            setup.dock.deck_m,
                            &real,
                            soles,
                            [robotd_params::FLEET_CAMERA_YAW_DEG, 0.0],
                            &mut self.rng,
                        )
                    })
                    .collect(),
                _ => Vec::new(),
            };
            self.late.push_back((
                now + SIM_TOOK + setup.latency,
                proto::TagsSeen {
                    tags: seen,
                    frame: Some([FRAME[0] as u32, FRAME[1] as u32]),
                    hz: 1.0 / SIM_PERIOD.as_secs_f64(),
                    took_ms: SIM_TOOK.as_secs_f64() * 1e3,
                },
            ));
        }
        let mut arrived = None;
        while self.late.front().is_some_and(|(at, _)| *at <= now) {
            arrived = self.late.pop_front().map(|(_, seen)| seen);
        }
        arrived
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup() -> Setup {
        Setup {
            dock: DockParams::default(),
            socket: PathBuf::from("/nonexistent"),
            camera_deg: [robotd_params::FLEET_CAMERA_YAW_DEG, 0.0],
            latency: Duration::from_millis(60),
        }
    }

    fn eye() -> Eye {
        Eye {
            shared: Arc::new(Shared {
                active: AtomicBool::new(false),
                latest: ArcSwapOption::empty(),
                camera: ArcSwap::from_pointee("off".to_owned()),
                socket: ArcSwap::from_pointee(PathBuf::new()),
                seq: AtomicU64::new(0),
            }),
            fk: HeadFk::alpha(),
            trunk_height: Model::alpha().trunk_height_m(),
            history: VecDeque::new(),
            used: 0,
            sim: None,
        }
    }

    /// A robot standing at a place in the dock's frame, its feet's plane `up` above the floor.
    fn standing(x: f64, y: f64, yaw: f64) -> Pose {
        Pose {
            head: [0.0; 4],
            imu: [(yaw / 2.0).cos(), 0.0, 0.0, (yaw / 2.0).sin()],
            odom: [x, y, Model::alpha().trunk_height_m()],
            yaw,
        }
    }

    /// What the detector would send of the dock at the world's origin.
    fn sighted(setup: &Setup, pose: &Pose, deck_z: f64) -> proto::TagsSeen {
        let mut rng = Rng(7);
        proto::TagsSeen {
            tags: tags(&setup.dock)
                .filter_map(|tag| {
                    synthesize(
                        &CameraIntrinsics::beta(),
                        tag,
                        [0.0; 3],
                        deck_z,
                        pose,
                        None,
                        setup.camera_deg,
                        &mut rng,
                    )
                })
                .collect(),
            ..Default::default()
        }
    }

    #[test]
    fn the_corners_of_a_dock_fit_back_to_it() {
        let p = DockParams::default();
        let model: Vec<_> = tags(&p).flat_map(Tag::corners).collect();
        assert_eq!(model.len(), 8);
        for dock in [[0.0, 0.0, 0.0], [0.4, -0.2, 2.0], [-1.0, 0.3, -3.0]] {
            let seen: Vec<_> = model
                .iter()
                .map(|m| {
                    let [x, y] = crate::fetch::rot(*m, dock[2]);
                    [dock[0] + x, dock[1] + y]
                })
                .collect();
            let (got, off) = fit(&model, &seen);
            for (g, w) in got.iter().zip(dock) {
                assert!((g - w).abs() < 1e-9, "{got:?} for {dock:?}");
            }
            assert!(off < 1e-9);
        }
    }

    /// The whole way: rays from a camera with the fleet's mount error, back to the dock — from in
    /// front of it, and from on it by the small tag between the feet.
    #[test]
    fn a_look_finds_the_dock_from_the_floor_and_from_the_deck() {
        let (eye, setup) = (eye(), setup());
        for (x, yaw, on_deck, neck, look) in [
            (0.34, std::f64::consts::PI, false, 0.0, 0.122),
            (0.6, 3.3, false, 0.0, 0.122),
            (0.09, 0.0, true, -0.3, 0.122),
            (0.16, 0.0, true, -0.9, 0.066),
        ] {
            let mut pose = standing(x, 0.01, yaw);
            // On the deck the odometry's floor is the deck.
            let deck_z = if on_deck { 0.0 } else { setup.dock.deck_m };
            pose.head = eye.look_at(&pose, [look, 0.0], on_deck, neck, &setup.dock);
            let seen = sighted(&setup, &pose, deck_z);
            let sight = eye
                .place(&seen, &pose, on_deck, &setup)
                .unwrap_or_else(|| panic!("no dock from {x}: {seen:?}"));
            let [dx, dy, dyaw] = sight.dock;
            assert!(
                dx.hypot(dy) < 0.012 && dyaw.abs() < 0.08,
                "{sight:?} from {x}"
            );
        }
    }

    #[test]
    fn another_tag_and_another_size_are_not_the_dock() {
        let (eye, setup) = (eye(), setup());
        let mut pose = standing(0.34, 0.0, std::f64::consts::PI);
        pose.head = eye.look_at(&pose, [0.12, 0.0], false, 0.0, &setup.dock);
        let mut other = sighted(&setup, &pose, setup.dock.deck_m);
        for tag in &mut other.tags {
            tag.id += 10;
        }
        assert_eq!(eye.place(&other, &pose, false, &setup), None);
        let mut small = setup.clone();
        small.dock.tag_size_m /= 2.0;
        small.dock.near_tag_size_m /= 2.0;
        let seen = sighted(&small, &pose, setup.dock.deck_m);
        assert_eq!(eye.place(&seen, &pose, false, &setup), None);
    }
}
