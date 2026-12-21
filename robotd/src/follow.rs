//! Following: another duck or a person, with the head always and with the legs while walking.
//!
//! **It is laser tracking with boxes for a dot.** `mediad`'s `media.detect` runs the neural
//! detectors and sends every box as two camera rays — its centre, and the middle of its bottom
//! edge, where a thing standing on the floor touches it. The foot ray meets the floor at the
//! target's place ([`crate::laser::project`], the laser's projection), which is what the legs walk
//! to and what odometry carries while the target is out of sight; the centre ray, stood up at that
//! place, is what the head looks at. A target is a place, not a pixel, for the laser's reasons.
//!
//! **It locks on.** With several people in the picture, the one being followed stays the one being
//! followed: each look, the box that continues the target is the one of its label nearest to where
//! the target was, within `gate_m` (widened by how long it has been unseen, since a person walks).
//! Nobody else is considered until the target has been out of sight for `memory_ms`; only then is a
//! new one taken. That is [`choose`], and it is pure so it can be tested without a robot.
//!
//! **Ducks make a line.** Without a lock, the target taken is the nearest — weighted hard towards
//! straight ahead — so a duck takes the duck in front of it rather than the one beside or behind.
//! Several ducks doing it each follow the one ahead, and stop `duck_stop_m` short: queue leu leu.
//! Nothing is said between them; a pair facing each other will meet and stop, which is the honest
//! limit of following with a camera.
//!
//! **A person box on a duck is the duck.** COCO's person class calls a distant duck a person, so a
//! person target runs the duck detector too and a person box mostly covered by a duck box
//! (`duck_veto`) is dropped before anything else sees it.
//!
//! **A foot below the picture is nearer than it looks.** Close up — a person at 30 cm fills the
//! frame — the box's bottom edge is the frame's, and the foot ray lands at the far edge of what the
//! camera sees of the floor: an upper bound on the distance. So a clipped target is turned to but
//! not walked at, which is the safe side of not knowing.
//!
//! **A client switches it** with `robot.follow`, as `robot.laserTrack` switches the laser, and may
//! ask for a target and for the legs or not while that following lasts ([`Asked`]). That is laid
//! over `[follow]` rather than written to it: the file stays what following starts with at boot,
//! and switching off — by the client or by an edit to `enabled` — forgets what was asked.
//!
//! **It shares the robot** exactly as the laser does (`main.rs` arbitrates, after the laser and
//! soccer): a deflected client stick has the legs, a client head pose has the head. While the robot
//! is not walking, the twist goes nowhere and only the head follows.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use duck_ipc_proto as proto;
use kinematics::head::HeadFk;
use robotd_params::{FollowParams, FollowTarget};

use crate::laser::{Pose, floor_z, imu_quat, in_trunk, project};

/// How fast the reader thread retries a `mediad` that is not answering.
const RECONNECT: Duration = Duration::from_secs(2);

/// How often the reader wakes when nothing arrives — to notice following being switched off, or
/// the params changing.
const WAKE: Duration = Duration::from_millis(300);

/// How often `[follow]` is checked for edits.
const RELOAD: Duration = Duration::from_secs(1);

/// A look older than this is not news: `mediad` answers every look, even with nothing, so a silence
/// this long is a stalled connection. Two and a half looks at the default `search_hz` of 2, plus the
/// time two models take.
const LOOK_STALE: Duration = Duration::from_millis(1500);

/// How fast a target may walk away, m/s, for widening the gate while it is unseen. A brisk walk.
const TARGET_SPEED: f64 = 1.2;

/// How much a bearing off straight ahead counts against a candidate, per radian, when nothing is
/// locked. At 2, a duck 45° to the side has to be less than ~0.6 the distance of one dead ahead to
/// be taken — which is what makes ducks line up behind the one in front.
const BEARING_COST: f64 = 2.0;

/// The head's gaze height when the centre ray cannot be stood up at the foot, metres above the
/// floor: about a duck's head.
const DEFAULT_LOOK_Z: f64 = 0.15;

/// Request id for the subscription. Any number; `mediad` echoes it.
const SUBSCRIBE_ID: u64 = 1;

/// One answer from `mediad`, stamped on arrival.
struct Sighting {
    seen: proto::ObjectsSeen,
    at: Instant,
    /// Bumped per arrival, so the loop projects each look once.
    seq: u64,
}

/// What `robot.follow` asked for beyond on: the target, and the legs or not. Nothing asked is the
/// file's own.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Asked {
    pub target: Option<FollowTarget>,
    pub walk: Option<bool>,
}

/// What the reader thread and the loop share.
struct Shared {
    active: AtomicBool,
    latest: ArcSwapOption<Sighting>,
    /// The camera side, as a line for `robot.state`.
    camera: ArcSwap<String>,
    /// `[follow]` as the file has it.
    params: ArcSwap<FollowParams>,
    /// What the client that switched following on asked for, until it is switched off.
    asked: ArcSwap<Asked>,
    seq: AtomicU64,
}

impl Shared {
    /// `[follow]` with what was asked for laid over it: what following runs on.
    fn effective(&self) -> Arc<FollowParams> {
        let asked = **self.asked.load();
        let file = self.params.load_full();
        if asked == Asked::default() {
            return file;
        }
        let mut params = (*file).clone();
        params.target = asked.target.unwrap_or(params.target);
        params.walk = asked.walk.unwrap_or(params.walk);
        Arc::new(params)
    }
}

/// Something a look found, on the floor.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Candidate {
    pub label: String,
    /// World x/y of its foot.
    pub at: [f64; 2],
    /// World height its centre was seen at, for the head.
    pub look_z: f64,
    /// Its foot is below the picture: `at` is the farthest it can be.
    pub clipped: bool,
}

/// The target being followed.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Locked {
    pub label: String,
    pub at: [f64; 2],
    pub look_z: f64,
    pub clipped: bool,
    pub seen: Instant,
}

/// What following asks of the loop this tick.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// A head pose that looks at the target, when `[follow] head` is on and there is one.
    pub head: Option<[f64; 4]>,
    /// A twist after it, when `[follow] walk` is on and there is one.
    pub twist: Option<[f64; 3]>,
    /// The block for `robot.state`. The loop sets `head`/`walk` once it knows which it took.
    pub state: proto::FollowState,
}

pub struct Follow {
    shared: Arc<Shared>,
    fk: HeadFk,
    target: Option<Locked>,
    /// The last sighting projected, by [`Sighting::seq`].
    projected: u64,
    /// The floor's height when odometry has none yet — see [`floor_z`].
    trunk_height: f64,
}

impl Follow {
    /// Start the reader thread. It holds no connection while following is off.
    pub fn spawn(params: FollowParams, config: PathBuf) -> Self {
        let follow = Self::new(params);
        let shared = follow.shared.clone();
        if std::thread::Builder::new()
            .name("follow-reader".into())
            .spawn(move || read(&shared, &config))
            .is_err()
        {
            tracing::warn!("cannot spawn the follow reader; no following");
        }
        follow
    }

    /// No reader behind it: looks are whatever is put in the slot. For the tests.
    fn new(params: FollowParams) -> Self {
        Self {
            shared: Arc::new(Shared {
                active: AtomicBool::new(params.enabled),
                latest: ArcSwapOption::empty(),
                camera: ArcSwap::from_pointee("starting".to_owned()),
                params: ArcSwap::from_pointee(params),
                asked: ArcSwap::from_pointee(Asked::default()),
                seq: AtomicU64::new(0),
            }),
            fk: HeadFk::alpha(),
            target: None,
            projected: 0,
            trunk_height: kinematics::Model::alpha().trunk_height_m(),
        }
    }

    pub fn active(&self) -> bool {
        self.shared.active.load(Ordering::Relaxed)
    }

    /// `robot.follow`: on, with what was asked for, or off. Switching on, or to another target,
    /// drops the lock — the one locked may not be what is now asked for. Asking again for the
    /// same keeps it, so the request is idempotent. Off forgets what was asked.
    pub fn set(&mut self, active: bool, asked: Asked) {
        let was = self.shared.active.swap(active, Ordering::Relaxed);
        let asked = if active { asked } else { Asked::default() };
        let before = *self.shared.asked.swap(Arc::new(asked));
        if active != was || asked != before {
            tracing::warn!(active, ?asked, "following");
        }
        if !active || !was || asked.target != before.target {
            self.target = None;
        }
    }

    /// One tick. Never blocks; `None` while following is off.
    pub fn tick(&mut self, pose: &Pose, neck_pitch: f64, now: Instant) -> Option<Drive> {
        if !self.active() {
            self.target = None;
            return None;
        }
        let params = self.shared.effective();
        let sighting = self.shared.latest.load_full();
        let fresh = sighting
            .as_ref()
            .filter(|s| now.saturating_duration_since(s.at) < LOOK_STALE);

        let memory = Duration::from_millis(params.memory_ms);
        if self
            .target
            .as_ref()
            .is_some_and(|t| now.saturating_duration_since(t.seen) >= memory)
        {
            self.target = None;
        }

        if let Some(s) = fresh
            && s.seq != self.projected
        {
            self.projected = s.seq;
            let floor = floor_z(pose, self.trunk_height) + params.floor_offset_m;
            let found = candidates(&self.fk, &s.seen.objects, pose, floor, &params);
            if let Some(i) = choose(self.target.as_ref(), &found, pose, &params, s.at) {
                let c = &found[i];
                if self.target.as_ref().is_none_or(|t| t.label != c.label) {
                    tracing::info!(label = %c.label, at = ?c.at, "follow: locked on");
                }
                self.target = Some(Locked {
                    label: c.label.clone(),
                    at: c.at,
                    look_z: c.look_z,
                    clipped: c.clipped,
                    seen: s.at,
                });
            }
        }

        let mut state = proto::FollowState {
            camera: self.shared.camera.load().as_ref().clone(),
            seen: fresh.map(|s| counts(&s.seen)).unwrap_or_default(),
            ..Default::default()
        };
        let Some(target) = self.target.clone() else {
            return Some(Drive {
                head: None,
                twist: None,
                state,
            });
        };

        // In the robot's heading frame: walking is planar, and the trunk's pitch is not a
        // direction to walk in.
        let (wx, wy) = (target.at[0] - pose.odom[0], target.at[1] - pose.odom[1]);
        let (c, s) = (pose.yaw.cos(), pose.yaw.sin());
        let ahead = [wx * c + wy * s, -wx * s + wy * c];
        let stop = params.stop_for(&target.label);
        state.target = Some(target.label.clone());
        state.target_m = Some(ahead);
        state.stop_m = Some(stop);
        state.clipped = target.clipped;
        state.age_ms = Some(now.saturating_duration_since(target.seen).as_millis() as u64);

        let head = params.head.then(|| {
            let rel = [wx, wy, target.look_z - pose.odom[2]];
            self.fk.look_at(in_trunk(pose, rel), neck_pitch).joints
        });
        let twist = params
            .walk
            .then(|| walk_after(ahead, stop, target.clipped, &params));
        state.twist = twist;
        Some(Drive { head, twist, state })
    }
}

/// How many of each label a look found.
fn counts(seen: &proto::ObjectsSeen) -> std::collections::BTreeMap<String, u32> {
    let mut counts = std::collections::BTreeMap::new();
    for object in &seen.objects {
        *counts.entry(object.label.clone()).or_insert(0) += 1;
    }
    counts
}

/// How much of `inner`'s area `outer` covers, 0–1.
fn coverage(inner: [f64; 4], outer: [f64; 4]) -> f64 {
    let w = (inner[2].min(outer[2]) - inner[0].max(outer[0])).max(0.0);
    let h = (inner[3].min(outer[3]) - inner[1].max(outer[1])).max(0.0);
    let area = (inner[2] - inner[0]) * (inner[3] - inner[1]);
    if area > 0.0 { w * h / area } else { 0.0 }
}

/// What a look found that may be followed, on the floor: the target's labels only, person boxes
/// that are really ducks dropped, and anything whose foot does not land on the floor within
/// `max_range_m` dropped.
pub(crate) fn candidates(
    fk: &HeadFk,
    objects: &[proto::SeenObject],
    pose: &Pose,
    floor: f64,
    params: &FollowParams,
) -> Vec<Candidate> {
    let ducks: Vec<[f64; 4]> = objects
        .iter()
        .filter(|o| o.label == "duck")
        .map(|o| o.box_px)
        .collect();
    objects
        .iter()
        .filter(|o| params.target.accepts(&o.label))
        .filter(|o| {
            o.label != "person"
                || !ducks
                    .iter()
                    .any(|d| coverage(o.box_px, *d) >= params.duck_veto)
        })
        .filter_map(|o| {
            let at = project(fk, o.foot_ray, pose, floor, params.max_range_m)?;
            Some(Candidate {
                label: o.label.clone(),
                at,
                look_z: look_height(fk, o.ray, pose, at).unwrap_or(floor + DEFAULT_LOOK_Z),
                clipped: o.clipped,
            })
        })
        .collect()
}

/// The world height at which the centre ray passes above the foot at `at` — where the head
/// should look. `None` for a ray that does not go that way.
fn look_height(fk: &HeadFk, ray: [f64; 2], pose: &Pose, at: [f64; 2]) -> Option<f64> {
    let camera = fk.camera_in_trunk_cv2(pose.head);
    let attitude = imu_quat(pose.imu);
    let dir = attitude.rotate(camera.quat.rotate([ray[0], ray[1], 1.0]));
    let offset = attitude.rotate(camera.pos);
    let origin = [
        pose.odom[0] + offset[0],
        pose.odom[1] + offset[1],
        pose.odom[2] + offset[2],
    ];
    let reach = (at[0] - origin[0]).hypot(at[1] - origin[1]);
    let planar = dir[0].hypot(dir[1]);
    (planar > 1e-6).then(|| origin[2] + dir[2] * reach / planar)
}

/// Which candidate continues the target, or — with none locked — which to take.
///
/// Locked: the nearest of the same label within the gate, or `None` (the target is out of sight
/// and stays locked until the memory runs out). Unlocked: the cheapest by distance, with a bearing
/// off straight ahead counting against it — the one in front.
pub(crate) fn choose(
    target: Option<&Locked>,
    found: &[Candidate],
    pose: &Pose,
    params: &FollowParams,
    now: Instant,
) -> Option<usize> {
    let distance = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    if let Some(target) = target {
        let unseen = now.saturating_duration_since(target.seen).as_secs_f64();
        let gate = params.gate_m + TARGET_SPEED * unseen;
        return found
            .iter()
            .enumerate()
            .filter(|(_, c)| c.label == target.label)
            .map(|(i, c)| (i, distance(c.at, target.at)))
            .filter(|(_, d)| *d <= gate)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i);
    }
    let here = [pose.odom[0], pose.odom[1]];
    found
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let (dx, dy) = (c.at[0] - here[0], c.at[1] - here[1]);
            let bearing = (dy.atan2(dx) - pose.yaw + std::f64::consts::PI)
                .rem_euclid(std::f64::consts::TAU)
                - std::f64::consts::PI;
            (i, dx.hypot(dy) * (1.0 + BEARING_COST * bearing.abs()))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// The twist that keeps `stop_m` from a target at `ahead` (+x ahead, +y left, metres).
///
/// Turn toward it in proportion to the bearing; walk in proportion to the distance left past
/// `stop_m`, scaled by how squarely it is faced — a target behind the shoulder is turned to before
/// it is walked to. Never closer when the target's foot is below the picture: its distance is then
/// only an upper bound.
fn walk_after(ahead: [f64; 2], stop_m: f64, clipped: bool, p: &FollowParams) -> [f64; 3] {
    let distance = ahead[0].hypot(ahead[1]);
    let bearing = ahead[1].atan2(ahead[0]);
    let vyaw = (p.k_yaw * bearing).clamp(-p.vyaw_max, p.vyaw_max);
    if distance <= stop_m {
        // There: still, unless it is off to the side — then keep facing it.
        return if bearing.abs() > 0.35 {
            [0.0, 0.0, vyaw]
        } else {
            [0.0, 0.0, 0.0]
        };
    }
    let facing = bearing.cos().max(0.0);
    let vx = if clipped {
        0.0
    } else {
        (p.k_dist * (distance - stop_m) * facing).clamp(0.0, p.vx_max)
    };
    [vx, 0.0, vyaw]
}

/// The reader: while following is on, hold a `media.detect` subscription and leave the newest look
/// in the slot. Also where `[follow]` is re-read, since this thread is awake anyway.
fn read(shared: &Shared, config: &Path) {
    let mut stamp = robotd_params::config_stamp(config);
    let mut checked = Instant::now();
    loop {
        reload(shared, config, &mut stamp, &mut checked);
        if !shared.active.load(Ordering::Relaxed) {
            shared.latest.store(None);
            shared.camera.store(Arc::new("off".to_owned()));
            std::thread::sleep(WAKE);
            continue;
        }
        let why = subscribe(shared, config, &mut stamp, &mut checked);
        shared.latest.store(None);
        tracing::info!(why, "follow: the subscription ended");
        let retune = why.starts_with("retuning");
        shared.camera.store(Arc::new(why));
        if shared.active.load(Ordering::Relaxed) && !retune {
            std::thread::sleep(RECONNECT);
        }
    }
}

/// Pick up edits to `[follow]`. A file that will not load keeps the params running and says so.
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
        Ok(params) if params.follow != **shared.params.load() => {
            tracing::warn!(follow = ?params.follow, "follow: [follow] changed, applying");
            // `enabled` is the boot state, and an edit to it is somebody switching following —
            // so it switches now, as `[laser] enabled` does.
            if params.follow.enabled != shared.params.load().enabled {
                shared
                    .active
                    .store(params.follow.enabled, Ordering::Relaxed);
                // Switched by the file, so on the file's own target and legs, not a client's.
                shared.asked.store(Arc::new(Asked::default()));
            }
            shared.params.store(Arc::new(params.follow));
            true
        }
        Ok(_) => false,
        Err(error) => {
            tracing::warn!(error = %error, "follow: the config will not load; keeping the running [follow]");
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
    let params = shared.effective();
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
        // A client asking for another target needs other detectors as much as an edit does.
        let edited = reload(shared, config, stamp, checked);
        if shared.effective().detect() != detect {
            return if edited {
                "retuning: [follow] changed"
            } else {
                "retuning: asked for another target"
            }
            .to_owned();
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
                // An older mediad does not know the method: the install consequence to name.
                return if error.code == proto::code::METHOD_NOT_FOUND {
                    "this mediad has no media.detect — update the robot".to_owned()
                } else {
                    format!("mediad refused: {}", error.message)
                };
            }
            shared.camera.store(Arc::new(format!(
                "looking for {} at {:.0}–{:.0} Hz",
                detect.detectors.join(" and "),
                detect.search_hz,
                detect.track_hz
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
        // What is missing is the line to read first: "the person model is not installed" is why a
        // robot following people never moves.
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

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> FollowParams {
        FollowParams {
            enabled: true,
            ..Default::default()
        }
    }

    /// Standing upright at the origin, heading +x, odometry at the trained trunk height.
    fn standing() -> Pose {
        Pose {
            head: [0.0; 4],
            imu: [1.0, 0.0, 0.0, 0.0],
            odom: [0.0, 0.0, kinematics::Model::alpha().trunk_height_m()],
            yaw: 0.0,
        }
    }

    fn candidate(label: &str, at: [f64; 2]) -> Candidate {
        Candidate {
            label: label.into(),
            at,
            look_z: 0.5,
            clipped: false,
        }
    }

    fn locked(label: &str, at: [f64; 2], seen: Instant) -> Locked {
        Locked {
            label: label.into(),
            at,
            look_z: 0.5,
            clipped: false,
            seen,
        }
    }

    fn object(label: &str, box_px: [f64; 4], foot_ray: [f64; 2]) -> proto::SeenObject {
        proto::SeenObject {
            label: label.into(),
            score: 0.8,
            box_px,
            ray: [foot_ray[0], foot_ray[1] - 0.2],
            foot_ray,
            clipped: false,
        }
    }

    fn push(f: &Follow, objects: Vec<proto::SeenObject>) {
        let seq = f.shared.seq.fetch_add(1, Ordering::Relaxed) + 1;
        f.shared.latest.store(Some(Arc::new(Sighting {
            seen: proto::ObjectsSeen {
                objects,
                frame: [720, 1280],
                ..Default::default()
            },
            at: Instant::now(),
            seq,
        })));
    }

    /// **Locked on is locked on.** Two people in view, the robot following the one on the left:
    /// a nearer one appearing on the right does not take over, and the left one, having moved a
    /// little, is still the one.
    #[test]
    fn a_locked_target_is_kept_over_a_nearer_stranger() {
        let now = Instant::now();
        let target = locked("person", [1.0, 0.5], now);
        let found = [
            candidate("person", [0.5, -0.3]), // nearer, and dead ahead-ish
            candidate("person", [1.1, 0.45]), // the target, moved 11 cm
        ];
        let pick = choose(Some(&target), &found, &standing(), &params(), now);
        assert_eq!(pick, Some(1));
    }

    /// Out of sight, the target stays locked rather than being swapped for whoever is visible —
    /// the memory decides when it is let go, not the next look.
    #[test]
    fn a_target_out_of_sight_is_not_replaced() {
        let now = Instant::now();
        let target = locked("person", [1.0, 0.5], now);
        let found = [candidate("person", [2.5, -1.0])];
        assert_eq!(
            choose(Some(&target), &found, &standing(), &params(), now),
            None
        );
        // Nor by a duck standing where the person was: the label is part of who it is.
        let found = [candidate("duck", [1.0, 0.5])];
        assert_eq!(
            choose(Some(&target), &found, &standing(), &params(), now),
            None
        );
    }

    /// The gate widens with time unseen: somebody walking behind a chair for a second comes out
    /// further on and is still the one.
    #[test]
    fn the_gate_widens_while_the_target_is_unseen() {
        let now = Instant::now();
        let target = locked("person", [1.0, 0.0], now);
        let found = [candidate("person", [2.0, 0.0])];
        assert_eq!(
            choose(Some(&target), &found, &standing(), &params(), now),
            None
        );
        let later = now + Duration::from_millis(1000);
        assert_eq!(
            choose(Some(&target), &found, &standing(), &params(), later),
            Some(0)
        );
    }

    /// **Queue leu leu.** With nothing locked, a duck takes the duck ahead of it, not a nearer one
    /// off to the side — which is how several ducks end up in a line rather than in a knot.
    #[test]
    fn unlocked_the_one_in_front_is_taken() {
        let found = [
            candidate("duck", [0.3, 0.35]), // 0.46 m, 49° to the left
            candidate("duck", [0.6, 0.02]), // 0.6 m, dead ahead
        ];
        let pick = choose(None, &found, &standing(), &params(), Instant::now());
        assert_eq!(pick, Some(1));
        // Turned to face the left one, it is the one ahead.
        let turned = Pose {
            yaw: 0.86,
            ..standing()
        };
        let pick = choose(None, &found, &turned, &params(), Instant::now());
        assert_eq!(pick, Some(0));
    }

    /// A "person" the duck detector says is a duck is not a candidate; a real person behind a
    /// duck — a large box the duck's covers a corner of — still is.
    #[test]
    fn a_person_box_on_a_duck_is_the_duck() {
        let fk = HeadFk::alpha();
        let pose = standing();
        let floor = floor_z(&pose, kinematics::Model::alpha().trunk_height_m());
        let duck = object("duck", [100.0, 400.0, 200.0, 560.0], [0.0, 0.3]);
        let fake = object("person", [98.0, 395.0, 205.0, 562.0], [0.0, 0.3]);
        let real = object("person", [300.0, 0.0, 700.0, 900.0], [0.1, 0.25]);
        let p = FollowParams {
            target: robotd_params::FollowTarget::Person,
            ..params()
        };
        let found = candidates(&fk, &[duck, fake, real], &pose, floor, &p);
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].label, "person");
    }

    /// The whole tick: a duck seen ahead and to the right is locked on, looked at and turned to
    /// on the right — the signs that matter on a robot.
    #[test]
    fn a_duck_on_the_right_is_turned_to_on_the_right() {
        let mut f = Follow::new(params());
        push(
            &f,
            vec![object("duck", [500.0, 600.0, 600.0, 700.0], [0.3, 0.3])],
        );
        let drive = f.tick(&standing(), 0.0, Instant::now()).expect("active");
        assert_eq!(drive.state.target.as_deref(), Some("duck"));
        let [x, y] = drive.state.target_m.expect("on the floor");
        assert!(x > 0.2 && y < -0.05, "ahead and right: {x},{y}");
        let twist = drive.twist.expect("walking");
        assert!(twist[2] < 0.0, "turn right: {twist:?}");
        let head = drive.head.expect("looking");
        assert!(head[2] < 0.0, "head yaw right: {head:?}");
    }

    /// Close enough is a stop, and a target whose foot is below the picture is turned to but never
    /// walked at: its distance is only an upper bound.
    #[test]
    fn close_or_clipped_does_not_walk_closer() {
        let p = params();
        assert_eq!(walk_after([0.25, 0.0], 0.30, false, &p), [0.0, 0.0, 0.0]);
        let [vx, _, _] = walk_after([1.0, 0.0], 0.30, false, &p);
        assert!(vx > 0.0);
        let [vx, _, vyaw] = walk_after([1.0, 0.4], 0.30, true, &p);
        assert_eq!(vx, 0.0, "clipped: no closer");
        assert!(vyaw > 0.0, "but still turns to it");
    }

    /// A target unseen for `memory_ms` is let go, and the robot given back.
    #[test]
    fn a_lost_target_is_let_go_after_the_memory() {
        let mut f = Follow::new(FollowParams {
            memory_ms: 50,
            ..params()
        });
        push(
            &f,
            vec![object("person", [100.0, 0.0, 400.0, 900.0], [0.0, 0.3])],
        );
        assert!(
            f.tick(&standing(), 0.0, Instant::now())
                .unwrap()
                .twist
                .is_some()
        );
        let later = Instant::now() + Duration::from_millis(60);
        let drive = f.tick(&standing(), 0.0, later).unwrap();
        assert_eq!(drive.twist, None);
        assert_eq!(drive.state.target, None);
    }

    /// What a client asks for is laid over the file while that following lasts: here people only
    /// and the head only, on a file that says anything and walking. Switched off, it is forgotten,
    /// and the file's own are what the next following runs on.
    #[test]
    fn what_was_asked_for_lasts_until_switched_off() {
        let mut f = Follow::new(FollowParams::default());
        assert!(!f.active(), "the file says off");
        let duck_and_person = || {
            vec![
                object("duck", [500.0, 600.0, 600.0, 700.0], [0.3, 0.3]),
                object("person", [100.0, 0.0, 300.0, 900.0], [-0.2, 0.3]),
            ]
        };
        f.set(
            true,
            Asked {
                target: Some(FollowTarget::Person),
                walk: Some(false),
            },
        );
        assert_eq!(
            f.shared.effective().detect().detectors,
            ["duck", "person"],
            "a person target still runs the duck detector, to veto ducks"
        );
        push(&f, duck_and_person());
        let drive = f.tick(&standing(), 0.0, Instant::now()).expect("on");
        assert_eq!(drive.state.target.as_deref(), Some("person"));
        assert_eq!(drive.twist, None, "head only, as asked");
        assert!(drive.head.is_some());

        f.set(false, Asked::default());
        assert_eq!(f.tick(&standing(), 0.0, Instant::now()), None, "off is off");
        assert_eq!(**f.shared.asked.load(), Asked::default(), "and forgets");

        f.set(true, Asked::default());
        push(
            &f,
            vec![object("duck", [500.0, 600.0, 600.0, 700.0], [0.3, 0.3])],
        );
        let drive = f.tick(&standing(), 0.0, Instant::now()).expect("on");
        assert_eq!(
            drive.state.target.as_deref(),
            Some("duck"),
            "the file's any"
        );
        assert!(drive.twist.is_some(), "and the file's legs");
    }

    /// Asking again for the same is idempotent: the person being followed stays the one, rather
    /// than the request dropping the lock and the nearest stranger being taken.
    #[test]
    fn asking_again_keeps_the_lock() {
        let mut f = Follow::new(FollowParams::default());
        let person = Asked {
            target: Some(FollowTarget::Person),
            walk: None,
        };
        f.set(true, person);
        push(
            &f,
            vec![object("person", [100.0, 0.0, 300.0, 900.0], [-0.2, 0.3])],
        );
        f.tick(&standing(), 0.0, Instant::now()).expect("on");
        let locked = f.target.as_ref().expect("locked").at;
        f.set(true, person);
        assert_eq!(f.target.as_ref().map(|t| t.at), Some(locked));
        f.set(
            true,
            Asked {
                target: Some(FollowTarget::Duck),
                walk: None,
            },
        );
        assert!(f.target.is_none(), "another target is a new following");
    }

    /// Off is off.
    #[test]
    fn switched_off_asks_for_nothing() {
        let mut f = Follow::new(FollowParams::default());
        push(&f, vec![object("duck", [0.0; 4], [0.0, 0.3])]);
        assert_eq!(f.tick(&standing(), 0.0, Instant::now()), None);
    }
}
