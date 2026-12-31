//! The duck behind Navette's robot contract (`navette_runtime::interfaces`): the adapter the
//! runtime drives, from the daemons' sockets.
//!
//! - **camera**: `mediad`'s floor looks (`media.floorSubscribe`, the floor model on the NPU), with
//!   the intrinsics each look carries; rays from [`Lens`]. Each look's camera pose is the
//!   kinematics' (`robot.state.frames.camera`) at its capture, turned by `camera_pitch_deg`.
//! - **imu**: the head IMU (`head_imu.stream`, the LSM6DSV16X on the face board), rotated into the
//!   camera frame by the kinematic mount. It rides on the head with the camera: the contract's
//!   "fixed to the camera".
//! - **base**: the legs — `robot.move` to `robotd`, odometry from `robot.state`. `robotd`'s
//!   deadman zeroes a twist nobody renews.
//! - **head**: held at the navigation pose (`robot.head` at [`HEAD_HZ`], which also keeps
//!   `robotd`'s idle look-around off), turned by the survey's sweep,
//!   lowered by `glance_pitch` for the runtime's look at the ground just ahead.
//!
//! Timing: `robot.state` is stamped ~21 ms earlier than the head IMU for the same motion
//! (`state_lead_s`), and the looks are on the IMU's timing (`docs/design/navd-design.md`, Timing).
//! Everything is `CLOCK_MONOTONIC`, the runtime's clock too, so a stamp is a time here as it is.
//!
//! A frame of mind the Python adapter (Navette's `navette.robots.microduck`, run from a laptop)
//! had first: this is its port, on the duck.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use base64::Engine as _;
use duck_ipc_proto as proto;
use navette_runtime::interfaces::{
    Base, BaseError, BaseState, BaseStatus, Camera, CameraError, Frame, Head, Image, Imu,
    ImuSample, Mat4, Odometry, Robot, RobotHooks,
};

use crate::geometry::Lens;
use crate::mask;
use crate::up::{ChipUp, up_in_camera};

/// The name `navd` gives `robotd`: `movement.source` says it while it drives.
pub const CLIENT: &str = "navd";
/// `robot.state` kept to pair looks and IMU samples with.
const HISTORY_S: f64 = 2.0;
/// `robot.state` older than this: `robotd` is not answering.
const STATE_STALE_S: f64 = 1.0;
/// The measured speed: odometry over this span.
const ODOM_SPAN_S: f64 = 0.2;
/// Policies whose legs take a twist; anything else is somebody's choice.
const WALKING: [&str; 2] = ["walk", "stand"];
/// Slowest turn on the spot sent to the legs, rad/s: from a settled stand the gait may ignore a slower one
/// (docs/design/navd-design.md §4).
const TURN_IN_PLACE_MIN_W: f64 = 1.5;
/// A turn on the spot that gained less than [`TURN_FROZEN_RAD`] in this long (s) is frozen: the gait sometimes
/// ignores even that rate. On Ducky every turn that worked gained 8 degrees or more in any 0.8 s (about 50 turns).
const TURN_WATCH_S: f64 = 0.8;
const TURN_FROZEN_RAD: f64 = 0.07;
/// A frozen turn is unstuck by turning the other way this long (s), which gets the feet stepping.
const TURN_KICK_S: f64 = 0.4;
/// `robot.head` resent this often (`robotd`'s idle look-around starts after 2 s without one).
pub const HEAD_HZ: f64 = 20.0;
/// A move back from a 90° sweep under `robotd`'s head smoothing (`[control] head_alpha` 0.2).
const HEAD_MOVE_S: f64 = 0.8;
/// Measured head yaw and pitch this close to the navigation pose: back.
const HEAD_BACK_RAD: f64 = 0.05;
/// How long opening the duck waits for the head to settle at the navigation pose before it warns and
/// goes on: `robotd`'s idle look-around fades out over 1.5 s (`[idle] fade_s`), then a move back
/// ([`HEAD_MOVE_S`]), then still for [`HEAD_MOVE_S`].
const HEAD_SETTLE_WAIT: Duration = Duration::from_secs(4);
/// The head's roll joint goes 25 degrees each way (`kinematics/assets/alpha/robot_walk.xml`), rad.
const HEAD_ROLL_MAX: f64 = 0.436;
/// Looks waiting for the runtime; older ones are dropped (counted).
const LOOK_QUEUE: usize = 4;
const RECONNECT: Duration = Duration::from_secs(2);
/// A blocking read wakes this often to notice it should stop.
const WAKE: Duration = Duration::from_millis(300);
/// Looks newer than the IMU are logged at most this often.
const LOOKS_BEFORE_IMU_LOG: Duration = Duration::from_secs(60);

/// What `[nav]` and the Navette config's `[adapter]` give the adapter.
#[derive(Clone, Debug)]
pub struct DuckCfg {
    pub robot_socket: PathBuf,
    pub media_socket: PathBuf,
    /// Floor looks per second asked of `mediad`; None: its `[floor_seg] hz`.
    pub floor_hz: Option<f64>,
    /// Each look's picture in grey too, this wide (`FloorSubscribeParams::gray_width`), for Navette's
    /// SLAM; None: masks only. Set by `crate::slam::prepare` when `[slam] enabled`.
    pub gray_width: Option<u32>,
    pub state_lead_s: f64,
    pub camera_pitch_deg: f64,
    pub camera_roll_deg: f64,
    /// `[neck_pitch, head_pitch, head_yaw, head_roll]`, rad; None leaves the head alone.
    pub head_nav: Option<[f64; 4]>,
    /// Added to the navigation pose's `head_pitch` to look down, rad; 0: the head never looks down.
    pub glance_pitch: f64,
    /// Nothing is sent to the legs (`nav.mode watch`). Switchable while running.
    pub dry: Arc<AtomicBool>,
}

// ---------------------------------------------------------------------------------------------
// Rotations

pub(crate) type M3 = [[f64; 3]; 3];

pub(crate) fn qmat(q: [f64; 4]) -> M3 {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    let (w, x, y, z) = (q[0] / n, q[1] / n, q[2] / n, q[3] / n);
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn mul(a: &M3, b: &M3) -> M3 {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn transpose(a: &M3) -> M3 {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = a[j][i];
        }
    }
    m
}

pub(crate) fn apply(a: &M3, v: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2])
}

/// The camera's rotation in its kinematic frame: `pitch_deg > 0`, it looks that much further down
/// than the kinematics say (the module tilted in the head, or its calibration's `cy`). About the
/// camera's x axis (right).
fn pitch_tilt(pitch_deg: f64) -> M3 {
    let a = (-pitch_deg).to_radians();
    let (c, s) = (a.cos(), a.sin());
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

/// How the camera sits against the kinematics' camera: `pitch_deg` further down, then turned by
/// `roll_deg` about its own optical axis (positive: clockwise, seen from behind it).
pub fn camera_tilt(pitch_deg: f64, roll_deg: f64) -> M3 {
    let (s, c) = roll_deg.to_radians().sin_cos();
    mul(
        &pitch_tilt(pitch_deg),
        &[[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
    )
}

// ---------------------------------------------------------------------------------------------
// robot.state

/// The part of one `robot.state` the adapter uses.
#[derive(Clone, Debug)]
pub struct State {
    pub t_ns: u64,
    /// Camera (OpenCV axes) in the trunk: position, rotation (tilt applied).
    pub cam_pos: [f64; 3],
    pub cam_rot: M3,
    /// Head IMU sensor axes in the trunk.
    pub imu_rot: Option<M3>,
    /// Odometry `[x, y, yaw]`.
    pub pose: [f64; 3],
    pub head_yaw: Option<f64>,
    pub head_pitch: Option<f64>,
    pub policy: String,
    pub autonomous: bool,
    pub fallen: bool,
    /// Who holds the legs, unless it is `navd` or a twist the deadman already zeroed.
    pub other_driver: Option<String>,
}

impl State {
    fn of(s: &proto::RobotState, tilt: &M3) -> Option<Self> {
        let frames = s.frames.as_ref()?;
        if s.t_ns == 0 {
            return None;
        }
        let joint = |name: &str| {
            proto::JOINT_NAMES
                .iter()
                .position(|n| *n == name)
                .and_then(|i| s.joints.get(i).copied())
        };
        let m = &s.movement;
        let other_driver = m
            .source
            .as_deref()
            .filter(|src| *src != CLIENT && !m.limited_by.iter().any(|l| l == "deadman"));
        Some(Self {
            t_ns: s.t_ns,
            cam_pos: frames.camera.pos,
            cam_rot: mul(&qmat(frames.camera.quat), tilt),
            imu_rot: frames.head_imu.as_ref().map(|p| qmat(p.quat)),
            pose: [s.odom.position[0], s.odom.position[1], s.odom.yaw],
            head_yaw: joint("head_yaw"),
            head_pitch: joint("head_pitch"),
            policy: s.policy.clone(),
            autonomous: s.autonomous,
            fallen: s.safety.fallen,
            other_driver: other_driver.map(str::to_owned),
        })
    }

    /// 4×4 camera in the trunk (the runtime's base frame).
    pub fn t_base_cam(&self) -> Mat4 {
        let r = &self.cam_rot;
        let p = self.cam_pos;
        [
            [r[0][0], r[0][1], r[0][2], p[0]],
            [r[1][0], r[1][1], r[1][2], p[1]],
            [r[2][0], r[2][1], r[2][2], p[2]],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }

    /// The head IMU's sensor axes into the camera frame.
    pub fn imu_to_camera(&self) -> Option<M3> {
        self.imu_rot.map(|r| mul(&transpose(&self.cam_rot), &r))
    }
}

/// `robot.state` as it arrives: the last [`HISTORY_S`].
pub struct States {
    hist: Mutex<VecDeque<State>>,
    arrived: Mutex<Option<Instant>>,
    lead_ns: u64,
    tilt: M3,
    /// Why there is no state, when there is none.
    pub down: Mutex<Option<String>>,
}

impl States {
    pub fn new(lead_s: f64, camera_pitch_deg: f64, camera_roll_deg: f64) -> Self {
        Self {
            hist: Mutex::new(VecDeque::new()),
            arrived: Mutex::new(None),
            lead_ns: (lead_s.max(0.0) * 1e9).round() as u64,
            tilt: camera_tilt(camera_pitch_deg, camera_roll_deg),
            down: Mutex::new(Some("waiting for robot.state".into())),
        }
    }

    pub fn push(&self, s: &proto::RobotState) {
        let Some(st) = State::of(s, &self.tilt) else {
            return;
        };
        let mut h = lock(&self.hist);
        while h
            .front()
            .is_some_and(|f| st.t_ns.saturating_sub(f.t_ns) as f64 * 1e-9 > HISTORY_S)
        {
            h.pop_front();
        }
        h.push_back(st);
        *lock(&self.arrived) = Some(Instant::now());
        *lock(&self.down) = None;
    }

    pub fn latest(&self) -> Option<State> {
        lock(&self.hist).back().cloned()
    }

    fn nearest(&self, t_ns: u64) -> Option<State> {
        lock(&self.hist)
            .iter()
            .min_by_key(|s| s.t_ns.abs_diff(t_ns))
            .cloned()
    }

    /// The robot at a look's or an IMU sample's instant: `robot.state` is stamped `lead` earlier.
    pub fn for_capture(&self, t_ns: u64) -> Option<State> {
        self.nearest(t_ns.saturating_sub(self.lead_ns))
    }

    /// The head pitch, once the head has been still at the navigation pose for the last
    /// [`HEAD_MOVE_S`]: every measured yaw within [`HEAD_BACK_RAD`] of `nav_yaw`, every pitch within
    /// it of the newest. None while it moves, and with less history than that.
    fn settled_pitch(&self, nav_yaw: f64) -> Option<f64> {
        let h = lock(&self.hist);
        let new = h.back()?;
        let pitch = new.head_pitch;
        for s in h.iter().rev() {
            if !head_back(s.head_yaw, s.head_pitch, nav_yaw, pitch) {
                return None;
            }
            if new.t_ns.saturating_sub(s.t_ns) as f64 * 1e-9 >= HEAD_MOVE_S {
                return pitch;
            }
        }
        None
    }

    pub fn stale(&self) -> bool {
        lock(&self.arrived).is_none_or(|t| t.elapsed().as_secs_f64() > STATE_STALE_S)
    }

    /// Odometry as the contract wants it, with the speed measured over [`ODOM_SPAN_S`].
    pub fn odometry(&self) -> Option<Odometry> {
        let h = lock(&self.hist);
        let new = h.back()?;
        let old = h.iter().min_by(|a, b| {
            let da = (new.t_ns.saturating_sub(a.t_ns) as f64 * 1e-9 - ODOM_SPAN_S).abs();
            let db = (new.t_ns.saturating_sub(b.t_ns) as f64 * 1e-9 - ODOM_SPAN_S).abs();
            da.total_cmp(&db)
        })?;
        let dt = new.t_ns.saturating_sub(old.t_ns) as f64 * 1e-9;
        let [x, y, th] = new.pose;
        let (mut v, mut w) = (0.0, 0.0);
        if dt > 0.0 {
            let (dx, dy, th0) = (x - old.pose[0], y - old.pose[1], old.pose[2]);
            v = (th0.cos() * dx + th0.sin() * dy) / dt;
            w = remainder(th - th0) / dt;
        }
        let t = (new.t_ns + self.lead_ns) as f64 * 1e-9;
        Some(Odometry::new(
            t.min(navette_runtime::clock::monotonic()),
            x,
            y,
            th,
            v,
            w,
        ))
    }
}

fn remainder(a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    a - tau * (a / tau).round()
}

pub fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

// ---------------------------------------------------------------------------------------------
// Feeds: a thread per subscription, reconnecting

/// A subscription thread: sends `request`, hands each notification named `method` to `on`, and
/// reconnects after [`RECONNECT`] until `stop`. Its last trouble is in `why`.
pub struct Feed {
    pub name: &'static str,
    pub why: Arc<Mutex<Option<String>>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Feed {
    pub fn spawn(
        name: &'static str,
        socket: PathBuf,
        request: proto::Request,
        method: &'static str,
        mut on: impl FnMut(serde_json::Value) + Send + 'static,
    ) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let why = Arc::new(Mutex::new(Some("connecting".to_owned())));
        let thread = {
            let (stop, why) = (stop.clone(), why.clone());
            std::thread::Builder::new()
                .name(format!("feed-{name}"))
                .spawn(move || {
                    let mut said = None::<String>;
                    while !stop.load(Ordering::Relaxed) {
                        let e = subscription(&socket, &request, method, &stop, &why, &mut on);
                        if stop.load(Ordering::Relaxed) {
                            return;
                        }
                        if said.as_deref() != Some(&e) {
                            tracing::warn!(feed = name, why = %e, socket = %socket.display(), "retrying");
                            said = Some(e.clone());
                        }
                        *lock(&why) = Some(e);
                        let until = Instant::now() + RECONNECT;
                        while Instant::now() < until && !stop.load(Ordering::Relaxed) {
                            std::thread::sleep(Duration::from_millis(50));
                        }
                    }
                })
                .expect("spawn a feed")
        };
        Self {
            name,
            why,
            stop,
            thread: Some(thread),
        }
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Feed {
    fn drop(&mut self) {
        self.stop();
    }
}

fn subscription(
    socket: &Path,
    request: &proto::Request,
    method: &str,
    stop: &AtomicBool,
    why: &Mutex<Option<String>>,
    on: &mut impl FnMut(serde_json::Value),
) -> String {
    let stream = match UnixStream::connect(socket) {
        Ok(s) => s,
        Err(e) => return format!("cannot connect: {e}"),
    };
    if let Err(e) = stream.set_read_timeout(Some(WAKE)) {
        return format!("socket: {e}");
    }
    let mut writer = match stream.try_clone() {
        Ok(w) => w,
        Err(e) => return format!("socket: {e}"),
    };
    let Ok(mut line) = serde_json::to_vec(request) else {
        return "encode".to_owned();
    };
    line.push(b'\n');
    if let Err(e) = writer.write_all(&line) {
        return format!("subscribe: {e}");
    }
    let mut reader = BufReader::new(stream);
    let mut raw = String::new();
    loop {
        if stop.load(Ordering::Relaxed) {
            return "stopped".into();
        }
        raw.clear();
        match reader.read_line(&mut raw) {
            Ok(0) => return "the daemon closed the subscription".into(),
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
        if let Ok(r) = serde_json::from_str::<proto::Response>(&raw)
            && r.id.is_some()
        {
            if let Some(e) = r.error {
                return if e.code == proto::code::METHOD_NOT_FOUND {
                    format!("{} is not known here — update the robot", request.method)
                } else {
                    format!("refused: {}", e.message)
                };
            }
            continue;
        }
        let Ok(note) = serde_json::from_str::<proto::Request>(&raw) else {
            continue;
        };
        if note.method != method {
            continue;
        }
        if let Some(p) = note.params {
            *lock(why) = None;
            on(p);
        }
    }
}

fn request(method: &str, params: Option<serde_json::Value>) -> proto::Request {
    proto::Request {
        jsonrpc: proto::JSONRPC_VERSION.to_owned(),
        id: Some(proto::Id::Number(1)),
        method: method.to_owned(),
        params,
    }
}

// ---------------------------------------------------------------------------------------------
// Commands: one connection to robotd for robot.move and robot.head

/// A connection to `robotd` that says who this is (`hello`), for notifications only. Reconnects
/// on the next send after a failure.
pub struct Commands {
    socket: PathBuf,
    stream: Mutex<Option<UnixStream>>,
}

impl Commands {
    pub fn new(socket: PathBuf) -> Self {
        Self {
            socket,
            stream: Mutex::new(None),
        }
    }

    fn connect(&self) -> std::io::Result<UnixStream> {
        let mut stream = UnixStream::connect(&self.socket)?;
        stream.set_read_timeout(Some(Duration::from_secs(2)))?;
        let hello = proto::Call::Hello(proto::HelloParams {
            api_version: proto::API_VERSION,
            client: Some(CLIENT.to_owned()),
        });
        let mut line = serde_json::to_vec(&proto::Request::call(proto::Id::Number(1), &hello))?;
        line.push(b'\n');
        stream.write_all(&line)?;
        let mut answer = String::new();
        BufReader::new(stream.try_clone()?).read_line(&mut answer)?;
        let api = serde_json::from_str::<proto::Response>(&answer)
            .ok()
            .and_then(|r| r.result_as::<proto::HelloResult>().ok())
            .map_or(0, |h| h.api_version);
        if api != proto::API_VERSION {
            tracing::info!(
                robotd = api,
                navd = proto::API_VERSION,
                "API versions differ"
            );
        }
        stream.set_read_timeout(None)?;
        // Nothing is read from here on: drain what robotd says, so a refusal never fills the buffer.
        let mut drain = stream.try_clone()?;
        std::thread::spawn(move || {
            let mut sink = [0u8; 1024];
            while matches!(std::io::Read::read(&mut drain, &mut sink), Ok(n) if n > 0) {}
        });
        Ok(stream)
    }

    pub fn send(&self, call: &proto::Call) -> std::io::Result<()> {
        let mut line = serde_json::to_vec(&proto::Request::notify(call))?;
        line.push(b'\n');
        let mut slot = lock(&self.stream);
        if slot.is_none() {
            *slot = Some(self.connect()?);
        }
        let r = slot.as_mut().map_or(Ok(()), |s| s.write_all(&line));
        if r.is_err() {
            *slot = None;
        }
        r
    }
}

// ---------------------------------------------------------------------------------------------
// Camera

pub struct DuckCamera {
    states: Arc<States>,
    looks: Arc<(Mutex<VecDeque<proto::FloorSeen>>, Condvar)>,
    shape: (usize, usize),
    intrinsics: proto::FloorIntrinsics,
    rays: Vec<[f64; 3]>,
    rays_low: Vec<[f64; 3]>,
    index: i64,
    last_t_ns: u64,
    pending: Option<Vec<bool>>,
    /// The newest IMU sample's time, ns (0: none yet).
    imu_ns: Arc<AtomicU64>,
    /// Looks dated after the newest IMU sample.
    before_imu: Arc<AtomicU64>,
    /// When that was last logged.
    warned: Option<Instant>,
    /// A grey picture that would not decode was said (once).
    gray_warned: bool,
}

/// The first floor look's camera: its intrinsics in mask pixels, the mask's size, and the grey
/// picture's size if it carried one.
#[derive(Clone, Debug)]
pub struct FirstLook {
    pub intrinsics: proto::FloorIntrinsics,
    pub mask: (u32, u32),
    pub gray: Option<(u32, u32)>,
}

/// A look's grey picture as Navette takes a camera picture: BGR, the grey in all three channels
/// (the runtime turns it back to grey for the SLAM). None if it does not decode to its size.
pub fn gray_image(g: &proto::FloorGray) -> Option<Image> {
    let bytes = base64::engine::general_purpose::STANDARD
        .decode(&g.data)
        .ok()?;
    let (w, h) = (g.width as usize, g.height as usize);
    if w == 0 || h == 0 || bytes.len() != w * h {
        return None;
    }
    Some(Image {
        width: w,
        height: h,
        channels: 3,
        data: bytes.iter().flat_map(|&p| [p, p, p]).collect(),
    })
}

impl Camera for DuckCamera {
    fn rays(&self) -> &[[f64; 3]] {
        &self.rays
    }

    fn rays_low(&self) -> &[[f64; 3]] {
        &self.rays_low
    }

    fn mask_shape(&self) -> (usize, usize) {
        self.shape
    }

    fn read(&mut self) -> Result<Option<Frame>, CameraError> {
        let look = {
            let (q, cv) = &*self.looks;
            let mut q = lock(q);
            if q.is_empty() {
                q = cv
                    .wait_timeout(q, Duration::from_millis(50))
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .0;
            }
            q.pop_front()
        };
        let Some(look) = look else {
            return Ok(None);
        };
        if look.t_ns <= self.last_t_ns
            || (look.height as usize, look.width as usize) != self.shape
            || look
                .intrinsics
                .as_ref()
                .is_some_and(|k| *k != self.intrinsics)
        {
            // The rays were made for the first look's camera: a mediad that changed it means a
            // new run (nav.mode off, then on).
            if look.t_ns > self.last_t_ns {
                tracing::warn!(
                    "the floor's mask size or intrinsics changed: switch navigation off and on"
                );
            }
            return Ok(None);
        }
        let Some(s) = self.states.for_capture(look.t_ns) else {
            return Ok(None);
        };
        // Decoded here: a mask that does not add up is a look skipped, not a run ended.
        let floor = match mask::decode(look.width, look.height, &look.runs) {
            Ok(m) => m,
            Err(e) => {
                tracing::warn!(error = %e, "a floor look skipped");
                return Ok(None);
            }
        };
        self.last_t_ns = look.t_ns;
        // A look newer than the IMU has no "up" of its own yet: Navette's `LiveUp::up_at` holds
        // the newest one, neither interpolating nor extrapolating (counted, and said once a minute).
        if look.t_ns > self.imu_ns.load(Ordering::Relaxed) {
            let n = self.before_imu.fetch_add(1, Ordering::Relaxed) + 1;
            if self
                .warned
                .is_none_or(|t| t.elapsed() >= LOOKS_BEFORE_IMU_LOG)
            {
                tracing::warn!(looks = n, "floor looks dated after the newest IMU sample");
                self.warned = Some(Instant::now());
            }
        }
        let mut frame = Frame::new(look.t_ns as f64 * 1e-9, self.index, s.t_base_cam());
        frame.ms.push(("model".into(), look.took_ms));
        if let Some(g) = &look.gray {
            frame.image = gray_image(g);
            if frame.image.is_none() && !self.gray_warned {
                tracing::warn!(
                    width = g.width,
                    height = g.height,
                    "a floor look's grey picture does not decode: the SLAM gets none"
                );
                self.gray_warned = true;
            }
        }
        self.index += 1;
        self.pending = Some(floor);
        Ok(Some(frame))
    }

    fn segment(&mut self, _frame: &mut Frame) -> Result<Vec<bool>, CameraError> {
        self.pending
            .take()
            .ok_or_else(|| CameraError::Failed("segment without a read".into()))
    }
}

// ---------------------------------------------------------------------------------------------
// IMU

pub struct DuckImu {
    samples: Arc<Mutex<Vec<ImuSample>>>,
}

impl Imu for DuckImu {
    fn name(&self) -> String {
        "head_imu (LSM6DSV16X)".into()
    }

    fn read(&mut self) -> Vec<ImuSample> {
        std::mem::take(&mut *lock(&self.samples))
    }
}

fn on_imu(
    states: &States,
    samples: &Mutex<Vec<ImuSample>>,
    chip: &ChipUp,
    imu_ns: &AtomicU64,
    last_t: &mut f64,
    p: serde_json::Value,
) {
    let Ok(f) = serde_json::from_value::<proto::HeadImuFrame>(p) else {
        return;
    };
    let Some(r) = states.for_capture(f.t_ns).and_then(|s| s.imu_to_camera()) else {
        return;
    };
    let t = f.t_ns as f64 * 1e-9;
    let gyro = apply(&r, f.gyro.map(f64::from));
    let acc = apply(&r, f.accel.map(f64::from));
    if t <= *last_t || !gyro.iter().chain(&acc).all(|v| v.is_finite()) {
        return;
    }
    *last_t = t;
    // The chip's own "up", before the sample it belongs to: Navette's filter looks it up by `t`.
    if let Some(up) = up_in_camera(f.quat.map(f64::from), &r) {
        chip.push(t, up);
    }
    imu_ns.store(f.t_ns, Ordering::Relaxed);
    let mut s = lock(samples);
    s.push(ImuSample::new(t, gyro, acc));
    // Nobody reading (the runtime not up yet): keep the last few seconds only.
    if s.len() > 2000 {
        s.drain(..1000);
    }
}

// ---------------------------------------------------------------------------------------------
// Base

/// The legs. A session is Navette driving them: it opens only on a walking robot nobody else
/// drives (the duck on its own, the pad — which holds the legs while connected, even at rest),
/// and ends in a FAULT as soon as one of them takes over.
pub struct DuckBase {
    states: Arc<States>,
    commands: Arc<Commands>,
    dry: Arc<AtomicBool>,
    inner: Mutex<BaseInner>,
}

#[derive(Default)]
struct BaseInner {
    session: bool,
    sent_nonzero: bool,
    turn: TurnWatch,
}

/// Watches a turn on the spot and answers the rate to send: the asked one, or for [`TURN_KICK_S`] its
/// opposite when the legs did not follow.
#[derive(Default)]
struct TurnWatch {
    /// The sense asked, and since when (s) and from which yaw its progress is measured.
    watched: Option<(f64, f64, f64)>,
    kick_until: Option<f64>,
}

impl TurnWatch {
    /// `w` is the rate asked at `t`, where the odometry's yaw is `yaw`.
    fn rate(&mut self, w: f64, t: f64, yaw: f64) -> f64 {
        let sense = w.signum();
        match self.watched {
            Some((s, t0, yaw0)) if s == sense => {
                if let Some(end) = self.kick_until {
                    if t < end {
                        return -w;
                    }
                    self.kick_until = None;
                    self.watched = Some((sense, t, yaw));
                } else if t - t0 >= TURN_WATCH_S {
                    self.watched = Some((sense, t, yaw));
                    if sense * remainder(yaw - yaw0) < TURN_FROZEN_RAD {
                        tracing::info!(w, "the turn is frozen: the other way for a moment");
                        self.kick_until = Some(t + TURN_KICK_S);
                        return -w;
                    }
                }
            }
            _ => {
                *self = Self {
                    watched: Some((sense, t, yaw)),
                    kick_until: None,
                };
            }
        }
        w
    }
}

impl DuckBase {
    fn why_not(&self) -> Option<String> {
        let p = self.states.latest();
        let Some(p) = p.filter(|_| !self.states.stale()) else {
            return Some("no robot.state from robotd".into());
        };
        if p.fallen {
            return Some("the robot is down".into());
        }
        if !WALKING.contains(&p.policy.as_str()) {
            return Some(format!(
                "the robot is not walking (policy {}): stand it up first",
                p.policy
            ));
        }
        if p.autonomous {
            return Some("the duck on its own drives the legs (robotctl autonomous off)".into());
        }
        match p.other_driver.as_deref() {
            Some("padd") => Some(
                "the pad drives the legs (a connected pad holds them even at rest: switch it off)"
                    .into(),
            ),
            Some(src) => Some(format!("{src} drives the legs")),
            None => None,
        }
    }

    fn send(&self, inner: &mut BaseInner, v: f64, w: f64) -> Result<(), BaseError> {
        if self.dry.load(Ordering::Relaxed) {
            return Ok(());
        }
        let w = if v == 0.0 && w != 0.0 {
            let w = w.signum() * w.abs().max(TURN_IN_PLACE_MIN_W);
            match self.states.latest() {
                Some(p) => inner
                    .turn
                    .rate(w, navette_runtime::clock::monotonic(), p.pose[2]),
                None => w,
            }
        } else {
            inner.turn = TurnWatch::default();
            w
        };
        self.commands
            .send(&proto::Call::RobotMove(proto::MoveParams {
                vx: v,
                vy: 0.0,
                vyaw: w,
            }))
            .map_err(|e| BaseError::failed(format!("robotd: {e}")))?;
        inner.sent_nonzero = v != 0.0 || w != 0.0;
        Ok(())
    }
}

impl Base for DuckBase {
    fn balancing(&self) -> bool {
        false
    }

    fn odometry(&self) -> Option<Odometry> {
        self.states.odometry()
    }

    fn start(&self) -> Result<(), BaseError> {
        if let Some(why) = self.why_not() {
            return Err(BaseError::refused(why));
        }
        lock(&self.inner).session = true;
        Ok(())
    }

    fn command(&self, v: f64, w: f64) -> Result<Option<i64>, BaseError> {
        let mut inner = lock(&self.inner);
        if inner.session {
            self.send(&mut inner, v, w)?;
        }
        Ok(None)
    }

    fn stop(&self) -> Result<(), BaseError> {
        let mut inner = lock(&self.inner);
        let was = std::mem::take(&mut inner.session);
        if was || inner.sent_nonzero {
            // Legs stop where they stand: one zero twist brakes. Not zeros at rate: they would
            // fight the pad that just took over.
            self.send(&mut inner, 0.0, 0.0)?;
        }
        Ok(())
    }

    fn park(&self) -> Result<bool, BaseError> {
        Ok(true)
    }

    fn status(&self) -> Result<BaseStatus, BaseError> {
        if !lock(&self.inner).session {
            return Ok(BaseStatus::new(BaseState::Stopped));
        }
        Ok(match self.why_not() {
            Some(why) => {
                let mut s = BaseStatus::new(BaseState::Fault);
                s.fault = why;
                s
            }
            None => BaseStatus::new(BaseState::Driving),
        })
    }
}

// ---------------------------------------------------------------------------------------------
// Head

/// The roll that keeps the camera level with the head turned to `yaw`. The yaw joint sits after the
/// two pitch joints, so on a lowered head it turns about a tilted axis, and turning alone rolls the
/// camera: about 30 degrees at the end of the survey's sweep with the head 0.48 rad down, where the
/// floor model then calls floor an obstacle.
fn level_roll(nav: [f64; 4], yaw: f64) -> f64 {
    let down = nav[1] - nav[0]; // how far the yaw axis leans forward; the two pitches oppose
    (yaw.sin() * down.tan()).atan()
}

/// Whether the measured head is back at the navigation pose: the yaw at the pose's, and the pitch
/// where it measured before the look-down, if there was one.
fn head_back(yaw: Option<f64>, pitch: Option<f64>, nav_yaw: f64, pitch_up: Option<f64>) -> bool {
    yaw.is_some_and(|y| (y - nav_yaw).abs() < HEAD_BACK_RAD)
        && pitch_up.is_none_or(|up| pitch.is_some_and(|p| (p - up).abs() < HEAD_BACK_RAD))
}

/// Where the head is asked to be, from the navigation pose (rad).
#[derive(Clone, Copy, Debug, Default)]
struct HeadOffset {
    yaw: f64,
    pitch: f64,
}

/// The head: the navigation pose plus the survey's yaw or the look-down's pitch, resent at
/// [`HEAD_HZ`] by a thread until the robot is closed.
pub struct DuckHead {
    states: Arc<States>,
    nav: [f64; 4],
    glance_pitch: f64,
    offset: Arc<Mutex<HeadOffset>>,
    /// The head pitch measured at the navigation pose before the last look-down: "back" is within
    /// `HEAD_BACK_RAD` of it. Measured, because the encoder's zero is not the command's; and the
    /// pose before, not the depth reached, because the head does not always get the whole
    /// `glance_pitch` down (Ducky, 2026-12-30: about 13° of 0.40 rad, so every glance and every
    /// survey after it waited out its retries). Only taken from a head that has been still at the
    /// pose ([`States::settled_pitch`]): Ducky's START look-down (2026-12-31) came while the head
    /// still rose to it, and the pitch taken mid-rise left every later return "not back". None
    /// until then: `is_back` reads the yaw alone.
    pitch_up: Option<f64>,
}

impl DuckHead {
    fn target(mut nav: [f64; 4], HeadOffset { yaw, pitch }: HeadOffset) -> proto::Call {
        nav[1] += pitch;
        proto::Call::RobotHead(proto::HeadParams {
            neck_pitch: nav[0],
            head_pitch: nav[1],
            head_yaw: nav[2] + yaw,
            head_roll: (nav[3] + level_roll(nav, nav[2] + yaw))
                .clamp(-HEAD_ROLL_MAX, HEAD_ROLL_MAX),
            alpha: None,
        })
    }
}

impl Head for DuckHead {
    fn move_s(&self) -> f64 {
        HEAD_MOVE_S
    }

    fn look_down(&mut self) {
        let mut offset = lock(&self.offset);
        if offset.pitch == 0.0 && offset.yaw == 0.0 {
            // asked at the navigation pose and settled there: where it measures is "back";
            // still on its way, the last reference stands
            if let Some(p) = self.states.settled_pitch(self.nav[2]) {
                self.pitch_up = Some(p);
            }
        }
        *offset = HeadOffset {
            yaw: 0.0,
            pitch: self.glance_pitch,
        };
    }

    fn look_back(&mut self) {
        *lock(&self.offset) = HeadOffset::default();
    }

    fn is_back(&mut self) -> bool {
        let Some(s) = self.states.latest() else {
            return false;
        };
        head_back(s.head_yaw, s.head_pitch, self.nav[2], self.pitch_up)
    }

    fn glances(&self) -> bool {
        self.glance_pitch > 0.0
    }

    /// Lowering the head costs the legs nothing, so also look down when there is no way forward.
    fn glances_without_path(&self) -> bool {
        true
    }

    fn look_yaw(&mut self, yaw: f64) -> bool {
        *lock(&self.offset) = HeadOffset { yaw, pitch: 0.0 };
        true
    }
}

// ---------------------------------------------------------------------------------------------
// The robot

/// The rest of the robot: the feeds and the head's thread, released on close.
pub struct Hooks {
    feeds: Vec<Feed>,
    head: Option<(Arc<AtomicBool>, std::thread::JoinHandle<()>)>,
    meta: serde_json::Value,
    dropped: Arc<std::sync::atomic::AtomicU64>,
    before_imu: Arc<AtomicU64>,
}

impl RobotHooks for Hooks {
    fn meta(&self) -> serde_json::Value {
        let mut m = self.meta.clone();
        if let Some(o) = m.as_object_mut() {
            o.insert(
                "frames_dropped".into(),
                self.dropped.load(Ordering::Relaxed).into(),
            );
            o.insert(
                "looks_before_imu".into(),
                self.before_imu.load(Ordering::Relaxed).into(),
            );
            let feeds: serde_json::Map<_, _> = self
                .feeds
                .iter()
                .map(|f| (f.name.to_owned(), lock(&f.why).clone().into()))
                .collect();
            o.insert("feeds".into(), feeds.into());
        }
        m
    }

    fn close(&mut self) {
        for f in &mut self.feeds {
            f.stop();
        }
        if let Some((stop, t)) = self.head.take() {
            stop.store(true, Ordering::Relaxed);
            let _ = t.join();
        }
    }
}

impl Drop for Hooks {
    fn drop(&mut self) {
        self.close();
    }
}

/// Why opening the robot failed: the feed that did not deliver, in words.
#[derive(Debug)]
pub struct OpenError(pub String);

impl std::fmt::Display for OpenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

/// Subscribe, wait for the first state, look and IMU sample, and hand the runtime its robot. The
/// legs only move after a START; the head is held at `head_nav` from here on, and waited for there.
/// Also returns the newest floor look's capture time (`CLOCK_MONOTONIC` ns), for `nav.status`, the
/// chip's "up", for the runtime's attitude filter, and the first look's camera, for the SLAM's
/// calibration (`crate::slam::write_calib`).
pub fn open(
    cfg: &DuckCfg,
    timeout: Duration,
) -> Result<
    (
        Robot,
        Arc<std::sync::atomic::AtomicU64>,
        Arc<ChipUp>,
        FirstLook,
    ),
    OpenError,
> {
    let states = Arc::new(States::new(
        cfg.state_lead_s,
        cfg.camera_pitch_deg,
        cfg.camera_roll_deg,
    ));
    let mut feeds = Vec::new();
    {
        let states = states.clone();
        feeds.push(Feed::spawn(
            "robot.state",
            cfg.robot_socket.clone(),
            proto::Request::call(
                proto::Id::Number(1),
                &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: None }),
            ),
            proto::method::ROBOT_STATE,
            move |p| {
                if let Ok(s) = serde_json::from_value::<proto::RobotState>(p) {
                    states.push(&s);
                }
            },
        ));
    }
    let looks = Arc::new((
        Mutex::new(VecDeque::<proto::FloorSeen>::new()),
        Condvar::new(),
    ));
    let first = Arc::new(Mutex::new(None::<proto::FloorSeen>));
    let dropped = Arc::new(std::sync::atomic::AtomicU64::new(0));
    let last_look = Arc::new(std::sync::atomic::AtomicU64::new(0));
    {
        let (looks, first, dropped, last_look) = (
            looks.clone(),
            first.clone(),
            dropped.clone(),
            last_look.clone(),
        );
        let want_gray = cfg.gray_width.is_some();
        feeds.push(Feed::spawn(
            "floor",
            cfg.media_socket.clone(),
            request(
                proto::method::MEDIA_FLOOR_SUBSCRIBE,
                serde_json::to_value(proto::FloorSubscribeParams {
                    hz: cfg.floor_hz,
                    gray_width: cfg.gray_width,
                })
                .ok(),
            ),
            proto::method::MEDIA_FLOOR_SEEN,
            move |p| {
                let Ok(seen) = serde_json::from_value::<proto::FloorSeen>(p) else {
                    return;
                };
                last_look.store(seen.t_ns, Ordering::Relaxed);
                {
                    let mut f = lock(&first);
                    if f.is_none() {
                        if can_be_first(&seen, want_gray) {
                            *f = Some(seen.clone());
                        }
                        return;
                    }
                }
                let (q, cv) = &*looks;
                let mut q = lock(q);
                if q.len() == LOOK_QUEUE {
                    q.pop_front();
                    dropped.fetch_add(1, Ordering::Relaxed);
                }
                q.push_back(seen);
                cv.notify_one();
            },
        ));
    }
    let samples = Arc::new(Mutex::new(Vec::new()));
    let chip = Arc::new(ChipUp::default());
    let imu_ns = Arc::new(AtomicU64::new(0));
    {
        let (states, samples, chip, imu_ns) = (
            states.clone(),
            samples.clone(),
            chip.clone(),
            imu_ns.clone(),
        );
        let mut last_t = f64::NEG_INFINITY;
        feeds.push(Feed::spawn(
            "head_imu",
            cfg.robot_socket.clone(),
            proto::Request::call(proto::Id::Number(1), &proto::Call::HeadImuStream),
            proto::method::HEAD_IMU_FRAME,
            move |p| on_imu(&states, &samples, &chip, &imu_ns, &mut last_t, p),
        ));
    }
    let wait = |what: &str, ok: &dyn Fn() -> bool| -> Result<(), OpenError> {
        let end = Instant::now() + timeout;
        while !ok() {
            if Instant::now() > end {
                let whys: Vec<String> = feeds
                    .iter()
                    .filter_map(|f| lock(&f.why).clone().map(|w| format!("{}: {w}", f.name)))
                    .collect();
                return Err(OpenError(format!(
                    "no {what} in {} s ({})",
                    timeout.as_secs(),
                    whys.join("; ")
                )));
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        Ok(())
    };
    wait("robot.state", &|| states.latest().is_some())?;
    wait(
        "floor look with the camera's intrinsics (is mediad's floor model there?)",
        &|| lock(&first).is_some(),
    )?;
    wait("head IMU sample", &|| !lock(&samples).is_empty())?;
    let first = lock(&first).take().expect("waited for");
    let k = first.intrinsics.clone().expect("a look with intrinsics");
    let lens =
        Lens::of(&k).ok_or_else(|| OpenError(format!("unusable camera intrinsics {k:?}")))?;
    let (w, h) = (first.width as usize, first.height as usize);
    let first_look = FirstLook {
        intrinsics: k.clone(),
        mask: (first.width, first.height),
        gray: first.gray.as_ref().map(|g| (g.width, g.height)),
    };
    let before_imu = Arc::new(AtomicU64::new(0));
    let camera = DuckCamera {
        states: states.clone(),
        looks,
        shape: (h, w),
        intrinsics: k.clone(),
        rays: lens.mask_rays(w, h, 0.0),
        rays_low: lens.mask_rays(w, h, 0.5),
        index: 0,
        last_t_ns: first.t_ns,
        pending: None,
        imu_ns,
        before_imu: before_imu.clone(),
        warned: None,
        gray_warned: false,
    };
    let commands = Arc::new(Commands::new(cfg.robot_socket.clone()));
    let base = DuckBase {
        states: states.clone(),
        commands: commands.clone(),
        dry: cfg.dry.clone(),
        inner: Mutex::new(BaseInner::default()),
    };
    let mut head_thread = None;
    let head = cfg.head_nav.map(|nav| {
        let offset = Arc::new(Mutex::new(HeadOffset::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let t = {
            let (offset, stop, commands) = (offset.clone(), stop.clone(), commands.clone());
            std::thread::Builder::new()
                .name("head".into())
                .spawn(move || {
                    let mut said = None::<String>;
                    while !stop.load(Ordering::Relaxed) {
                        match commands.send(&DuckHead::target(nav, *lock(&offset))) {
                            Ok(()) => said = None,
                            Err(e) => {
                                if said.as_deref() != Some(&e.to_string()) {
                                    tracing::warn!(error = %e, "robot.head");
                                    said = Some(e.to_string());
                                }
                            }
                        }
                        std::thread::sleep(Duration::from_secs_f64(1.0 / HEAD_HZ));
                    }
                    // Back to the navigation pose; robotd keeps that last target.
                    let _ = commands.send(&DuckHead::target(nav, HeadOffset::default()));
                })
                .expect("spawn the head thread")
        };
        head_thread = Some((stop, t));
        Box::new(DuckHead {
            states: states.clone(),
            nav,
            glance_pitch: cfg.glance_pitch,
            offset,
            pitch_up: None,
        }) as Box<dyn Head>
    });
    // Until now the head was `robotd`'s: its idle look-around has it 2 s after the duck stands, and
    // `explore` from `off` STARTs right after this returns. On Ducky (2026-12-31) the first look
    // then saw the camera 17° off the base's axis and the START look-down came while the head
    // still rose. So the runtime gets the robot once the head is still at the navigation pose; a
    // head that never gets there is a warning, not a refusal.
    if let Some(nav) = cfg.head_nav {
        let end = Instant::now() + HEAD_SETTLE_WAIT;
        while states.settled_pitch(nav[2]).is_none() {
            if Instant::now() > end {
                tracing::warn!(
                    wait_s = HEAD_SETTLE_WAIT.as_secs(),
                    "the head is not still at the navigation pose: navigating anyway"
                );
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    }
    let p = states.latest().expect("waited for");
    let meta = serde_json::json!({
        "adapter": "navd (microduck)",
        "intrinsics": serde_json::to_value(&k).unwrap_or_default(),
        "mask_shape": [h, w],
        "policy": p.policy,
        "state_lead_s": cfg.state_lead_s,
        "camera_pitch_deg": cfg.camera_pitch_deg,
        "camera_roll_deg": cfg.camera_roll_deg,
        "head_nav": cfg.head_nav,
        "glance_pitch": cfg.glance_pitch,
        "T_base_cam": p.t_base_cam(),
        "R_cam_imu": p.imu_to_camera(),
    });
    tracing::info!(mask = %format!("{w}x{h}"), policy = %p.policy, "robot.state, floor and head IMU flowing");
    let robot = Robot {
        camera: Box::new(camera),
        imu: Box::new(DuckImu { samples }),
        base: Some(Arc::new(base)),
        head,
        hooks: Box::new(Hooks {
            feeds,
            head: head_thread,
            meta,
            dropped,
            before_imu,
        }),
    };
    Ok((robot, last_look, chip, first_look))
}

/// Whether a look can be the run's first one, the one the camera calibration is written from.
///
/// It needs the lens; and, when the grey picture was asked for, the picture too. mediad reads the
/// grey width before each frame, so a look already under way when navd subscribes goes out
/// without it (Ducky, 2026-12-30): taking that one as the first switched SLAM off for the run.
fn can_be_first(seen: &proto::FloorSeen, want_gray: bool) -> bool {
    seen.intrinsics.is_some() && (!want_gray || seen.gray.is_some())
}

#[cfg(test)]
pub(crate) mod tests {
    //! The adapter against a fake `robotd` and `mediad` on Unix sockets: what the duck's daemons
    //! say, in their wire format, at their rates.
    use super::*;
    use std::os::unix::net::UnixListener;

    /// What the fake robotd was told: (method, params).
    pub(crate) type Told = Arc<Mutex<Vec<(String, serde_json::Value)>>>;

    const CAM_Q: [f64; 4] = [0.5, -0.5, 0.5, -0.5]; // OpenCV camera looking along the trunk's +x
    const CAM_POS: [f64; 3] = [0.065, 0.0, 0.12];
    /// How far the fake chip's quaternion tilts the head from what its accelerometer says.
    pub(crate) const FAKE_CHIP_TILT_DEG: f64 = 10.0;

    fn now_ns() -> u64 {
        (navette_runtime::clock::monotonic() * 1e9) as u64
    }

    fn state(t_ns: u64, policy: &str, yaw: f64) -> proto::RobotState {
        proto::RobotState {
            t: 1.0,
            movement: proto::MoveState {
                requested: [0.0; 3],
                applied: [0.0; 3],
                limited_by: vec![],
                source: None,
            },
            head: [0.0; 4],
            policy: policy.to_owned(),
            safety: proto::SafetyState {
                fallen: false,
                limp: false,
                gravity: [0.0, 0.0, -1.0],
                gain: Some(32),
                picked_up: false,
            },
            control_loop: proto::LoopState {
                hz: 50.0,
                missed: 0,
            },
            joints: vec![0.0; proto::JOINT_NAMES.len()],
            targets: vec![0.0; proto::JOINT_NAMES.len()],
            velocities: Vec::new(),
            currents_ma: Vec::new(),
            impact_guard: Vec::new(),
            odom: proto::OdomState {
                yaw,
                ..Default::default()
            },
            theremin: None,
            laser: None,
            soccer: None,
            follow: None,
            autonomous: false,
            chorale: None,
            t_ns,
            imu: None,
            frames: Some(proto::FramesState {
                camera: proto::PoseState {
                    pos: CAM_POS,
                    quat: CAM_Q,
                },
                head_imu: Some(proto::PoseState {
                    pos: [0.05, 0.0, 0.1],
                    quat: [1.0, 0.0, 0.0, 0.0],
                }),
                ..Default::default()
            }),
            skeleton: Vec::new(),
            hearing: None,
        }
    }

    fn line(w: &mut UnixStream, msg: &impl serde::Serialize) -> std::io::Result<()> {
        let mut l = serde_json::to_vec(msg).unwrap();
        l.push(b'\n');
        w.write_all(&l)
    }

    fn note(method: &str, params: impl serde::Serialize) -> proto::Request {
        proto::Request {
            jsonrpc: proto::JSONRPC_VERSION.to_owned(),
            id: None,
            method: method.to_owned(),
            params: serde_json::to_value(params).ok(),
        }
    }

    /// A daemon: each connection's first request picks what it streams or records.
    fn serve(path: PathBuf, policy: Arc<Mutex<String>>, told: Told, yaw_step: f64) {
        let listener = UnixListener::bind(&path).unwrap();
        std::thread::spawn(move || {
            for conn in listener.incoming() {
                let Ok(mut w) = conn else { return };
                let (policy, told) = (policy.clone(), told.clone());
                std::thread::spawn(move || {
                    let mut r = BufReader::new(w.try_clone().unwrap());
                    let mut first = String::new();
                    if r.read_line(&mut first).unwrap_or(0) == 0 {
                        return;
                    }
                    let req: proto::Request = serde_json::from_str(&first).unwrap();
                    let mut yaw = 0.0;
                    let ok = |w: &mut UnixStream| {
                        line(
                            w,
                            &proto::Response::ok(req.id.clone(), &serde_json::json!({})),
                        )
                    };
                    match req.method.as_str() {
                        "robot.subscribe" => loop {
                            yaw += yaw_step;
                            let mut s = state(now_ns(), &lock(&policy), yaw);
                            // the head pitch follows its command, from an encoder zero of its own
                            let head = lock(&told)
                                .iter()
                                .rfind(|(m, _)| m == "robot.head")
                                .cloned();
                            let i = proto::JOINT_NAMES.iter().position(|n| *n == "head_pitch");
                            s.joints[i.unwrap()] =
                                0.3 + head.map_or(0.0, |(_, p)| p["head_pitch"].as_f64().unwrap());
                            if line(&mut w, &proto::Request::notify_state(&s)).is_err() {
                                return;
                            }
                            std::thread::sleep(Duration::from_millis(20));
                        },
                        "head_imu.stream" => loop {
                            let f = proto::HeadImuFrame {
                                t_ns: now_ns(),
                                gyro: [0.1, 0.0, 0.0],
                                accel: [0.0, 0.0, 9.81],
                                // The accelerometer says level; the chip's fusion says the head is
                                // tilted [`FAKE_CHIP_TILT_DEG`] about its x axis. They disagree so
                                // that a run shows which one Navette was given.
                                quat: [
                                    (FAKE_CHIP_TILT_DEG.to_radians() / 2.0).cos() as f32,
                                    (FAKE_CHIP_TILT_DEG.to_radians() / 2.0).sin() as f32,
                                    0.0,
                                    0.0,
                                ],
                                ..Default::default()
                            };
                            if line(&mut w, &note(proto::method::HEAD_IMU_FRAME, f)).is_err() {
                                return;
                            }
                            std::thread::sleep(Duration::from_millis(16));
                        },
                        "media.floorSubscribe" => {
                            let _ = ok(&mut w);
                            loop {
                                let seen = proto::FloorSeen {
                                    t_ns: now_ns(),
                                    width: 8,
                                    height: 6,
                                    runs: vec![24, 24],
                                    intrinsics: Some(proto::FloorIntrinsics {
                                        fx: 5.0,
                                        fy: 5.0,
                                        cx: 3.5,
                                        cy: 2.5,
                                        ..Default::default()
                                    }),
                                    ..Default::default()
                                };
                                if line(&mut w, &note(proto::method::MEDIA_FLOOR_SEEN, seen))
                                    .is_err()
                                {
                                    return;
                                }
                                std::thread::sleep(Duration::from_millis(100));
                            }
                        }
                        "hello" => {
                            let hello = proto::HelloResult {
                                api_version: proto::API_VERSION,
                                daemon_version: None,
                                revision: None,
                            };
                            let _ = line(&mut w, &proto::Response::ok(req.id.clone(), &hello));
                            let mut raw = String::new();
                            while r.read_line(&mut raw).unwrap_or(0) > 0 {
                                let q: proto::Request = serde_json::from_str(&raw).unwrap();
                                lock(&told).push((q.method, q.params.unwrap_or_default()));
                                raw.clear();
                            }
                        }
                        _ => {}
                    }
                });
            }
        });
    }

    pub(crate) fn duck(dir: &Path, pitch: f64) -> (DuckCfg, Arc<Mutex<String>>, Told) {
        duck_turning(dir, pitch, 0.002)
    }

    /// [`duck`], its odometry turning `yaw_step` rad every 20 ms state: 0 is a duck standing still,
    /// which is when Navette maps.
    pub(crate) fn duck_turning(
        dir: &Path,
        pitch: f64,
        yaw_step: f64,
    ) -> (DuckCfg, Arc<Mutex<String>>, Told) {
        let _ = std::fs::remove_dir_all(dir);
        std::fs::create_dir_all(dir).unwrap();
        let (policy, told): (_, Told) = (Arc::new(Mutex::new("stand".to_owned())), Arc::default());
        serve(
            dir.join("robotd.sock"),
            policy.clone(),
            told.clone(),
            yaw_step,
        );
        serve(
            dir.join("media.sock"),
            policy.clone(),
            told.clone(),
            yaw_step,
        );
        let cfg = DuckCfg {
            robot_socket: dir.join("robotd.sock"),
            media_socket: dir.join("media.sock"),
            floor_hz: Some(10.0),
            gray_width: None,
            state_lead_s: 0.021,
            camera_pitch_deg: pitch,
            camera_roll_deg: 0.0,
            head_nav: Some([0.0, 0.1, 0.0, 0.0]),
            glance_pitch: 0.0,
            dry: Arc::new(AtomicBool::new(false)),
        };
        (cfg, policy, told)
    }

    pub(crate) fn told(t: &Told, method: &str) -> Vec<serde_json::Value> {
        lock(t)
            .iter()
            .filter(|(m, _)| m == method)
            .map(|(_, p)| p.clone())
            .collect()
    }

    /// The first look sets the calibration: one that arrives without the grey picture navd asked
    /// for (mediad's frame already under way at the subscription) must wait for the next.
    #[test]
    fn a_first_look_without_its_asked_for_grey_waits_for_the_next() {
        let lens = proto::FloorSeen {
            intrinsics: Some(proto::FloorIntrinsics::default()),
            ..Default::default()
        };
        let grey = proto::FloorSeen {
            gray: Some(proto::FloorGray {
                width: 2,
                height: 1,
                data: "AAA=".into(),
            }),
            ..lens.clone()
        };
        assert!(!can_be_first(&proto::FloorSeen::default(), false));
        assert!(can_be_first(&lens, false));
        assert!(!can_be_first(&lens, true));
        assert!(can_be_first(&grey, true));
    }

    /// Opened on the daemons' streams: looks paired with the state of their instant, the camera
    /// pose with this duck's pitch, the head IMU in the camera frame, the masks decoded.
    #[test]
    fn the_camera_and_the_imu_from_the_daemons() {
        let dir = std::env::temp_dir().join(format!("navd-duck-{}", std::process::id()));
        let (cfg, _, _) = duck(&dir, 1.0);
        let (mut robot, _, _, _) = open(&cfg, Duration::from_secs(3)).unwrap();
        assert_eq!(robot.camera.mask_shape(), (6, 8));
        assert_eq!(robot.camera.rays().len(), 48);
        let frame = loop {
            if let Some(f) = robot.camera.read().unwrap() {
                break f;
            }
        };
        assert!((navette_runtime::clock::monotonic() - frame.t).abs() < 0.5);
        let want = mul(&qmat(CAM_Q), &camera_tilt(1.0, 0.0));
        for (row, (w, p)) in frame.t_base_cam.iter().zip(want.iter().zip(CAM_POS)) {
            assert!(row[..3].iter().zip(w).all(|(a, b)| (a - b).abs() < 1e-12));
            assert_eq!(row[3], p);
        }
        // pitch_deg > 0 looks further down: the optical axis (camera z) gets a -z trunk component
        assert!(frame.t_base_cam[2][2] < -0.017 && frame.t_base_cam[2][2] > -0.018);
        let mut frame = frame;
        let mask = robot.camera.segment(&mut frame).unwrap();
        assert_eq!(mask.iter().filter(|m| **m).count(), 24);
        assert!(!mask[0] && mask[47]);
        std::thread::sleep(Duration::from_millis(200));
        let samples = robot.imu.read();
        assert!(samples.len() > 5, "{}", samples.len());
        // the sensor's x is the trunk's x, the camera's optical axis z (with a degree of pitch)
        let g = samples[0].gyro;
        assert!((g[2] - 0.1 * 1f64.to_radians().cos()).abs() < 1e-6, "{g:?}");
        assert!(robot.imu.read().len() < samples.len(), "each sample once");
        let odom = robot.base.as_ref().unwrap().odometry().unwrap();
        assert!(
            odom.w > 0.05 && odom.w < 0.15,
            "0.1 rad/s turning: {}",
            odom.w
        );
        robot.hooks.close();
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The turned head keeps the camera level, by the neck's own kinematics: the command is an
    /// offset from the home pose (0.3491 rad on both pitches), and unlevelled it rolls 24 degrees.
    #[test]
    fn a_turned_head_keeps_the_camera_level() {
        let roll_deg = |h: [f64; 4]| {
            let pose = kinematics::head::HeadFk::alpha().camera_in_trunk_cv2([
                0.3491 + h[0],
                0.3491 + h[1],
                h[2],
                h[3],
            ]);
            let r = qmat(pose.quat.wxyz());
            r[2][0].atan2(-r[2][1]).to_degrees() // the picture's right, against the trunk's level
        };
        let sent = |nav, yaw| {
            let proto::Call::RobotHead(h) = DuckHead::target(nav, HeadOffset { yaw, pitch: 0.0 })
            else {
                unreachable!()
            };
            [h.neck_pitch, h.head_pitch, h.head_yaw, h.head_roll]
        };
        let nav = [0.0, 0.48, 0.0, 0.0];
        for yaw in [-60f64, -30.0, 0.0, 30.0, 60.0].map(f64::to_radians) {
            let left = roll_deg(sent(nav, yaw));
            assert!(left.abs() < 2.0, "yaw {yaw:.2}: {left:.1} deg");
        }
        assert!(roll_deg([0.0, 0.48, 60f64.to_radians(), 0.0]).abs() > 20.0);
        // never past the joint's travel, and a level head is sent no roll at all
        assert_eq!(sent([0.0, 0.8, 0.0, 0.0], 1.5)[3], HEAD_ROLL_MAX);
        assert_eq!(sent([0.0; 4], 1.0)[3], 0.0);
    }

    /// A camera turned clockwise on its axis sees "up" leaning to its left; where it looks, and so
    /// the heading, stays.
    #[test]
    fn a_rolled_camera_leans_the_up_and_keeps_the_heading() {
        let at = |roll: f64| {
            let s = States::new(0.0, 0.0, roll);
            s.push(&state(1_000, "walk", 0.0));
            s.latest().unwrap()
        };
        let (level, rolled) = (at(0.0), at(1.6));
        let r = rolled.imu_to_camera().unwrap();
        let up = up_in_camera([1.0, 0.0, 0.0, 0.0], &r).unwrap();
        let (s, c) = 1.6f64.to_radians().sin_cos();
        for (got, want) in up.iter().zip([-s, -c, 0.0]) {
            assert!((got - want).abs() < 1e-9, "up {up:?}");
        }
        for (a, b) in level.cam_rot.iter().zip(&rolled.cam_rot) {
            assert!((a[2] - b[2]).abs() < 1e-12, "the optical axis moved");
        }
    }

    /// The chip's "up" is pushed for the sample it belongs to, at the sample's own time; a zero
    /// quaternion leaves that sample without one.
    #[test]
    fn the_imu_sample_comes_with_its_up() {
        let states = States::new(0.0, 0.0, 0.0);
        states.push(&state(1_000, "walk", 0.0));
        let (samples, chip, imu_ns) =
            (Mutex::new(Vec::new()), ChipUp::default(), AtomicU64::new(0));
        let mut last_t = f64::NEG_INFINITY;
        let frame = |t_ns: u64, quat: [f32; 4]| {
            serde_json::to_value(proto::HeadImuFrame {
                t_ns,
                accel: [0.0, 0.0, 9.81],
                quat,
                ..Default::default()
            })
            .unwrap()
        };
        on_imu(
            &states,
            &samples,
            &chip,
            &imu_ns,
            &mut last_t,
            frame(2_000_000_000, [1.0, 0.0, 0.0, 0.0]),
        );
        on_imu(
            &states,
            &samples,
            &chip,
            &imu_ns,
            &mut last_t,
            frame(2_016_000_000, [0.0; 4]),
        );
        let s = lock(&samples);
        assert_eq!(s.len(), 2);
        // A level duck (identity quaternion) is up along the camera's -y: the camera is `CAM_Q`,
        // OpenCV axes, y pointing down.
        let up = chip.at(s[0].t).expect("the first sample has its up");
        for (got, want) in up.iter().zip([0.0, -1.0, 0.0]) {
            assert!((got - want).abs() < 1e-9, "up {up:?}");
        }
        assert_eq!(chip.at(s[1].t), None);
        assert_eq!(imu_ns.load(Ordering::Relaxed), 2_016_000_000);
    }

    /// A look dated after the newest IMU sample is counted (Navette's `LiveUp::up_at` holds the
    /// newest "up" for it); one before it is not.
    #[test]
    fn looks_newer_than_the_imu_are_counted() {
        let states = Arc::new(States::new(0.0, 0.0, 0.0));
        states.push(&state(1_000_000_000, "walk", 0.0));
        let intrinsics = proto::FloorIntrinsics {
            fx: 5.0,
            fy: 5.0,
            cx: 3.5,
            cy: 2.5,
            ..Default::default()
        };
        let looks = Arc::new((Mutex::new(VecDeque::new()), Condvar::new()));
        let (imu_ns, before_imu) = (
            Arc::new(AtomicU64::new(1_000_000_000)),
            Arc::new(AtomicU64::new(0)),
        );
        let mut cam = DuckCamera {
            states,
            looks: looks.clone(),
            shape: (6, 8),
            intrinsics: intrinsics.clone(),
            rays: Vec::new(),
            rays_low: Vec::new(),
            index: 0,
            last_t_ns: 0,
            pending: None,
            imu_ns,
            before_imu: before_imu.clone(),
            warned: None,
            gray_warned: false,
        };
        let mut look = |t_ns: u64| {
            lock(&looks.0).push_back(proto::FloorSeen {
                t_ns,
                width: 8,
                height: 6,
                runs: vec![24, 24],
                intrinsics: Some(intrinsics.clone()),
                ..Default::default()
            });
            assert!(cam.read().unwrap().is_some());
        };
        look(999_000_000);
        assert_eq!(before_imu.load(Ordering::Relaxed), 0);
        look(1_020_000_000);
        assert_eq!(before_imu.load(Ordering::Relaxed), 1);
        // a look with its grey picture: the frame's picture, the grey in all three channels
        let mut push = |t_ns: u64, data: &str| {
            lock(&looks.0).push_back(proto::FloorSeen {
                t_ns,
                width: 8,
                height: 6,
                runs: vec![24, 24],
                intrinsics: Some(intrinsics.clone()),
                gray: Some(proto::FloorGray {
                    width: 2,
                    height: 1,
                    data: data.into(),
                }),
                ..Default::default()
            });
            cam.read().unwrap().expect("a frame")
        };
        let frame = push(1_030_000_000, "AP8="); // [0, 255]
        let image = frame.image.expect("its picture");
        assert_eq!((image.width, image.height, image.channels), (2, 1, 3));
        assert_eq!(image.data, [0, 0, 0, 255, 255, 255]);
        // one that does not decode to its size: no picture, the look still stepped
        assert!(push(1_040_000_000, "AA==").image.is_none());
    }

    /// The legs: refused unless the robot walks, a twist while driving, one zero twist on a stop;
    /// the head held at the navigation pose and turned by the survey, back on close.
    #[test]
    fn the_legs_and_the_head() {
        let dir = std::env::temp_dir().join(format!("navd-legs-{}", std::process::id()));
        let (cfg, policy, t) = duck(&dir, 0.0);
        *lock(&policy) = "held".to_owned();
        let (mut robot, _, _, _) = open(&cfg, Duration::from_secs(3)).unwrap();
        let base = robot.base.clone().unwrap();
        let e = base.start().unwrap_err();
        assert!(e.to_string().contains("not walking"), "{e}");
        *lock(&policy) = "walk".to_owned();
        std::thread::sleep(Duration::from_millis(100));
        base.start().unwrap();
        assert_eq!(base.status().unwrap().state, BaseState::Driving);
        base.command(0.2, 0.1).unwrap();
        base.command(0.0, -0.3).unwrap(); // on the spot: fast enough for the gait to step
        base.command(0.0, 2.0).unwrap(); // already fast enough: as asked
        base.stop().unwrap();
        base.command(0.3, 0.0).unwrap(); // outside a session: nothing
        let head = robot.head.as_mut().unwrap();
        assert!(!head.glances());
        assert!(head.look_yaw(0.5));
        std::thread::sleep(Duration::from_millis(300));
        robot.hooks.close();
        std::thread::sleep(Duration::from_millis(100));
        let moves = told(&t, "robot.move");
        let sent: Vec<_> = moves
            .iter()
            .map(|m| (m["vx"].as_f64().unwrap(), m["vyaw"].as_f64().unwrap()))
            .collect();
        assert_eq!(sent, [(0.2, 0.1), (0.0, -1.5), (0.0, 2.0), (0.0, 0.0)]);
        let heads = told(&t, "robot.head");
        assert!(heads.len() > 4, "held at 20 Hz: {}", heads.len());
        assert!(heads.iter().any(|h| h["head_yaw"] == 0.5));
        assert_eq!(heads.last().unwrap()["head_yaw"], 0.0, "back on close");
        assert_eq!(heads[0]["head_pitch"], 0.1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// With a `glance_pitch` the head looks down by it, and is back once measured back up. A sweep
    /// is at the navigation pitch.
    #[test]
    fn the_head_looks_down_and_back() {
        let dir = std::env::temp_dir().join(format!("navd-glance-{}", std::process::id()));
        let (mut cfg, _, t) = duck(&dir, 0.0);
        cfg.glance_pitch = 0.25;
        let (mut robot, _, _, _) = open(&cfg, Duration::from_secs(3)).unwrap();
        let wait = || std::thread::sleep(Duration::from_millis(200));
        let pitch = || told(&t, "robot.head").last().unwrap()["head_pitch"].clone();
        let head = robot.head.as_mut().unwrap();
        assert!(head.glances() && head.glances_without_path());
        wait(); // at the navigation pose first: where it measures there is "back"
        head.look_down();
        wait();
        assert_eq!(pitch(), 0.35);
        head.look_back();
        assert!(!head.is_back(), "asked, not there yet");
        wait();
        assert_eq!(pitch(), 0.1);
        assert!(head.is_back());
        head.look_back(); // resent: still judged from the same look
        wait();
        assert!(head.is_back());
        head.look_down();
        head.look_yaw(0.5);
        wait();
        assert_eq!(pitch(), 0.1);
        head.look_down();
        robot.hooks.close();
        wait();
        assert_eq!(pitch(), 0.1, "back on close");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A look-down that only gets part of the way (Ducky, 2026-12-30: 0.23 of 0.40 rad) is back
    /// once the pitch measures where it was before; the old rule wanted it 0.35 above the depth
    /// reached and never saw it back.
    #[test]
    fn a_shallow_look_down_is_back_where_it_started() {
        let up = Some(0.48);
        assert!(!head_back(Some(0.0), Some(0.71), 0.0, up), "still down");
        assert!(head_back(Some(0.0), Some(0.50), 0.0, up));
        assert!(!head_back(Some(0.2), Some(0.48), 0.0, up), "yaw off");
        assert!(
            head_back(Some(0.0), None, 0.0, None),
            "no look-down yet: yaw only"
        );
        assert!(!head_back(Some(0.0), None, 0.0, up), "no pitch measured");
    }

    /// Ducky, 2026-12-31: the START look-down came 0.3 s into a head still rising to the
    /// navigation pose. That pitch is not the reference; the return to the settled pose is back.
    /// Robot time is faked, a state every 20 ms; the head as `robotd` measures it.
    #[test]
    fn a_look_down_while_the_head_rises_is_judged_from_where_it_settles() {
        let states = Arc::new(States::new(0.0, 0.0, 0.0));
        let joint = |n: &str| proto::JOINT_NAMES.iter().position(|j| *j == n).unwrap();
        let mut t_ns = 10_000_000_000u64;
        let mut push = |yaw: f64, pitch: f64| {
            let mut s = state(t_ns, "stand", 0.0);
            s.joints[joint("head_yaw")] = yaw;
            s.joints[joint("head_pitch")] = pitch;
            states.push(&s);
            t_ns += 20_000_000;
        };
        let mut head = DuckHead {
            states: states.clone(),
            nav: [0.0, 0.48, 0.0, 0.0],
            glance_pitch: 0.4,
            offset: Arc::default(),
            pitch_up: None,
        };
        // rising 0.30 -> 0.48 over 0.5 s; asked to look down 0.3 s in, at 0.40
        for i in 0..15 {
            push(0.0, 0.30 + 0.18 * f64::from(i) / 25.0);
        }
        head.look_down();
        assert_eq!(
            head.pitch_up, None,
            "the pitch mid-rise is not the reference"
        );
        for _ in 0..20 {
            push(0.0, 0.62); // part of the way down
        }
        head.look_back();
        for _ in 0..50 {
            push(0.0, 0.48);
        }
        assert!(
            head.is_back(),
            "the old rule wanted 0.40 and never saw it back"
        );
        // still at the pose for HEAD_MOVE_S: that one counts
        head.look_down();
        assert_eq!(head.pitch_up, Some(0.48));
        // yawed away, as by the idle look-around, and still there: not the pose
        for _ in 0..50 {
            push(0.3, 0.48);
        }
        assert_eq!(states.settled_pitch(0.0), None);
    }

    /// Yaw gained every 0.1 s in real left turns from a stand (Ducky, 2026-12-16): the frozen one is
    /// kicked the other way and watched again, the good ones are left alone.
    #[test]
    fn only_a_frozen_turn_is_kicked() {
        let run = |yaws: &[f64], w: f64| -> Vec<f64> {
            let mut watch = TurnWatch::default();
            yaws.iter()
                .enumerate()
                .map(|(i, y)| {
                    watch.rate(
                        w,
                        10.0 + 0.1 * i as f64 + 1e-6 * i as f64,
                        3.1 + y * w.signum(),
                    )
                })
                .collect()
        };
        let mut frozen = vec![0.0, 0.02, 0.06, 0.10, 0.11, 0.12, 0.12, 0.13];
        frozen.resize(40, 0.15);
        for w in [1.5, -1.5] {
            let sent = run(&frozen, w);
            let kicked: Vec<_> = (0..40).filter(|&i| sent[i] == -w).collect();
            assert_eq!(kicked, [16, 17, 18, 19, 28, 29, 30, 31], "{sent:?}");
            assert!(sent.iter().all(|v| v.abs() == 1.5));
        }
        let slow_start = [
            0.0, 0.0, 0.04, 0.05, 0.09, 0.09, 0.08, 0.2, 0.38, 0.51, 0.55, 0.66, 0.73, 0.95, 1.04,
            1.05, 1.07, 1.15, 1.27, 1.44, 1.58, 1.61, 1.66, 1.73, 1.87, 2.02, 2.16, 2.14, 2.19,
            2.28,
        ];
        let other = [
            0.0, 0.01, 0.07, 0.1, 0.15, 0.18, 0.23, 0.25, 0.29, 0.3, 0.36, 0.45, 0.57,
        ];
        for good in [&slow_start[..], &other[..]] {
            assert!(run(good, 1.5).iter().all(|&v| v == 1.5));
        }
    }

    /// The same down the wire, on a duck that does not turn; walking or the other sense starts afresh.
    #[test]
    fn a_frozen_turn_is_kicked_on_the_wire() {
        let dir = std::env::temp_dir().join(format!("navd-kick-{}", std::process::id()));
        let (cfg, policy, t) = duck_turning(&dir, 0.0, 0.0);
        *lock(&policy) = "walk".to_owned();
        let (mut robot, _, _, _) = open(&cfg, Duration::from_secs(3)).unwrap();
        let base = robot.base.clone().unwrap();
        base.start().unwrap();
        let turn = |n: usize, w: f64| {
            for _ in 0..n {
                base.command(0.0, w).unwrap();
                std::thread::sleep(Duration::from_millis(50));
            }
        };
        turn(12, 1.0); // 0.6 s: too soon
        base.command(0.3, 0.0).unwrap();
        turn(12, 1.0);
        turn(12, -1.0);
        turn(32, 1.0); // 1.6 s: kicked once
        base.stop().unwrap();
        robot.hooks.close();
        std::thread::sleep(Duration::from_millis(100));
        let sent: Vec<_> = told(&t, "robot.move")
            .iter()
            .map(|m| m["vyaw"].as_f64().unwrap())
            .collect();
        assert!(sent[..12].iter().chain(&sent[13..25]).all(|&w| w == 1.5));
        assert!(sent[25..37].iter().all(|&w| w == -1.5));
        let last = &sent[37..69];
        let kicked = last.iter().filter(|&&w| w == -1.5).count();
        assert!((5..=9).contains(&kicked), "0.4 s the other way: {last:?}");
        assert!(last[0] == 1.5 && last[31] == 1.5, "{last:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
