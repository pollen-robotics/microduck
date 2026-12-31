//! Navette's runtime on the duck, and the mode it is in.
//!
//! `off` has no runtime: no feeds, no floor subscription (the floor model costs the NPU nothing),
//! the head left alone. Any other mode opens the duck ([`crate::duck::open`]) and spawns Navette's
//! runtime on it; the runtime then stays up until `off`, so its map carries over between `watch`,
//! `explore` and `goto`.
//!
//! - `watch`: the runtime up and IDLE — it maps and plans, the legs get nothing.
//! - `explore` / `goto`: a run, START in that mode. Navette's page dead-man is off (`[page]
//!   timeout_s = 0` in navd's config): the console has no heartbeat, and the pad, `nav.mode off`
//!   and `robotd`'s deadman are the duck's stops, as they were for the first navd.
//!
//! The mode is read back from the runtime, not remembered: a halt, the pad taking over, a run that
//! ended all show in `nav.status` as they happen.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use navette_runtime::config::Config;
use navette_runtime::controller::CtrlState;
use navette_runtime::runtime::{Control, Options, Record, Runtime, RuntimeHandle, StatusReply};

use crate::duck::{self, DuckCfg, lock};

/// How long opening the duck may wait for its first state, look and IMU sample.
const OPEN_TIMEOUT: Duration = Duration::from_secs(10);
/// How often navd checks that the runtime is still up.
const HEARTBEAT: Duration = Duration::from_millis(500);
/// How long a STOP may take before a START in another mode.
const STOP_WAIT: Duration = Duration::from_secs(5);
/// How long a START waits for a runtime just spawned to step its first frame.
const FIRST_FRAME_WAIT: Duration = Duration::from_secs(5);
/// Run folders kept under the runs directory (each a few MB without pictures).
const KEEP_RUNS: usize = 10;

pub struct Session {
    cfg: Config,
    open_timeout: Duration,
    duck: DuckCfg,
    runs: PathBuf,
    /// Serialises switches: opening the duck takes seconds, and status answers must not wait.
    switching: Mutex<()>,
    inner: Mutex<Inner>,
}

#[derive(Default)]
struct Inner {
    handle: Option<Arc<RuntimeHandle>>,
    opening: bool,
    /// Why the last attempt to switch on failed, or why the runtime ended on its own.
    why: Option<String>,
    goal: Option<[f64; 2]>,
    /// The heading to end the goto on (`nav.goal`'s `yaw`); None: the way it came.
    goal_yaw: Option<f64>,
    /// The newest floor look's capture, `CLOCK_MONOTONIC` ns (0: none yet).
    last_look_ns: Option<Arc<AtomicU64>>,
}

impl Session {
    pub fn new(cfg: Config, duck: DuckCfg, runs: PathBuf) -> Arc<Self> {
        Self::with_open_timeout(cfg, duck, runs, OPEN_TIMEOUT)
    }

    pub fn with_open_timeout(
        cfg: Config,
        duck: DuckCfg,
        runs: PathBuf,
        open_timeout: Duration,
    ) -> Arc<Self> {
        let s = Arc::new(Self {
            cfg,
            open_timeout,
            duck,
            runs,
            switching: Mutex::new(()),
            inner: Mutex::new(Inner::default()),
        });
        let weak = Arc::downgrade(&s);
        std::thread::Builder::new()
            .name("heartbeat".into())
            .spawn(move || {
                while let Some(s) = weak.upgrade() {
                    s.tick();
                    drop(s);
                    std::thread::sleep(HEARTBEAT);
                }
            })
            .expect("spawn the heartbeat");
        s
    }

    pub fn handle(&self) -> Option<Arc<RuntimeHandle>> {
        lock(&self.inner).handle.clone()
    }

    /// The runtime that ended on its own is put away and said.
    fn tick(&self) {
        let Some(h) = self.handle() else {
            return;
        };
        if h.finished() {
            let _guard = lock(&self.switching);
            let mut inner = lock(&self.inner);
            if let Some(h) = inner.handle.take() {
                let why = match h.shutdown() {
                    Ok(()) => "the run ended".to_owned(),
                    Err(e) => format!("the run ended: {e}"),
                };
                tracing::warn!(why = %why, "navigation off");
                inner.why = Some(why);
            }
        }
    }

    pub fn mode(&self) -> proto::NavMode {
        let (handle, opening) = {
            let i = lock(&self.inner);
            (i.handle.clone(), i.opening)
        };
        match handle {
            None if opening => proto::NavMode::Watch,
            None => proto::NavMode::Off,
            Some(h) => mode_of(&h.snapshot()),
        }
    }

    pub fn why(&self) -> Option<String> {
        lock(&self.inner).why.clone()
    }

    pub fn goal(&self) -> Option<[f64; 2]> {
        lock(&self.inner).goal
    }

    /// Age of the newest floor look, ms; None while off or before the first.
    pub fn floor_age_ms(&self) -> Option<u64> {
        let t = lock(&self.inner)
            .last_look_ns
            .as_ref()?
            .load(Ordering::Relaxed);
        let now = (navette_runtime::clock::monotonic() * 1e9) as u64;
        (t > 0).then(|| now.saturating_sub(t) / 1_000_000)
    }

    pub fn opening(&self) -> bool {
        lock(&self.inner).opening
    }

    /// Switch to `mode`: blocking (opening the duck takes seconds), so off the async thread.
    pub fn set_mode(&self, mode: proto::NavMode) -> Result<(), String> {
        let _guard = lock(&self.switching);
        tracing::warn!(?mode, "nav.mode");
        let r = self.switch(mode);
        if let Err(e) = &r {
            tracing::warn!(error = %e, ?mode, "nav.mode refused");
            lock(&self.inner).why = Some(e.clone());
        }
        r
    }

    fn switch(&self, mode: proto::NavMode) -> Result<(), String> {
        if mode == proto::NavMode::Off {
            let h = lock(&self.inner).handle.take();
            if let Some(h) = h {
                h.shutdown().map_err(|e| e.to_string())?;
                tracing::info!("navigation off: the runtime is down, the floor model released");
            }
            lock(&self.inner).why = None;
            return Ok(());
        }
        let h = self.ensure_open()?;
        match mode {
            proto::NavMode::Off => unreachable!(),
            proto::NavMode::Watch => {
                stop_and_wait(&h);
                Ok(())
            }
            proto::NavMode::Explore => self.start(&h, "explore"),
            proto::NavMode::Goto => {
                let (goal, yaw) = {
                    let inner = lock(&self.inner);
                    (
                        inner.goal.ok_or("goto: no goal (nav.goal first)")?,
                        inner.goal_yaw,
                    )
                };
                let pose = h.snapshot().run.pose.unwrap_or([0.0; 3]);
                // Navette turns to this heading once at the goal
                let theta = yaw.unwrap_or_else(|| (goal[1] - pose[1]).atan2(goal[0] - pose[0]));
                let r = h.control(Control::Goal {
                    x: goal[0],
                    y: goal[1],
                    theta,
                });
                if !r.ok {
                    return Err(format!("goto: {}", r.status));
                }
                self.start(&h, "goto")
            }
        }
    }

    fn start(&self, h: &RuntimeHandle, mode: &str) -> Result<(), String> {
        let s = h.snapshot();
        if !s.run.modes.iter().any(|m| m == mode) {
            return Err(format!(
                "{mode} is not one of this run's modes {:?}",
                s.run.modes
            ));
        }
        if s.ctrl.state != CtrlState::Idle {
            if s.run.behaviour == mode {
                return Ok(());
            }
            stop_and_wait(h);
        }
        wait_first_frame(h);
        let r = h.control(Control::Start {
            mode: Some(mode.to_owned()),
        });
        if r.ok {
            lock(&self.inner).why = None;
            Ok(())
        } else {
            Err(r.status)
        }
    }

    /// The runtime, opening the duck and spawning it first if it is not up.
    fn ensure_open(&self) -> Result<Arc<RuntimeHandle>, String> {
        if let Some(h) = self.handle() {
            return Ok(h);
        }
        lock(&self.inner).opening = true;
        let r = self.open();
        let mut inner = lock(&self.inner);
        inner.opening = false;
        let (h, last_look) = r?;
        let h = Arc::new(h);
        inner.handle = Some(h.clone());
        inner.last_look_ns = Some(last_look);
        inner.why = None;
        Ok(h)
    }

    fn open(&self) -> Result<(RuntimeHandle, Arc<AtomicU64>), String> {
        let (robot, last_look, chip, first) =
            duck::open(&self.duck, self.open_timeout).map_err(|e| e.to_string())?;
        // The SLAM's camera: the grey picture's calibration, from this camera's first look.
        let mut cfg = self.cfg.clone();
        crate::slam::write_calib(&mut cfg, &first);
        prune_runs(&self.runs, KEEP_RUNS - 1);
        let mut options = Options::new(&self.runs);
        options.record = Record::Keyframes;
        options.up_filter = Some(chip.filter());
        // Without this, a START with the SLAM off (watch -> explore, explore -> goto) began with an empty
        // map, and a goto set off with nothing of what the exploration had seen. The whole session is one
        // odometry frame, so the map stays true until `off`. With the SLAM on, the runtime keeps it within
        // one SLAM chunk (a handling starts the next).
        options.keep_map_without_slam = true;
        options.log = Some(Arc::new(
            |line: &str| tracing::info!(target: "navette", "{line}"),
        ));
        let h = Runtime::spawn(robot, &cfg, options).map_err(|e| e.to_string())?;
        tracing::info!(out = %h.out_dir().display(), "navigation on: Navette's runtime is up");
        Ok((h, last_look))
    }

    /// A goal; set while navigation is on, it switches to `goto`.
    pub fn set_goal(&self, goal: Option<[f64; 2]>, yaw: Option<f64>) -> Result<(), String> {
        tracing::warn!(?goal, ?yaw, "nav.goal");
        {
            let mut inner = lock(&self.inner);
            inner.goal = goal;
            inner.goal_yaw = goal.and(yaw);
        }
        if goal.is_some() && self.handle().is_some() {
            return self.set_mode(proto::NavMode::Goto);
        }
        Ok(())
    }

    /// Down, as on `off`: the way out of navd.
    pub fn shutdown(&self) {
        let _ = self.set_mode(proto::NavMode::Off);
    }
}

/// The mode a runtime's status says it is in.
pub fn mode_of(s: &StatusReply) -> proto::NavMode {
    match s.ctrl.state {
        CtrlState::Idle => proto::NavMode::Watch,
        _ if s.run.behaviour == "goto" => proto::NavMode::Goto,
        _ => proto::NavMode::Explore,
    }
}

/// A START sent before the runtime's loop has stepped a frame is never seen as one: the loop takes the
/// controller's run as it finds it, so off -> explore began without the START's relocalisation, glance and
/// survey (2026-12-31). Watch -> explore never raced: the loop was up long before.
fn wait_first_frame(h: &RuntimeHandle) {
    let end = Instant::now() + FIRST_FRAME_WAIT;
    while h.snapshot().run.frames == 0 {
        if Instant::now() >= end {
            tracing::warn!(
                "the runtime stepped no frame in {FIRST_FRAME_WAIT:?}: START sent anyway"
            );
            return;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn stop_and_wait(h: &RuntimeHandle) {
    if h.snapshot().ctrl.state == CtrlState::Idle {
        return;
    }
    h.control(Control::Stop);
    let end = Instant::now() + STOP_WAIT;
    while h.snapshot().ctrl.state != CtrlState::Idle && Instant::now() < end {
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Keep the newest `keep` run folders (named by their start time, so by name).
fn prune_runs(dir: &Path, keep: usize) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    let mut runs: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    runs.sort();
    let n = runs.len().saturating_sub(keep);
    for old in &runs[..n] {
        if let Err(e) = std::fs::remove_dir_all(old) {
            tracing::warn!(error = %e, run = %old.display(), "could not remove an old run");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::duck::lock;

    #[test]
    fn old_runs_are_pruned_by_name() {
        let dir = std::env::temp_dir().join(format!("navd-runs-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for name in ["20261201-100000", "20261202-100000", "20261203-100000"] {
            std::fs::create_dir_all(dir.join(name)).unwrap();
        }
        prune_runs(&dir, 2);
        let mut left: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(left, ["20261202-100000", "20261203-100000"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Explore straight from off: the START reaches the runtime after its loop stepped a frame, or the
    /// loop never sees it as one (no relocalisation, glance or survey; Ducky, 2026-12-31).
    #[test]
    fn explore_from_off_starts_after_the_first_frame() {
        let dir = std::env::temp_dir().join(format!("navd-session-off-{}", std::process::id()));
        let (duck_cfg, policy, _told) = crate::duck::tests::duck(&dir, 0.81);
        *lock(&policy) = "walk".to_owned();
        let nav = robotd_params::NavParams {
            survey: Some(false),
            ..Default::default()
        };
        let (cfg, _, _) =
            crate::config::build(&nav, &duck_cfg.robot_socket, &duck_cfg.media_socket).unwrap();
        let s = Session::with_open_timeout(cfg, duck_cfg, dir.join("runs"), Duration::from_secs(3));
        s.set_mode(proto::NavMode::Explore).unwrap();
        let h = s.handle().unwrap();
        assert!(
            h.snapshot().run.frames >= 1,
            "START sent before the first frame"
        );
        s.set_mode(proto::NavMode::Off).unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Navette's runtime on the fake duck, through the modes: watch steps looks and serves the
    /// page with a preview, explore drives the legs, off releases everything and the head goes
    /// back.
    #[test]
    fn the_runtime_on_a_fake_duck_through_the_modes() {
        let dir = std::env::temp_dir().join(format!("navd-session-{}", std::process::id()));
        let (duck_cfg, policy, told) = crate::duck::tests::duck(&dir, 0.81);
        *lock(&policy) = "walk".to_owned();
        let nav = robotd_params::NavParams {
            survey: Some(false), // straight to driving: the survey has its own tests upstream
            ..Default::default()
        };
        let (cfg, _, _) =
            crate::config::build(&nav, &duck_cfg.robot_socket, &duck_cfg.media_socket).unwrap();
        let s = Session::with_open_timeout(cfg, duck_cfg, dir.join("runs"), Duration::from_secs(3));
        assert_eq!(s.mode(), proto::NavMode::Off);

        s.set_mode(proto::NavMode::Watch).unwrap();
        assert_eq!(s.mode(), proto::NavMode::Watch);
        let h = s.handle().unwrap();
        let end = Instant::now() + Duration::from_secs(5);
        while h.snapshot().run.frames < 5 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(
            h.snapshot().run.frames >= 5,
            "looks stepped: {}",
            h.snapshot().run.frames
        );
        let age = s.floor_age_ms().expect("a look's age for the console");
        assert!(age < 500, "{age} ms");
        let st = crate::server::status(&s);
        assert_eq!(st.mode, proto::NavMode::Watch);
        assert!(st.floor_age_ms.is_some());
        let r = h.serve(&navette_runtime::page::Request {
            method: "GET",
            path: "/api/status",
            content_type: None,
            body: b"",
        });
        assert_eq!(r.status, 200);
        let preview = || {
            h.serve(&navette_runtime::page::Request {
                method: "GET",
                path: "/api/preview.jpg",
                content_type: None,
                body: b"",
            })
        };
        let end = Instant::now() + Duration::from_secs(3);
        while preview().status != 200 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(50));
        }
        let r = preview();
        assert_eq!(
            r.status,
            200,
            "{} {:?}",
            String::from_utf8_lossy(&r.body),
            h.snapshot().run.message
        );
        assert_eq!(&r.body[..2], &[0xff, 0xd8], "a JPEG");
        assert!(
            crate::duck::tests::told(&told, "robot.move").is_empty(),
            "watch: the legs get nothing"
        );

        s.set_mode(proto::NavMode::Explore).unwrap();
        let end = Instant::now() + Duration::from_secs(5);
        while crate::duck::tests::told(&told, "robot.move").is_empty() && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(50));
        }
        assert_eq!(
            s.mode(),
            proto::NavMode::Explore,
            "{:?}",
            h.snapshot().ctrl.reason
        );
        assert!(
            !crate::duck::tests::told(&told, "robot.move").is_empty(),
            "explore: the legs driven"
        );
        std::thread::sleep(Duration::from_secs(3)); // no page dead-man: it keeps going
        assert_eq!(
            s.mode(),
            proto::NavMode::Explore,
            "{:?}",
            h.snapshot().ctrl.reason
        );

        s.set_mode(proto::NavMode::Off).unwrap();
        assert_eq!(s.mode(), proto::NavMode::Off);
        assert!(s.handle().is_none());
        let moves = crate::duck::tests::told(&told, "robot.move");
        assert_eq!(moves.last().unwrap()["vx"], 0.0, "stopped");
        let heads = crate::duck::tests::told(&told, "robot.head");
        assert_eq!(heads.last().unwrap()["head_yaw"], 0.0, "the head back");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[cfg(test)]
mod map_tests {
    use super::*;
    use std::time::{Duration, Instant};

    /// **Watching a duck that stands still maps the floor, and the map reaches the console** — a
    /// `nav.grid` with cells, small enough for one data-channel message.
    #[test]
    fn watching_a_still_duck_maps_and_the_map_fits_the_console() {
        let dir = std::env::temp_dir().join(format!("navd-map-{}", std::process::id()));
        let (duck_cfg, policy, _told) = crate::duck::tests::duck_turning(&dir, 0.81, 0.0);
        *lock(&policy) = "walk".to_owned();
        let nav = robotd_params::NavParams::default();
        let (cfg, _, _) =
            crate::config::build(&nav, &duck_cfg.robot_socket, &duck_cfg.media_socket).unwrap();
        let s = Session::with_open_timeout(cfg, duck_cfg, dir.join("runs"), Duration::from_secs(3));
        s.set_mode(proto::NavMode::Watch).unwrap();
        let end = Instant::now() + Duration::from_secs(8);
        let mut g = crate::server::grid(&s);
        while g.width == 0 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(200));
            g = crate::server::grid(&s);
        }
        s.set_mode(proto::NavMode::Off).unwrap();
        assert!(g.width > 0, "nothing mapped");
        assert!(
            g.cells.chars().any(|c| c != '?'),
            "a map with nothing known"
        );
        let wire = serde_json::to_string(&g).unwrap();
        assert!(
            wire.len() < 60_000,
            "{} bytes: one data-channel message",
            wire.len()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// **Navette steps on the chip's "up", not on its own accelerometer filter.** The fake's
    /// accelerometer says level and its quaternion says tilted: `steps.csv` records the "up" each
    /// step used, in the camera frame (level is -y).
    #[test]
    fn the_run_steps_on_the_chips_up() {
        let dir = std::env::temp_dir().join(format!("navd-up-{}", std::process::id()));
        let (duck_cfg, policy, _told) = crate::duck::tests::duck_turning(&dir, 0.81, 0.0);
        *lock(&policy) = "walk".to_owned();
        let nav = robotd_params::NavParams::default();
        let (cfg, _, _) =
            crate::config::build(&nav, &duck_cfg.robot_socket, &duck_cfg.media_socket).unwrap();
        let s = Session::with_open_timeout(cfg, duck_cfg, dir.join("runs"), Duration::from_secs(3));
        s.set_mode(proto::NavMode::Watch).unwrap();
        let out = s
            .handle()
            .expect("the runtime is up")
            .out_dir()
            .to_path_buf();
        // A map means steps were taken.
        let end = Instant::now() + Duration::from_secs(8);
        while crate::server::grid(&s).width == 0 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(200));
        }
        s.set_mode(proto::NavMode::Off).unwrap();
        let steps = std::fs::read_to_string(out.join("steps.csv")).unwrap();
        let mut lines = steps.lines();
        let header: Vec<&str> = lines.next().unwrap().split(',').collect();
        let col = |name: &str| header.iter().position(|c| *c == name).expect(name);
        let (uy, uz) = (col("up_y"), col("up_z"));
        let mut rows = 0;
        for line in lines {
            let cells: Vec<&str> = line.split(',').collect();
            let (y, z): (f64, f64) = (cells[uy].parse().unwrap(), cells[uz].parse().unwrap());
            // The angle between this step's "up" and a level duck's.
            let off = (-y).clamp(-1.0, 1.0).acos().to_degrees();
            assert!(
                (off - crate::duck::tests::FAKE_CHIP_TILT_DEG).abs() < 1.0,
                "up is {off:.2} deg off level (y {y}, z {z}): not the chip's"
            );
            rows += 1;
        }
        assert!(rows > 0, "no step recorded");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
