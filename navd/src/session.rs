//! Navette's runtime on the duck, and the mode it is in.
//!
//! `off` has no runtime: no feeds, no floor subscription (the floor model costs the NPU nothing),
//! the head left alone. Any other mode opens the duck ([`crate::duck::open`]) and spawns Navette's
//! runtime on it; the runtime then stays up until `off`, so its map carries over between `watch`,
//! `explore` and `goto`, and between runs started from the page.
//!
//! - `watch`: the runtime up and IDLE — it maps and plans, the legs get nothing.
//! - `explore` / `goto`: a run, START in that mode. A run started with `nav.mode` (robotctl, the
//!   console) is kept alive by navd's own heartbeat; one started from the page halts when the page
//!   goes quiet (`[page] timeout_s`), as Navette's page dead-man is meant to.
//!
//! The mode is read back from the runtime, not remembered: the page's START and STOP, a halt, the
//! pad taking over all show in `nav.status` as they happen.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;
use navette_runtime::config::Config;
use navette_runtime::controller::CtrlState;
use navette_runtime::runtime::{Control, Options, Record, Runtime, RuntimeHandle, StatusReply};

use crate::duck::{self, DuckCfg, lock};

/// How long opening the duck may wait for its first state, look and IMU sample.
const OPEN_TIMEOUT: Duration = Duration::from_secs(10);
/// The heartbeat of a run started with `nav.mode`, and the check that the runtime is still up.
const HEARTBEAT: Duration = Duration::from_millis(500);
/// How long a STOP may take before a START in another mode.
const STOP_WAIT: Duration = Duration::from_secs(5);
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
    /// The run was started with `nav.mode`: navd keeps the page dead-man fed.
    socket_driven: AtomicBool,
}

#[derive(Default)]
struct Inner {
    handle: Option<Arc<RuntimeHandle>>,
    opening: bool,
    /// Why the last attempt to switch on failed, or why the runtime ended on its own.
    why: Option<String>,
    goal: Option<[f64; 2]>,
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
            socket_driven: AtomicBool::new(false),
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

    /// The runtime that ended on its own is put away and said; a run navd started is kept alive.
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
            return;
        }
        if self.socket_driven.load(Ordering::Relaxed) {
            let s = h.poll();
            if s.ctrl.state == CtrlState::Idle {
                self.socket_driven.store(false, Ordering::Relaxed);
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
            self.socket_driven.store(false, Ordering::Relaxed);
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
                self.socket_driven.store(false, Ordering::Relaxed);
                stop_and_wait(&h);
                Ok(())
            }
            proto::NavMode::Explore => self.start(&h, "explore"),
            proto::NavMode::Goto => {
                let goal = lock(&self.inner)
                    .goal
                    .ok_or("goto: no goal (nav.goal first)")?;
                let pose = h.snapshot().run.pose.unwrap_or([0.0; 3]);
                let theta = (goal[1] - pose[1]).atan2(goal[0] - pose[0]);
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
                self.socket_driven.store(true, Ordering::Relaxed);
                return Ok(());
            }
            stop_and_wait(h);
        }
        self.socket_driven.store(true, Ordering::Relaxed);
        let r = h.control(Control::Start {
            mode: Some(mode.to_owned()),
        });
        if r.ok {
            lock(&self.inner).why = None;
            Ok(())
        } else {
            self.socket_driven.store(false, Ordering::Relaxed);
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
        let h = Arc::new(r?);
        inner.handle = Some(h.clone());
        inner.why = None;
        Ok(h)
    }

    fn open(&self) -> Result<RuntimeHandle, String> {
        let robot = duck::open(&self.duck, self.open_timeout).map_err(|e| e.to_string())?;
        prune_runs(&self.runs, KEEP_RUNS - 1);
        let mut options = Options::new(&self.runs);
        options.record = Record::Keyframes;
        options.log = Some(Arc::new(
            |line: &str| tracing::info!(target: "navette", "{line}"),
        ));
        let h = Runtime::spawn(robot, &self.cfg, options).map_err(|e| e.to_string())?;
        tracing::info!(out = %h.out_dir().display(), "navigation on: Navette's runtime is up");
        Ok(h)
    }

    /// A goal; set while navigation is on, it switches to `goto`.
    pub fn set_goal(&self, goal: Option<[f64; 2]>) -> Result<(), String> {
        tracing::warn!(?goal, "nav.goal");
        lock(&self.inner).goal = goal;
        if goal.is_some() && self.handle().is_some() {
            return self.set_mode(proto::NavMode::Goto);
        }
        Ok(())
    }

    /// A START from the page: that run is on the page's dead-man, not navd's heartbeat.
    pub fn page_started(&self) {
        self.socket_driven.store(false, Ordering::Relaxed);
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
        std::thread::sleep(Duration::from_secs(3)); // past the page dead-man: navd's heartbeat holds it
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
