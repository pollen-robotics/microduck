//! What the threads share: the inputs as they arrive, what the navigator last decided, what was
//! sent, and the switches `nav.*` sets. One mutex, held for copies only — the navigator itself
//! lives behind its own ([`crate::Ctx::core`]), so a plan never holds up a status answer.

use std::collections::VecDeque;
use std::sync::{Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use duck_ipc_proto as proto;

use crate::navigator::History;

/// `CLOCK_MONOTONIC`, nanoseconds: the clock of `robot.state` and of a floor look's capture.
pub fn now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: a valid out-pointer to a timespec on the stack; CLOCK_MONOTONIC exists everywhere
    // this builds (Linux and macOS).
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// The fields of the newest `robot.state` that decide whether `navd` may drive.
#[derive(Debug, Clone)]
pub struct Robot {
    /// When it arrived.
    pub at: Instant,
    /// `robotd`'s autonomy switch: `autod` drives.
    pub autonomous: bool,
    /// Who filled the twist slot last ([`proto::MoveState::source`]).
    pub source: Option<String>,
    /// The deadman has zeroed the twist: whoever filled it has stopped sending.
    pub deadman: bool,
    pub policy: String,
    pub fallen: bool,
    /// When this `robotd` started, whole seconds of `CLOCK_MONOTONIC`: a new one is a new
    /// odometry, and the map in the old one's frame means nothing.
    pub started_s: i64,
}

impl Robot {
    pub fn of(state: &proto::RobotState) -> Self {
        Self {
            at: Instant::now(),
            autonomous: state.autonomous,
            source: state.movement.source.clone(),
            deadman: state.movement.limited_by.iter().any(|l| l == "deadman"),
            policy: state.policy.clone(),
            fallen: state.safety.fallen,
            started_s: (state.t_ns as f64 / 1e9 - state.t).round() as i64,
        }
    }
}

/// What the navigator wants sent: its output for the look captured at `t_ns`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Want {
    pub v: f64,
    pub w: f64,
    pub t_ns: u64,
}

/// The navigator's side of the status: written by the worker after each step.
#[derive(Debug, Clone, Default)]
pub struct Step {
    pub t_ns: u64,
    pub state: String,
    pub request: [f64; 2],
    pub finished: bool,
    pub blind_stop: bool,
    pub scan: Vec<f32>,
    pub scan_from: Option<proto::NavPose>,
    pub pose: Option<proto::NavPose>,
    pub goal_state: String,
    /// Why the last look could not be used, or why its output is not to be driven.
    pub why: Option<String>,
    pub want: Option<Want>,
}

#[derive(Default)]
pub struct Shared {
    // ── switches, set by `nav.*` ─────────────────────────────────────────────
    pub mode: proto::NavMode,
    pub goal: Option<[f64; 2]>,
    pub shutdown: bool,

    // ── inputs ───────────────────────────────────────────────────────────────
    pub history: History,
    pub robot: Option<Robot>,
    pub robot_down: Option<String>,
    pub floor: Option<proto::FloorSeen>,
    /// Bumped with each look, so the worker steps each one once.
    pub floor_seq: u64,
    pub floor_down: Option<String>,
    pub floor_arrivals: VecDeque<Instant>,

    // ── outputs ──────────────────────────────────────────────────────────────
    pub step: Step,
    /// What the drive thread last sent, `[v, w]`; zeros while it sends nothing.
    pub sent: [f64; 2],
    /// Why the drive thread is not sending what the navigator wants.
    pub drive_why: Option<String>,
}

/// Floor silence this long is worth a `why`: ten looks at the default rate.
const FLOOR_QUIET_NS: u64 = 2_000_000_000;

/// How far back the floor rate is measured.
const RATE_WINDOW: Duration = Duration::from_secs(3);

impl Shared {
    pub fn floor_arrived(&mut self, seen: proto::FloorSeen) {
        let now = Instant::now();
        self.floor_arrivals.push_back(now);
        while self
            .floor_arrivals
            .front()
            .is_some_and(|t| now.duration_since(*t) > RATE_WINDOW)
        {
            self.floor_arrivals.pop_front();
        }
        self.floor = Some(seen);
        self.floor_seq += 1;
        self.floor_down = None;
    }

    fn floor_hz(&self) -> f64 {
        let now = Instant::now();
        let n = self
            .floor_arrivals
            .iter()
            .filter(|t| now.duration_since(**t) <= RATE_WINDOW)
            .count();
        n as f64 / RATE_WINDOW.as_secs_f64()
    }

    pub fn status(&self) -> proto::NavStatusResult {
        let now = now_ns();
        let off = self.mode == proto::NavMode::Off;
        // Most fundamental first: no floor explains everything after it.
        // Subscribed and still nothing: the subscription's answer was fine, so say what is missing.
        let quiet = match &self.floor {
            None => Some("waiting for the first floor look from mediad".to_owned()),
            Some(f) if now.saturating_sub(f.t_ns) > FLOOR_QUIET_NS => Some(format!(
                "no floor look for {:.0} s — is the floor model installed ([floor_seg] model)?",
                now.saturating_sub(f.t_ns) as f64 * 1e-9
            )),
            Some(_) => None,
        };
        let why = if off {
            None
        } else {
            self.floor_down
                .clone()
                .or(quiet)
                .or_else(|| self.robot_down.clone())
                .or_else(|| self.step.why.clone())
                .or_else(|| self.drive_why.clone())
        };
        proto::NavStatusResult {
            t_ns: if self.step.t_ns > 0 {
                self.step.t_ns
            } else {
                now
            },
            mode: self.mode,
            state: if off {
                "off".to_owned()
            } else if self.step.state.is_empty() {
                "waiting".to_owned()
            } else {
                self.step.state.clone()
            },
            pose: self.step.pose,
            command: self.sent,
            request: self.step.request,
            goal: self.goal,
            goal_state: self.step.goal_state.clone(),
            finished: self.step.finished,
            blind_stop: self.step.blind_stop,
            scan: self.step.scan.clone(),
            scan_from: self.step.scan_from,
            floor_age_ms: self
                .floor
                .as_ref()
                .filter(|_| !off)
                .map(|f| now.saturating_sub(f.t_ns) / 1_000_000),
            floor_hz: self.floor_hz(),
            why,
        }
    }
}

/// [`Shared`] and the condition the worker waits on for a new look or a new switch.
#[derive(Default)]
pub struct Hub {
    state: Mutex<Shared>,
    pub wake: Condvar,
}

impl Hub {
    pub fn lock(&self) -> MutexGuard<'_, Shared> {
        self.state.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Wait for a nudge, at most `timeout`.
    pub fn wait<'a>(
        &self,
        guard: MutexGuard<'a, Shared>,
        timeout: Duration,
    ) -> MutexGuard<'a, Shared> {
        match self.wake.wait_timeout(guard, timeout) {
            Ok((g, _)) => g,
            Err(p) => p.into_inner().0,
        }
    }
}
