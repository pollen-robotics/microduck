//! The navigation thread: each new floor look, paired with the robot of its instant, through
//! Navette, into what the drive thread should send.
//!
//! The mode decides the navigator's life: `off` has none, and switching on from `off` starts a
//! fresh one (an empty map, its frame where the duck stands). Between `watch`, `explore` and `goto`
//! the same navigator carries on, so a map watched into being is the map explored from. A new
//! `robotd` is a new odometry, so it also starts a fresh one.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use duck_ipc_proto as proto;
use robotd_params::NavParams;

use crate::navigator::Core;
use crate::shared::{Hub, Step, Want};

/// A look is paired with a state sample at most this far from its capture. The state comes at
/// 25 Hz, so the nearest is 20 ms away at worst; this much more is a stream that stalled.
const PAIR_NS: u64 = 100_000_000;

/// How long the thread sleeps when nothing nudges it: switches are noticed this fast.
const IDLE: Duration = Duration::from_millis(100);

pub fn run(hub: Arc<Hub>, core: Arc<Mutex<Option<Core>>>, params: NavParams) {
    let mut seen_seq = 0u64;
    let mut started_s: Option<i64> = None;
    let mut said: Option<String> = None;
    loop {
        let (mode, goal, look, at, robot_started, v_prev) = {
            let mut s = hub.lock();
            if s.floor_seq == seen_seq && !s.shutdown {
                s = hub.wait(s, IDLE);
            }
            if s.shutdown {
                return;
            }
            let look = (s.floor_seq != seen_seq).then(|| s.floor.clone()).flatten();
            seen_seq = s.floor_seq;
            let at = look
                .as_ref()
                .and_then(|l| s.history.nearest(l.t_ns))
                .filter(|a| {
                    look.as_ref()
                        .is_some_and(|l| a.t_ns.abs_diff(l.t_ns) <= PAIR_NS)
                });
            (
                s.mode,
                s.goal,
                look,
                at,
                s.robot.as_ref().map(|r| r.started_s),
                s.sent[0],
            )
        };

        let mut slot = core.lock().unwrap_or_else(|p| p.into_inner());
        if mode == proto::NavMode::Off {
            started_s = robot_started.or(started_s);
            if slot.take().is_some() {
                tracing::warn!("navigation off — the map is forgotten");
            }
            hub.lock().step = Step::default();
            continue;
        }
        // Two seconds of slack, as `autod` allows: the start time is derived from two clocks read
        // microseconds apart and rounded, so it may flicker by one.
        let restarted = matches!(
            (robot_started, started_s),
            (Some(now), Some(before)) if now.abs_diff(before) > 2
        );
        if restarted {
            tracing::warn!("robotd restarted — a new odometry, so a new map");
        }
        if slot.is_none() || restarted {
            match Core::new(&params) {
                Ok(c) => {
                    tracing::warn!(
                        ?mode,
                        "navigation on — a new map, its frame where the duck stands"
                    );
                    *slot = Some(c);
                }
                Err(e) => {
                    tracing::error!(error = %e, "Navette refused [nav]'s parameters");
                    hub.lock().step.why = Some(format!("Navette refused [nav]: {e}"));
                    continue;
                }
            }
        }
        if restarted || started_s.is_none() {
            started_s = robot_started;
        }
        let nav = slot.as_mut().expect("made above");
        nav.set_goal(if mode == proto::NavMode::Goto {
            goal
        } else {
            None
        });

        let Some(look) = look else {
            continue;
        };
        let Some(at) = at else {
            hub.lock().step.why = Some(
                "no robot.state within 100 ms of the floor look — is robotd running?".to_owned(),
            );
            continue;
        };
        let stepped = nav.step(&look, &at, v_prev);
        let goal_state = nav.goal_state().to_owned();
        drop(slot);

        let mut s = hub.lock();
        match stepped {
            Ok(None) => {}
            Ok(Some(st)) => {
                let drives = matches!(mode, proto::NavMode::Explore | proto::NavMode::Goto);
                // Only where it stops something: in `watch` nothing walks, and a head looking
                // around maps exactly as well (the map takes the camera's heading).
                let why = if let Some(deg) = st.head_off_deg.filter(|_| drives) {
                    Some(format!(
                        "the head looks {deg:.0}° off the trunk's heading (more than [nav] \
                         max_head_yaw_deg) — mapping, not walking"
                    ))
                } else if mode == proto::NavMode::Goto && goal.is_none() {
                    Some("no goal — nav.goal sets one".to_owned())
                } else {
                    None
                };
                s.step = Step {
                    t_ns: look.t_ns,
                    state: st.out.state.as_str().to_ascii_lowercase(),
                    request: [st.out.v_req, st.out.w_req],
                    finished: st.out.finished,
                    blind_stop: st.out.blind_stop,
                    scan: st.scan,
                    scan_from: Some(st.scan_from),
                    pose: Some(st.pose),
                    goal_state: if mode == proto::NavMode::Goto {
                        goal_state
                    } else {
                        String::new()
                    },
                    want: (drives && why.is_none()).then_some(Want {
                        v: st.out.v,
                        w: st.out.w,
                        t_ns: look.t_ns,
                    }),
                    why,
                };
                tracing::debug!(
                    state = %s.step.state,
                    v = st.out.v,
                    w = st.out.w,
                    v_req = st.out.v_req,
                    w_req = st.out.w_req,
                    cam_h = st.cam_h,
                    "step"
                );
            }
            Err(why) => {
                s.step.why = Some(why);
                s.step.want = None;
            }
        }
        // Each distinct reason once, and its end: a look every 200 ms would otherwise say the same
        // thing five times a second.
        if s.step.why != said {
            match &s.step.why {
                Some(why) => tracing::warn!(why = %why, "not navigating on this look"),
                None => tracing::info!(state = %s.step.state, "navigating"),
            }
            said = s.step.why.clone();
        }
    }
}
