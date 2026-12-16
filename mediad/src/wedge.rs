//! Telling a `webrtcsink` that has stopped taking frames from one that is merely slow.
//!
//! **Why this exists: a console that leaves at the wrong moment deadlocks `webrtcsink`, for good.**
//! Measured on Prod-Surfphit (2026-12-14) and reproduced against `mediad --sim-camera`'s test
//! pattern on a laptop: a consumer that closes its signalling socket a few milliseconds after
//! sending its SDP answer — a reload, a closed tab, the console's own freeze watchdog reconnecting —
//! leaves three threads in a cycle inside the plugin (gst-plugins-rs 1.28.2):
//!
//! - the session's teardown (`finalize_session`) sets its pipeline to NULL, holds that pipeline's
//!   state lock, and waits in `webrtcbin`'s `_quit_pc_loop` for `webrtcbin`'s own thread to end;
//! - that thread is still running the answer's callback (`on_remote_description_set` →
//!   `connect_input_stream` → `gst_bin_sync_children_states`), holding `webrtcsink`'s state lock,
//!   and waits for the pipeline state lock the teardown holds;
//! - everything else that wants `webrtcsink`'s state lock waits behind them for ever: the video
//!   branch's push into the sink — so the camera stopped, the detectors starved and `robotctl
//!   health` said "camera stopped" — and every new session, which never gets an offer.
//!
//! Nothing inside the process can undo it: setting the pipeline to NULL needs the same locks. What
//! can be done here is to keep the camera out of it (the video branch's queue is leaky, see
//! `pipeline`) and to notice, so the daemon exits and systemd (`Restart=always`) brings a working
//! one back a few seconds later instead of a robot that needs a reboot. The real fix belongs in the
//! plugin.
//!
//! **What counts as wedged**: frames keep arriving at the video branch and none has been handed to
//! `webrtcsink` for [`WEDGED_AFTER`]. A camera that stops is not this — that is capture's fault,
//! and restarting `mediad` for it would only hide it — and a sink that has never taken a frame is
//! still starting.

use std::time::{Duration, Instant};

/// How long `webrtcsink` may hold one frame before it counts as wedged.
///
/// Far above anything it does on purpose while holding its lock — building a session's encoder is
/// a few hundred milliseconds on the board — and short enough that a viewer who reconnects finds
/// the robot back.
pub const WEDGED_AFTER: Duration = Duration::from_secs(10);

/// How often the counters are looked at.
pub const CHECK_EVERY: Duration = Duration::from_secs(1);

/// The verdict, fed the two frame counters every [`CHECK_EVERY`].
#[derive(Debug, Default, Clone)]
pub struct Watch {
    fed: u64,
    taken: u64,
    /// Since when frames have kept arriving while none was taken.
    stuck_since: Option<Instant>,
}

impl Watch {
    /// `fed` counts frames that reached the video branch, `taken` the frames it handed to
    /// `webrtcsink`. Answers how long it has been stuck, once that is [`WEDGED_AFTER`] or more.
    pub fn check(&mut self, fed: u64, taken: u64, now: Instant) -> Option<Duration> {
        let arriving = fed != self.fed;
        let moving = taken != self.taken;
        self.fed = fed;
        self.taken = taken;

        // Not armed until the sink has taken a frame, and cleared whenever it takes one — or when
        // nothing arrives, which is the camera's problem rather than the sink's.
        if taken == 0 || moving || !arriving {
            self.stuck_since = None;
            return None;
        }
        let since = *self.stuck_since.get_or_insert(now);
        let stuck = now.duration_since(since);
        (stuck >= WEDGED_AFTER).then_some(stuck)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Feed one check a second; `taken_moves` says whether the sink took a frame that second.
    fn run(watch: &mut Watch, start: Instant, seconds: u64, taken_moves: bool) -> Option<Duration> {
        let mut verdict = None;
        for s in 1..=seconds {
            let fed = watch.fed + 30;
            let taken = watch.taken + u64::from(taken_moves);
            verdict = watch.check(fed, taken, start + Duration::from_secs(s));
        }
        verdict
    }

    #[test]
    fn a_flowing_sink_is_never_wedged() {
        let mut watch = Watch::default();
        assert_eq!(run(&mut watch, Instant::now(), 60, true), None);
    }

    #[test]
    fn a_sink_that_stops_taking_while_frames_arrive_is_wedged_after_the_limit() {
        let start = Instant::now();
        let mut watch = Watch::default();
        run(&mut watch, start, 5, true);
        // The first stuck check starts the clock, so the limit is reached on the eleventh.
        let short = WEDGED_AFTER.as_secs();
        let mut probe = watch.clone();
        assert_eq!(run(&mut probe, start, short, false), None);
        let verdict = run(&mut watch, start, short + 1, false);
        assert_eq!(verdict, Some(WEDGED_AFTER));
    }

    #[test]
    fn a_sink_that_never_took_a_frame_is_starting_not_wedged() {
        let mut watch = Watch::default();
        assert_eq!(run(&mut watch, Instant::now(), 60, false), None);
    }

    #[test]
    fn a_camera_that_stops_is_not_the_sink_s_fault() {
        let start = Instant::now();
        let mut watch = Watch::default();
        run(&mut watch, start, 3, true);
        // Nothing arrives and nothing is taken, for a minute.
        for s in 4..64 {
            let (fed, taken) = (watch.fed, watch.taken);
            assert_eq!(
                watch.check(fed, taken, start + Duration::from_secs(s)),
                None
            );
        }
    }

    #[test]
    fn one_frame_taken_restarts_the_clock() {
        let start = Instant::now();
        let mut watch = Watch::default();
        run(&mut watch, start, 3, true);
        run(&mut watch, start, WEDGED_AFTER.as_secs() - 1, false);
        run(&mut watch, start, 1, true);
        assert_eq!(
            run(&mut watch, start, WEDGED_AFTER.as_secs() - 1, false),
            None
        );
    }
}
