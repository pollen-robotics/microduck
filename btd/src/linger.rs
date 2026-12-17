//! When to hang up on an LE central that stays connected without a session.
//!
//! The robot advertises as connectable only once no LE central is connected (`bluez`'s reconcile
//! loop says why), so a central that keeps its link keeps the robot busy. This decides when to end
//! that. Generic over the address and free of BlueZ, so it is tested on any host.

use std::collections::{HashMap, HashSet};
use std::hash::Hash;
use std::time::Duration;

use tokio::time::Instant;

/// The two limits: `fresh` for a central that has not had a session on this link yet, `after` for
/// one whose session ended while its link stayed up.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    pub fresh: Duration,
    pub after: Duration,
}

/// The connected `centrals` to hang up on at `now`.
///
/// `lingering` holds when each was first seen connected without a session; `ended` the ones whose
/// session ended on this link. Both are pruned of centrals no longer connected, so an address that
/// reconnects starts over as a fresh one. A central that is returned is dropped from `lingering`,
/// so a hang-up that fails is retried after another full limit rather than every tick.
pub fn due_for_hang_up<A: Copy + Eq + Hash>(
    centrals: &[A],
    lingering: &mut HashMap<A, Instant>,
    ended: &mut HashSet<A>,
    limits: Limits,
    now: Instant,
) -> Vec<A> {
    lingering.retain(|address, _| centrals.contains(address));
    ended.retain(|address| centrals.contains(address));
    let mut due = Vec::new();
    for &address in centrals {
        let since = *lingering.entry(address).or_insert(now);
        let limit = if ended.contains(&address) {
            limits.after
        } else {
            limits.fresh
        };
        if now.duration_since(since) >= limit {
            lingering.remove(&address);
            due.push(address);
        }
    }
    due
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: Limits = Limits {
        fresh: Duration::from_secs(60),
        after: Duration::from_secs(5),
    };

    fn run(
        centrals: &[u8],
        lingering: &mut HashMap<u8, Instant>,
        ended: &mut HashSet<u8>,
        now: Instant,
    ) -> Vec<u8> {
        due_for_hang_up(centrals, lingering, ended, LIMITS, now)
    }

    #[test]
    fn a_fresh_central_gets_the_full_minute() {
        let t0 = Instant::now();
        let (mut lingering, mut ended) = (HashMap::new(), HashSet::new());
        assert!(run(&[1], &mut lingering, &mut ended, t0).is_empty());
        assert!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(59)
            )
            .is_empty()
        );
        assert_eq!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(60)
            ),
            vec![1]
        );
    }

    #[test]
    fn a_central_whose_session_ended_gets_seconds() {
        let t0 = Instant::now();
        let (mut lingering, mut ended) = (HashMap::new(), HashSet::from([1]));
        assert!(run(&[1], &mut lingering, &mut ended, t0).is_empty());
        assert!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(4)
            )
            .is_empty()
        );
        assert_eq!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(5)
            ),
            vec![1]
        );
    }

    #[test]
    fn each_central_has_its_own_clock() {
        let t0 = Instant::now();
        let (mut lingering, mut ended) = (HashMap::new(), HashSet::new());
        run(&[1], &mut lingering, &mut ended, t0);
        // 2's session ends while it is connected, which is the only time btd marks one.
        ended.insert(2);
        run(
            &[1, 2],
            &mut lingering,
            &mut ended,
            t0 + Duration::from_secs(56),
        );
        // 2 is due at 61 s, 1 at 60 s: neither waits for the other.
        assert_eq!(
            run(
                &[1, 2],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(60)
            ),
            vec![1]
        );
        assert_eq!(
            run(
                &[2],
                &mut lingering,
                &mut ended,
                t0 + Duration::from_secs(61)
            ),
            vec![2]
        );
    }

    #[test]
    fn a_central_that_left_starts_over_as_fresh() {
        let t0 = Instant::now();
        let (mut lingering, mut ended) = (HashMap::new(), HashSet::from([1]));
        run(&[1], &mut lingering, &mut ended, t0);
        run(&[], &mut lingering, &mut ended, t0 + Duration::from_secs(1));
        assert!(ended.is_empty());
        let back = t0 + Duration::from_secs(2);
        run(&[1], &mut lingering, &mut ended, back);
        assert!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                back + Duration::from_secs(10)
            )
            .is_empty()
        );
    }

    #[test]
    fn a_failed_hang_up_is_retried_after_another_limit_not_every_tick() {
        let t0 = Instant::now();
        let (mut lingering, mut ended) = (HashMap::new(), HashSet::from([1]));
        run(&[1], &mut lingering, &mut ended, t0);
        let first = t0 + Duration::from_secs(5);
        assert_eq!(run(&[1], &mut lingering, &mut ended, first), vec![1]);
        let tick = first + Duration::from_millis(100);
        assert!(run(&[1], &mut lingering, &mut ended, tick).is_empty());
        assert_eq!(
            run(
                &[1],
                &mut lingering,
                &mut ended,
                tick + Duration::from_secs(5)
            ),
            vec![1]
        );
    }
}
