//! The ducks this duck has met: who they are, how often they met, and what is happening with them
//! now — one arriving, a friend coming nearer, one leaving.
//!
//! Other ducks are known by the beacon id they put on the air (`robot.state`'s `ducks`, from
//! `[social] presence` or a chorale), the same id for the same duck every day. Pure: the brain feeds
//! it what was heard each tick with its clock and the wall clock, and acts on what it says; `main.rs`
//! keeps [`Ducks::known`] in a file so a friend is still a friend after a restart.
//!
//! **A meeting** is a duck heard after [`APART_S`] without it, or for the first time. **A friend**
//! is one met [`FRIEND_MEETINGS`] times, or with [`FRIEND_S`] spent together. **Gone** is not heard
//! for [`GONE_S`] — on top of the 20 s `robotd` already waits, because Bluetooth discovery is lossy
//! and a duck behind a sofa is not a duck that left.

use std::collections::{BTreeMap, VecDeque};

use serde::{Deserialize, Serialize};

/// Apart this long, seconds of wall clock, and hearing it again is meeting it again.
pub const APART_S: u64 = 600;
/// Met this many times, a duck is a friend.
pub const FRIEND_MEETINGS: u32 = 3;
/// Or this long together, seconds.
pub const FRIEND_S: f64 = 600.0;
/// Not heard for this long, by the brain's clock, a duck has left.
pub const GONE_S: f64 = 40.0;
/// A visit this short ends without anybody noticing it ended.
pub const STAYED_S: f64 = 60.0;
/// A friend's signal climbing this much within [`NEARING_WINDOW_S`] is a friend coming closer, dB.
pub const NEARING_DB: i16 = 10;
pub const NEARING_WINDOW_S: f64 = 10.0;
/// And only once it is this strong: a rise far away is the radio, not a duck walking over, dBm.
pub const NEARING_FROM_DBM: i16 = -72;

/// What the duck remembers of another, kept between runs.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Known {
    /// Meetings, this one included once it started.
    pub met: u32,
    /// Time spent together, seconds.
    pub together_s: f64,
    /// When it was last heard, seconds since the epoch.
    pub last_unix: u64,
}

impl Known {
    pub fn friend(&self) -> bool {
        self.met >= FRIEND_MEETINGS || self.together_s >= FRIEND_S
    }
}

/// A duck heard this tick: its id, and how strong its signal was, dBm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heard {
    pub id: u16,
    pub rssi: Option<i16>,
    /// It would sing: in a chorale, or waiting for one.
    pub willing: bool,
}

/// What changed with the ducks around.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Event {
    /// A duck arrived. `first`: never met before. `friend`: one it knows well.
    Met { id: u16, first: bool, friend: bool },
    /// A friend already around is coming closer.
    Nearing { id: u16 },
    /// A duck that had been around a while has gone.
    Left { id: u16, friend: bool },
}

/// A duck around now.
#[derive(Debug, Clone)]
struct Here {
    since: f64,
    last: f64,
    /// Its signal over the last [`NEARING_WINDOW_S`]: brain clock, dBm.
    rssi: VecDeque<(f64, i16)>,
    told_nearing: bool,
}

#[derive(Debug, Default)]
pub struct Ducks {
    known: BTreeMap<u16, Known>,
    here: BTreeMap<u16, Here>,
    /// Something worth writing down changed since [`Ducks::take_dirty`].
    dirty: bool,
}

impl Ducks {
    pub fn new(known: BTreeMap<u16, Known>) -> Self {
        Self {
            known,
            ..Self::default()
        }
    }

    /// Everything remembered, for the file.
    pub fn known(&self) -> &BTreeMap<u16, Known> {
        &self.known
    }

    /// Whether [`Ducks::known`] changed since last asked.
    pub fn take_dirty(&mut self) -> bool {
        std::mem::take(&mut self.dirty)
    }

    /// The duck around with the strongest signal, and what is known of it.
    pub fn nearest(&self) -> Option<(u16, &Known)> {
        let rssi = |h: &Here| h.rssi.back().map_or(i16::MIN, |(_, r)| *r);
        let (id, _) = self.here.iter().max_by_key(|(_, h)| rssi(h))?;
        Some((*id, self.known.get(id)?))
    }

    /// Whether a friend is around now.
    pub fn friend_around(&self) -> bool {
        self.here
            .keys()
            .any(|id| self.known.get(id).is_some_and(Known::friend))
    }

    /// One tick: the ducks heard, at the brain's `clock` and the wall clock's `unix` seconds.
    pub fn step(&mut self, clock: f64, unix: u64, heard: &[Heard]) -> Vec<Event> {
        let mut events = Vec::new();
        for h in heard {
            let known = self.known.entry(h.id).or_default();
            if let std::collections::btree_map::Entry::Vacant(slot) = self.here.entry(h.id) {
                // A meeting, unless it was here a moment ago and only dropped off the radio.
                let first = known.met == 0;
                if first || unix.saturating_sub(known.last_unix) >= APART_S {
                    let friend = known.friend();
                    known.met += 1;
                    events.push(Event::Met {
                        id: h.id,
                        first,
                        friend,
                    });
                }
                slot.insert(Here {
                    since: clock,
                    last: clock,
                    rssi: VecDeque::new(),
                    told_nearing: false,
                });
                self.dirty = true;
            }
            known.last_unix = unix;
            let friend = known.friend();
            let Some(here) = self.here.get_mut(&h.id) else {
                continue;
            };
            here.last = clock;
            if let Some(rssi) = h.rssi {
                here.rssi.push_back((clock, rssi));
                while here
                    .rssi
                    .front()
                    .is_some_and(|(t, _)| clock - t > NEARING_WINDOW_S)
                {
                    here.rssi.pop_front();
                }
                let low = here.rssi.iter().map(|(_, r)| *r).min().unwrap_or(rssi);
                if friend
                    && !here.told_nearing
                    && rssi >= NEARING_FROM_DBM
                    && rssi - low >= NEARING_DB
                {
                    here.told_nearing = true;
                    events.push(Event::Nearing { id: h.id });
                }
            }
        }
        let gone: Vec<u16> = self
            .here
            .iter()
            .filter(|(_, h)| clock - h.last > GONE_S)
            .map(|(id, _)| *id)
            .collect();
        for id in gone {
            let Some(here) = self.here.remove(&id) else {
                continue;
            };
            let stayed = here.last - here.since;
            let known = self.known.entry(id).or_default();
            let was_friend = known.friend();
            known.together_s += stayed;
            self.dirty = true;
            if stayed >= STAYED_S {
                events.push(Event::Left {
                    id,
                    friend: was_friend || known.friend(),
                });
            }
        }
        events
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heard(id: u16, rssi: i16) -> Heard {
        Heard {
            id,
            rssi: Some(rssi),
            willing: false,
        }
    }

    /// Run `secs` hearing `ids` each second, from `clock` and `unix`; the events, in order.
    fn run(
        d: &mut Ducks,
        clock: &mut f64,
        unix: &mut u64,
        secs: u32,
        ids: &[(u16, i16)],
    ) -> Vec<Event> {
        let mut out = Vec::new();
        for _ in 0..secs {
            let h: Vec<_> = ids.iter().map(|(id, r)| heard(*id, *r)).collect();
            out.extend(d.step(*clock, *unix, &h));
            *clock += 1.0;
            *unix += 1;
        }
        out
    }

    /// A stranger the first time; met again after a while apart, and a friend by the third meeting.
    /// Dropping off the radio for a moment is no new meeting.
    #[test]
    fn a_stranger_becomes_a_friend() {
        let mut d = Ducks::default();
        let (mut clock, mut unix) = (0.0, 1_000_000);
        let first = run(&mut d, &mut clock, &mut unix, 90, &[(7, -60)]);
        assert_eq!(
            first,
            [Event::Met {
                id: 7,
                first: true,
                friend: false
            }]
        );
        // Away 20 s, back: the same visit.
        assert!(run(&mut d, &mut clock, &mut unix, 20, &[]).is_empty());
        assert!(run(&mut d, &mut clock, &mut unix, 30, &[(7, -60)]).is_empty());
        // Gone for good, and the visit was long enough to notice.
        let left = run(&mut d, &mut clock, &mut unix, 50, &[]);
        assert_eq!(
            left,
            [Event::Left {
                id: 7,
                friend: false
            }]
        );
        unix += APART_S;
        let again = run(&mut d, &mut clock, &mut unix, 5, &[(7, -60)]);
        assert_eq!(
            again,
            [Event::Met {
                id: 7,
                first: false,
                friend: false
            }]
        );
        run(&mut d, &mut clock, &mut unix, 50, &[]);
        unix += APART_S;
        run(&mut d, &mut clock, &mut unix, 5, &[(7, -60)]);
        run(&mut d, &mut clock, &mut unix, 50, &[]);
        unix += APART_S;
        let fourth = run(&mut d, &mut clock, &mut unix, 5, &[(7, -60)]);
        assert_eq!(
            fourth,
            [Event::Met {
                id: 7,
                first: false,
                friend: true
            }]
        );
        assert_eq!(d.known()[&7].met, 4);
    }

    /// Remembered across a restart: what the file kept is what it knows.
    #[test]
    fn a_friend_is_still_a_friend_after_a_restart() {
        let known = BTreeMap::from([(
            9,
            Known {
                met: 1,
                together_s: FRIEND_S,
                last_unix: 0,
            },
        )]);
        let mut d = Ducks::new(known);
        let met = d.step(0.0, APART_S + 1, &[heard(9, -70)]);
        assert_eq!(
            met,
            [Event::Met {
                id: 9,
                first: false,
                friend: true
            }]
        );
        assert!(d.friend_around());
        assert!(d.take_dirty());
        assert!(!d.take_dirty());
    }

    /// A friend's signal climbing fast and strong is a friend walking over, said once a visit; a
    /// stranger's, or a rise far away, is nothing.
    #[test]
    fn a_friend_coming_closer_is_noticed_once() {
        let friend = Known {
            met: FRIEND_MEETINGS,
            ..Known::default()
        };
        let mut d = Ducks::new(BTreeMap::from([(3, friend)]));
        let (mut clock, mut unix) = (0.0, APART_S * 10);
        run(&mut d, &mut clock, &mut unix, 5, &[(3, -85), (4, -85)]);
        let mut events = Vec::new();
        for r in [-82, -78, -74, -70, -66, -64, -62] {
            events.extend(run(&mut d, &mut clock, &mut unix, 1, &[(3, r), (4, r)]));
        }
        assert_eq!(events, [Event::Nearing { id: 3 }]);
        let again = run(&mut d, &mut clock, &mut unix, 3, &[(3, -85), (4, -85)]);
        let again: Vec<_> = again
            .into_iter()
            .chain(run(&mut d, &mut clock, &mut unix, 1, &[(3, -60)]))
            .collect();
        assert!(again.is_empty(), "{again:?}");
    }
}
