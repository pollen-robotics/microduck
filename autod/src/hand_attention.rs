//! Hands: which of the hands in view the duck watches, and when open hands call it over.
//! `docs/design/autonomous.md` §4 "Hands" is the reasoning; this is the mechanism.
//!
//! [`crate::attention`] picks what to look at — a person, a duck, something that moved. When a
//! person shows their hands (`media.detect`'s `hand`, with `[autonomous] hands`), this picks **one**
//! of them, and the head goes from the person to that hand and back the way an animal's would:
//!
//! - **Intent, not presence.** Each hand earns intent from what it does: held out low toward the
//!   duck, coming nearer, open or pointing, moving. A hand resting on a knee earns little, so the
//!   duck does not stare at hands for being hands.
//! - **One at a time, and sticky.** The hand being watched keeps the duck unless another shows
//!   clearly more intent ([`SWITCH_FACTOR`], [`SWITCH_MARGIN`]) for a while ([`DWELL_S`]), and not
//!   before it has been watched for [`MIN_HOLD_S`]. A hand lost for a moment is waited for
//!   ([`LOST_GRACE_S`]): the detector misses frames, and a duck whose eyes jump at every miss looks
//!   broken, not alive.
//! - **Eased.** What the head is aimed at glides toward the watched hand ([`GAZE_TAU_S`]), so a
//!   switch between two hands is a turn of the head, not a cut.
//! - **A call.** Open hands held out low, near enough, for [`CALL_HOLD_S`] — the gesture people
//!   make to a pet — is [`HandFocus::calling`], once; the brain goes over as it does to a voice.
//! - **The circle game.** Thumb and index in a ring, seen for [`CIRCLE_HOLD_S`]: the duck looked,
//!   so it lost ([`HandAttention::fooled`]). Once per ring made.
//!
//! Pure, like the rest of the brain: hands in, a focus out.

use duck_ipc_proto as proto;
use kinematics::head::HeadFk;

use crate::attention::At;

/// Wrist to middle finger's root on an adult hand, metres: what turns a palm's size in the picture
/// into a distance.
const PALM_M: f64 = 0.09;
/// Nothing is placed nearer or farther than this: a palm that size is a misread.
const RANGE_M: (f64, f64) = (0.12, 3.5);
/// A sighting continues a track within this distance, growing while the track is unseen.
const GATE_M: f64 = 0.25;
const GATE_PER_S: f64 = 0.6;
/// A track not seen for this long is gone.
const FORGET_S: f64 = 1.5;
/// Intent follows what a hand does with this time constant: a single look's pose does not move it.
const INTENT_TAU_S: f64 = 0.6;
/// And drains with this one while the hand is not seen.
const UNSEEN_TAU_S: f64 = 0.8;
/// A hand's distance and speed are smoothed with this share of each look.
const SMOOTH: f64 = 0.5;
/// Lower than this in the trunk's frame, a hand is held out at the duck's height — reaching to it.
/// A standing person's hanging hands are ~0.6 m up; resting on a sofa's seat, ~0.35.
const LOW_Z_M: f64 = 0.3;
/// Coming nearer at this speed is all the approach intent there is.
const APPROACH_MPS: f64 = 0.4;
/// Moving faster than this is a hand doing something — a wave, a beckon.
const MOVING_MPS: f64 = 0.25;
/// A hand is looked at once it has been seen this many times and shows this much intent.
const CONFIRM: u32 = 2;
const START_INTENT: f64 = 0.35;
/// Below this the watched hand is let go.
const MIN_INTENT: f64 = 0.15;
/// Another hand takes over only with this much more intent, by ratio and by margin, held for
/// [`DWELL_S`], once the watched one has had [`MIN_HOLD_S`].
pub const SWITCH_FACTOR: f64 = 1.5;
pub const SWITCH_MARGIN: f64 = 0.15;
pub const DWELL_S: f64 = 0.8;
pub const MIN_HOLD_S: f64 = 1.2;
/// The watched hand, not seen, is waited for this long before the duck lets it go.
pub const LOST_GRACE_S: f64 = 1.0;
/// The aim glides to the watched hand with this time constant.
pub const GAZE_TAU_S: f64 = 0.4;
/// Open hands, low, nearer than this, held for this long (shorter with both hands): a call.
const CALL_MAX_M: f64 = 2.2;
pub const CALL_HOLD_S: f64 = 1.0;
const CALL_HOLD_BOTH_S: f64 = 0.6;
/// A gap in the open hand this short does not restart the hold: the detector misses looks.
const CALL_GAP_S: f64 = 0.6;
/// One call, then none for this long: time to walk over, and it may be called again.
pub const CALL_AGAIN_S: f64 = 8.0;
/// Two hands this close to each other are held out together, and a hand this close to where they
/// were is still theirs.
const TOGETHER_M: f64 = 0.6;
/// A hand not seen for this long is not where the hands are now.
const THERE_S: f64 = 0.5;

/// The circle game: the ring seen this many times and for this long, no gap longer than
/// [`CIRCLE_GAP_S`], nearer than this.
const CIRCLE_LOOKS: u32 = 3;
pub const CIRCLE_HOLD_S: f64 = 0.5;
const CIRCLE_GAP_S: f64 = 0.6;
const CIRCLE_MAX_M: f64 = 2.5;

/// The finger gun: aimed for this many looks and this long, nearer than this, and gone after this
/// long unseen. The hand jumping up this much from one look to the next is the recoil: as an angle, at the
/// distance it had, since a gun into the lens reads nearer and farther from look to look.
const GUN_LOOKS: u32 = 3;
const GUN_HOLD_S: f64 = 0.4;
const GUN_MAX_M: f64 = 2.5;
const GUN_GONE_S: f64 = 1.0;
const GUN_KICK_M: f64 = 0.10;
const GUN_KICK_S: f64 = 0.6;
const EYE_Z_M: f64 = 0.10;

/// What the fingers make, as `mediad` says it ([`proto::SeenHand::pose`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pose {
    Open,
    Point,
    ThumbUp,
    ThumbDown,
    Fist,
    /// Thumb and index in a ring.
    Circle,
    /// A finger gun aimed at the duck, and one with its thumb dropped.
    Gun,
    Bang,
    Other,
}

impl Pose {
    pub fn of(name: &str) -> Self {
        match name {
            "open" => Self::Open,
            "point" => Self::Point,
            "thumb_up" => Self::ThumbUp,
            "thumb_down" => Self::ThumbDown,
            "fist" => Self::Fist,
            "circle" => Self::Circle,
            "gun" => Self::Gun,
            "bang" => Self::Bang,
            _ => Self::Other,
        }
    }

    /// How much a hand making this shape is addressing somebody.
    fn intent(self) -> f64 {
        match self {
            Self::Point | Self::Circle | Self::Gun | Self::Bang => 0.45,
            Self::Open => 0.4,
            Self::ThumbUp | Self::ThumbDown => 0.35,
            Self::Other => 0.15,
            Self::Fist => 0.1,
        }
    }
}

/// One hand seen, placed.
#[derive(Debug, Clone, PartialEq)]
pub struct HandSighting {
    /// Where the palm is, odometry frame `[x, y]`, and how high, trunk frame.
    pub xy: [f64; 2],
    pub z: f64,
    pub pose: Pose,
}

/// The hand to look at.
#[derive(Debug, Clone, PartialEq)]
pub struct HandFocus {
    pub id: u32,
    /// Where to aim: odometry `[x, y]` and trunk-frame height, eased toward the watched hand.
    pub xy: [f64; 2],
    pub z: f64,
    /// The watched hand's intent, 0..~1.
    pub intent: f64,
    pub pose: Pose,
    /// Open hands held out to it: come here. True on the one tick the call is made.
    pub calling: bool,
    /// Off the nose, radians, +left, and how far, of the hand itself.
    pub bearing: f64,
    pub dist_m: f64,
}

/// A look's hands, placed from where the head was: the direction of the palm's middle, out to
/// the distance its size gives.
pub fn place(fk: &HeadFk, seen: &proto::ObjectsSeen, at: &At) -> Vec<HandSighting> {
    seen.objects
        .iter()
        .filter_map(|o| {
            let hand = o.hand.as_ref()?;
            let (wrist, middle) = (hand.rays.first()?, hand.rays.get(9)?);
            let angle = angle_between(*wrist, *middle);
            if !(angle.is_finite() && angle > 1e-3) || !o.ray.iter().all(|v| v.is_finite()) {
                return None;
            }
            let range = (PALM_M / angle).clamp(RANGE_M.0, RANGE_M.1);
            let (xy, z) = place_at_range(fk, o.ray, range, at);
            Some(HandSighting {
                xy,
                z,
                pose: Pose::of(&hand.pose),
            })
        })
        .collect()
}

/// The angle between two camera rays `[x, y]` (`z` = 1).
fn angle_between(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (na, nb) = (
        (a[0] * a[0] + a[1] * a[1] + 1.0).sqrt(),
        (b[0] * b[0] + b[1] * b[1] + 1.0).sqrt(),
    );
    let cos = (a[0] * b[0] + a[1] * b[1] + 1.0) / (na * nb);
    cos.clamp(-1.0, 1.0).acos()
}

/// A camera ray out to `range_m` along it: odometry `[x, y]` and trunk-frame height.
fn place_at_range(fk: &HeadFk, ray: [f64; 2], range_m: f64, at: &At) -> ([f64; 2], f64) {
    let cam = fk.camera_in_trunk_cv2(at.head);
    let level = kinematics::tof::level_from_gravity(at.gravity);
    let pos = level.rotate(cam.pos);
    let v = (level * cam.quat).rotate([ray[0], ray[1], 1.0]);
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let p = [
        pos[0] + range_m * v[0] / n,
        pos[1] + range_m * v[1] / n,
        pos[2] + range_m * v[2] / n,
    ];
    let (s, c) = at.pose[2].sin_cos();
    (
        [
            at.pose[0] + c * p[0] - s * p[1],
            at.pose[1] + s * p[0] + c * p[1],
        ],
        p[2],
    )
}

#[derive(Debug, Clone)]
struct Track {
    id: u32,
    xy: [f64; 2],
    z: f64,
    pose: Pose,
    seen_s: f64,
    hits: u32,
    /// Distance from the duck, smoothed, and how fast it shrinks (m/s, + = coming nearer).
    dist: f64,
    closing: f64,
    /// How fast it moves, smoothed, m/s.
    speed: f64,
    intent: f64,
    /// Since when it has been held out open and low; the last look that said so.
    open_low_since: Option<f64>,
    open_low_at: f64,
    circle: Ring,
    gun: Gun,
}

/// A ring being shown by one hand.
#[derive(Debug, Clone, Copy, Default)]
struct Ring {
    since: f64,
    at: f64,
    looks: u32,
    /// Already answered: a ring held on is one joke.
    told: bool,
}

impl Ring {
    fn look(&mut self, now: f64, shown: bool) {
        if self.looks > 0 && now - self.at > CIRCLE_GAP_S {
            *self = Self::default();
        }
        if shown {
            if self.looks == 0 {
                self.since = now;
            }
            self.at = now;
            self.looks += 1;
        }
    }

    fn due(&self) -> bool {
        !self.told && self.looks >= CIRCLE_LOOKS && self.at - self.since >= CIRCLE_HOLD_S
    }
}

/// A finger gun held by one hand.
#[derive(Debug, Clone, Copy, Default)]
struct Gun {
    since: f64,
    at: f64,
    looks: u32,
    /// How many of those had the thumb up: a gun has to be cocked to fire.
    cocked: u32,
    z: f64,
    dist: f64,
    fired: bool,
    /// Already answered.
    told: bool,
}

impl Gun {
    fn look(&mut self, now: f64, pose: Pose, z: f64, dist: f64) {
        if self.looks > 0 && now - self.at > GUN_GONE_S {
            *self = Self::default();
        }
        if matches!(pose, Pose::Gun | Pose::Bang) {
            if self.looks == 0 {
                self.since = now;
            }
            self.fired |= pose == Pose::Bang && self.cocked >= 2 || self.kicked(now, z, dist);
            self.cocked += u32::from(pose == Pose::Gun);
            self.looks += 1;
            self.at = now;
            self.z = z;
            self.dist = dist;
        } else if self.kicked(now, z, dist) {
            // Kicked up, the fingers point at the ceiling and it is no gun to look at.
            self.fired = true;
            self.at = now;
        }
    }

    fn kicked(&self, now: f64, z: f64, dist: f64) -> bool {
        // Seen from the camera, about this far above the trunk's middle.
        let slope = |z: f64, dist: f64| (z - EYE_Z_M) / dist.max(0.1);
        self.looks >= GUN_LOOKS
            && now - self.at <= GUN_KICK_S
            && (slope(z, dist) - slope(self.z, self.dist)) * self.dist > GUN_KICK_M
    }

    fn due(&self) -> bool {
        !self.told && self.looks >= GUN_LOOKS && self.at - self.since >= GUN_HOLD_S
    }
}

/// What a gun the duck has been told of is doing now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Barrel {
    /// Still aimed, from here: odometry `[x, y]` and trunk-frame height.
    Aimed([f64; 2], f64),
    Fired,
    /// Lowered, or out of sight.
    Gone,
}

impl Track {
    /// What this look says about the hand's intent, before smoothing.
    fn raw_intent(&self) -> f64 {
        let mut v = self.pose.intent();
        if self.z < LOW_Z_M {
            v += 0.25;
        }
        v += 0.3 * (self.closing / APPROACH_MPS).clamp(0.0, 1.0);
        // Nearer is more: full at 0.4 m, nothing from 1.6 m.
        v += 0.2 * (1.0 - (self.dist - 0.4) / 1.2).clamp(0.0, 1.0);
        if self.speed > MOVING_MPS {
            v += 0.1;
        }
        v
    }

    fn open_low(&self, now: f64) -> bool {
        self.open_low_since.is_some() && now - self.open_low_at <= CALL_GAP_S
    }
}

#[derive(Debug, Default)]
pub struct HandAttention {
    tracks: Vec<Track>,
    focus: Option<u32>,
    focus_since: f64,
    /// The hand that would take over, and since when it has.
    challenger: Option<(u32, f64)>,
    /// Where the head is aimed: eased toward the watched hand.
    gaze: Option<([f64; 2], f64)>,
    next_id: u32,
    call_after: f64,
}

impl HandAttention {
    /// Fold in a look's hands, at behaviour time `now`, the duck at `pose`.
    pub fn observe(&mut self, sightings: &[HandSighting], now: f64, pose: [f64; 3]) {
        let dist = |xy: [f64; 2]| (xy[0] - pose[0]).hypot(xy[1] - pose[1]);
        let mut taken: Vec<u32> = Vec::new();
        for s in sightings {
            let best = self
                .tracks
                .iter_mut()
                .filter(|t| !taken.contains(&t.id))
                .map(|t| {
                    let d = (t.xy[0] - s.xy[0])
                        .hypot(t.xy[1] - s.xy[1])
                        .hypot(t.z - s.z);
                    (d, t)
                })
                .filter(|(d, t)| *d <= GATE_M + GATE_PER_S * (now - t.seen_s).max(0.0))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match best {
                Some((moved, t)) => {
                    let dt = (now - t.seen_s).max(1e-3);
                    let d = dist(s.xy);
                    t.closing += SMOOTH * ((t.dist - d) / dt - t.closing);
                    t.speed += SMOOTH * (moved / dt - t.speed);
                    t.dist += SMOOTH * (d - t.dist);
                    t.xy = s.xy;
                    t.z = s.z;
                    t.pose = s.pose;
                    t.seen_s = now;
                    t.hits += 1;
                    let k = 1.0 - (-dt / INTENT_TAU_S).exp();
                    t.intent += k * (t.raw_intent() - t.intent);
                    taken.push(t.id);
                }
                None => {
                    self.next_id += 1;
                    let mut t = Track {
                        id: self.next_id,
                        xy: s.xy,
                        z: s.z,
                        pose: s.pose,
                        seen_s: now,
                        hits: 1,
                        dist: dist(s.xy),
                        closing: 0.0,
                        speed: 0.0,
                        intent: 0.0,
                        open_low_since: None,
                        open_low_at: f64::NEG_INFINITY,
                        circle: Ring::default(),
                        gun: Gun::default(),
                    };
                    // A new hand starts at half of what it shows: one look is not yet intent.
                    t.intent = 0.5 * t.raw_intent();
                    taken.push(t.id);
                    self.tracks.push(t);
                }
            }
            if let Some(t) = self.tracks.iter_mut().find(|t| Some(&t.id) == taken.last()) {
                t.circle
                    .look(now, t.pose == Pose::Circle && t.dist <= CIRCLE_MAX_M);
                if t.dist <= GUN_MAX_M {
                    // This look's own distance: the smoothed one lags the height.
                    t.gun.look(now, t.pose, t.z, dist(t.xy));
                }
                let open_low = t.pose == Pose::Open && t.z < LOW_Z_M && t.dist <= CALL_MAX_M;
                if open_low {
                    if !t.open_low(now) {
                        t.open_low_since = Some(now);
                    }
                    t.open_low_at = now;
                } else if now - t.open_low_at > CALL_GAP_S {
                    t.open_low_since = None;
                }
            }
        }
    }

    /// Somebody made the ring and the duck saw it: where, odometry `[x, y]` and trunk-frame height.
    /// Said once per ring, whether or not the duck is free to answer.
    pub fn fooled(&mut self) -> Option<([f64; 2], f64)> {
        let t = self.tracks.iter_mut().find(|t| t.circle.due())?;
        t.circle.told = true;
        Some((t.xy, t.z))
    }

    /// Somebody is aiming a finger gun at the duck: which hand, and where. Said once per gun.
    pub fn held_up(&mut self) -> Option<(u32, [f64; 2], f64)> {
        let t = self.tracks.iter_mut().find(|t| t.gun.due())?;
        t.gun.told = true;
        Some((t.id, t.xy, t.z))
    }

    /// A hand making a gun now: a head snapping round to it can have the tracker take it for a new one.
    pub fn another_gun(&self, now: f64) -> Option<u32> {
        self.tracks
            .iter()
            .filter(|t| t.gun.looks > 0 && now - t.gun.at <= GUN_GONE_S)
            .max_by(|a, b| a.gun.at.total_cmp(&b.gun.at))
            .map(|t| t.id)
    }

    /// What the gun in hand `id` is doing at `now`.
    pub fn barrel(&self, id: u32, now: f64) -> Barrel {
        match self.tracks.iter().find(|t| t.id == id) {
            Some(t) if t.gun.fired => Barrel::Fired,
            // The hand still there and not opened counts too: its fingers come and go from look to look.
            Some(t)
                if t.gun.looks > 0
                    && now - t.seen_s <= GUN_GONE_S
                    && (now - t.gun.at <= GUN_GONE_S || t.pose != Pose::Open) =>
            {
                Barrel::Aimed(t.xy, t.z)
            }
            _ => Barrel::Gone,
        }
    }

    /// Where the low hands around `near` are now, odometry `[x, y]`: the middle of them. Whatever
    /// their fingers do: walked up to, hands turn, close and beckon.
    pub fn held_out(&self, near: [f64; 2], now: f64) -> Option<[f64; 2]> {
        let there: Vec<[f64; 2]> = self
            .tracks
            .iter()
            .filter(|t| now - t.seen_s <= THERE_S && t.hits >= CONFIRM && t.z < LOW_Z_M + 0.1)
            .map(|t| t.xy)
            .filter(|p| (p[0] - near[0]).hypot(p[1] - near[1]) <= TOGETHER_M)
            .collect();
        let n = there.len() as f64;
        (n > 0.0).then_some([
            there.iter().map(|p| p[0]).sum::<f64>() / n,
            there.iter().map(|p| p[1]).sum::<f64>() / n,
        ])
    }

    /// Forget every hand: a new session, or the duck was carried.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Advance by `dt` at behaviour time `now`, from `pose`: the hand to look at, if any.
    pub fn step(&mut self, dt: f64, now: f64, pose: [f64; 3]) -> Option<HandFocus> {
        self.tracks.retain(|t| now - t.seen_s <= FORGET_S);
        for t in &mut self.tracks {
            if now - t.seen_s > 0.3 {
                t.intent *= (-dt / UNSEEN_TAU_S).exp();
            }
        }
        // The watched hand, while it is still there or only just lost.
        let current = self
            .focus
            .and_then(|id| self.tracks.iter().find(|t| t.id == id))
            .filter(|t| now - t.seen_s <= LOST_GRACE_S && t.intent >= MIN_INTENT)
            .map(|t| (t.id, t.intent));
        let best = self
            .tracks
            .iter()
            .filter(|t| t.hits >= CONFIRM && Some(t.id) != current.map(|c| c.0))
            .filter(|t| now - t.seen_s <= 0.5)
            .map(|t| (t.id, t.intent))
            .max_by(|a, b| a.1.total_cmp(&b.1));
        let next = match (current, best) {
            (Some(cur), Some(b)) => {
                let clearly = b.1 > SWITCH_FACTOR * cur.1 && b.1 - cur.1 > SWITCH_MARGIN;
                if clearly {
                    let since = match self.challenger {
                        Some((id, since)) if id == b.0 => since,
                        _ => now,
                    };
                    self.challenger = Some((b.0, since));
                    let dwelt = now - since >= DWELL_S;
                    let held = now - self.focus_since >= MIN_HOLD_S;
                    if dwelt && held {
                        Some(b.0)
                    } else {
                        Some(cur.0)
                    }
                } else {
                    self.challenger = None;
                    Some(cur.0)
                }
            }
            (Some(cur), None) => {
                self.challenger = None;
                Some(cur.0)
            }
            (None, b) => {
                self.challenger = None;
                b.filter(|b| b.1 >= START_INTENT).map(|b| b.0)
            }
        };
        if next != self.focus {
            self.focus_since = now;
            self.challenger = None;
            if next.is_some() && self.focus.is_some() {
                tracing::debug!(from = ?self.focus, to = ?next, "hands: watching the other hand");
            }
        }
        self.focus = next;
        let Some(t) = self.tracks.iter().find(|t| Some(t.id) == self.focus) else {
            self.gaze = None;
            return None;
        };
        // The aim glides; a first hand is looked at from where it is, the brain's head easing
        // the rest.
        let k = 1.0 - (-dt / GAZE_TAU_S).exp();
        let gaze = match self.gaze {
            Some((xy, z)) => (
                [xy[0] + k * (t.xy[0] - xy[0]), xy[1] + k * (t.xy[1] - xy[1])],
                z + k * (t.z - z),
            ),
            None => (t.xy, t.z),
        };
        self.gaze = Some(gaze);
        // Both hands held out open count for more than one.
        let both = self
            .tracks
            .iter()
            .filter(|o| o.open_low(now) && now - o.seen_s <= CALL_GAP_S)
            .count()
            >= 2;
        let hold = if both { CALL_HOLD_BOTH_S } else { CALL_HOLD_S };
        let calling = now >= self.call_after
            && t.open_low(now)
            && t.open_low_since.is_some_and(|since| now - since >= hold);
        if calling {
            self.call_after = now + CALL_AGAIN_S;
        }
        let (dx, dy) = (t.xy[0] - pose[0], t.xy[1] - pose[1]);
        Some(HandFocus {
            id: t.id,
            xy: gaze.0,
            z: gaze.1,
            intent: t.intent,
            pose: t.pose,
            calling,
            bearing: crate::brain::wrap_angle(dy.atan2(dx) - pose[2]),
            dist_m: dx.hypot(dy),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hand(x: f64, y: f64, z: f64, pose: Pose) -> HandSighting {
        HandSighting {
            xy: [x, y],
            z,
            pose,
        }
    }

    /// `secs` of 50 Hz ticks with a look every 0.2 s (5 Hz) at `sightings(t)`.
    fn run(
        a: &mut HandAttention,
        from: f64,
        secs: f64,
        sightings: impl Fn(f64) -> Vec<HandSighting>,
    ) -> Vec<Option<HandFocus>> {
        let mut out = Vec::new();
        for k in 0..(secs * 50.0) as usize {
            let now = from + k as f64 * 0.02;
            if k % 10 == 0 {
                a.observe(&sightings(now), now, [0.0; 3]);
            }
            out.push(a.step(0.02, now, [0.0; 3]));
        }
        out
    }

    fn ids(out: &[Option<HandFocus>]) -> Vec<u32> {
        let mut v: Vec<u32> = out.iter().flatten().map(|f| f.id).collect();
        v.dedup();
        v
    }

    /// Hands at someone's sides earn no look: being a hand is not intent.
    #[test]
    fn idle_hands_are_not_watched() {
        let mut a = HandAttention::default();
        let out = run(&mut a, 0.0, 4.0, |_| {
            vec![
                hand(1.4, 0.3, 0.6, Pose::Other),
                hand(1.4, -0.3, 0.6, Pose::Fist),
            ]
        });
        assert!(out.iter().all(Option::is_none));
    }

    /// Two hands showing about the same intent: the duck keeps the one it picked, through the
    /// detector missing it now and then.
    #[test]
    fn it_does_not_jump_between_similar_hands() {
        let mut a = HandAttention::default();
        let out = run(&mut a, 0.0, 8.0, |t| {
            let mut v = Vec::new();
            // The left one drops out every third look; the right one shows slightly more.
            if ((t * 5.0).round() as i64) % 3 != 0 {
                v.push(hand(0.8, 0.25, 0.25, Pose::Open));
            }
            v.push(hand(0.8, -0.25, 0.25, Pose::Point));
            v
        });
        assert_eq!(ids(&out).len(), 1, "{:?}", ids(&out));
    }

    /// A hand that clearly shows more intent takes over — after the dwell, not at once.
    #[test]
    fn a_clearly_more_intent_hand_takes_over_after_a_dwell() {
        let mut a = HandAttention::default();
        // The left hand alone, open and low, for 3 s.
        let first = run(&mut a, 0.0, 3.0, |_| vec![hand(1.0, 0.3, 0.25, Pose::Open)]);
        let left = first.last().unwrap().as_ref().unwrap().id;
        // Then it sinks to a resting fist, and the right one reaches out, open and low.
        let rest = |_t: f64| {
            vec![
                hand(1.0, 0.3, 0.5, Pose::Fist),
                hand(0.6, -0.3, 0.2, Pose::Open),
            ]
        };
        let second = run(&mut a, 3.0, 4.0, rest);
        let switched_at = second
            .iter()
            .position(|f| f.as_ref().is_some_and(|f| f.id != left))
            .expect("the reaching hand is watched");
        // Not before the intent has built and the dwell has passed.
        assert!(switched_at as f64 * 0.02 >= DWELL_S, "{switched_at}");
        assert_eq!(
            ids(&second).len(),
            2,
            "one switch, no flicker: {:?}",
            ids(&second)
        );
    }

    /// A switch is a glide: the aim never jumps from one hand to the other.
    #[test]
    fn the_aim_glides_between_hands() {
        let mut a = HandAttention::default();
        run(&mut a, 0.0, 3.0, |_| vec![hand(1.0, 0.4, 0.25, Pose::Open)]);
        let out = run(&mut a, 3.0, 5.0, |_| {
            vec![
                hand(1.0, 0.4, 0.6, Pose::Fist),
                hand(0.6, -0.4, 0.2, Pose::Open),
            ]
        });
        let ys: Vec<f64> = out.iter().flatten().map(|f| f.xy[1]).collect();
        let biggest = ys
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .fold(0.0, f64::max);
        // 0.8 m apart; at 50 Hz with a 0.4 s glide no tick moves more than ~4 cm.
        assert!(biggest < 0.05, "{biggest}");
        assert!(ys.last().unwrap() < &-0.35, "{ys:?}");
    }

    /// A hand lost for a moment is waited for; lost for good, let go.
    #[test]
    fn a_lost_hand_is_waited_for_then_let_go() {
        let mut a = HandAttention::default();
        run(&mut a, 0.0, 2.0, |_| vec![hand(0.8, 0.0, 0.25, Pose::Open)]);
        let gone = run(&mut a, 2.0, 3.0, |_| Vec::new());
        let held = gone.iter().take_while(|f| f.is_some()).count() as f64 * 0.02;
        assert!(
            (LOST_GRACE_S - 0.25..=LOST_GRACE_S + 0.05).contains(&held),
            "{held}"
        );
        assert!(gone.last().unwrap().is_none());
    }

    /// Open hands held out low: a call, once; then not again for a while.
    #[test]
    fn open_hands_held_out_low_call_it_over_once() {
        let mut a = HandAttention::default();
        let out = run(&mut a, 0.0, 4.0, |_| {
            vec![
                hand(1.2, 0.25, 0.2, Pose::Open),
                hand(1.2, -0.25, 0.2, Pose::Open),
            ]
        });
        let calls: Vec<usize> = out
            .iter()
            .enumerate()
            .filter(|(_, f)| f.as_ref().is_some_and(|f| f.calling))
            .map(|(i, _)| i)
            .collect();
        assert_eq!(calls.len(), 1, "{calls:?}");
        assert!(calls[0] as f64 * 0.02 >= CALL_HOLD_BOTH_S, "{calls:?}");

        // A hand held out high, or pointing, is not a call.
        let mut b = HandAttention::default();
        let out = run(&mut b, 0.0, 4.0, |_| vec![hand(1.2, 0.0, 0.6, Pose::Open)]);
        assert!(out.iter().flatten().all(|f| !f.calling));
        let out = run(&mut b, 4.0, 4.0, |_| vec![hand(1.2, 0.0, 0.2, Pose::Point)]);
        assert!(out.iter().flatten().all(|f| !f.calling));
    }

    /// A ring held up fools it once, however long it is held; made again, once more. A ring in one
    /// look, or a far one, does not.
    #[test]
    fn a_ring_fools_it_once_each_time_it_is_made() {
        let times = |ring: &dyn Fn(f64) -> bool, x: f64| {
            let mut a = HandAttention::default();
            let mut n = 0;
            for k in 0..500 {
                let now = k as f64 * 0.02;
                if k % 10 == 0 {
                    let pose = if ring(now) { Pose::Circle } else { Pose::Other };
                    a.observe(&[hand(x, 0.0, 0.3, pose)], now, [0.0; 3]);
                }
                a.step(0.02, now, [0.0; 3]);
                n += usize::from(a.fooled().is_some());
            }
            n
        };
        assert_eq!(times(&|_| true, 0.8), 1);
        // One look in three misses it.
        assert_eq!(times(&|t| (t * 5.0).round() as i64 % 3 != 0, 0.8), 1);
        assert_eq!(times(&|t| t < 2.0 || t > 5.0, 0.8), 2);
        assert_eq!(times(&|t| (2.0..2.3).contains(&t), 0.8), 0);
        assert_eq!(times(&|_| true, 3.0), 0);
    }

    /// A palm's size in rays is its distance: 9 cm across at 0.1 rad is 0.9 m.
    #[test]
    fn a_palm_size_is_a_distance() {
        let a = [0.0, 0.0];
        let b = [0.1f64.tan(), 0.0];
        assert!((angle_between(a, b) - 0.1).abs() < 1e-9);
        assert!((PALM_M / angle_between(a, b) - 0.9).abs() < 1e-6);
    }

    /// One hand's looks, five a second: the pose and how high.
    fn gun_run(looks: &[(Pose, f64)]) -> (Option<usize>, Barrel) {
        let (mut h, mut id, mut told) = (HandAttention::default(), None, None);
        let mut now = 0.0;
        for (k, (pose, z)) in looks.iter().enumerate() {
            now = k as f64 * 0.2;
            let hand = HandSighting {
                xy: [0.8, 0.0],
                z: *z,
                pose: *pose,
            };
            h.observe(&[hand], now, [0.0; 3]);
            if let Some((i, ..)) = h.held_up() {
                assert!(told.is_none(), "said twice");
                (id, told) = (Some(i), Some(k));
            }
        }
        (told, id.map_or(Barrel::Gone, |id| h.barrel(id, now)))
    }

    #[test]
    fn a_gun_fires_with_its_thumb_or_its_recoil() {
        use Pose::{Bang, Gun, Open, Other};
        let aim = [(Gun, 0.3); 4];
        let with = |more: &[(Pose, f64)]| gun_run(&[&aim[..], more].concat());
        assert_eq!(with(&[]), (Some(2), Barrel::Aimed([0.8, 0.0], 0.3)));
        assert_eq!(with(&[(Bang, 0.3)]).1, Barrel::Fired);
        assert_eq!(with(&[(Open, 0.45)]).1, Barrel::Fired);
        assert!(matches!(with(&[(Other, 0.32)]).1, Barrel::Aimed(..)));
        assert_eq!(with(&[(Open, 0.3); 7]).1, Barrel::Gone);
        // A thumb that was never up has not come down: aimed, not fired.
        let (told, now) = gun_run(&[(Bang, 0.3); 5]);
        assert!(told.is_some() && matches!(now, Barrel::Aimed(..)));
        // Stray looks at a hand doing something else are no gun.
        assert_eq!(
            gun_run(&[(Gun, 0.3), (Other, 0.3), (Open, 0.3), (Open, 0.3)]).0,
            None
        );
    }

    /// A gun into the lens reads nearer and farther from look to look, along the same line of sight:
    /// that is no recoil.
    #[test]
    fn a_gun_that_reads_nearer_and_farther_has_not_fired() {
        let mut h = HandAttention::default();
        let mut id = None;
        for (k, d) in [0.6, 0.6, 0.6, 0.9, 0.6, 0.9].iter().enumerate() {
            let hand = HandSighting {
                xy: [*d, 0.0],
                z: EYE_Z_M + 0.5 * d,
                pose: Pose::Gun,
            };
            h.observe(&[hand], k as f64 * 0.2, [0.0; 3]);
            id = id.or(h.held_up().map(|(i, ..)| i));
        }
        assert!(matches!(h.barrel(id.unwrap(), 1.0), Barrel::Aimed(..)));
    }
}
