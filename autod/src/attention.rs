//! Attention: what the duck looks at, when something is worth looking at.
//! `docs/design/autonomous.md` §4 "Attention" is the reasoning; this is the mechanism.
//!
//! The brain's states move the head on a schedule — drifts, glances, the survey sweep — never
//! *toward* anything. Gaze is most of what reads as alive: turning to look at you, holding it,
//! losing interest, looking back. So under the states there is one target, chosen every tick:
//!
//! - **Sightings** come from `mediad`'s detectors (`media.detect`), a person or another duck.
//!   Each look is paired with the head pose it was taken from and turned into a place in the
//!   odometry frame, so the duck keeps looking at where you are as it turns, and between looks.
//! - **Tracks.** A sighting continues the track of its label nearest to it; a track not seen for
//!   [`FORGET_S`] is forgotten.
//! - **Salience** is what it is (a person over a duck), how new it is, and whether it just moved.
//! - **Habituation.** Interest in a track drains while the duck looks at it and comes back while
//!   it does not, so the duck looks, holds, looks away, and looks back — rather than staring.
//!
//! Pure, like the brain: sightings in, a focus out, no sockets.

use duck_ipc_proto as proto;
use kinematics::head::HeadFk;

/// A track not seen for this long is forgotten: out of the picture and out of mind.
pub const FORGET_S: f64 = 8.0;
/// Motion is a moment, not a thing: forgotten this much sooner.
const MOTION_FORGET_S: f64 = 1.5;
/// Motion within this angle of a person or a duck seen lately is that one moving, not something
/// else. Motion has no distance, so it is matched by direction alone.
const MOTION_GATE_RAD: f64 = 0.3;
/// The label of what moved without being anything a detector knows.
pub const MOTION: &str = "motion";
/// A sighting continues a track in about the same direction from the duck: within this angle,
/// growing with how long the track has been unseen (people walk), up to a limit. Direction, not
/// place, because a look's distance is the weak part of it — the foot of anyone close is below the
/// picture — while its direction is good to a few degrees.
const GATE_RAD: f64 = 0.35;
const GATE_PER_S: f64 = 0.3;
const GATE_MAX_RAD: f64 = 0.9;
/// And at a distance not more than this factor off the track's, either way — unless it is within
/// [`GATE_SURE_RAD`] of the track's direction, where the distance, the weak part of a look, is not
/// allowed to make a second person of one. Two people in a line still stay two: one look's two
/// boxes never continue the same track.
const GATE_RATIO: f64 = 2.5;
const GATE_SURE_RAD: f64 = 0.1;
/// A track is looked at once it has been seen this many times: one look's mistake is not a thing.
const CONFIRM: u32 = 2;
/// Each look pulls a track's place this far toward it: the place steadies instead of jumping
/// with each look's distance.
const SMOOTH: f64 = 0.4;
/// Interest drains with this time constant while looked at, and refills with the other while
/// not: a few seconds of looking, half a minute to be interesting again.
const BORED_TAU_S: f64 = 5.0;
const REFILL_TAU_S: f64 = 30.0;
/// Below this interest a thing stops being looked at, however salient; and it is not looked at
/// again until its interest is back above the other. Between the two the duck looks elsewhere.
const MIN_INTEREST: f64 = 0.25;
const START_INTEREST: f64 = 0.5;
/// A track this young is new, and new is interesting.
const NEW_S: f64 = 3.0;
/// A track that moved this far across the line of sight within [`MOVED_OVER_S`], and at least
/// this share of its distance (so this angle), is moving, which is interesting again. Across, not
/// along: a look's direction is good and its distance wobbles, and a wobble is not a walk.
const MOVED_M: f64 = 0.12;
const MOVED_SHARE: f64 = 0.08;
const MOVED_OVER_S: f64 = 0.5;
/// How long after it moved a track still counts as moving.
const MOVING_S: f64 = 2.0;
/// A track's direction follows a look faster than its distance does ([`SMOOTH`]): the direction
/// is the good part of a look, and a head that trails somebody walking past is not watching them.
const SMOOTH_DIR: f64 = 0.7;
/// Something moving does not bore: while it moves, interest comes back with this time constant
/// even though it is being looked at.
const MOVING_TAU_S: f64 = 3.0;
/// Another target has to beat the current one by this factor, and the current one has been held
/// at least this long: two people get looked at in turn, not flicked between.
const SWITCH_FACTOR: f64 = 1.4;
pub const MIN_HOLD_S: f64 = 2.5;
/// Where a look's foot ray does not reach the floor, the thing is taken this far away.
const DEFAULT_DIST_M: f64 = 1.5;
/// A box whose top is this close to the picture's is cut by it.
const TOP_CUT_PX: f64 = 4.0;
/// Nothing is placed farther than this: a box that far is a guess.
const MAX_DIST_M: f64 = 4.0;
/// Frame capture to the answer, before inference: the camera and the pipeline.
pub const CAPTURE_LATENCY_S: f64 = 0.04;

/// One thing seen, placed.
#[derive(Debug, Clone, PartialEq)]
pub struct Sighting {
    pub label: String,
    /// Where it is, odometry frame `[x, y]`, and how high its box centre is, trunk frame.
    pub xy: [f64; 2],
    pub z: f64,
    /// Its foot was not in the picture, so it is no further than `xy`, and maybe nearer.
    pub no_foot: bool,
    /// How high its top is, trunk frame, when the whole of it was in the picture.
    pub top: Option<f64>,
}

/// What the brain should look at.
#[derive(Debug, Clone, PartialEq)]
pub struct Focus {
    pub label: String,
    /// Odometry `[x, y]` and trunk-frame height of the place to look at.
    pub xy: [f64; 2],
    pub z: f64,
    /// Its bearing off the nose, radians, +left.
    pub bearing: f64,
    pub dist_m: f64,
    /// How interested, 0..1.
    pub interest: f64,
    /// The track was born this tick: worth a perk.
    pub new: bool,
    /// It moved in the last [`MOVING_S`]: somebody walking past, to be followed with the eyes.
    pub moving: bool,
    /// How many looks have found it.
    pub hits: u32,
    pub id: u32,
    /// How long since a look found it.
    pub unseen_s: f64,
    /// How high its top is, trunk frame, once a look had the whole of it.
    pub top: Option<f64>,
}

/// Where the robot was when a look was taken, as [`crate::obstacle::Sample`] has it.
pub struct At {
    pub head: [f64; 4],
    pub pose: [f64; 3],
    pub trunk_height_m: f64,
    /// Projected gravity in the trunk frame: the trunk's tilt, which carries the camera with it —
    /// a lot of it while seated.
    pub gravity: [f64; 3],
}

/// One look's boxes, placed in the odometry frame from where the head was.
pub fn place(fk: &HeadFk, seen: &proto::ObjectsSeen, at: &At) -> Vec<Sighting> {
    seen.objects
        .iter()
        .filter(|o| o.ray.iter().chain(&o.foot_ray).all(|v| v.is_finite()))
        .map(|o| {
            let mut s = place_ray(fk, &o.label, o.ray, Some(o.foot_ray), at);
            s.no_foot |= o.clipped;
            let whole = !s.no_foot && o.box_px[1] > TOP_CUT_PX;
            s.top = o.edge_rays.filter(|_| whole).map(|e| {
                // The top edge, at the distance the foot gave: the same point, seen higher.
                place_ray(fk, &o.label, e[1], Some(o.foot_ray), at).z
            });
            let (dx, dy) = (s.xy[0] - at.pose[0], s.xy[1] - at.pose[1]);
            tracing::debug!(
                what = %o.label,
                score = format_args!("{:.2}", o.score),
                bearing = format_args!("{:.2}", crate::brain::wrap_angle(dy.atan2(dx) - at.pose[2])),
                dist_m = format_args!("{:.2}", dx.hypot(dy)),
                clipped = o.clipped,
                "seen"
            );
            s
        })
        .collect()
}

/// One look's moving regions, placed the same way. A region has no foot, so it is taken at
/// [`DEFAULT_DIST_M`]: for looking at, the direction is what matters.
pub fn place_motion(fk: &HeadFk, seen: &proto::MotionSeen, at: &At) -> Vec<Sighting> {
    seen.moved
        .iter()
        .filter(|m| m.ray.iter().all(|v| v.is_finite()))
        .map(|m| place_ray(fk, MOTION, m.ray, None, at))
        .collect()
}

fn place_ray(fk: &HeadFk, label: &str, ray: [f64; 2], foot: Option<[f64; 2]>, at: &At) -> Sighting {
    // The camera in the gravity-levelled frame: the head chain in the trunk's, then the trunk's
    // tilt. Same origin, so the floor is still `trunk_height_m` below it.
    let cam = fk.camera_in_trunk_cv2(at.head);
    let level = kinematics::tof::level_from_gravity(at.gravity);
    let cam = kinematics::Pose {
        pos: level.rotate(cam.pos),
        quat: level * cam.quat,
    };
    let dir = |ray: [f64; 2]| {
        let v = cam.quat.rotate([ray[0], ray[1], 1.0]);
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        [v[0] / n, v[1] / n, v[2] / n]
    };
    // How far: where the foot meets the floor, when it does, ahead of the camera.
    let floor_z = -at.trunk_height_m;
    let (dist, no_foot) = match foot.map(dir) {
        Some(f) if f[2] < -0.02 => {
            let t = (floor_z - cam.pos[2]) / f[2];
            ((t * f[0]).hypot(t * f[1]), false)
        }
        _ => (DEFAULT_DIST_M, true),
    };
    let dist = dist.clamp(0.15, MAX_DIST_M);
    // The centre ray, out to that horizontal distance.
    let d = dir(ray);
    let planar = d[0].hypot(d[1]).max(1e-3);
    let k = dist / planar;
    let p = [
        cam.pos[0] + k * d[0],
        cam.pos[1] + k * d[1],
        cam.pos[2] + k * d[2],
    ];
    let (s, c) = at.pose[2].sin_cos();
    Sighting {
        label: label.to_owned(),
        xy: [
            at.pose[0] + c * p[0] - s * p[1],
            at.pose[1] + s * p[0] + c * p[1],
        ],
        z: p[2],
        no_foot,
        top: None,
    }
}

#[derive(Debug, Clone)]
struct Track {
    id: u32,
    label: String,
    xy: [f64; 2],
    z: f64,
    top: Option<f64>,
    born_s: f64,
    seen_s: f64,
    /// Where it was a second or so ago, for "it moved".
    then: ([f64; 2], f64),
    moved_s: f64,
    interest: f64,
    announced: bool,
    /// How many looks have found it.
    hits: u32,
}

#[derive(Debug, Default)]
pub struct Attention {
    tracks: Vec<Track>,
    focus: Option<u32>,
    focus_since: f64,
    next_id: u32,
}

fn salience(label: &str) -> f64 {
    match label {
        "person" => 1.0,
        MOTION => 0.8,
        "duck" => 0.7,
        _ => 0.4,
    }
}

fn forget_s(label: &str) -> f64 {
    if label == MOTION {
        MOTION_FORGET_S
    } else {
        FORGET_S
    }
}

impl Attention {
    /// Fold in a look's sightings, at behaviour time `now`, the duck at `pose`.
    pub fn observe(&mut self, sightings: &[Sighting], now: f64, pose: [f64; 3]) {
        let mut taken: Vec<u32> = Vec::new();
        let bearing = |xy: [f64; 2]| (xy[1] - pose[1]).atan2(xy[0] - pose[0]);
        for s in sightings {
            if s.label == MOTION {
                // Motion where a person or a duck is: that one moved.
                let b = bearing(s.xy);
                let near = |t: &Track| {
                    crate::brain::wrap_angle(bearing(t.xy) - b).abs() <= MOTION_GATE_RAD
                };
                if let Some(t) = self
                    .tracks
                    .iter_mut()
                    .filter(|t| t.label != MOTION && now - t.seen_s <= 2.0)
                    .find(|t| near(t))
                {
                    t.moved_s = now;
                    continue;
                }
                // Motion where motion was: the same moment, still going.
                if let Some(t) = self
                    .tracks
                    .iter_mut()
                    .find(|t| t.label == MOTION && near(t))
                {
                    t.xy = s.xy;
                    t.z = s.z;
                    t.seen_s = now;
                    t.hits += 1;
                    continue;
                }
            }
            let dist = |xy: [f64; 2]| (xy[0] - pose[0]).hypot(xy[1] - pose[1]).max(0.1);
            let (sb, sd) = (bearing(s.xy), dist(s.xy));
            let best = self
                .tracks
                .iter_mut()
                .filter(|t| t.label == s.label && t.label != MOTION && !taken.contains(&t.id))
                .map(|t| {
                    let off = crate::brain::wrap_angle(bearing(t.xy) - sb).abs();
                    let gate =
                        (GATE_RAD + GATE_PER_S * (now - t.seen_s).max(0.0)).min(GATE_MAX_RAD);
                    let ratio = (dist(t.xy) / sd).max(sd / dist(t.xy));
                    (
                        off,
                        off <= gate && (ratio <= GATE_RATIO || off <= GATE_SURE_RAD),
                        t,
                    )
                })
                .filter(|(_, ok, _)| *ok)
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match best {
                Some((_, _, t)) => {
                    let (tb, td) = (bearing(t.xy), dist(t.xy));
                    let b = tb + SMOOTH_DIR * crate::brain::wrap_angle(sb - tb);
                    // Looking up at somebody loses their foot: they are where they were, unless
                    // even the edge of the picture says nearer.
                    let d = if s.no_foot && sd > td {
                        td
                    } else {
                        td + SMOOTH * (sd - td)
                    };
                    t.top = s.top.or(t.top);
                    t.xy = [pose[0] + d * b.cos(), pose[1] + d * b.sin()];
                    t.z += SMOOTH * (s.z - t.z);
                    if now - t.then.1 >= MOVED_OVER_S {
                        let d = dist(t.xy);
                        let los = [(t.xy[0] - pose[0]) / d, (t.xy[1] - pose[1]) / d];
                        let step = [t.xy[0] - t.then.0[0], t.xy[1] - t.then.0[1]];
                        let across = (step[0] * los[1] - step[1] * los[0]).abs();
                        if across >= MOVED_M.max(MOVED_SHARE * d) {
                            t.moved_s = now;
                        }
                        t.then = (t.xy, now);
                    }
                    t.seen_s = now;
                    t.hits += 1;
                    taken.push(t.id);
                }
                None => {
                    self.next_id += 1;
                    self.tracks.push(Track {
                        id: self.next_id,
                        label: s.label.clone(),
                        xy: s.xy,
                        z: s.z,
                        top: s.top,
                        born_s: now,
                        seen_s: now,
                        then: (s.xy, now),
                        moved_s: f64::NEG_INFINITY,
                        interest: 1.0,
                        announced: false,
                        // Motion is a glance at a moment, already judged by `autod`: it needs no
                        // second look.
                        hits: if s.label == MOTION { CONFIRM } else { 1 },
                    });
                    taken.push(self.next_id);
                }
            }
        }
    }

    /// Forget everything: a new session, or the duck was carried.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Advance by `dt` at behaviour time `now`, from `pose`; what to look at, if anything.
    pub fn step(&mut self, dt: f64, now: f64, pose: [f64; 3]) -> Option<Focus> {
        self.tracks.retain(|t| now - t.seen_s <= forget_s(&t.label));
        for t in &mut self.tracks {
            if Some(t.id) == self.focus && now - t.moved_s < MOVING_S {
                t.interest = 1.0 - (1.0 - t.interest) * (-dt / MOVING_TAU_S).exp();
            } else if Some(t.id) == self.focus {
                t.interest *= (-dt / BORED_TAU_S).exp();
            } else {
                t.interest = 1.0 - (1.0 - t.interest) * (-dt / REFILL_TAU_S).exp();
            }
        }
        let score = |t: &Track| {
            let new = if now - t.born_s < NEW_S { 1.5 } else { 1.0 };
            let moving = if now - t.moved_s < MOVING_S { 1.3 } else { 1.0 };
            // A track not seen for a while is a fading memory, not a thing in view.
            let fresh = (1.0 - (now - t.seen_s) / forget_s(&t.label)).clamp(0.0, 1.0);
            salience(&t.label) * new * moving * fresh * t.interest
        };
        let current = self
            .focus
            .and_then(|id| self.tracks.iter().find(|t| t.id == id))
            .filter(|t| t.interest >= MIN_INTEREST)
            .map(|t| (t.id, score(t)));
        let best = self
            .tracks
            .iter()
            .filter(|t| t.hits >= CONFIRM)
            .filter(|t| t.interest >= START_INTEREST || Some(t.id) == self.focus)
            .filter(|t| t.interest >= MIN_INTEREST)
            .map(|t| (t.id, score(t)))
            .max_by(|a, b| a.1.total_cmp(&b.1));
        // Motion is a glance at a moment: anything worth more takes over at once — which is how
        // a person found where something moved gets looked at.
        let on_motion = self
            .focus
            .and_then(|id| self.tracks.iter().find(|t| t.id == id))
            .is_some_and(|t| t.label == MOTION);
        let held = on_motion || now - self.focus_since >= MIN_HOLD_S;
        let next = match (current, best) {
            (Some(cur), Some(b)) if held && b.0 != cur.0 && b.1 > SWITCH_FACTOR * cur.1 => {
                Some(b.0)
            }
            (Some(cur), _) => Some(cur.0),
            (None, b) => b.map(|b| b.0),
        };
        if next != self.focus {
            self.focus_since = now;
        }
        self.focus = next;
        let t = self.tracks.iter_mut().find(|t| Some(t.id) == self.focus)?;
        let new = !t.announced;
        t.announced = true;
        let (dx, dy) = (t.xy[0] - pose[0], t.xy[1] - pose[1]);
        Some(Focus {
            label: t.label.clone(),
            xy: t.xy,
            z: t.z,
            bearing: crate::brain::wrap_angle(dy.atan2(dx) - pose[2]),
            dist_m: dx.hypot(dy),
            interest: t.interest,
            new,
            moving: now - t.moved_s < MOVING_S,
            hits: t.hits,
            id: t.id,
            unseen_s: now - t.seen_s,
            top: t.top,
        })
    }
}

/// `xy` (odometry) and `z` (trunk) as a trunk-frame point from `pose`.
pub fn in_trunk(xy: [f64; 2], z: f64, pose: [f64; 3]) -> [f64; 3] {
    let (s, c) = pose[2].sin_cos();
    let (dx, dy) = (xy[0] - pose[0], xy[1] - pose[1]);
    [c * dx + s * dy, -s * dx + c * dy, z]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn person(x: f64, y: f64) -> Sighting {
        Sighting {
            label: "person".into(),
            xy: [x, y],
            z: 0.3,
            no_foot: false,
            top: None,
        }
    }

    /// Run `secs` of 50 Hz ticks, a look every half second at `sightings(t)`.
    fn run(
        a: &mut Attention,
        from: f64,
        secs: f64,
        sightings: impl Fn(f64) -> Vec<Sighting>,
    ) -> Vec<Option<Focus>> {
        let mut out = Vec::new();
        let ticks = (secs * 50.0) as usize;
        for k in 0..ticks {
            let now = from + k as f64 * 0.02;
            if k % 25 == 0 {
                a.observe(&sightings(now), now, [0.0; 3]);
            }
            out.push(a.step(0.02, now, [0.0; 3]));
        }
        out
    }

    /// A box placed from the camera comes back where the thing is: ray in, place out.
    #[test]
    fn a_look_is_placed_where_the_thing_is() {
        let fk = HeadFk::alpha();
        let head = [0.0, 0.0, 0.3, 0.0];
        let cam = fk.camera_in_trunk_cv2(head);
        let trunk_h = 0.12;
        // A person 1.2 m ahead, 0.4 m left; foot on the floor, centre 0.5 m above the trunk.
        let (foot, centre) = ([1.2, 0.4, -trunk_h], [1.2, 0.4, 0.5]);
        let ray = |p: [f64; 3]| {
            let v = cam.quat.conjugate().rotate([
                p[0] - cam.pos[0],
                p[1] - cam.pos[1],
                p[2] - cam.pos[2],
            ]);
            [v[0] / v[2], v[1] / v[2]]
        };
        let seen = proto::ObjectsSeen {
            objects: vec![proto::SeenObject {
                label: "person".into(),
                ray: ray(centre),
                foot_ray: ray(foot),
                ..Default::default()
            }],
            ..Default::default()
        };
        let pose = [1.0, 2.0, 0.5];
        let s = &place(
            &fk,
            &seen,
            &At {
                head,
                pose,
                trunk_height_m: trunk_h,
                gravity: [0.0, 0.0, -1.0],
            },
        )[0];
        let back = in_trunk(s.xy, s.z, pose);
        for (got, want) in back.iter().zip(centre) {
            assert!((got - want).abs() < 0.02, "{back:?} vs {centre:?}");
        }
    }

    /// A tilted trunk — seated, or leaning — carries the camera with it: the look is placed
    /// where the thing is only with the tilt taken out, and well off without it.
    #[test]
    fn a_tilted_trunk_is_levelled_out() {
        let fk = HeadFk::alpha();
        let head = [0.0, 0.2, -0.3, 0.0];
        let trunk_h = 0.09;
        // Nose down by 0.3 rad: gravity leans toward the trunk's front.
        let gravity = [0.3f64.sin(), 0.0, -(0.3f64.cos())];
        let level = kinematics::tof::level_from_gravity(gravity);
        let cam = fk.camera_in_trunk_cv2(head);
        let cam = kinematics::Pose {
            pos: level.rotate(cam.pos),
            quat: level * cam.quat,
        };
        // In the levelled frame: a person 1.4 m ahead, 0.5 m right.
        let (foot, centre) = ([1.4, -0.5, -trunk_h], [1.4, -0.5, 0.4]);
        let ray = |p: [f64; 3]| {
            let v = cam.quat.conjugate().rotate([
                p[0] - cam.pos[0],
                p[1] - cam.pos[1],
                p[2] - cam.pos[2],
            ]);
            [v[0] / v[2], v[1] / v[2]]
        };
        let seen = proto::ObjectsSeen {
            objects: vec![proto::SeenObject {
                label: "person".into(),
                ray: ray(centre),
                foot_ray: ray(foot),
                ..Default::default()
            }],
            ..Default::default()
        };
        let at = |gravity| At {
            head,
            pose: [0.0; 3],
            trunk_height_m: trunk_h,
            gravity,
        };
        let s = &place(&fk, &seen, &at(gravity))[0];
        assert!(
            (s.xy[0] - 1.4).abs() < 0.03 && (s.xy[1] + 0.5).abs() < 0.03,
            "levelled: {:?}",
            s.xy
        );
        let s = &place(&fk, &seen, &at([0.0, 0.0, -1.0]))[0];
        assert!(
            (s.xy[0] - 1.4).hypot(s.xy[1] + 0.5) > 0.08,
            "the tilt ignored is well off: {:?}",
            s.xy
        );
    }

    /// Looked at, interest drains and the duck looks away; unlooked, it comes back and the duck
    /// looks again.
    #[test]
    fn it_looks_holds_looks_away_and_looks_back() {
        let mut a = Attention::default();
        let out = run(&mut a, 0.0, 60.0, |_| vec![person(1.5, 0.5)]);
        let looking: Vec<bool> = out.iter().map(Option::is_some).collect();
        // Confirmed by the second look, half a second in.
        assert!(!looking[10], "one look is not enough");
        assert!(looking[30], "it looks once it has seen it twice");
        let first_away = 30
            + looking[30..]
                .iter()
                .position(|l| !l)
                .expect("it looks away");
        assert!(
            (2.0 * 50.0..15.0 * 50.0).contains(&(first_away as f64)),
            "after a few seconds of holding, not at once and not forever: {first_away} ticks"
        );
        assert!(
            looking[first_away..].iter().any(|l| *l),
            "and looks back later"
        );
    }

    /// Two people are looked at in turn — each held a while, the walking one keeping its id as
    /// it walks — not flicked between.
    #[test]
    fn two_people_are_looked_at_in_turn() {
        let mut a = Attention::default();
        let out = run(&mut a, 0.0, 20.0, |t| {
            vec![person(1.5 + 0.05 * t, 0.5), person(1.5, -0.8)]
        });
        let ids: Vec<u32> = out.iter().map(|f| f.as_ref().map_or(0, |f| f.id)).collect();
        let mut runs: Vec<(u32, usize)> = Vec::new();
        for id in ids {
            match runs.last_mut() {
                Some((last, n)) if *last == id => *n += 1,
                _ => runs.push((id, 1)),
            }
        }
        let looked: Vec<_> = runs.iter().filter(|(id, _)| *id != 0).collect();
        assert!(
            looked.iter().any(|(id, _)| *id == 1) && looked.iter().any(|(id, _)| *id == 2),
            "both get a look: {runs:?}"
        );
        // The last run may be cut short by the end of the test.
        for (_, n) in &looked[..looked.len() - 1] {
            assert!(
                *n as f64 * 0.02 >= MIN_HOLD_S - 0.02,
                "held long enough: {runs:?}"
            );
        }
    }

    /// A person is worth more than a duck.
    #[test]
    fn a_person_over_a_duck() {
        let mut a = Attention::default();
        a.observe(
            &[
                Sighting {
                    label: "duck".into(),
                    xy: [0.8, 0.0],
                    z: 0.0,
                    no_foot: false,
                    top: None,
                },
                person(2.0, 1.0),
            ],
            0.0,
            [0.0; 3],
        );
        a.observe(
            &[
                Sighting {
                    label: "duck".into(),
                    xy: [0.8, 0.0],
                    z: 0.0,
                    no_foot: false,
                    top: None,
                },
                person(2.0, 1.0),
            ],
            0.2,
            [0.0; 3],
        );
        assert_eq!(a.step(0.02, 0.0, [0.0; 3]).unwrap().label, "person");
    }

    /// Out of sight long enough, out of mind.
    #[test]
    fn a_thing_not_seen_is_forgotten() {
        let mut a = Attention::default();
        a.observe(&[person(1.5, 0.0)], 0.0, [0.0; 3]);
        a.observe(&[person(1.5, 0.0)], 0.0, [0.0; 3]);
        assert!(a.step(0.02, 0.0, [0.0; 3]).is_some());
        assert!(a.step(0.02, FORGET_S + 0.1, [0.0; 3]).is_none());
    }

    /// New is announced once, not every tick.
    #[test]
    fn a_new_track_is_new_once() {
        let mut a = Attention::default();
        a.observe(&[person(1.5, 0.0)], 0.0, [0.0; 3]);
        a.observe(&[person(1.5, 0.0)], 0.0, [0.0; 3]);
        assert!(a.step(0.02, 0.0, [0.0; 3]).unwrap().new);
        assert!(!a.step(0.02, 0.02, [0.0; 3]).unwrap().new);
    }

    /// The bearing follows the duck's own turning: the place stays put in the world.
    #[test]
    fn the_bearing_is_from_where_the_duck_faces() {
        let mut a = Attention::default();
        a.observe(&[person(0.0, 2.0)], 0.0, [0.0; 3]);
        a.observe(&[person(0.0, 2.0)], 0.0, [0.0; 3]);
        let left = a.step(0.02, 0.0, [0.0; 3]).unwrap().bearing;
        let ahead = a
            .step(0.02, 0.02, [0.0, 0.0, std::f64::consts::FRAC_PI_2])
            .unwrap()
            .bearing;
        assert!((left - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        assert!(ahead.abs() < 1e-6);
    }

    /// Looking up at somebody, their foot out of the picture, does not move them away.
    #[test]
    fn a_lost_foot_keeps_the_distance() {
        let mut a = Attention::default();
        a.observe(&[person(0.5, 0.0)], 0.0, [0.0; 3]);
        for k in 1..10 {
            let up = Sighting {
                no_foot: true,
                ..person(1.5, 0.0)
            };
            a.observe(&[up], 0.2 * f64::from(k), [0.0; 3]);
        }
        let f = a.step(0.02, 1.8, [0.0; 3]).unwrap();
        assert!((f.dist_m - 0.5).abs() < 0.01, "{}", f.dist_m);
    }

    fn motion(x: f64, y: f64) -> Sighting {
        Sighting {
            label: MOTION.into(),
            xy: [x, y],
            z: 0.2,
            no_foot: false,
            top: None,
        }
    }

    /// Something moving that no detector knows gets a look, and is soon forgotten.
    #[test]
    fn motion_gets_a_glance_and_is_gone() {
        let mut a = Attention::default();
        a.observe(&[motion(1.0, 1.0)], 0.0, [0.0; 3]);
        assert_eq!(a.step(0.02, 0.0, [0.0; 3]).unwrap().label, MOTION);
        assert!(a.step(0.02, MOTION_FORGET_S + 0.1, [0.0; 3]).is_none());
    }

    /// Motion where a person stands is that person moving, not a second thing.
    #[test]
    fn motion_on_a_person_is_the_person_moving() {
        let mut a = Attention::default();
        a.observe(&[person(3.0, 0.0)], 0.0, [0.0; 3]);
        // Placed at the default distance, on the same bearing.
        a.observe(&[motion(1.5, 0.05)], 0.5, [0.0; 3]);
        assert_eq!(a.tracks.len(), 1);
        assert_eq!(a.tracks[0].moved_s, 0.5);
    }

    /// A person found where something moved takes the gaze at once: motion is not held.
    #[test]
    fn a_person_where_it_moved_takes_over() {
        let mut a = Attention::default();
        a.observe(&[motion(1.5, 1.5)], 0.0, [0.0; 3]);
        assert_eq!(a.step(0.02, 0.0, [0.0; 3]).unwrap().label, MOTION);
        a.observe(&[person(1.0, -2.0)], 0.3, [0.0; 3]);
        a.observe(&[person(1.0, -2.0)], 0.3, [0.0; 3]);
        assert_eq!(a.step(0.02, 0.3, [0.0; 3]).unwrap().label, "person");
    }

    /// What the robot did on 2026-12-03: one person, a steady direction, a distance that jumps
    /// with every look (the foot below the picture). One track, held — not a new person each look.
    #[test]
    fn a_jumping_distance_is_still_one_person() {
        let mut a = Attention::default();
        let dists = [1.1, 3.6, 0.7, 2.0, 1.3, 3.0, 0.9, 2.4];
        let out = run(&mut a, 0.0, 4.0, |t| {
            let d = dists[((t * 2.0) as usize) % dists.len()];
            let b = 0.3 + 0.05 * (t * 3.0).sin();
            vec![person(d * b.cos(), d * b.sin())]
        });
        let ids: std::collections::BTreeSet<u32> = out.iter().flatten().map(|f| f.id).collect();
        assert_eq!(ids.len(), 1, "{ids:?}");
        assert_eq!(out.iter().flatten().filter(|f| f.new).count(), 1);
    }

    /// A detector's one-look mistake never takes the gaze.
    /// Somebody walking past is followed for as long as they walk: the place keeps up with them,
    /// they are reported moving, and the interest that drains on somebody standing does not.
    #[test]
    fn somebody_walking_past_is_followed() {
        let mut a = Attention::default();
        let pose = [0.0; 3];
        let (mut now, mut last) = (0.0, None);
        // Across the front at 1.5 m, 0.6 m/s, seen four times a second, for 6 s.
        for k in 0..(6 * 50) {
            now = f64::from(k) * 0.02;
            let y = -1.8 + 0.6 * now;
            if k % 12 == 0 {
                a.observe(&[person(1.5, y)], now, pose);
            }
            if let Some(f) = a.step(0.02, now, pose) {
                last = Some((f, y));
            }
        }
        let (f, y) = last.expect("looked at nobody");
        assert!(now > 5.9 && f.label == "person");
        assert!(f.moving, "not seen as moving");
        assert!(f.interest > 0.6, "bored of a walker: {:.2}", f.interest);
        assert!(
            // A quarter of a second since the last look is 0.15 m of walking by itself.
            (f.xy[1] - y).abs() < 0.3,
            "trailing them by {:.2} m",
            (f.xy[1] - y).abs()
        );
        // Standing for as long, they bore as before.
        let mut a = Attention::default();
        let mut least: f64 = 1.0;
        for k in 0..(12 * 50) {
            let now = f64::from(k) * 0.02;
            if k % 12 == 0 {
                a.observe(&[person(1.5, 0.0)], now, pose);
            }
            if let Some(f) = a.step(0.02, now, pose) {
                least = least.min(f.interest);
            }
        }
        assert!(least < 0.4, "never bored of a still one: {least:.2}");
    }

    #[test]
    fn one_look_is_not_a_thing() {
        let mut a = Attention::default();
        a.observe(&[person(1.5, 0.5)], 0.0, [0.0; 3]);
        assert!(a.step(0.02, 0.0, [0.0; 3]).is_none());
        // Somewhere else on the next look: still nothing confirmed.
        a.observe(&[person(-1.0, -1.5)], 0.5, [0.0; 3]);
        assert!(a.step(0.02, 0.5, [0.0; 3]).is_none());
    }
}
