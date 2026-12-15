//! Which way is down **for the feet**: the floor's tilt against the IMU, learnt standing.
//!
//! The support foot is the one whose sole reaches lowest, and "lowest" needs a vertical. The
//! IMU's is not the floor's: the production robots read 2° to 5° of roll with both soles flat,
//! from how the IMU is mounted or from a floor that slopes, and over the 85 mm between the feet
//! 3° is 4.5 mm. The foot that reads high then has to be beaten by that much before it can lose
//! the support, and the one that reads low keeps it through any step that lifts it less — the
//! footstep policy's first steps do (`docs/robot/footsteps.md`, the support foot).
//!
//! A robot standing still on two feet says what the error is: both soles are on the floor, so
//! the rotation that puts them at one height is the floor's tilt along the line between them.
//! That is the one component two feet can see, and the one that decides between them.
//!
//! Held in the trunk's axes, where an IMU's mounting error is constant. A sloped floor's turns
//! with the robot instead, and is learnt again at the next stand.

/// How long the robot must have stood still for its stance to count, in samples (50 Hz).
pub(crate) const STILL_TICKS: u32 = 25;

/// Still: no leg joint farther than this from where it was when the window opened, radians, and
/// the vertical no farther than this either. Robots standing on the gait stay within a third of
/// it; a step, a push or a hand does not.
const STILL_RAD: f64 = 0.02;

/// More tilt than this is not a floor or a mounting error but a foot off the ground: 12 mm
/// between the feet. Such a stance teaches nothing.
pub(crate) const MAX_TILT: f64 = 8.0 * std::f64::consts::PI / 180.0;

/// How far the soles' own lean may be from the line between them, radians. Two feet on one floor
/// lean with it; a foot held up tilts the line and not the soles, so 3° is a foot 4.5 mm up.
/// The mean of the two soles, because one ankle's zero is off by a degree or three (robot .146:
/// the left sole reads 1.5° to 4° more roll than the right, their mean 0.4° to 1.8° more than
/// the line).
pub(crate) const MAX_DISAGREEMENT: f64 = 3.0 * std::f64::consts::PI / 180.0;

pub(crate) type V3 = [f64; 3];

pub(crate) fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// `v` turned by the rotation vector `r` (Rodrigues).
fn turned(v: V3, r: V3) -> V3 {
    let angle = norm(r);
    if angle < 1e-12 {
        return v;
    }
    let k = r.map(|x| x / angle);
    let (s, c) = angle.sin_cos();
    let (kxv, kv) = (cross(k, v), dot(k, v));
    std::array::from_fn(|i| v[i] * c + kxv[i] * s + k[i] * kv * (1.0 - c))
}

/// One sample of a stance, in the trunk's axes.
pub(crate) struct Stance<'a> {
    /// The leg joints, for telling whether they move.
    pub legs: &'a [f64],
    /// The IMU's vertical.
    pub up: V3,
    /// Every contact point of each sole.
    pub points: [&'a [V3]; 2],
    /// Each sole's own vertical.
    pub soles: [V3; 2],
}

/// The tilt along the line between the feet that puts both soles' lowest points at one height,
/// as a rotation vector on the IMU's vertical — or `None` for a stance that is not two feet flat
/// on a floor.
pub(crate) fn tilt_of(stance: &Stance) -> Option<V3> {
    let centre = |points: &[V3]| -> V3 {
        std::array::from_fn(|k| points.iter().map(|p| p[k]).sum::<f64>() / points.len() as f64)
    };
    let (l, r) = (centre(stance.points[0]), centre(stance.points[1]));
    let axis = cross(stance.up, std::array::from_fn(|k| l[k] - r[k]));
    let length = norm(axis);
    if length < 0.02 {
        return None; // One foot over the other: no line to level.
    }
    let axis = axis.map(|x| x / length);
    let at = |angle: f64| turned(stance.up, axis.map(|x| x * angle));
    let gap = |angle: f64| {
        let up = at(angle);
        let lowest = |points: &[V3]| points.iter().map(|p| dot(up, *p)).fold(f64::MAX, f64::min);
        lowest(stance.points[0]) - lowest(stance.points[1])
    };
    // Turning up towards the left foot raises the left and lowers the right, whatever corner is
    // lowest, so the gap grows with the angle and has one zero.
    let (mut lo, mut hi) = (-MAX_TILT, MAX_TILT);
    if gap(lo) > 0.0 || gap(hi) < 0.0 {
        return None;
    }
    for _ in 0..16 {
        let mid = (lo + hi) / 2.0;
        if gap(mid) < 0.0 { lo = mid } else { hi = mid }
    }
    let angle = (lo + hi) / 2.0;
    let up = at(angle);
    // The soles' mean lean about the same axis, against the levelled vertical.
    let mean: V3 = std::array::from_fn(|k| stance.soles[0][k] + stance.soles[1][k]);
    let lean = dot(cross(up, mean), axis).atan2(dot(up, mean));
    (lean.abs() < MAX_DISAGREEMENT).then(|| axis.map(|x| x * angle))
}

/// The tilt in force, and the stance being watched for the next one.
#[derive(Default)]
pub(crate) struct Level {
    tilt: V3,
    /// Where the window opened: the legs and the vertical.
    opened: Option<(Vec<f64>, V3)>,
    sum: V3,
    ticks: u32,
}

impl Level {
    /// The floor's vertical, for an IMU that says `up`.
    pub fn up(&self, up: V3) -> V3 {
        turned(up, self.tilt)
    }

    /// The tilt in force, radians.
    pub fn angle(&self) -> f64 {
        norm(self.tilt)
    }

    /// Anything but standing: the tilt stays what it was, and the next stance starts from zero.
    pub fn interrupt(&mut self) {
        self.opened = None;
    }

    /// One more sample of a robot that is meant to be standing. Once it has been still for
    /// [`STILL_TICKS`], the mean over them is the tilt, and the next window opens.
    pub fn watch(&mut self, stance: &Stance) {
        let moved = self.opened.as_ref().is_some_and(|(legs, up)| {
            let far = |a: &f64, b: &f64| (a - b).abs() > STILL_RAD;
            legs.iter().zip(stance.legs).any(|(a, b)| far(a, b))
                || norm(std::array::from_fn(|k| up[k] - stance.up[k])) > STILL_RAD
        });
        let Some(tilt) = tilt_of(stance).filter(|_| !moved) else {
            self.interrupt();
            return;
        };
        if self.opened.is_none() {
            self.opened = Some((stance.legs.to_vec(), stance.up));
            self.sum = [0.0; 3];
            self.ticks = 0;
        }
        self.ticks += 1;
        for (sum, t) in self.sum.iter_mut().zip(tilt) {
            *sum += t;
        }
        if self.ticks >= STILL_TICKS {
            self.tilt = self.sum.map(|s| s / f64::from(self.ticks));
            self.opened = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two flat 40 × 20 mm feet 85 mm apart, the right one `lift` up with its sole still level,
    /// seen by an IMU `roll` degrees off.
    fn learnt(lift: f64, roll: f64) -> Option<f64> {
        let foot = |y: f64, z: f64| {
            [(-0.02, -0.01), (-0.02, 0.01), (0.02, -0.01), (0.02, 0.01)]
                .map(|(dx, dy)| [dx, y + dy, z])
        };
        let (l, r) = (foot(0.0425, -0.2), foot(-0.0425, -0.2 + lift));
        let (s, c) = roll.to_radians().sin_cos();
        tilt_of(&Stance {
            legs: &[],
            up: [0.0, s, c],
            points: [&l, &r],
            soles: [[0.0, 0.0, 1.0]; 2],
        })
        .map(|t| norm(t).to_degrees())
    }

    #[test]
    fn a_lifted_foot_is_not_a_tilted_floor() {
        for roll in [-3.0, 0.0, 3.0] {
            let tilt = learnt(0.0, roll).expect("both feet down");
            assert!((tilt - f64::abs(roll)).abs() < 0.01, "{roll}: {tilt}");
            for lift in [-0.010, -0.007, 0.007, 0.010, 0.030] {
                assert_eq!(learnt(lift, roll), None, "{lift} m at {roll}°");
            }
        }
    }
}
