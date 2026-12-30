//! Shot with a finger gun: how the duck dies. `docs/design/autonomous.md` §4 "The finger gun".
//!
//! Pure: seconds into an act in, where the head, the body and the beak go out. The brain runs the
//! acts it does on its feet; once `robotd` has thrown it on its back (`play_dead`), `main.rs` runs
//! [`dead`] from that label alone, so a duck told to play dead from the pad dies as well.

use crate::brain::Sound;

const TAU: f64 = std::f64::consts::TAU;

/// One tick of the show. Head `[neck_pitch, head_pitch, yaw, roll]`, pitch positive up; body
/// `[z, pitch, roll]`, pitch negative leaning back.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub head: [f64; 4],
    pub alpha: f64,
    pub body: [f64; 3],
    pub mouth: f64,
}

/// Held up for this long at least before it can be shot: it has to see it coming.
pub const FREEZE_S: f64 = 0.7;
/// Aimed at for this long and nobody fires: its nerves do it.
pub const NERVE_S: f64 = 3.5;

/// The death on its feet: hit, staggered one way, then the other, sagging, better after all, and a
/// last look. Then it goes over.
const HIT_S: f64 = 0.55;
const LEFT_S: f64 = 1.35;
const RIGHT_S: f64 = 2.15;
const SAG_S: f64 = 3.1;
const BETTER_S: f64 = 4.0;
pub const DYING_S: f64 = 5.0;
pub const DYING_SOUNDS: [(f64, Sound); 5] = [
    (0.0, Sound::Alarm),
    (LEFT_S, Sound::Bwep),
    (RIGHT_S + 0.2, Sound::Coo),
    (SAG_S + 0.2, Sound::Inquire),
    (BETTER_S + 0.1, Sound::Coo),
];

/// On its back, seconds from the moment it goes over; down about a second in. `robotd` kicks the
/// legs once at 3 s and gets it up at 8.
const TWITCH_S: f64 = 3.1;
const PEEK_S: f64 = 4.4;
const DEAD_AGAIN_S: f64 = 6.5;
pub const DEAD_SOUNDS: [(f64, Sound); 3] = [
    (0.1, Sound::Bwep),
    (TWITCH_S, Sound::Chirp),
    (DEAD_AGAIN_S + 0.1, Sound::Coo),
];

/// Looking down the barrel at `at_gun`: frozen, thrown back from it, beak open, trembling.
pub fn aimed(t: f64, at_gun: [f64; 4]) -> Frame {
    let mut head = at_gun;
    head[1] += 0.12;
    head[2] += 0.035 * (TAU * 6.0 * t).sin();
    Frame {
        head,
        alpha: 0.5,
        body: [0.0, -0.12 * (t / 0.3).min(1.0), 0.0],
        mouth: 0.6,
    }
}

pub fn dying(t: f64, at_gun: [f64; 4]) -> Frame {
    // Each act eases into the next over the head's own smoothing, and the body's over this.
    let ease = |since: f64, secs: f64| ((t - since) / secs).clamp(0.0, 1.0);
    let frame = |head, alpha, body, mouth| Frame {
        head,
        alpha,
        body,
        mouth,
    };
    if t < HIT_S {
        frame([0.0, 0.7, at_gun[2], 0.3], 0.6, [0.0, -0.18, 0.0], 1.0)
    } else if t < LEFT_S {
        let k = ease(HIT_S, 0.35);
        frame(
            [0.0, 0.35, 0.7, 0.6],
            0.25,
            [-0.006 * k, -0.18 + 0.12 * k, 0.14 * k],
            0.8,
        )
    } else if t < RIGHT_S {
        let k = ease(LEFT_S, 0.45);
        frame(
            [0.0, -0.4, -0.7, -0.6],
            0.25,
            [-0.006 - 0.004 * k, -0.06, 0.14 - 0.28 * k],
            0.8,
        )
    } else if t < SAG_S {
        // Going: the head sinks in jerks.
        let k = ease(RIGHT_S, SAG_S - RIGHT_S);
        let jerk = (k * 3.0).floor() / 3.0 + 1.0 / 3.0;
        frame(
            [0.0, -0.9 * jerk.min(1.0), at_gun[2] * k, -0.3 * (1.0 - k)],
            0.2,
            [-0.010, -0.06 + 0.12 * k, -0.14 * (1.0 - k)],
            0.25,
        )
    } else if t < BETTER_S {
        // Wait — it is all right after all.
        let k = ease(SAG_S, 0.4);
        frame(
            at_gun,
            0.15,
            [-0.010 * (1.0 - k), 0.06 * (1.0 - k), 0.0],
            0.0,
        )
    } else {
        // It is not. One last look at whoever did this, the head cocked.
        let k = ease(BETTER_S, 0.8);
        let mut head = at_gun;
        head[3] = 0.4;
        head[1] -= 0.1 * k;
        frame(head, 0.08, [0.0, -0.12 * k, 0.0], 0.45 * k)
    }
}

/// On its back. Dead; a last twitch; then up comes the head to see whether anybody is still
/// watching, looks one way, the other — caught: dead again.
pub fn dead(t: f64) -> Frame {
    let mut f = Frame {
        head: [0.0; 4],
        alpha: 0.5,
        body: [0.0; 3],
        mouth: 0.4,
    };
    if t < 0.9 {
        f.mouth = 1.0;
    } else if (TWITCH_S..TWITCH_S + 0.35).contains(&t) {
        f.mouth = 0.9;
        f.head[3] = 0.25;
    } else if (PEEK_S..DEAD_AGAIN_S).contains(&t) {
        let into = t - PEEK_S;
        let yaw = match into {
            s if s < 0.9 => 0.0,
            s if s < 1.4 => 0.35,
            s if s < 1.9 => -0.35,
            _ => 0.0,
        };
        // Chin on the chest: past its own feet, at whoever shot it.
        f.head = [-1.05, -1.05, yaw, 0.0];
        f.alpha = if into < 0.9 { 0.06 } else { 0.2 };
        f.mouth = 0.0;
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Leaning little enough to stay on its feet until it is told to go over, and never a jump
    /// of the body the legs cannot follow.
    #[test]
    fn it_stays_on_its_feet_until_it_is_time() {
        let gun = [0.0, 0.3, 0.2, 0.0];
        let mut last: Option<Frame> = None;
        for k in 0..(DYING_S * 50.0) as usize {
            let f = dying(k as f64 * 0.02, gun);
            assert!(f.body[1].abs() <= 0.2 && f.body[2].abs() <= 0.14, "{f:?}");
            assert!((0.0..=1.0).contains(&f.mouth));
            if let Some(last) = last {
                for i in 1..3 {
                    assert!((f.body[i] - last.body[i]).abs() < 0.08, "at {k}: {f:?}");
                }
            }
            last = Some(f);
        }
    }

    #[test]
    fn a_dead_duck_twitches_peeks_once_and_dies_again() {
        assert_eq!(dead(2.0).head, [0.0; 4]);
        assert!(dead(TWITCH_S + 0.1).mouth > 0.8);
        assert!(dead(5.0).head[0] < -1.0);
        assert_eq!(dead(7.0).head, [0.0; 4]);
        let peeks = (0..400)
            .map(|k| dead(k as f64 * 0.02).head[0] < -0.5)
            .collect::<Vec<_>>()
            .windows(2)
            .filter(|w| !w[0] && w[1])
            .count();
        assert_eq!(peeks, 1);
    }
}
