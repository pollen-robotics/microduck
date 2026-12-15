//! The head IMU chip's own orientation, as Navette's "up".
//!
//! Navette's attitude filter (`navette_runtime::up::UpFilter`) is given only a time, the gyro and
//! the accelerometer. While the duck walks the accelerometer reads the steps, so a filter built on
//! it tilts the floor and smears the map; the chip's fusion (`HeadImuFrame.quat`) does not. The
//! chip's "up" therefore travels beside the sample, found by its time, and the filter Navette is
//! given ([`ChipUp::filter`]) answers that and ignores what it was fed.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use navette_runtime::up::{SharedMakeFilter, UpFilter};

use crate::duck::{M3, apply, lock, qmat};

/// How long an "up" is kept. Navette holds the first second of samples back while it measures
/// |g|, then feeds them all at once: the history must outlast that.
const HISTORY_S: f64 = 2.0;

/// The chip's "up" in the camera frame, by the time of the sample it belongs to.
#[derive(Default)]
pub struct ChipUp {
    hist: Mutex<VecDeque<(f64, [f64; 3])>>,
}

impl ChipUp {
    /// The "up" of the sample at `t` (the very same f64 the sample carries), before the sample.
    pub fn push(&self, t: f64, up: [f64; 3]) {
        let mut h = lock(&self.hist);
        h.push_back((t, up));
        while h.front().is_some_and(|(t0, _)| t - t0 > HISTORY_S) {
            h.pop_front();
        }
    }

    /// The "up" pushed at exactly `t`; None for a sample that had none (or a NaN time).
    pub fn at(&self, t: f64) -> Option<[f64; 3]> {
        lock(&self.hist)
            .iter()
            .rev()
            .find(|(t0, _)| *t0 == t)
            .map(|(_, u)| *u)
    }

    /// What `runtime::Options::up_filter` takes: a filter that returns [`ChipUp::at`].
    pub fn filter(self: &Arc<Self>) -> SharedMakeFilter {
        let chip = self.clone();
        Arc::new(move |g| {
            Box::new(ChipFilter {
                chip: chip.clone(),
                g,
            })
        })
    }
}

struct ChipFilter {
    chip: Arc<ChipUp>,
    g: f64,
}

impl UpFilter for ChipFilter {
    fn update(&mut self, t: f64, _gyro: [f64; 3], _acc: [f64; 3]) -> Option<[f64; 3]> {
        self.chip.at(t)
    }

    fn g(&self) -> f64 {
        self.g
    }
}

/// "Up" in the camera frame from the chip's quaternion (scalar-first, sensor to world, gravity
/// down): the third row of its matrix is the world's z in sensor axes. None for a quaternion that
/// is zero or not finite: no "up" for that sample, never a wrong one.
pub fn up_in_camera(quat: [f64; 4], imu_to_camera: &M3) -> Option<[f64; 3]> {
    let n = quat.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !n.is_finite() || n == 0.0 {
        return None;
    }
    let r = qmat(quat);
    let up = apply(imu_to_camera, r[2]);
    up.iter().all(|v| v.is_finite()).then_some(up)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_1_SQRT_2;

    const IDENTITY: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    #[test]
    fn level_is_up_along_z() {
        let up = up_in_camera([1.0, 0.0, 0.0, 0.0], &IDENTITY).unwrap();
        assert_eq!(up, [0.0, 0.0, 1.0]);
    }

    /// The quaternion takes sensor axes to the world, so "up" in the sensor is the third row of
    /// its matrix.
    #[test]
    fn a_roll_turns_up() {
        let q = [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0, 0.0];
        let up = up_in_camera(q, &IDENTITY).unwrap();
        assert!(
            up.iter()
                .zip([0.0, 1.0, 0.0])
                .all(|(a, b)| (a - b).abs() < 1e-9),
            "{up:?}"
        );
    }

    #[test]
    fn no_quaternion_no_up() {
        assert_eq!(up_in_camera([0.0; 4], &IDENTITY), None);
        assert_eq!(up_in_camera([1.0, f64::NAN, 0.0, 0.0], &IDENTITY), None);
        assert_eq!(
            up_in_camera([1.0, f64::INFINITY, 0.0, 0.0], &IDENTITY),
            None
        );
    }

    #[test]
    fn a_sample_with_no_up_gives_none() {
        let chip = Arc::new(ChipUp::default());
        chip.push(1.0, [0.0, 0.0, 1.0]);
        let mut f = chip.filter()(9.81);
        assert_eq!(f.update(1.5, [0.0; 3], [0.0, 0.0, 9.81]), None);
        assert_eq!(f.update(f64::NAN, [0.0; 3], [0.0; 3]), None);
    }

    /// The filter Navette gets answers the pushed "up" whatever the gyro and accelerometer say.
    #[test]
    fn the_filter_returns_the_pushed_up() {
        let chip = Arc::new(ChipUp::default());
        let t = 1_234_567_890_f64 * 1e-9;
        chip.push(t, [0.0, 0.6, 0.8]);
        let mut f = chip.filter()(9.81);
        assert_eq!(f.g(), 9.81);
        assert_eq!(
            f.update(t, [5.0, -3.0, 1.0], [9.0, 9.0, 9.0]),
            Some([0.0, 0.6, 0.8])
        );
        assert_eq!(f.update(t, [0.0; 3], [0.0; 3]), Some([0.0, 0.6, 0.8]));
    }

    #[test]
    fn old_ups_are_forgotten() {
        let chip = ChipUp::default();
        for i in 0..300 {
            chip.push(f64::from(i) / 60.0, [0.0, 0.0, 1.0]);
        }
        assert_eq!(chip.at(0.0), None);
        assert!(chip.at(299.0 / 60.0).is_some());
        // 2 s back from the newest is still there
        assert!(chip.at(180.0 / 60.0).is_some());
    }
}
