//! How dark it is where the camera looks: how hard the sensor works to see.
//!
//! An exposure loop, this daemon's or the 3A engine's, turns the shutter and the gain up as the light
//! goes, so the two multiplied say how little of it there is, and say it when the picture itself does
//! not: a converged picture is as bright at night as at noon. Measured on a GC2093 (2026-12-16), in
//! milliseconds of shutter times gain: a lit room 10, a dim one 80, a dark one 310 to 390, and 160 to
//! 330 there with the robot's own flashlight at a tenth.
//!
//! Read off the sensor's V4L2 controls, only while somebody watches for motion
//! ([`crate::motion`]), and seldom: a room does not go dark five times a second.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use crate::sensor::Exposure;

/// Between two readings. Each runs `v4l2-ctl` once, about 12 ms.
const EVERY: Duration = Duration::from_secs(5);

static SENSOR: OnceLock<(String, Exposure)> = OnceLock::new();

/// The camera to read. Called once, at start, with a real one only.
pub fn metered_by(device: String, exposure: Exposure) {
    let _ = SENSOR.set((device, exposure));
}

/// The reading, for as long as somebody watches.
#[derive(Default)]
pub struct Light {
    asked: Option<Instant>,
    /// Hundredths of a millisecond; 0 is none yet, or none to be had.
    latest: Arc<AtomicU32>,
    reading: Arc<AtomicBool>,
}

impl Light {
    /// The last reading, asking for the next one when it is due. Never waits for it: a look has the
    /// camera's frame in hand.
    pub fn camera_ms(&mut self, now: Instant) -> Option<f64> {
        if let Some((device, exposure)) = SENSOR.get()
            && self.asked.is_none_or(|at| now.duration_since(at) >= EVERY)
            && !self.reading.swap(true, Ordering::AcqRel)
        {
            self.asked = Some(now);
            let (latest, reading) = (Arc::clone(&self.latest), Arc::clone(&self.reading));
            std::thread::spawn(move || {
                let ms = read(device, exposure).map_or(0, |ms| (ms * 100.0) as u32);
                latest.store(ms, Ordering::Relaxed);
                reading.store(false, Ordering::Release);
            });
        }
        match self.latest.load(Ordering::Relaxed) {
            0 => None,
            v => Some(f64::from(v) / 100.0),
        }
    }
}

fn read(device: &str, exposure: &Exposure) -> Option<f64> {
    let output = std::process::Command::new("v4l2-ctl")
        .args(["-d", device, "--get-ctrl=exposure,analogue_gain"])
        .output()
        .ok()?;
    parse(&String::from_utf8_lossy(&output.stdout), exposure)
}

/// `exposure: 338` and `analogue_gain: 66`, one a line, among whatever else it says.
fn parse(said: &str, exposure: &Exposure) -> Option<f64> {
    let value = |name: &str| {
        said.lines()
            .filter_map(|l| l.split_once(':'))
            .find(|(k, _)| k.trim() == name)
            .and_then(|(_, v)| v.trim().parse::<f64>().ok())
    };
    let gain = value("analogue_gain")? / f64::from(exposure.unity_gain);
    Some(value("exposure")? * exposure.line_us / 1000.0 * gain)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensor::GC2093;

    #[test]
    fn it_reads_the_rooms_it_was_measured_in() {
        let ms = |lines: u32, gain: u32| {
            let said = format!(
                "VIDIOC_SUBDEV_S_CLIENT_CAP: failed: Inappropriate ioctl for device\n\
                 exposure: {lines}\nanalogue_gain: {gain}\n"
            );
            parse(&said, &GC2093.exposure).unwrap()
        };
        assert!((ms(338, 66) - 10.3).abs() < 0.2, "lit");
        assert!((ms(1350, 130) - 81.0).abs() < 2.0, "dim");
        assert!((ms(1350, 622) - 389.0).abs() < 3.0, "dark");
        assert_eq!(parse("unknown control 'exposure'", &GC2093.exposure), None);
    }
}
