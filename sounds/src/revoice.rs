//! Re-voicing: a sound made in one duck's voice, sung again in another's.
//!
//! The emotions ship as wavs designed by ear on one duck. Played as they are, every duck borrows
//! that one duck's voice for its emotions while its quacks stay its own, so the emotions sound like
//! somebody else. This keeps everything the design put in the sound — when each call starts and
//! stops, how loud it is, where its pitch goes, its breath and its crackle — and sings it with this
//! duck's voice instead:
//!
//! 1. **Read the sound.** Every 5 ms: the pitch (YIN, on a 12 kHz copy, which keeps it cheap on the
//!    board), whether that moment is voiced, and the loudness, averaged over one buzz period of the
//!    source voice so the source's own quack buzz does not leak into the result.
//! 2. **Move the pitch into this duck's register**: every pitch times the ratio of the two voices'
//!    pitch centres, so a contour the designer put a fifth above the source's centre lands a fifth
//!    above this duck's.
//! 3. **Sing it again** with this duck's harmonics, buzz, breath, vibrato and jitter — the shared
//!    core every recipe of the bank uses — under the source's loudness. A stretch with no pitch in
//!    it (a huff) is sung as noise, not as a hum at the last pitch.
//! 4. **Keep the source's noise.** The synth's voice is seven harmonics, so everything in the source
//!    above its seventh harmonic is breath, crackle or a click: what the design added, not whose
//!    voice it is. That band is added back as it was.
//!
//! The pitch track already carries the source's vibrato and jitter, so this duck's own are added
//! only for the part they exceed the source's: a steady voice re-voicing a wobbly one stays as
//! wobbly as the source, never twice as wobbly.
//!
//! The result is peaked like the input, so the emotion stays as loud as it was designed. A sound
//! with nothing voiced in it comes back unchanged, and so does one re-voiced into its own voice.

use crate::personality::Personality;
use crate::synth::{self as s, SR};

/// Analysis rate: the input decimated by 4. Duck pitches stay under 1.2 kHz, so 12 kHz keeps every
/// fundamental YIN needs while dividing its cost by 16.
const DECIMATE: usize = 4;
const AR: f64 = SR as f64 / DECIMATE as f64;
/// One analysis frame every 5 ms.
const HOP: usize = 60;
/// YIN's integration window: 30 ms, two periods of the lowest pitch it looks for.
const WINDOW: usize = 360;
/// The pitch range searched, hertz. Below the lowest a designer used and above the highest squeak.
const F0_MIN: f64 = 70.0;
const F0_MAX: f64 = 1200.0;
/// YIN's absolute threshold, and the aperiodicity above which a frame is not voiced.
const YIN_THRESHOLD: f32 = 0.15;
const VOICED_MAX_APERIODICITY: f32 = 0.35;
/// A frame quieter than this, relative to the loudest, is silence: no pitch is read in it.
const SILENCE_DB: f64 = -50.0;
/// How many loud frames with no pitch in a row make a noise (a huff) rather than the ragged edge
/// of a call: 20 ms.
const NOISE_RUN: usize = 4;
/// Where the source's own noise starts, in multiples of its highest pitch: its seventh harmonic is
/// the voice's last, and the margin puts it more than 35 dB down the high-pass skirt.
const NOISE_ABOVE_HARMONIC: f64 = 12.0;

/// What the analysis read in one frame.
#[derive(Debug, Clone, Copy)]
struct FrameRead {
    /// log2 of the pitch, hertz. Only meaningful when `voiced`.
    log_f0: f64,
    voiced: bool,
    /// Above the silence floor.
    loud: bool,
}

/// Sing `input` (mono, [`SR`]) again in `to`'s voice. `from` is the voice it was made with.
pub fn revoice(input: &[f32], from: &Personality, to: &Personality) -> Vec<f32> {
    if from.seed == to.seed || input.len() < WINDOW * DECIMATE * 2 {
        return input.to_vec();
    }
    let frames = analyse(input);
    let Some(track) = pitch_track(&frames) else {
        return input.to_vec();
    };
    let noisy = noise_runs(&frames);
    let n = input.len();
    let ratio = to.pitch_center_hz / from.pitch_center_hz;

    // Per-sample pitch and voicing, interpolated between frame centres.
    let mut freq = Vec::with_capacity(n);
    let mut voicing = Vec::with_capacity(n);
    for i in 0..n {
        let x = (i as f64 / DECIMATE as f64) / HOP as f64;
        let k = (x.floor() as usize).min(track.len() - 1);
        let k1 = (k + 1).min(track.len() - 1);
        let w = (x - k as f64).clamp(0.0, 1.0);
        let lf = track[k] + (track[k1] - track[k]) * w;
        freq.push((2f64.powf(lf) * ratio).clamp(F0_MIN * 0.5, 2000.0) as f32);
        let v0 = if noisy[k] { 0.0 } else { 1.0 };
        let v1 = if noisy[k1] { 0.0 } else { 1.0 };
        voicing.push(v0 + (v1 - v0) * w as f32);
    }
    // A 10 ms ramp between voice and noise, so a voicing decision is a crossfade, not a click.
    let voicing = moving_average(&voicing, (0.010 * f64::from(SR)) as usize);
    let envelope = envelope(input, from);

    // This duck's voice along that contour. Vibrato and jitter only beyond what the contour,
    // read off the source, already carries.
    let mut voice_of = *to;
    voice_of.vibrato_depth = (to.vibrato_depth - from.vibrato_depth).max(0.0);
    voice_of.jitter_depth = (to.jitter_depth - from.jitter_depth).max(0.0);
    let mut rng = to.variant_rng("revoice", 0);
    let t: Vec<f32> = (0..n).map(|i| i as f32 / SR as f32).collect();
    let mut sung = crate::voices::voice(&voice_of, &t, &freq, &mut rng, 1.0, 1.0);
    let mut noise = s::pink_noise(n, &mut rng);
    unit_rms(&mut sung);
    unit_rms(&mut noise);

    let mut out: Vec<f32> = (0..n)
        .map(|i| envelope[i] * (voicing[i] * sung[i] + (1.0 - voicing[i]) * noise[i]))
        .collect();

    // The source's breath, crackle and clicks: everything above its highest seventh harmonic.
    let mut highest: Vec<f64> = frames
        .iter()
        .filter(|f| f.voiced)
        .map(|f| f.log_f0)
        .collect();
    highest.sort_by(f64::total_cmp);
    let top = 2f64.powf(highest[(highest.len() - 1) * 99 / 100]);
    let cutoff = NOISE_ABOVE_HARMONIC * top;
    if cutoff < 0.4 * f64::from(SR) {
        for (o, r) in out.iter_mut().zip(high_pass(input, cutoff)) {
            *o += r;
        }
    }

    let peak = input.iter().fold(0.0f32, |m, &v| m.max(v.abs()));
    if peak > 0.0 {
        s::normalise(&mut out, 20.0 * f64::from(peak).log10());
    }
    out
}

/// The source's loudness, per sample.
///
/// Averaged over one period of the source's buzz (its AM), so the buzz itself stays out and the
/// target's own buzz is what is heard. That average also starts a call half a period early and
/// ends it half a period late, so it is gated by a 10 ms one: where that one has fallen to
/// nothing, the call has not started yet or is already over.
fn envelope(input: &[f32], from: &Personality) -> Vec<f32> {
    let sr = f64::from(SR);
    let buzz_period = (sr / from.am_rate_hz.max(1.0)).clamp(0.010 * sr, 0.050 * sr) as usize;
    let long = rms_envelope(input, buzz_period);
    let short = rms_envelope(input, (0.010 * sr) as usize);
    long.iter()
        .zip(&short)
        .map(|(&l, &s)| {
            if l > 0.0 {
                l * (2.0 * s / l).min(1.0)
            } else {
                0.0
            }
        })
        .collect()
}

/// Which frames are a noise of their own: loud, no pitch, and for at least [`NOISE_RUN`] frames.
fn noise_runs(frames: &[FrameRead]) -> Vec<bool> {
    let mut noisy = vec![false; frames.len()];
    let mut k = 0;
    while k < frames.len() {
        if frames[k].loud && !frames[k].voiced {
            let start = k;
            while k < frames.len() && frames[k].loud && !frames[k].voiced {
                k += 1;
            }
            if k - start >= NOISE_RUN {
                noisy[start..k].fill(true);
            }
        } else {
            k += 1;
        }
    }
    noisy
}

/// Eighth-order Butterworth high-pass (four RBJ biquads): steep enough that the source's own
/// harmonics stay out of the noise it hands over.
fn high_pass(x: &[f32], cutoff_hz: f64) -> Vec<f32> {
    let mut y: Vec<f64> = x.iter().map(|&v| f64::from(v)).collect();
    for q in [0.509_795_6, 0.601_344_9, 0.899_976_2, 2.562_915_5] {
        let w0 = std::f64::consts::TAU * cutoff_hz / f64::from(SR);
        let alpha = w0.sin() / (2.0 * q);
        let cos = w0.cos();
        let a0 = 1.0 + alpha;
        let b0 = (1.0 + cos) / 2.0 / a0;
        let b1 = -(1.0 + cos) / a0;
        let b2 = b0;
        let a1 = -2.0 * cos / a0;
        let a2 = (1.0 - alpha) / a0;
        let (mut x1, mut x2, mut y1, mut y2) = (0.0, 0.0, 0.0, 0.0);
        for v in &mut y {
            let x0 = *v;
            let out = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            (x2, x1, y2, y1) = (x1, x0, y1, out);
            *v = out;
        }
    }
    y.into_iter().map(|v| v as f32).collect()
}

/// YIN over the decimated input, one [`FrameRead`] per [`HOP`].
fn analyse(input: &[f32]) -> Vec<FrameRead> {
    let x = decimate(input);
    let tau_min = (AR / F0_MAX).floor() as usize;
    let tau_max = (AR / F0_MIN).ceil() as usize;
    let span = WINDOW + tau_max;
    let frames = x.len().div_ceil(HOP);
    let energies: Vec<f64> = (0..frames)
        .map(|k| {
            let c = k * HOP;
            let lo = c.saturating_sub(WINDOW / 2);
            let hi = (c + WINDOW / 2).min(x.len());
            let sum: f64 = x[lo..hi].iter().map(|&v| f64::from(v) * f64::from(v)).sum();
            sum / (hi - lo).max(1) as f64
        })
        .collect();
    let loudest = energies.iter().copied().fold(0.0, f64::max);
    let floor = loudest * 10f64.powf(SILENCE_DB / 10.0);

    let mut d = vec![0.0f32; tau_max + 1];
    (0..frames)
        .map(|k| {
            let silent = FrameRead {
                log_f0: 0.0,
                voiced: false,
                loud: false,
            };
            if energies[k] <= floor || loudest == 0.0 {
                return silent;
            }
            let unvoiced = FrameRead {
                loud: true,
                ..silent
            };
            // The window starts half a window before the frame centre, pulled in at the ends so
            // it always has `span` samples to compare.
            if x.len() < span {
                return silent;
            }
            let start = (k * HOP).saturating_sub(WINDOW / 2).min(x.len() - span);
            let w = &x[start..start + span];
            // Difference function and its cumulative-mean normalisation.
            let mut running = 0.0f32;
            d[0] = 1.0;
            for tau in 1..=tau_max {
                let mut acc = 0.0f32;
                for j in 0..WINDOW {
                    let e = w[j] - w[j + tau];
                    acc += e * e;
                }
                running += acc;
                d[tau] = if running > 0.0 {
                    acc * tau as f32 / running
                } else {
                    1.0
                };
            }
            // The first dip under the threshold, followed to its bottom; else the deepest dip.
            let mut best = None;
            let mut tau = tau_min.max(2);
            while tau < tau_max {
                if d[tau] < YIN_THRESHOLD {
                    while tau + 1 < tau_max && d[tau + 1] < d[tau] {
                        tau += 1;
                    }
                    best = Some(tau);
                    break;
                }
                tau += 1;
            }
            let tau = best.unwrap_or_else(|| {
                (tau_min.max(2)..tau_max)
                    .min_by(|&a, &b| d[a].total_cmp(&d[b]))
                    .unwrap_or(tau_min)
            });
            if d[tau] > VOICED_MAX_APERIODICITY {
                return unvoiced;
            }
            // Parabolic interpolation around the dip.
            let (a, b, c) = (d[tau - 1], d[tau], d[tau + 1]);
            let denom = a - 2.0 * b + c;
            let shift = if denom.abs() > 1e-9 {
                (0.5 * (a - c) / denom).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let period = tau as f64 + f64::from(shift);
            FrameRead {
                log_f0: (AR / period).log2(),
                voiced: true,
                loud: true,
            }
        })
        .collect()
}

/// The frames' pitch as one continuous curve (log2 hertz per frame), or `None` with nothing voiced.
///
/// Voiced frames are median-filtered over five, which removes YIN's lone octave slips; the
/// unvoiced gaps are bridged by a straight line between their neighbours, and the ends hold.
fn pitch_track(frames: &[FrameRead]) -> Option<Vec<f64>> {
    let voiced: Vec<usize> = (0..frames.len()).filter(|&k| frames[k].voiced).collect();
    if voiced.is_empty() {
        return None;
    }
    let mut smooth = vec![0.0; frames.len()];
    for (idx, &k) in voiced.iter().enumerate() {
        let lo = idx.saturating_sub(2);
        let hi = (idx + 3).min(voiced.len());
        // Only neighbours that are actually near in time: a new call is not smoothed into the last.
        let mut near: Vec<f64> = voiced[lo..hi]
            .iter()
            .filter(|&&j| j.abs_diff(k) <= 4)
            .map(|&j| frames[j].log_f0)
            .collect();
        near.sort_by(f64::total_cmp);
        smooth[k] = near[near.len() / 2];
    }
    let mut track = vec![0.0; frames.len()];
    let first = voiced[0];
    let last = voiced[voiced.len() - 1];
    for (k, out) in track.iter_mut().enumerate() {
        *out = if k <= first {
            smooth[first]
        } else if k >= last {
            smooth[last]
        } else if frames[k].voiced {
            smooth[k]
        } else {
            let after = voiced.partition_point(|&j| j < k);
            let (a, b) = (voiced[after - 1], voiced[after]);
            let w = (k - a) as f64 / (b - a) as f64;
            smooth[a] + (smooth[b] - smooth[a]) * w
        };
    }
    Some(track)
}

/// Low-pass under the analysis Nyquist, then keep one sample in [`DECIMATE`].
fn decimate(x: &[f32]) -> Vec<f32> {
    // A windowed-sinc low-pass at 5 kHz: under the 6 kHz Nyquist of the 12 kHz copy.
    const TAPS: usize = 63;
    let fc = 5000.0 / f64::from(SR);
    let mid = (TAPS / 2) as f64;
    let mut h: Vec<f32> = (0..TAPS)
        .map(|i| {
            let m = i as f64 - mid;
            let sinc = if m == 0.0 {
                2.0 * fc
            } else {
                (std::f64::consts::TAU * fc * m).sin() / (std::f64::consts::PI * m)
            };
            let hann = 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / (TAPS - 1) as f64).cos();
            (sinc * hann) as f32
        })
        .collect();
    let gain: f32 = h.iter().sum();
    for v in &mut h {
        *v /= gain;
    }
    (0..x.len())
        .step_by(DECIMATE)
        .map(|i| {
            let mut acc = 0.0f32;
            for (j, &c) in h.iter().enumerate() {
                let idx = i as isize + j as isize - mid as isize;
                if idx >= 0 && (idx as usize) < x.len() {
                    acc += c * x[idx as usize];
                }
            }
            acc
        })
        .collect()
}

/// RMS over a centred window of `len` samples, per sample.
fn rms_envelope(x: &[f32], len: usize) -> Vec<f32> {
    let len = len.max(1);
    let mut prefix = Vec::with_capacity(x.len() + 1);
    prefix.push(0.0f64);
    for &v in x {
        let last = *prefix.last().unwrap_or(&0.0);
        prefix.push(last + f64::from(v) * f64::from(v));
    }
    (0..x.len())
        .map(|i| {
            let lo = i.saturating_sub(len / 2);
            let hi = (i + len - len / 2).min(x.len());
            ((prefix[hi] - prefix[lo]) / (hi - lo).max(1) as f64).sqrt() as f32
        })
        .collect()
}

/// Centred moving average over `len` samples.
fn moving_average(x: &[f32], len: usize) -> Vec<f32> {
    let len = len.max(1);
    let mut prefix = Vec::with_capacity(x.len() + 1);
    prefix.push(0.0f64);
    for &v in x {
        let last = *prefix.last().unwrap_or(&0.0);
        prefix.push(last + f64::from(v));
    }
    (0..x.len())
        .map(|i| {
            let lo = i.saturating_sub(len / 2);
            let hi = (i + len - len / 2).min(x.len());
            ((prefix[hi] - prefix[lo]) / (hi - lo).max(1) as f64) as f32
        })
        .collect()
}

/// Scale to an RMS of 1 (left alone when silent).
fn unit_rms(x: &mut [f32]) {
    let rms = (x.iter().map(|&v| f64::from(v) * f64::from(v)).sum::<f64>() / x.len().max(1) as f64)
        .sqrt();
    if rms > 1e-12 {
        let g = (1.0 / rms) as f32;
        for v in x {
            *v *= g;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plain tone at `hz`, `secs` long.
    fn tone(hz: f64, secs: f64) -> Vec<f32> {
        (0..(secs * f64::from(SR)) as usize)
            .map(|i| (0.5 * (std::f64::consts::TAU * hz * i as f64 / f64::from(SR)).sin()) as f32)
            .collect()
    }

    #[test]
    fn the_pitch_read_is_the_pitch_played() {
        for hz in [140.0, 238.0, 520.0] {
            let frames = analyse(&tone(hz, 0.5));
            let voiced: Vec<f64> = frames
                .iter()
                .filter(|f| f.voiced)
                .map(|f| 2f64.powf(f.log_f0))
                .collect();
            assert!(voiced.len() > frames.len() / 2, "{hz} Hz is voiced");
            let mean = voiced.iter().sum::<f64>() / voiced.len() as f64;
            assert!((mean / hz - 1.0).abs() < 0.01, "read {mean:.1} Hz for {hz}");
        }
    }

    #[test]
    fn the_same_voice_is_left_alone() {
        let p = Personality::from_seed(4_145_077_059);
        let x = tone(238.0, 0.5);
        assert_eq!(revoice(&x, &p, &p), x);
    }

    #[test]
    fn silence_and_noise_come_back_unchanged() {
        let from = Personality::from_seed(1);
        let to = Personality::from_seed(2);
        let silence = vec![0.0f32; SR as usize];
        assert_eq!(revoice(&silence, &from, &to), silence);
    }

    /// The point of it: the re-voiced sound sits where the new voice's centre is, by the ratio of
    /// the two centres, and keeps the length and the peak it was designed with.
    #[test]
    fn the_pitch_moves_by_the_ratio_of_the_two_centres_and_the_rest_stays() {
        let from = Personality::from_seed(4_145_077_059);
        let to = (0..200)
            .map(Personality::from_seed)
            .find(|p| p.pitch_center_hz > 1.5 * from.pitch_center_hz && p.pitch_center_hz < 600.0)
            .expect("a higher duck");
        let x = tone(200.0, 0.6);
        let y = revoice(&x, &from, &to);
        assert_eq!(y.len(), x.len());
        let peak = |v: &[f32]| v.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
        assert!((peak(&y) - peak(&x)).abs() < 1e-3);
        let read: Vec<f64> = analyse(&y)
            .iter()
            .filter(|f| f.voiced)
            .map(|f| 2f64.powf(f.log_f0))
            .collect();
        let mut sorted = read.clone();
        sorted.sort_by(f64::total_cmp);
        let median = sorted[sorted.len() / 2];
        let want = 200.0 * to.pitch_center_hz / from.pitch_center_hz;
        assert!(
            (median / want - 1.0).abs() < 0.05,
            "read {median:.1} Hz, want {want:.1}"
        );
    }
}
