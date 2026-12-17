//! The robot's voice: a tiny seedable synth for pet vocalisations.
//!
//! A single integer seed deterministically derives a [`Personality`] — pitch register,
//! harmonic tilt, nasality, vibrato, quackiness, tempo. Two seeds sound like two different
//! creatures; the same seed always sounds the same. Each sound **tag** has several
//! **variants** (small re-rolls within the same voice) so the duck doesn't sound like a
//! stuck recording.
//!
//! Tags: `alarm`, `greet`, `inquire`, `peck`, `chirp`, `coo`, `wheee`. `wheee` is segmented
//! (start / loop / end) so `robotd` can stream it for as long as the ride lasts.
//!
//! ## Ported from Python, and what that changed
//!
//! This is `apirrone/microduck_sounds` (numpy) rewritten in Rust so a release carries its
//! own voice generator — no venv, no numpy, no ffmpeg on the board. The recipes are ported
//! faithfully, but the random streams are not numpy's, and rendering is 48 kHz native
//! instead of 22.05 kHz + resample — so **every robot's voice re-rolls once** when the bank
//! regenerates. That is a bank-version bump ([`BANK_VERSION`]), the same event as a synth
//! retune upstream, not data loss: the voice is derived from the SoC serial and stays
//! stable from here on, guarded by the pinned-RNG test in `rng.rs`.
//!
//! Not ported: the `parrot` module (mic → learned-phrase squawks) — an experiment nothing
//! in the runtime shipped; it can follow if it ever graduates.

pub mod chorale;
pub mod personality;
pub mod revoice;
pub mod rng;
pub mod stream;
pub mod synth;
pub mod voices;

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};

pub use personality::Personality;
pub use stream::Stream;
pub use synth::SR;

/// Bump when the synth changes enough that existing banks should re-render on the next
/// install — the `.seed` marker includes it, so old banks stop matching and regenerate.
/// v4 was the last Python bank; v5 is the Rust port (new RNG, 48 kHz native); v6 adds `bwep`,
/// and leaves every other tag as it was; v7 adds the [`MUFFLED`] takes, and leaves the rest too.
pub const BANK_VERSION: u32 = 7;

/// The bank's second take of every sound, the beak shut on something, in this directory beside the
/// tags and laid out as they are.
pub const MUFFLED: &str = "muffled";

/// A recipe: personality + variant in, f32 mono at [`SR`] out.
pub type Recipe = fn(&Personality, u32) -> Vec<f32>;

/// Every tag and its recipe. Order is the render order, nothing more.
pub const TAGS: [(&str, Recipe); 8] = [
    ("alarm", voices::alarm),
    ("greet", voices::greet),
    ("inquire", voices::inquire),
    ("peck", voices::peck),
    ("chirp", voices::chirp),
    ("coo", voices::coo),
    ("wheee", voices::wheee),
    ("bwep", voices::bwep),
];

/// How many variants each tag gets. The robot picks a random variant at play time, so more
/// variants directly means a more organic-feeling duck. `chirp` (mouth trigger) and `greet`
/// (wake-up) are the most-heard tags, so they get the most.
pub fn variant_count(tag: &str) -> u32 {
    match tag {
        "greet" | "chirp" => 12,
        "wheee" => 6,
        _ => 10,
    }
}

/// Synthesize one sound. Returns f32 mono at [`SR`].
pub fn render(tag: &str, p: &Personality, variant: u32) -> Result<Vec<f32>> {
    let recipe = TAGS
        .iter()
        .find(|(name, _)| *name == tag)
        .map(|(_, f)| f)
        .with_context(|| format!("unknown tag {tag:?}"))?;
    Ok(recipe(p, variant))
}

/// One sound's segments, in playing order, with the beak shut on something. The middle one of
/// three is a loop. One gain for all, so the levels still meet.
fn muffled(p: &Personality, segments: &[&[f32]]) -> Vec<Vec<f32>> {
    // Above the lowest duck's hum: its speaker makes nothing much under 300 Hz. The ride climbs to
    // about twice the register, and its hum with it.
    let top = if segments.len() > 1 { 2.6 } else { 1.5 };
    let cutoff = (top * p.pitch_center_hz).max(500.0);
    let mut out: Vec<Vec<f32>> = (0..segments.len())
        .map(|i| {
            let before = segments[i.min(1).min(segments.len() - 1)];
            let before = if i == 0 { &[][..] } else { before };
            synth::muffle(segments[i], before, cutoff)
        })
        .collect();
    let peak = |x: &[f32]| x.iter().fold(0.0f32, |m, v| m.max(v.abs()));
    let was = segments.iter().map(|x| peak(x)).fold(0.0, f32::max);
    let is = out.iter().map(|x| peak(x)).fold(1e-9, f32::max);
    for v in out.iter_mut().flatten() {
        *v *= was / is;
    }
    out
}

/// [`render`], with the beak shut on something.
pub fn render_muffled(tag: &str, p: &Personality, variant: u32) -> Result<Vec<f32>> {
    if tag == "wheee" {
        let (start, loop_seg, end) = voices::wheee_segments(p, variant);
        let m = muffled(p, &[&start, &loop_seg, &end]);
        return Ok([&m[0][..], &m[1], &m[1], &m[2]].concat());
    }
    Ok(muffled(p, &[&render(tag, p, variant)?]).remove(0))
}

/// Write a buffer as a 16-bit mono wav at [`SR`].
pub fn to_wav(buffer: &[f32], path: &Path) -> Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: SR,
        bits_per_sample: 16,
        sample_format: hound::SampleFormat::Int,
    };
    let mut writer =
        hound::WavWriter::create(path, spec).with_context(|| path.display().to_string())?;
    for sample in synth::to_i16(buffer) {
        writer.write_sample(sample)?;
    }
    writer.finalize()?;
    Ok(())
}

/// Read a mono wav at [`SR`] (16-bit or float), as f32 in -1..1.
///
/// Any other rate is refused rather than resampled: everything this crate writes and everything
/// the robot plays is 48 kHz, so another rate is a file that was never meant for a duck.
pub fn read_wav(path: &Path) -> Result<Vec<f32>> {
    let mut reader = hound::WavReader::open(path).with_context(|| path.display().to_string())?;
    let spec = reader.spec();
    anyhow::ensure!(
        spec.sample_rate == SR,
        "{}: {} Hz, not {SR}",
        path.display(),
        spec.sample_rate
    );
    let samples: Vec<f32> = match spec.sample_format {
        hound::SampleFormat::Float => reader.samples::<f32>().collect::<Result<_, _>>()?,
        hound::SampleFormat::Int => {
            let scale = 1.0 / (1u64 << (spec.bits_per_sample - 1)) as f32;
            reader
                .samples::<i32>()
                .map(|s| s.map(|v| v as f32 * scale))
                .collect::<Result<_, _>>()?
        }
    };
    let channels = usize::from(spec.channels.max(1));
    Ok(samples
        .chunks(channels)
        .map(|frame| frame.iter().sum::<f32>() / channels as f32)
        .collect())
}

/// Sing the wav at `input`, made in `from`'s voice, again in `to`'s, into `out` (see [`revoice`]).
pub fn revoice_file(input: &Path, out: &Path, from: &Personality, to: &Personality) -> Result<()> {
    let sound = read_wav(input)?;
    to_wav(&revoice::revoice(&sound, from, to), out)
}

/// Render every (tag, variant) pair into `<out_dir>/<tag>/<tag>_<letter>.wav` — the layout
/// `robotd` plays from. Segmented tags write `<tag>_start_<letter>.wav` / `_loop_` /
/// `_end_` triads instead. Every one again under [`MUFFLED`].
pub fn render_all(p: &Personality, out_dir: &Path) -> Result<Vec<PathBuf>> {
    let mut paths = Vec::new();
    for (tag, _) in TAGS {
        for variant in 0..variant_count(tag) {
            let letter = char::from(b'a' + variant as u8);
            if tag == "wheee" {
                let (start, loop_seg, end) = voices::wheee_segments(p, variant);
                let names = ["start", "loop", "end"];
                let shut = muffled(p, &[&start, &loop_seg, &end]);
                for (dir, bufs) in [
                    (out_dir.join(tag), [start, loop_seg, end]),
                    (
                        out_dir.join(MUFFLED).join(tag),
                        shut.try_into().expect("three segments in, three out"),
                    ),
                ] {
                    for (name, buf) in names.iter().zip(bufs) {
                        let path = dir.join(format!("{tag}_{name}_{letter}.wav"));
                        to_wav(&buf, &path)?;
                        paths.push(path);
                    }
                }
            } else {
                let buf = render(tag, p, variant)?;
                let shut = muffled(p, &[&buf]).remove(0);
                for (dir, buf) in [
                    (out_dir.join(tag), buf),
                    (out_dir.join(MUFFLED).join(tag), shut),
                ] {
                    let path = dir.join(format!("{tag}_{letter}.wav"));
                    to_wav(&buf, &path)?;
                    paths.push(path);
                }
            }
        }
    }
    Ok(paths)
}

/// The voice seed this hardware derives — the SoC's efuse serial hashed to a u32.
///
/// The serial is burned into the chip and survives reflashes; it is the same value configd names
/// the robot from, read where this board keeps a per-chip one ([`robotd_params::serial`]).
/// `/etc/machine-id` (unique per OS install) is the fallback for a board without one. sha256 decorrelates consecutive factory serials so two robots from
/// the same batch don't get neighbouring (and thus meaninglessly different) seeds.
pub fn hardware_seed() -> Result<u32> {
    // **One machine, several ducks** — the one situation where deriving identity from hardware is
    // wrong. The simulator runs a robot per container, or several on one laptop, and they would
    // otherwise share a serial and therefore a voice *and a chorale id*: that id is how a duck
    // recognises its own beacon reflected back, so identical ducks drop each other's beacons as
    // their own and can never hear anybody. Nothing on a robot sets this.
    if let Some(named) = std::env::var_os("DUCK_IDENTITY") {
        return Ok(seed_from_id(&named.to_string_lossy()));
    }
    let id = match robotd_params::serial::soc_serial() {
        Some(serial) => serial,
        None => std::fs::read_to_string("/etc/machine-id")
            .map(|s| s.trim().to_owned())
            .context("no SoC serial, and /etc/machine-id is not readable")?,
    };
    Ok(seed_from_id(&id))
}

/// sha256(id), first 8 hex chars as u32 — the exact derivation the Python installer used,
/// so a robot keeps the seed (and personality traits) it already had.
pub fn seed_from_id(id: &str) -> u32 {
    use sha2::{Digest, Sha256};
    let digest = Sha256::digest(id.as_bytes());
    u32::from_be_bytes([digest[0], digest[1], digest[2], digest[3]])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The seed derivation is the robot's identity — pin it against the shell original
    /// (`sha256sum | cut -c1-8` read as hex).
    #[test]
    fn the_seed_derivation_matches_the_installer() {
        // printf 'test-serial' | sha256sum → c96f1146...
        assert_eq!(seed_from_id("test-serial"), 0xC96F_1146);
    }

    #[test]
    fn render_all_writes_the_layout_the_robot_plays_from() {
        let dir = std::env::temp_dir().join(format!("sounds-test-{}", std::process::id()));
        let p = Personality::from_seed(100);
        let paths = render_all(&p, &dir).unwrap();
        // 7 one-shot tags × their variants + wheee (6 × 3 segments).
        let expected = 10 + 12 + 10 + 10 + 12 + 10 + 6 * 3 + 10;
        assert_eq!(paths.len(), 2 * expected, "each with the beak shut too");
        assert!(dir.join("muffled/chirp/chirp_a.wav").exists());
        assert!(dir.join("muffled/wheee/wheee_loop_f.wav").exists());
        assert!(dir.join("chirp/chirp_a.wav").exists());
        assert!(dir.join("chirp/chirp_l.wav").exists(), "12 chirp variants");
        assert!(dir.join("wheee/wheee_loop_f.wav").exists());
        std::fs::remove_dir_all(&dir).ok();
    }
}
