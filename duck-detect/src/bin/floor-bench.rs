//! Does Navette's floor segmentation model run on this board's NPU, how fast, and does it still
//! find the floor?
//!
//! ```text
//! floor-bench --model floor_mmse.rknn --frames /var/tmp/frames --save /var/tmp/floor-masks
//! ```
//!
//! The model is Navette's (`SteveNguyen/reachy-mini-floor-seg-dev`, `v10c_crossdoor`), converted by
//! `scripts/floor_seg_to_rknn.py`: 320×192 RGB uint8 in (the ImageNet normalisation is baked into
//! the `.rknn`), three logit planes out. Planes 0-1 are not-floor / floor, read with a softmax over
//! those two; plane 2 is "under" — floor with something low above it — read with a sigmoid.
//! Drivable = floor > 0.7 and under <= 0.5, Navette's cutoffs.
//!
//! Same three questions as `duck-bench`, in the same order: does it run, does it still see the
//! floor (the mean drivable fraction, and `--save` writes every frame's mask over its picture to look
//! at), and what does it cost — inference, the resize and the decode timed apart, and this
//! process's CPU.
//!
//! The resize here is the CPU's, from a decoded JPEG. On the robot it would be `mediad`'s UYVY
//! sampler or the RGA, so its time is reported on its own line rather than folded into the
//! model's.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use clap::Parser;
use duck_detect::bench::{cpu_seconds, jpegs, percentile, soc_temperature};
use duck_detect::rknn::Model;
use image::imageops::FilterType;

#[derive(Parser)]
#[command(about = "Run Navette's floor model on this board's NPU and report what it costs")]
struct Args {
    /// The `.rknn`, as `scripts/floor_seg_to_rknn.py` writes it (INT8 or fp16).
    #[arg(long)]
    model: PathBuf,

    /// A directory of JPEGs — a capture session works.
    #[arg(long)]
    frames: PathBuf,

    /// Runs before measuring, so the first-call costs are not the answer.
    #[arg(long, default_value_t = 5)]
    warmup: usize,

    /// Run the whole set this many times.
    #[arg(long, default_value_t = 3)]
    passes: usize,

    /// Inferences per second. Paced, as `duck-bench` is, because a board run flat out throttles and
    /// then reports a throttled board's numbers. Navette's loop ran at ~8 Hz on the Reachy Mini;
    /// `--hz 0` for the ceiling.
    #[arg(long, default_value_t = 5.0)]
    hz: f64,

    /// Floor probability cutoff.
    #[arg(long, default_value_t = 0.7)]
    floor_threshold: f32,

    /// "Under" probability cutoff: floor with something low above it is not drivable.
    #[arg(long, default_value_t = 0.5)]
    under_threshold: f32,

    /// Write each frame's drivable mask over its picture (green) here, as PNG, on the first pass.
    #[arg(long)]
    save: Option<PathBuf>,

    /// A line per frame.
    #[arg(long)]
    verbose: bool,
}

/// Logits (3 planes of `pixels`, channel-major) -> drivable mask. Navette's `seg_probs` and
/// `drive_mask`, folded: floor = softmax over planes 0-1, taking plane 1; under = sigmoid(plane 2).
/// The comparisons are done on logits, which is the same test without an `exp` per pixel:
/// `softmax > t` is `z1 - z0 > ln(t / (1 - t))`, and `sigmoid(u) <= t` is `u <= ln(t / (1 - t))`.
fn drivable(logits: &[f32], pixels: usize, floor_t: f32, under_t: f32, mask: &mut Vec<bool>) {
    let logit = |p: f32| (p / (1.0 - p)).ln();
    let (floor_l, under_l) = (logit(floor_t), logit(under_t));
    let (z0, rest) = logits.split_at(pixels);
    let (z1, z2) = rest.split_at(pixels);
    mask.clear();
    mask.extend(
        z0.iter()
            .zip(z1)
            .zip(&z2[..pixels])
            .map(|((&a, &b), &u)| b - a > floor_l && (u <= under_l || u.is_nan())),
    );
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    let args = Args::parse();

    let paths = jpegs(&args.frames)?;
    let mut model = Model::open(&args.model)?;
    let (height, width, channels) = model.input;
    let pixels = width * height;
    println!(
        "runtime api {} · driver {}\nmodel {}×{}×{}, {} outputs\n{} frames, {} passes\n",
        model.api_version,
        model.driver_version,
        width,
        height,
        channels,
        model.output_len,
        paths.len(),
        args.passes
    );
    if channels != 3 {
        bail!("expected an RGB model, got {channels} channels");
    }
    // Three planes the size of the input: the 3-channel floor + under model. A 2-channel model
    // (floor only) would need the under test dropped; not handled until there is one to run.
    if model.output_len != 3 * pixels {
        bail!(
            "expected 3 × {height} × {width} logits, got {} — not the floor + under model",
            model.output_len
        );
    }
    if let Some(dir) = &args.save {
        std::fs::create_dir_all(dir).with_context(|| format!("cannot create {}", dir.display()))?;
    }

    // Decoded once, up front: JPEG decoding is not what is being measured.
    let mut frames = Vec::new();
    for path in &paths {
        let image = image::open(path)
            .with_context(|| format!("cannot decode {}", path.display()))?
            .to_rgb8();
        frames.push((path.clone(), image));
    }

    // Triangle, not nearest: a 4× shrink with nearest aliases, and the model was trained on an
    // area-filtered one (Navette resizes with cv2.INTER_AREA).
    let shrink = |image: &image::RgbImage| {
        image::imageops::resize(image, width as u32, height as u32, FilterType::Triangle)
    };

    let mut raw = Vec::new();
    let mut mask = Vec::new();
    for _ in 0..args.warmup {
        let small = shrink(&frames[0].1);
        model.infer(small.as_raw(), &mut raw)?;
    }

    let mut infer_t: Vec<Duration> = Vec::new();
    let mut resize_t: Vec<Duration> = Vec::new();
    let mut decode_t: Vec<Duration> = Vec::new();
    let mut drivable_sum = 0.0f64;
    let cpu_before = cpu_seconds()?;
    let wall_before = Instant::now();
    let period = (args.hz > 0.0).then(|| Duration::from_secs_f64(1.0 / args.hz));
    let mut next = Instant::now();

    for pass in 0..args.passes {
        for (path, image) in &frames {
            if let Some(period) = period {
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                }
                next += period;
            }
            let t0 = Instant::now();
            let small = shrink(image);
            let t1 = Instant::now();
            model.infer(small.as_raw(), &mut raw)?;
            let t2 = Instant::now();
            drivable(
                &raw,
                pixels,
                args.floor_threshold,
                args.under_threshold,
                &mut mask,
            );
            let t3 = Instant::now();
            resize_t.push(t1 - t0);
            infer_t.push(t2 - t1);
            decode_t.push(t3 - t2);

            if pass == 0 {
                let fraction = mask.iter().filter(|&&m| m).count() as f64 / pixels as f64;
                drivable_sum += fraction;
                if args.verbose {
                    println!(
                        "  {}: {:.1} % drivable ({:.1} ms)",
                        path.file_name().unwrap_or_default().to_string_lossy(),
                        100.0 * fraction,
                        (t2 - t1).as_secs_f64() * 1e3
                    );
                }
                if let Some(dir) = &args.save {
                    let mut out = small.clone();
                    for (pixel, &m) in out.pixels_mut().zip(&mask) {
                        if m {
                            pixel[0] = (pixel[0] as f32 * 0.45) as u8;
                            pixel[1] = (pixel[1] as f32 * 0.45 + 0.55 * 220.0) as u8;
                            pixel[2] = (pixel[2] as f32 * 0.45) as u8;
                        }
                    }
                    let name = path.file_stem().unwrap_or_default().to_string_lossy();
                    out.save(dir.join(format!("{name}.png")))?;
                }
            }
        }
    }

    let wall = wall_before.elapsed();
    let cpu = cpu_seconds()? - cpu_before;
    let n = infer_t.len();
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    let line = |label: &str, v: &mut Vec<Duration>| {
        v.sort();
        println!(
            "{label:<10} p50 {:.1} ms · p95 {:.1} ms · max {:.1} ms",
            ms(percentile(v, 0.50)),
            ms(percentile(v, 0.95)),
            ms(*v.last().unwrap())
        );
    };
    println!();
    line("inference", &mut infer_t);
    line("decode", &mut decode_t);
    line("resize", &mut resize_t);
    println!(
        "           (inference: rknn_run + dequantise; resize: CPU, here only — see the module doc)"
    );
    match period {
        Some(_) => println!("paced at   {:.1} Hz", args.hz),
        None => println!(
            "throughput {:.1} fps flat out — watch the temperature",
            n as f64 / wall.as_secs_f64()
        ),
    }
    let cpu_per_frame = 1e3 * cpu / n as f64;
    let rate = if args.hz > 0.0 {
        args.hz
    } else {
        1000.0 / cpu_per_frame
    };
    println!(
        "cpu        {:.1} ms per frame, resize included — {:.0}% of one core at {:.1} Hz",
        cpu_per_frame,
        0.1 * cpu_per_frame * rate,
        rate
    );
    if let Some(temperature) = soc_temperature() {
        println!("soc temp   {temperature:.0} °C at the end of the run");
    }
    println!(
        "drivable   {:.1} % of pixels, mean over {} frames",
        100.0 * drivable_sum / frames.len() as f64,
        frames.len()
    );
    if let Some(dir) = &args.save {
        println!("masks      {}", dir.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::drivable;

    /// The logit-space test agrees with Navette's probability-space one on either side of each
    /// cutoff.
    #[test]
    fn drivable_matches_the_probability_cutoffs() {
        let sig = |x: f32| 1.0 / (1.0 + (-x).exp());
        // Four pixels: z1 - z0 just above / below logit(0.7) ≈ 0.847, under just below / above 0.
        let z0 = [0.0, 0.0, 0.0, 0.0];
        let z1 = [0.86, 0.83, 3.0, 3.0];
        let z2 = [-5.0, -5.0, -0.01, 0.01];
        let logits: Vec<f32> = z0.iter().chain(&z1).chain(&z2).copied().collect();
        let mut mask = Vec::new();
        drivable(&logits, 4, 0.7, 0.5, &mut mask);
        let expected: Vec<bool> = (0..4)
            .map(|i| sig(z1[i] - z0[i]) > 0.7 && sig(z2[i]) <= 0.5)
            .collect();
        assert_eq!(mask, expected);
        assert_eq!(mask, [true, false, true, false]);
    }
}
