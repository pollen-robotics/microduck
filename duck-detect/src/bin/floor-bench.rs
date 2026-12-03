//! Does Navette's floor segmentation model run on this board, how fast, and does it still find the
//! floor — on the NPU, or on the CPU the way the Reachy Mini's CM4 runs it?
//!
//! ```text
//! floor-bench --model floor_mmse.rknn --frames /var/tmp/frames --save /var/tmp/out/mmse
//! floor-bench --model floor.onnx --threads 2 --frames /var/tmp/frames --save /var/tmp/out/cpu
//! ```
//!
//! The model is Navette's (`SteveNguyen/reachy-mini-floor-seg-dev`, `v10c_crossdoor`): 320×192 RGB
//! in, three logit planes out. Planes 0-1 are not-floor / floor, read with a softmax over those two;
//! plane 2 is "under" — floor with something low above it — read with a sigmoid. Drivable = floor >
//! 0.7 and under <= 0.5, Navette's cutoffs. A `.rknn` (from `scripts/floor_seg_to_rknn.py`, INT8 or
//! fp16) runs on the NPU with the ImageNet normalisation baked in; a `.onnx` runs on the CPU through
//! ONNX Runtime with the normalisation done here — the model as the CM4 runs it.
//!
//! Same three questions as `duck-bench`, in the same order: does it run, does it still see the
//! floor (the mean drivable fraction; `--save` keeps every frame's input, floor probability and
//! mask so backends can be compared pixel for pixel), and what does it cost — inference, the resize
//! and the decode timed apart, and this process's CPU.
//!
//! The resize here is the CPU's, from a decoded image. On the robot it would be `mediad`'s UYVY
//! sampler or the RGA, so its time is reported on its own line rather than folded into the
//! model's.

use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use clap::Parser;
use duck_detect::bench::{cpu_seconds, images, percentile, soc_temperature};
use duck_detect::floor::{MEAN, STD, decode};
use duck_detect::{onnx, rknn};
use image::imageops::FilterType;

#[derive(Parser)]
#[command(about = "Run Navette's floor model on this board (NPU or CPU) and report what it costs")]
struct Args {
    /// `.rknn` for the NPU, `.onnx` for the CPU.
    #[arg(long)]
    model: PathBuf,

    /// A directory of JPEG or PNG frames — a capture session, or `/frame` snapshots.
    #[arg(long)]
    frames: PathBuf,

    /// CPU only: ONNX Runtime's intra-op threads. Navette runs 2 on the CM4 (1 → 86 ms, 2 → 60,
    /// 3 → 56, 4 → 62 there), leaving the other cores to the rest.
    #[arg(long, default_value_t = 2)]
    threads: usize,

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

    /// Keep, per frame, the model's input (`<frame>_input.png`, 320×192), the floor probability
    /// (`_floor.png`, 0..255) and the drivable mask (`_mask.png`), plus `frames.csv` and
    /// `summary.txt`. First pass only.
    #[arg(long)]
    save: Option<PathBuf>,

    /// A line per frame.
    #[arg(long)]
    verbose: bool,
}

/// The two places the model can run, behind one call.
enum Backend {
    Npu(rknn::Model),
    Cpu(onnx::Model),
}

impl Backend {
    fn open(path: &Path, threads: usize) -> Result<Self> {
        match path.extension().and_then(|e| e.to_str()) {
            Some("rknn") => Ok(Self::Npu(rknn::Model::open(path)?)),
            Some("onnx") => Ok(Self::Cpu(onnx::Model::open_with(path, threads, MEAN, STD)?)),
            _ => bail!(
                "{}: expected a .rknn (NPU) or a .onnx (CPU)",
                path.display()
            ),
        }
    }

    /// `[height, width, channels]`.
    fn input(&self) -> (usize, usize, usize) {
        match self {
            Self::Npu(m) => m.input,
            Self::Cpu(m) => m.input,
        }
    }

    fn infer(&mut self, frame: &[u8], out: &mut Vec<f32>) -> Result<()> {
        match self {
            Self::Npu(m) => m.infer(frame, out),
            Self::Cpu(m) => m.infer(frame, out),
        }
    }

    fn describe(&self, threads: usize) -> String {
        match self {
            Self::Npu(m) => format!(
                "NPU · runtime api {} · driver {}",
                m.api_version, m.driver_version
            ),
            Self::Cpu(_) => format!("CPU · ONNX Runtime · {threads} threads"),
        }
    }
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .init();
    let args = Args::parse();

    let paths = images(&args.frames)?;
    let mut model = Backend::open(&args.model, args.threads)?;
    let (height, width, channels) = model.input();
    let pixels = width * height;
    let header = format!(
        "{}\nmodel {} · {}×{}×{}\n{} frames, {} passes",
        model.describe(args.threads),
        args.model.display(),
        width,
        height,
        channels,
        paths.len(),
        args.passes
    );
    println!("{header}\n");
    if channels != 3 {
        bail!("expected an RGB model, got {channels} channels");
    }
    if let Some(dir) = &args.save {
        std::fs::create_dir_all(dir).with_context(|| format!("cannot create {}", dir.display()))?;
    }

    // Decoded once, up front: image decoding is not what is being measured.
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
    let mut floor = Vec::new();
    let mut mask = Vec::new();
    for _ in 0..args.warmup {
        let small = shrink(&frames[0].1);
        model.infer(small.as_raw(), &mut raw)?;
    }
    // Three planes the size of the input: the floor + under model. A 2-channel (floor only) model
    // would need the under test dropped; not handled until there is one to run.
    if raw.len() != 3 * pixels {
        bail!(
            "expected 3 × {height} × {width} logits, got {} — not the floor + under model",
            raw.len()
        );
    }

    let mut csv = match &args.save {
        Some(dir) => {
            let mut f = std::fs::File::create(dir.join("frames.csv"))?;
            writeln!(f, "frame,infer_ms,drivable")?;
            Some(f)
        }
        None => None,
    };

    let mut infer_t: Vec<Duration> = Vec::new();
    let mut resize_t: Vec<Duration> = Vec::new();
    let mut decode_t: Vec<Duration> = Vec::new();
    let mut drivable_sum = 0.0f64;
    // CPU seconds spent inside the model call alone. `/proc` counts in 10 ms ticks, so one call's
    // difference is noise, but summed over hundreds of calls it is the answer: how much of a core
    // the NPU path burns waiting (does `rknn_run` busy-wait?) and how much the CPU path computes.
    let mut infer_cpu = 0.0f64;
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
            let c1 = cpu_seconds()?;
            let t1 = Instant::now();
            model.infer(small.as_raw(), &mut raw)?;
            let t2 = Instant::now();
            infer_cpu += cpu_seconds()? - c1;
            let fraction = decode(
                &raw,
                pixels,
                args.floor_threshold,
                args.under_threshold,
                &mut mask,
                Some(&mut floor),
            );
            let t3 = Instant::now();
            resize_t.push(t1 - t0);
            infer_t.push(t2 - t1);
            decode_t.push(t3 - t2);

            if pass == 0 {
                let fraction = fraction as f64;
                drivable_sum += fraction;
                let name = path.file_stem().unwrap_or_default().to_string_lossy();
                if args.verbose {
                    println!(
                        "  {name}: {:.1} % drivable ({:.1} ms)",
                        100.0 * fraction,
                        (t2 - t1).as_secs_f64() * 1e3
                    );
                }
                if let (Some(dir), Some(csv)) = (&args.save, csv.as_mut()) {
                    writeln!(
                        csv,
                        "{name},{:.2},{fraction:.4}",
                        (t2 - t1).as_secs_f64() * 1e3
                    )?;
                    small.save(dir.join(format!("{name}_input.png")))?;
                    let (w, h) = (width as u32, height as u32);
                    let prob: Vec<u8> = floor.iter().map(|p| (p * 255.0).round() as u8).collect();
                    image::GrayImage::from_raw(w, h, prob)
                        .context("floor image")?
                        .save(dir.join(format!("{name}_floor.png")))?;
                    let bits: Vec<u8> = mask.iter().map(|&m| if m { 255 } else { 0 }).collect();
                    image::GrayImage::from_raw(w, h, bits)
                        .context("mask image")?
                        .save(dir.join(format!("{name}_mask.png")))?;
                }
            }
        }
    }

    let wall = wall_before.elapsed();
    let cpu = cpu_seconds()? - cpu_before;
    let n = infer_t.len();
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    let mut report = String::new();
    let mut line = |label: &str, v: &mut Vec<Duration>| {
        v.sort();
        report.push_str(&format!(
            "{label:<10} p50 {:.1} ms · p95 {:.1} ms · max {:.1} ms\n",
            ms(percentile(v, 0.50)),
            ms(percentile(v, 0.95)),
            ms(*v.last().unwrap())
        ));
    };
    line("inference", &mut infer_t);
    line("decode", &mut decode_t);
    line("resize", &mut resize_t);
    report.push_str(
        "           (inference: the model call, dequantise included; resize: CPU, bench only)\n",
    );
    match period {
        Some(_) => report.push_str(&format!("paced at   {:.1} Hz\n", args.hz)),
        None => report.push_str(&format!(
            "throughput {:.1} fps flat out — watch the temperature\n",
            n as f64 / wall.as_secs_f64()
        )),
    }
    let cpu_per_frame = 1e3 * cpu / n as f64;
    let rate = if args.hz > 0.0 {
        args.hz
    } else {
        1000.0 / cpu_per_frame
    };
    report.push_str(&format!(
        "cpu        {:.1} ms per frame, resize included — {:.0}% of one core at {:.1} Hz\n",
        cpu_per_frame,
        0.1 * cpu_per_frame * rate,
        rate
    ));
    let infer_cpu_ms = 1e3 * infer_cpu / n as f64;
    report.push_str(&format!(
        "cpu infer  {:.1} ms per frame in the model call alone — {:.0}% of one core at {:.1} Hz\n",
        infer_cpu_ms,
        0.1 * infer_cpu_ms * rate,
        rate
    ));
    if let Some(temperature) = soc_temperature() {
        report.push_str(&format!(
            "soc temp   {temperature:.0} °C at the end of the run\n"
        ));
    }
    report.push_str(&format!(
        "drivable   {:.1} % of pixels, mean over {} frames\n",
        100.0 * drivable_sum / frames.len() as f64,
        frames.len()
    ));
    print!("{report}");
    if let Some(dir) = &args.save {
        std::fs::write(dir.join("summary.txt"), format!("{header}\n\n{report}"))?;
        println!("saved      {}", dir.display());
    }
    Ok(())
}
