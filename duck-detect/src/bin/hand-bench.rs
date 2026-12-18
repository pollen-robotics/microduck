//! Do the hand models run on this board, how fast, at what CPU cost — and what do they find?
//!
//! ```text
//! hand-bench --palm palm_detection_lite.rknn --landmarks hand_landmark_lite.rknn \
//!     --frames /var/tmp/hands --out /var/tmp/hands.jsonl
//! ```
//!
//! The same three questions as `duck-bench`, for the two-stage hand pipeline in
//! [`duck_detect::hands`]: the palm detector on the whole frame, then the landmark model on each of
//! the best two palms. `--out` writes what it found per frame, in upright-frame pixels, for drawing
//! on the frames afterwards — the quality half of the question, which milliseconds cannot answer.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use clap::Parser;
use duck_detect::bench::{cpu_seconds, jpegs, percentile, soc_temperature};
use duck_detect::hands::{self, Crop, Hand, LANDMARK_INPUT, PALM_INPUT};
use duck_detect::rknn::Model;

#[derive(Parser)]
#[command(about = "Run the hand models on this board and report what they cost and find")]
struct Args {
    #[arg(long)]
    palm: PathBuf,
    #[arg(long)]
    landmarks: PathBuf,
    /// A directory of upright JPEGs.
    #[arg(long)]
    frames: PathBuf,
    #[arg(long, default_value_t = 3)]
    warmup: usize,
    #[arg(long, default_value_t = 3)]
    passes: usize,
    /// Palm score threshold, after the sigmoid.
    #[arg(long, default_value_t = 0.5)]
    threshold: f32,
    /// Landmark presence below which a palm is dropped.
    #[arg(long, default_value_t = 0.5)]
    presence: f32,
    /// Hands to run the landmark model on per frame, best palm first.
    #[arg(long, default_value_t = 2)]
    hands: usize,
    /// Looks per second; 0 runs flat out.
    #[arg(long, default_value_t = 5.0)]
    hz: f64,
    /// What each frame found, one JSON line per frame (first pass only).
    #[arg(long)]
    out: Option<PathBuf>,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let paths = jpegs(&args.frames)?;
    let mut palm = Model::open(&args.palm)?;
    let mut marks = Model::open(&args.landmarks)?;
    println!(
        "runtime api {} · driver {}\npalm {:?} → {:?}\nlandmarks {:?} → {:?}\n{} frames, {} passes",
        palm.api_version,
        palm.driver_version,
        palm.input,
        palm.outputs,
        marks.input,
        marks.outputs,
        paths.len(),
        args.passes
    );
    anyhow::ensure!(palm.input == (PALM_INPUT, PALM_INPUT, 3), "palm input");
    anyhow::ensure!(
        marks.input == (LANDMARK_INPUT, LANDMARK_INPUT, 3),
        "landmark input"
    );
    // The palm model's outputs are boxes then scores, but a conversion may list them either way:
    // tell them apart by size.
    let boxes_first = palm.outputs[0] > palm.outputs[1];

    // Decoded one at a time, outside the timed part: a capture session decoded up front is more
    // than the board's gigabyte of memory.
    let decode = |path: &PathBuf| -> Result<image::RgbImage> {
        Ok(image::open(path)
            .with_context(|| format!("cannot decode {}", path.display()))?
            .to_rgb8())
    };
    let frames = &paths;

    let anchors = hands::anchors();
    let mut square = Vec::new();
    let mut palm_out = vec![Vec::new(), Vec::new()];
    let mut mark_out = vec![Vec::new(); marks.outputs.len()];
    let mut out = match &args.out {
        Some(path) => Some(std::fs::File::create(path)?),
        None => None,
    };

    let (mut palm_ms, mut mark_ms, mut look_ms) = (Vec::new(), Vec::new(), Vec::new());
    let (mut with_hand, mut hand_count) = (0usize, 0usize);
    let period = (args.hz > 0.0).then(|| Duration::from_secs_f64(1.0 / args.hz));
    let mut cpu_before = cpu_seconds()?;
    let mut wall_before = Instant::now();
    let mut next = Instant::now();

    for pass in 0..args.passes + 1 {
        // Pass 0 is the warmup, on a few frames, and is not measured.
        let take = if pass == 0 { args.warmup } else { frames.len() };
        if pass == 1 {
            cpu_before = cpu_seconds()?;
            wall_before = Instant::now();
        }
        for path in frames.iter().take(take) {
            let image = &decode(path)?;
            if let Some(period) = period {
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                }
                next += period;
            }
            let (w, h) = (image.width() as usize, image.height() as usize);
            let started = Instant::now();
            let whole = Crop::whole(w, h);
            hands::crop_rgb(image.as_raw(), w, h, whole, PALM_INPUT, &mut square);
            palm.infer_all(&square, &mut palm_out)?;
            let (b, s) = if boxes_first { (0, 1) } else { (1, 0) };
            let palms =
                hands::decode_palms(&anchors, &palm_out[b], &palm_out[s], args.threshold, 0.3);
            let palm_took = started.elapsed();

            let mut found: Vec<(f32, Hand)> = Vec::new();
            for p in palms.iter().take(args.hands) {
                let t = Instant::now();
                let crop = whole.around_palm(p);
                hands::crop_rgb(image.as_raw(), w, h, crop, LANDMARK_INPUT, &mut square);
                marks.infer_all(&square, &mut mark_out)?;
                if pass > 0 {
                    mark_ms.push(t.elapsed());
                }
                let presence = mark_out[1].first().copied().unwrap_or(0.0);
                let handedness = mark_out[2].first().copied().unwrap_or(0.0);
                if presence < args.presence {
                    continue;
                }
                if let Some(hand) = Hand::from_raw(&mark_out[0], presence, handedness, crop) {
                    found.push((p.score, hand));
                }
            }
            if pass == 0 {
                continue;
            }
            palm_ms.push(palm_took);
            look_ms.push(started.elapsed());

            if pass == 1 {
                hand_count += found.len();
                with_hand += usize::from(!found.is_empty());
                if let Some(file) = out.as_mut() {
                    let mut line = format!(
                        r#"{{"frame":"{}","width":{w},"height":{h},"palms":{},"hands":["#,
                        path.file_name().unwrap_or_default().to_string_lossy(),
                        palms.len()
                    );
                    for (i, (score, hand)) in found.iter().enumerate() {
                        let points: Vec<String> = hand
                            .points
                            .iter()
                            .map(|p| format!("[{:.1},{:.1}]", p[0], p[1]))
                            .collect();
                        let _ = write!(
                            line,
                            r#"{}{{"palm":{score:.3},"presence":{:.3},"pose":"{}","palm_px":{:.1},"points":[{}]}}"#,
                            if i > 0 { "," } else { "" },
                            hand.presence,
                            hand.pose().name(),
                            hand.palm_px(),
                            points.join(",")
                        );
                    }
                    line.push_str("]}\n");
                    file.write_all(line.as_bytes())?;
                }
            }
        }
    }

    let wall = wall_before.elapsed();
    let cpu = cpu_seconds()? - cpu_before;
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    let report = |name: &str, v: &mut Vec<Duration>| {
        v.sort();
        if v.is_empty() {
            println!("{name:<10} none");
        } else {
            println!(
                "{name:<10} p50 {:.1} ms · p95 {:.1} ms · max {:.1} ms · n {}",
                ms(percentile(v, 0.5)),
                ms(percentile(v, 0.95)),
                ms(*v.last().unwrap()),
                v.len()
            );
        }
    };
    println!();
    report("palm", &mut palm_ms);
    report("landmarks", &mut mark_ms);
    report("look", &mut look_ms);
    println!(
        "cpu       {:.1}% of one core over {:.1} s ({:.1} ms of cpu a look)",
        100.0 * cpu / wall.as_secs_f64(),
        wall.as_secs_f64(),
        1e3 * cpu / look_ms.len().max(1) as f64
    );
    println!(
        "found     {hand_count} hands in {with_hand} of {} frames",
        frames.len()
    );
    if let Some(t) = soc_temperature() {
        println!("soc       {t:.1} °C");
    }
    Ok(())
}
