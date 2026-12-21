//! What `uyvy::shape::shape_in_box` costs a call, on the machine it runs on: for measuring it
//! on a robot's CPU. Lines on stdin as for the `shape` example (`file width height x0 y0 x1 y1`);
//! each box is run `REPEAT` times (default 200), interleaved so the caches see a mix, and the
//! per-call times are printed as percentiles, overall and by box size.

use std::io::BufRead;
use std::time::Instant;

fn main() {
    let repeat: usize = std::env::var("REPEAT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(200);
    let mut frames: Vec<(String, Vec<u8>)> = Vec::new();
    let mut boxes: Vec<(usize, usize, usize, [f64; 4])> = Vec::new();
    for line in std::io::stdin().lock().lines().map_while(Result::ok) {
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() != 7 {
            continue;
        }
        let frame = match frames.iter().position(|(name, _)| name == parts[0]) {
            Some(i) => i,
            None => {
                frames.push((parts[0].to_owned(), std::fs::read(parts[0]).expect("frame")));
                frames.len() - 1
            }
        };
        let n: Vec<f64> = parts[1..]
            .iter()
            .map(|v| v.parse().expect("number"))
            .collect();
        boxes.push((
            frame,
            n[0] as usize,
            n[1] as usize,
            [n[2], n[3], n[4], n[5]],
        ));
    }
    // The machine's own speed, for comparing two: a dependent chain of float multiply-adds and
    // a walk over a frame-sized buffer.
    if std::env::var("CALIBRATE").is_ok() {
        let started = Instant::now();
        let mut x = 1.0f32;
        for k in 0..20_000_000u32 {
            x = std::hint::black_box(x * 0.999_999 + (k & 7) as f32 * 1e-7);
        }
        let arith = started.elapsed().as_secs_f64() * 1e3;
        let data = &frames[0].1;
        let started = Instant::now();
        let mut sum = 0u64;
        for _ in 0..20 {
            for row in data.chunks(2560).step_by(2) {
                for v in row.iter().step_by(8) {
                    sum += u64::from(*v);
                }
            }
        }
        let walk = started.elapsed().as_secs_f64() * 1e3;
        println!(
            "calibration: 20 M multiply-adds {arith:.0} ms, frame walk {walk:.1} ms ({x} {sum})"
        );
    }
    let mut all = Vec::new();
    let mut by_size: [(&str, Vec<f64>); 3] = [
        ("< 80 px", vec![]),
        ("80-200 px", vec![]),
        ("> 200 px", vec![]),
    ];
    let mut found = 0;
    let mut finder = uyvy::shape::ShapeFinder::default();
    for _ in 0..repeat {
        for (frame, width, height, b) in &boxes {
            let data = &frames[*frame].1;
            let started = Instant::now();
            let shape =
                std::hint::black_box(finder.find(std::hint::black_box(data), *width, *height, *b));
            let us = started.elapsed().as_secs_f64() * 1e6;
            found += usize::from(shape.is_some());
            all.push(us);
            let side = (b[2] - b[0]).max(b[3] - b[1]);
            let k = if side < 80.0 {
                0
            } else if side <= 200.0 {
                1
            } else {
                2
            };
            by_size[k].1.push(us);
        }
    }
    let line = |name: &str, v: &mut Vec<f64>| {
        if v.is_empty() {
            return;
        }
        v.sort_by(f64::total_cmp);
        let at = |q: f64| v[((v.len() - 1) as f64 * q).round() as usize];
        println!(
            "{name:<10} {:>6} calls  p50 {:>6.0} µs  p99 {:>6.0} µs  max {:>6.0} µs",
            v.len(),
            at(0.5),
            at(0.99),
            v[v.len() - 1]
        );
    };
    println!(
        "{} boxes × {repeat}, {} found a shape",
        boxes.len(),
        found / repeat.max(1)
    );
    line("all", &mut all);
    for (name, v) in by_size.iter_mut() {
        line(name, v);
    }
}
