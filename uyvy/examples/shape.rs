//! The shape in each box of raw UYVY frames, for looking at what `uyvy::shape` finds on frames
//! from a robot. Lines on stdin: `file width height x0 y0 x1 y1`; one line out per box.

use std::io::BufRead;

fn main() {
    let mut cache: Option<(String, Vec<u8>)> = None;
    for line in std::io::stdin().lock().lines().map_while(Result::ok) {
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() != 7 {
            continue;
        }
        if cache.as_ref().is_none_or(|(name, _)| name != parts[0]) {
            cache = Some((parts[0].to_owned(), std::fs::read(parts[0]).expect("frame")));
        }
        let n: Vec<f64> = parts[1..]
            .iter()
            .map(|v| v.parse().expect("number"))
            .collect();
        let data = &cache.as_ref().expect("read").1;
        let found =
            uyvy::shape::shape_in_box(data, n[0] as usize, n[1] as usize, [n[2], n[3], n[4], n[5]]);
        match found {
            Some(s) => println!(
                "{} {} {} {} {} {} {} {} {:.3}",
                s.major[0][0],
                s.major[0][1],
                s.major[1][0],
                s.major[1][1],
                s.minor[0][0],
                s.minor[0][1],
                s.minor[1][0],
                s.minor[1][1],
                s.fill
            ),
            None => println!("none"),
        }
    }
}
