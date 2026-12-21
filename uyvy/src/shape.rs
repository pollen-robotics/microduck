//! The shape of a small thing in a detector's box: which pixels are the thing and not the
//! floor, and the long and short axes of that patch.
//!
//! A detector says *where* an object is, as a box. A box says nothing about which way a pen
//! lies in it — a pen across the picture and a pen along a diagonal fill different boxes, but a
//! pen on either diagonal fills the same one. What the beak needs is the pen's direction, so the
//! pixels have to be looked at.
//!
//! **The floor is whatever surrounds the box.** The band of pixels just outside it is taken as
//! floor: its mean colour and spread, a second time without the pixels that were far from the
//! first (a neighbour object, a table leg). Inside the box a pixel belongs to the thing when its
//! colour is farther from that floor than the floor is from itself. Luma counts less than
//! chroma: the thing's own shadow is floor that is darker, and it lies beside the thing.
//!
//! **Then one patch.** The largest connected patch of such pixels is the thing; its second
//! moments give the long direction, and the ends are where the patch's pixels stop along that
//! direction and across it (the 3rd and 97th percentile, so one stray pixel is not an end).
//!
//! Everything is in pixels of the frame as the camera delivered it. What the axes are on the
//! floor is for whoever knows where the camera is.

/// The patch found in a box, in pixels of the delivered frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shape {
    /// The two ends of the long axis.
    pub major: [[f64; 2]; 2],
    /// The two ends of the short axis, through the same centre.
    pub minor: [[f64; 2]; 2],
    /// The patch's share of the box, 0 to 1.
    pub fill: f64,
    /// The thing's own colour, `[y, u, v]`: the median of the patch's samples, so its shadow and
    /// a highlight do not pull it. [`colour_name`] says it in a word.
    pub yuv: [f32; 3],
}

/// A colour in a word, from a UYVY sample's `[y, u, v]` (BT.601, limited range): `black`, `white`,
/// `grey`, or a hue — `red`, `orange`, `brown`, `yellow`, `green`, `blue`, `purple`, `pink`. Coarse
/// on purpose: what the camera's white balance and the room's light leave of a colour is the hue
/// family, not the shade.
pub fn colour_name([y, u, v]: [f32; 3]) -> &'static str {
    let (y, u, v) = ((y - 16.0) * 255.0 / 219.0, u - 128.0, v - 128.0);
    let rgb = [y + 1.596 * v, y - 0.392 * u - 0.813 * v, y + 2.017 * u]
        .map(|c| c.clamp(0.0, 255.0) / 255.0);
    let max = rgb.iter().copied().fold(0.0f32, f32::max);
    let min = rgb.iter().copied().fold(1.0f32, f32::min);
    let chroma = max - min;
    if max < 0.18 {
        return "black";
    }
    if chroma < 0.12 || chroma / max < 0.22 {
        return if max > 0.75 { "white" } else { "grey" };
    }
    let [r, g, b] = rgb;
    let hue = if max == r {
        60.0 * ((g - b) / chroma).rem_euclid(6.0)
    } else if max == g {
        60.0 * ((b - r) / chroma + 2.0)
    } else {
        60.0 * ((r - g) / chroma + 4.0)
    };
    match hue {
        h if h < 15.0 => "red",
        h if h < 42.0 && max < 0.55 => "brown",
        h if h < 42.0 => "orange",
        h if h < 70.0 => "yellow",
        h if h < 165.0 => "green",
        h if h < 255.0 => "blue",
        h if h < 290.0 => "purple",
        h if h < 340.0 => "pink",
        _ => "red",
    }
}

/// The most samples along the padded box's longer side: a larger box is sampled every other
/// pixel, every third, and so on. 48 keeps a call to a few thousand samples whatever the box —
/// a fraction of a millisecond on the robot's Cortex-A55 — and a pen 1 cm wide still a sample or
/// two wide in a box 20 cm long.
const GRID: usize = 48;
/// How far outside the box the floor is read, as a share of the box's longer side, and at
/// least this many pixels.
const BAND: f32 = 0.35;
const BAND_MIN: f32 = 6.0;
/// A pixel this many floor-spreads from the floor's colour is the thing.
const THRESHOLD: f32 = 3.2;
/// The floor's spread is never taken as less than this, in 8-bit luma and chroma: a floor that
/// reads perfectly even would make every sensor's noise a thing.
const LUMA_SPREAD_MIN: f32 = 9.0;
const CHROMA_SPREAD_MIN: f32 = 3.5;
/// Luma's distance counts for this much of chroma's: see the module header. It is also what
/// keeps a wood floor's grain — stripes of luma, hardly any colour — out of the patch.
const LUMA_SHARE: f32 = 0.6;
/// Fewer samples than this is no patch, and so is a patch under this share of the box: a speck.
/// (A box that is all thing has a band that is thing too, and so no pixel that differs.)
const MIN_SAMPLES: usize = 10;
const FILL_MIN: f64 = 0.08;

fn yuv(data: &[u8], width: usize, x: usize, y: usize) -> [f32; 3] {
    let at = (y * width + (x & !1)) * 2;
    let luma = data[at + 1 + 2 * (x & 1)];
    [
        f32::from(luma),
        f32::from(data[at]),
        f32::from(data[at + 2]),
    ]
}

/// The floor's colour: mean and spread, as `1 / spread` weighted so that a squared distance is
/// floor-spreads squared (see [`Floor::away2`]).
#[derive(Clone, Copy)]
struct Floor {
    mean: [f32; 3],
    scale: [f32; 3],
}

impl Floor {
    fn of(samples: &[[f32; 3]]) -> Self {
        let n = samples.len().max(1) as f32;
        let mut mean = [0.0f32; 3];
        for s in samples {
            for k in 0..3 {
                mean[k] += s[k];
            }
        }
        mean = mean.map(|m| m / n);
        let mut var = [0.0f32; 3];
        for s in samples {
            for k in 0..3 {
                var[k] += (s[k] - mean[k]).powi(2);
            }
        }
        let spread = var.map(|v| (v / n).sqrt());
        Self {
            mean,
            scale: [
                LUMA_SHARE / spread[0].max(LUMA_SPREAD_MIN),
                1.0 / spread[1].max(CHROMA_SPREAD_MIN),
                1.0 / spread[2].max(CHROMA_SPREAD_MIN),
            ],
        }
    }

    /// How far a colour is from the floor's, in floor-spreads, squared.
    fn away2(&self, c: [f32; 3]) -> f32 {
        let y = (c[0] - self.mean[0]) * self.scale[0];
        let u = (c[1] - self.mean[1]) * self.scale[1];
        let v = (c[2] - self.mean[2]) * self.scale[2];
        y * y + u * u + v * v
    }
}

/// The thing in the box `[x0, y0, x1, y1]` of a UYVY frame, or `None` when no patch stands out
/// from the floor round the box. A caller that looks often keeps a [`ShapeFinder`] instead.
pub fn shape_in_box(data: &[u8], width: usize, height: usize, box_px: [f64; 4]) -> Option<Shape> {
    ShapeFinder::default().find(data, width, height, box_px)
}

/// [`shape_in_box`] with its working memory kept from one call to the next: no allocation once
/// it has seen a box as large, which on the robot's board is most of what a call would cost.
#[derive(Debug, Default)]
pub struct ShapeFinder {
    col_in: Vec<bool>,
    row_in: Vec<bool>,
    colour: Vec<[f32; 3]>,
    ring: Vec<[f32; 3]>,
    mask: Vec<bool>,
    label: Vec<u32>,
    stack: Vec<usize>,
    points: Vec<[f64; 2]>,
    along: Vec<f64>,
}

impl ShapeFinder {
    /// The thing in the box, as [`shape_in_box`].
    pub fn find(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        box_px: [f64; 4],
    ) -> Option<Shape> {
        let Self {
            col_in,
            row_in,
            colour,
            ring,
            mask,
            label,
            stack,
            points,
            along,
        } = self;
        if width < 2 || height < 2 || data.len() < width * height * 2 {
            return None;
        }
        let [x0, y0, x1, y1] = box_px.map(|v| v as f32);
        if !(x1 > x0 && y1 > y0) {
            return None;
        }
        let band = (BAND * (x1 - x0).max(y1 - y0)).max(BAND_MIN);
        let clamp = |v: f32, max: usize| v.round().clamp(0.0, max as f32 - 1.0) as usize;
        let (left, right) = (clamp(x0 - band, width), clamp(x1 + band, width));
        let (top, bottom) = (clamp(y0 - band, height), clamp(y1 + band, height));
        let step = (right - left).max(bottom - top).div_ceil(GRID).max(1);
        let (cols, rows) = ((right - left) / step + 1, (bottom - top) / step + 1);
        let px = |i: usize, j: usize| (left + i * step, top + j * step);
        // Which columns and rows of the grid are inside the box.
        col_in.clear();
        col_in.extend((0..cols).map(|i| {
            let x = px(i, 0).0 as f32;
            x >= x0 && x <= x1
        }));
        row_in.clear();
        row_in.extend((0..rows).map(|j| {
            let y = px(0, j).1 as f32;
            y >= y0 && y <= y1
        }));

        // One read of every sample.
        colour.clear();
        for j in 0..rows {
            for i in 0..cols {
                let (x, y) = px(i, j);
                colour.push(yuv(data, width, x, y));
            }
        }

        // The floor: the band outside the box, twice.
        ring.clear();
        ring.extend(
            (0..cols * rows)
                .filter(|&at| !(col_in[at % cols] && row_in[at / cols]))
                .map(|at| colour[at]),
        );
        if ring.len() < MIN_SAMPLES {
            return None;
        }
        let first = Floor::of(ring);
        let all = ring.len();
        ring.retain(|c| first.away2(*c) < 4.0);
        let floor = if ring.len() >= all / 2 {
            Floor::of(ring)
        } else {
            first
        };

        // The thing: samples of the box that are not floor.
        let threshold2 = THRESHOLD * THRESHOLD;
        mask.clear();
        mask.resize(cols * rows, false);
        let mut boxed = 0usize;
        for (at, m) in mask.iter_mut().enumerate() {
            if col_in[at % cols] && row_in[at / cols] {
                boxed += 1;
                *m = floor.away2(colour[at]) > threshold2;
            }
        }

        // Its largest connected patch: labelled with sizes, and the largest's samples picked once.
        label.clear();
        label.resize(cols * rows, 0);
        stack.clear();
        let (mut next, mut best, mut best_size) = (0u32, 0u32, 0usize);
        for start in 0..mask.len() {
            if !mask[start] || label[start] != 0 {
                continue;
            }
            next += 1;
            let mut size = 0usize;
            label[start] = next;
            stack.push(start);
            while let Some(at) = stack.pop() {
                size += 1;
                let (i, j) = (at % cols, at / cols);
                let mut visit = |to: usize| {
                    if mask[to] && label[to] == 0 {
                        label[to] = next;
                        stack.push(to);
                    }
                };
                if i > 0 {
                    visit(at - 1);
                }
                if i + 1 < cols {
                    visit(at + 1);
                }
                if j > 0 {
                    visit(at - cols);
                }
                if j + 1 < rows {
                    visit(at + cols);
                }
            }
            if size > best_size {
                (best, best_size) = (next, size);
            }
        }
        let fill = best_size as f64 / boxed.max(1) as f64;
        if best_size < MIN_SAMPLES || fill < FILL_MIN {
            return None;
        }

        // Its axes.
        points.clear();
        points.extend((0..label.len()).filter(|&at| label[at] == best).map(|at| {
            let (x, y) = px(at % cols, at / cols);
            [x as f64, y as f64]
        }));
        let n = points.len() as f64;
        let centre = points
            .iter()
            .fold([0.0, 0.0], |c, p| [c[0] + p[0] / n, c[1] + p[1] / n]);
        let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
        for p in points.iter() {
            let (dx, dy) = (p[0] - centre[0], p[1] - centre[1]);
            xx += dx * dx / n;
            xy += dx * dy / n;
            yy += dy * dy / n;
        }
        let angle = 0.5 * (2.0 * xy).atan2(xx - yy);
        let long = [angle.cos(), angle.sin()];
        let short = [-long[1], long[0]];
        let mut ends = |axis: [f64; 2]| {
            along.clear();
            along.extend(
                points
                    .iter()
                    .map(|p| (p[0] - centre[0]) * axis[0] + (p[1] - centre[1]) * axis[1]),
            );
            let last = along.len() - 1;
            let mut pick = |share: f64| {
                let k = (last as f64 * share).round() as usize;
                *along.select_nth_unstable_by(k, f64::total_cmp).1
            };
            // Half a sample each way: a sample stands for the square round it.
            let half = step as f64 / 2.0;
            (pick(0.03) - half, pick(0.97) + half)
        };
        let (a0, a1) = ends(long);
        let (b0, b1) = ends(short);
        // Each axis through the middle of the other, not through the centroid: a hammer's
        // centroid is in its head.
        let mid = |along: f64, across: f64| {
            [
                centre[0] + along * long[0] + across * short[0],
                centre[1] + along * long[1] + across * short[1],
            ]
        };
        let (am, bm) = ((a0 + a1) / 2.0, (b0 + b1) / 2.0);
        // Its colour: the median of each channel over the patch's samples.
        ring.clear();
        ring.extend(
            (0..label.len())
                .filter(|&at| label[at] == best)
                .map(|at| colour[at]),
        );
        let mut median = |k: usize| {
            along.clear();
            along.extend(ring.iter().map(|c| f64::from(c[k])));
            let mid = along.len() / 2;
            *along.select_nth_unstable_by(mid, f64::total_cmp).1 as f32
        };
        let yuv = [median(0), median(1), median(2)];
        Some(Shape {
            major: [mid(a0, bm), mid(a1, bm)],
            minor: [mid(am, b0), mid(am, b1)],
            fill,
            yuv,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RGB as a camera would send it: BT.601, limited range.
    fn yuv_of([r, g, b]: [f32; 3]) -> [f32; 3] {
        [
            16.0 + 0.257 * r + 0.504 * g + 0.098 * b,
            128.0 - 0.148 * r - 0.291 * g + 0.439 * b,
            128.0 + 0.439 * r - 0.368 * g - 0.071 * b,
        ]
    }

    #[test]
    fn colours_are_named_by_family() {
        for (rgb, name) in [
            ([220.0, 30.0, 30.0], "red"),
            ([240.0, 140.0, 20.0], "orange"),
            ([110.0, 60.0, 25.0], "brown"),
            ([230.0, 210.0, 40.0], "yellow"),
            ([40.0, 170.0, 60.0], "green"),
            ([30.0, 80.0, 210.0], "blue"),
            ([130.0, 50.0, 190.0], "purple"),
            ([240.0, 110.0, 180.0], "pink"),
            ([245.0, 245.0, 240.0], "white"),
            ([120.0, 120.0, 125.0], "grey"),
            ([20.0, 20.0, 25.0], "black"),
        ] {
            assert_eq!(colour_name(yuv_of(rgb)), name, "{rgb:?}");
        }
    }

    /// A frame of even floor with a bar of another colour: `half` its half length and half
    /// width, turned by `angle`.
    fn frame(
        w: usize,
        h: usize,
        at: [f64; 2],
        half: [f64; 2],
        angle: f64,
        bar: [u8; 3],
    ) -> Vec<u8> {
        let mut data = vec![0u8; w * h * 2];
        for y in 0..h {
            for x in 0..w {
                let (dx, dy) = (x as f64 - at[0], y as f64 - at[1]);
                let along = dx * angle.cos() + dy * angle.sin();
                let across = -dx * angle.sin() + dy * angle.cos();
                let on = along.abs() <= half[0] && across.abs() <= half[1];
                // A floor with a grain: a few counts of luma, row by row.
                let [luma, u, v] = if on {
                    bar
                } else {
                    [150 + ((x * 7 + y * 13) % 9) as u8, 120, 135]
                };
                let i = (y * w + (x & !1)) * 2;
                data[i + 1 + 2 * (x & 1)] = luma;
                if on || x & 1 == 0 {
                    data[i] = u;
                    data[i + 2] = v;
                }
            }
        }
        data
    }

    fn direction(s: &Shape) -> f64 {
        let d = [s.major[1][0] - s.major[0][0], s.major[1][1] - s.major[0][1]];
        let a = d[1].atan2(d[0]).to_degrees();
        (a + 360.0) % 180.0
    }

    fn length(ends: [[f64; 2]; 2]) -> f64 {
        (ends[1][0] - ends[0][0]).hypot(ends[1][1] - ends[0][1])
    }

    #[test]
    fn a_bar_gives_its_direction_and_its_two_lengths() {
        for degrees in [0.0f64, 30.0, 60.0, 90.0, 135.0, 170.0] {
            let angle = degrees.to_radians();
            let data = frame(320, 240, [160.0, 120.0], [40.0, 6.0], angle, [60, 90, 190]);
            // The box a detector would put round it.
            let (c, s) = (angle.cos().abs(), angle.sin().abs());
            let (hw, hh) = (40.0 * c + 6.0 * s, 40.0 * s + 6.0 * c);
            let found = shape_in_box(
                &data,
                320,
                240,
                [160.0 - hw, 120.0 - hh, 160.0 + hw, 120.0 + hh],
            )
            .expect("a patch");
            let off = (direction(&found) - degrees + 90.0).rem_euclid(180.0) - 90.0;
            assert!(off.abs() < 3.0, "{degrees}: {found:?}");
            assert!(
                (length(found.major) - 80.0).abs() < 6.0,
                "{degrees}: {found:?}"
            );
            assert!(
                (length(found.minor) - 12.0).abs() < 4.0,
                "{degrees}: {found:?}"
            );
        }
    }

    #[test]
    fn a_grey_thing_on_a_grey_floor_is_found_by_its_luma() {
        let data = frame(320, 240, [100.0, 80.0], [30.0, 8.0], 0.4, [30, 120, 135]);
        let found = shape_in_box(&data, 320, 240, [68.0, 58.0, 132.0, 102.0]).expect("a patch");
        // Its own colour, not the floor's.
        assert_eq!(found.yuv, [30.0, 120.0, 135.0]);
        assert!(
            (direction(&found) - 0.4f64.to_degrees()).abs() < 4.0,
            "{found:?}"
        );
    }

    #[test]
    fn a_square_has_two_axes_of_the_same_length() {
        let data = frame(320, 240, [160.0, 120.0], [15.0, 15.0], 0.0, [60, 90, 190]);
        let found = shape_in_box(&data, 320, 240, [143.0, 103.0, 177.0, 137.0]).expect("a patch");
        let ratio = length(found.major) / length(found.minor);
        assert!(ratio < 1.15, "{found:?}");
    }

    #[test]
    fn bare_floor_has_no_shape_and_neither_has_a_box_that_is_all_thing() {
        let data = frame(320, 240, [160.0, 120.0], [0.0, 0.0], 0.0, [60, 90, 190]);
        assert_eq!(
            shape_in_box(&data, 320, 240, [100.0, 80.0, 180.0, 140.0]),
            None
        );
        // A box well inside a large patch: the band round it is the thing too.
        let data = frame(320, 240, [160.0, 120.0], [150.0, 110.0], 0.0, [60, 90, 190]);
        assert_eq!(
            shape_in_box(&data, 320, 240, [120.0, 90.0, 200.0, 150.0]),
            None
        );
        assert_eq!(shape_in_box(&data, 320, 240, [10.0, 10.0, 5.0, 5.0]), None);
        assert_eq!(
            shape_in_box(&data[..100], 320, 240, [10.0, 10.0, 50.0, 50.0]),
            None
        );
    }

    #[test]
    fn a_box_at_the_edge_of_the_frame_is_read_without_leaving_it() {
        let data = frame(320, 240, [300.0, 230.0], [18.0, 5.0], 0.0, [60, 90, 190]);
        let found = shape_in_box(&data, 320, 240, [280.0, 222.0, 319.0, 239.0]).expect("a patch");
        assert!(
            direction(&found) < 5.0 || direction(&found) > 175.0,
            "{found:?}"
        );
    }
}
