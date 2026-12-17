//! Finding other Microducks in this Microduck's camera, on the NPU.
//!
//! The model is trained in [`duck_detector`](https://github.com/pollen-robotics/duck_detector) and
//! arrives here as an INT8 `.rknn`: one class, 320×320 in, 2100 candidate boxes out. This crate is
//! the three things between a camera frame and a bounding box — the letterbox, the runtime, and the
//! decode — plus `duck-bench`, which measures them on a real board.
//!
//! The sampler that turns a `UYVY` frame the right way up and shrinks it is not here: it is in
//! [`uyvy`], because `mediad` and `robotctl monitor` need the same arithmetic and must not link a
//! model runtime to get it.
//!
//! **Everything here has to agree with how the model was trained**, and nothing enforces that
//! across the two repositories except this comment and the numbers below:
//!
//! * frames are letterboxed, not stretched, into a square, padded with 114 grey;
//! * RGB, not BGR;
//! * the picture is the one `mediad` has already turned the right way up (`--rotate`, default 90°),
//!   because that is what the dataset was captured through.
//!
//! Get one of those wrong and the detector does not fail — it just gets quietly worse, which is the
//! failure mode this crate is most exposed to.

pub mod onnx;
pub mod rknn;

// Its own signatures speak in these: `letterbox_rgb` returns a [`Letterbox`] and `decode` takes
// one back. The samplers themselves are not re-exported — a consumer that wants pixels wants
// [`uyvy`], not a second name for it here.
pub use uyvy::{Letterbox, PAD};

/// What the head emits per candidate: cx, cy, w, h, score.
const STRIDE: usize = 5;

/// One detection, in the coordinates of the frame that went in — not of the letterbox.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    pub score: f32,
    /// Pixels, `x0 y0 x1 y1`, in the original frame.
    pub box_: [f32; 4],
}

impl Detection {
    pub fn width(&self) -> f32 {
        self.box_[2] - self.box_[0]
    }

    pub fn height(&self) -> f32 {
        self.box_[3] - self.box_[1]
    }

    /// Where the duck is, across the frame: -1 hard left, 0 straight ahead, 1 hard right.
    ///
    /// The one number a behaviour actually wants — "turn towards it" needs a bearing, not a box.
    pub fn bearing(&self, frame_width: f32) -> f32 {
        let centre = (self.box_[0] + self.box_[2]) / 2.0;
        (centre / frame_width) * 2.0 - 1.0
    }
}

/// Scale to fit and pad to square, writing NHWC RGB bytes into `out`.
///
/// Nearest-neighbour on purpose: this runs per frame beside a 50 Hz control loop, the input is a
/// blurred 720×1280 photograph of a room, and a bilinear resize costs three times as much to move a
/// box by a pixel. If a measurement ever says the accuracy is worth it, the RGA can do it for free.
pub fn letterbox_rgb(
    frame: &[u8],
    width: usize,
    height: usize,
    size: usize,
    out: &mut Vec<u8>,
) -> Letterbox {
    let scale = (size as f32 / width as f32).min(size as f32 / height as f32);
    let fitted_w = ((width as f32 * scale).round() as usize).max(1).min(size);
    let fitted_h = ((height as f32 * scale).round() as usize).max(1).min(size);
    let pad_x = (size - fitted_w) / 2;
    let pad_y = (size - fitted_h) / 2;

    out.clear();
    out.resize(size * size * 3, PAD);
    for y in 0..fitted_h {
        // Nearest source row/column, computed from the fitted size so rounding cannot walk off the
        // end of the source on the last row.
        let source_y = (y * height) / fitted_h.max(1);
        for x in 0..fitted_w {
            let source_x = (x * width) / fitted_w.max(1);
            let source = (source_y * width + source_x) * 3;
            let target = ((y + pad_y) * size + (x + pad_x)) * 3;
            out[target..target + 3].copy_from_slice(&frame[source..source + 3]);
        }
    }

    Letterbox {
        scale,
        pad_x: pad_x as f32,
        pad_y: pad_y as f32,
    }
}

/// Candidates over `threshold`, suppressed, and mapped back to the original frame.
///
/// **The head does not suppress anything.** 2100 candidates means one duck comes back as twenty
/// overlapping boxes, and every consumer of this crate would otherwise have to know that. The
/// threshold is a property of *this* model, quantised: an INT8 output tensor carries its own scale,
/// so a value that means 0.9 on the float model is not 0.9 here. Tune it against the board.
pub fn decode(raw: &[f32], letterbox: Letterbox, threshold: f32, iou_limit: f32) -> Vec<Detection> {
    let candidates = raw.len() / STRIDE;
    let mut found: Vec<Detection> = Vec::new();
    let unit = box_unit(raw, candidates);

    // The tensor is `[1, 5, N]`: all the cx values, then all the cy values, and so on — not five
    // numbers per box. Reading it as interleaved gives boxes that are almost plausible, which is
    // the worst kind of wrong.
    for index in 0..candidates {
        let score = raw[4 * candidates + index];
        if score < threshold {
            continue;
        }
        let cx = raw[index] * unit;
        let cy = raw[candidates + index] * unit;
        let w = raw[2 * candidates + index] * unit;
        let h = raw[3 * candidates + index] * unit;
        // Out of the letterbox, back into the frame the camera took.
        let unpad = |value: f32, pad: f32| (value - pad) / letterbox.scale;
        found.push(Detection {
            score,
            box_: [
                unpad(cx - w / 2.0, letterbox.pad_x),
                unpad(cy - h / 2.0, letterbox.pad_y),
                unpad(cx + w / 2.0, letterbox.pad_x),
                unpad(cy + h / 2.0, letterbox.pad_y),
            ],
        });
    }
    suppress(found, iou_limit)
}

/// Which YOLO head a model ends in, read from its outputs' shapes. One class only, so far.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Head {
    /// The stock export: one `[1, 5, N]` tensor, decoded by [`decode`].
    Stock,
    /// Rockchip's: six tensors, each stride's `(h, w)` grid. Decoded by [`decode_split`].
    Split([(usize, usize); 3]),
}

impl Head {
    /// From the outputs' dims, in the model's order. Anything else is an error that says what it
    /// saw, because a model with another head decodes to nonsense rather than failing.
    pub fn of(outputs: &[&[usize]]) -> Result<Self, String> {
        match outputs {
            [[1, 5, _]] => Ok(Self::Stock),
            [[1, rows, _]] if *rows > 5 => Err(format!(
                "a {}-class YOLO head: only one class is decoded so far",
                rows - 4
            )),
            [_, _, _, _, _, _] => split_grids(outputs).map(Self::Split).ok_or_else(|| {
                format!("six outputs {outputs:?}, but not one-class box/score pairs per stride")
            }),
            other => Err(format!("not a YOLO head this decodes: outputs {other:?}")),
        }
    }

    /// The `(width, height)` the boxes are in: the model's input before any pad in its graph.
    pub fn inner(&self, raw_len: usize) -> (usize, usize) {
        match self {
            Self::Stock => (square_side(raw_len), square_side(raw_len)),
            Self::Split(grids) => (grids[0].1 * SPLIT_STRIDES[0], grids[0].0 * SPLIT_STRIDES[0]),
        }
    }

    pub fn decode(
        &self,
        raw: &[f32],
        letterbox: Letterbox,
        threshold: f32,
        iou_limit: f32,
    ) -> Vec<Detection> {
        match self {
            Self::Stock => decode(raw, letterbox, threshold, iou_limit),
            Self::Split(grids) => decode_split(raw, grids, letterbox, threshold, iou_limit),
        }
    }
}

/// A split head's grids: outputs alternate `[1, 64, h, w]` boxes and `[1, 1, h, w]` scores,
/// stride 8 first, each grid half the last.
fn split_grids(outputs: &[&[usize]]) -> Option<[(usize, usize); 3]> {
    let mut grids = [(0, 0); 3];
    for (k, pair) in outputs.chunks(2).enumerate() {
        let ([1, 64, h, w], [1, 1, sh, sw]) = (pair[0], pair[1]) else {
            return None;
        };
        if (h, w) != (sh, sw) {
            return None;
        }
        grids[k] = (*h, *w);
    }
    let halves =
        |a: (usize, usize), b: (usize, usize)| a.0.div_ceil(2) == b.0 && a.1.div_ceil(2) == b.1;
    (halves(grids[0], grids[1]) && halves(grids[1], grids[2])).then_some(grids)
}

/// The strides of YOLO11's three scales, in the order the split head emits them.
pub const SPLIT_STRIDES: [usize; 3] = [8, 16, 32];
/// Bins per box side in the DFL: each side is a softmax over 0..16 grid cells.
const DFL_BINS: usize = 16;

/// Rockchip's YOLO11 head (`rk_head_onnx.py` in duck_detector), decoded on the CPU.
///
/// **Why a second head.** The stock head ends in the DFL softmax over all 2100 candidates, and the
/// RK3566 runtime runs that softmax on the CPU, every look: measured, 6.4 of the 14 ms of CPU a
/// look cost. This head stops before it: per stride, `[1, 64, h, w]` box logits then `[1, 1, h, w]`
/// scores after the sigmoid, back to back in `raw` (NCHW, the runtime's float output). The scores
/// are thresholded first, and the softmax runs only on the few cells that pass.
///
/// `grids` is each stride's `(h, w)`. Boxes come out in the model's input pixels (the grid times
/// the stride), then through `letterbox` as [`decode`]'s do.
pub fn decode_split(
    raw: &[f32],
    grids: &[(usize, usize); 3],
    letterbox: Letterbox,
    threshold: f32,
    iou_limit: f32,
) -> Vec<Detection> {
    let mut found = Vec::new();
    let mut start = 0;
    for (&(h, w), stride) in grids.iter().zip(SPLIT_STRIDES) {
        let cells = h * w;
        let boxes = &raw[start..start + 4 * DFL_BINS * cells];
        let scores = &raw[start + 4 * DFL_BINS * cells..start + (4 * DFL_BINS + 1) * cells];
        start += (4 * DFL_BINS + 1) * cells;
        for (cell, &score) in scores.iter().enumerate() {
            if score < threshold {
                continue;
            }
            // Left, top, right, bottom: how far each side is from the cell's centre, in cells.
            let side = |s: usize| {
                let logit = |b: usize| boxes[(s * DFL_BINS + b) * cells + cell];
                let top = (0..DFL_BINS).map(logit).fold(f32::MIN, f32::max);
                let (mut sum, mut weighted) = (0.0, 0.0);
                for b in 0..DFL_BINS {
                    let p = (logit(b) - top).exp();
                    sum += p;
                    weighted += p * b as f32;
                }
                weighted / sum
            };
            let (cx, cy) = ((cell % w) as f32 + 0.5, (cell / w) as f32 + 0.5);
            let s = stride as f32;
            let unpad = |value: f32, pad: f32| (value - pad) / letterbox.scale;
            found.push(Detection {
                score,
                box_: [
                    unpad((cx - side(0)) * s, letterbox.pad_x),
                    unpad((cy - side(1)) * s, letterbox.pad_y),
                    unpad((cx + side(2)) * s, letterbox.pad_x),
                    unpad((cy + side(3)) * s, letterbox.pad_y),
                ],
            });
        }
    }
    suppress(found, iou_limit)
}

/// Best first, and a box overlapping a better one by more than `iou_limit` is the same duck.
fn suppress(mut found: Vec<Detection>, iou_limit: f32) -> Vec<Detection> {
    found.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut kept: Vec<Detection> = Vec::new();
    for detection in found {
        if kept
            .iter()
            .all(|other| iou(&detection.box_, &other.box_) < iou_limit)
        {
            kept.push(detection);
        }
    }
    kept
}

/// What one unit of the box rows is worth in input pixels: 1 for a model that emits pixels, the
/// input side for one that emits boxes as fractions of it.
///
/// **Why a model would emit fractions.** The head is one `[1, 5, N]` tensor, and INT8 gives a
/// tensor one scale. In pixels the box rows reach ~450, so a step is ~1.8 and every score under
/// ~0.9 rounds to zero: the quantised model drops most of the ducks the float one sees.
/// `duck_detector`'s `to_rknn.py` therefore divides the box rows by the input side before
/// quantising (from model v3), so boxes and scores share a 0..~1.4 range. The `.onnx` CPU fallback
/// stays in pixels.
///
/// **Told apart by the data, not a flag**, so every model on either side of that change decodes.
/// The candidates are anchored on a grid over the whole input, so a pixel model's largest `cx` is
/// near the input side (316 of 320) and a fractional one's is near 1. Nothing falls in between.
///
/// The side follows from the candidate count: strides 8, 16 and 32 give `N = 21 · side² / 1024`,
/// so 2100 candidates is 320.
fn box_unit(raw: &[f32], candidates: usize) -> f32 {
    let widest = raw[..candidates].iter().copied().fold(0.0_f32, f32::max);
    if widest > 4.0 {
        return 1.0;
    }
    square_side(raw.len()) as f32
}

/// The side of the square the model's boxes are in, from the length of its raw output — the same
/// arithmetic as [`box_unit`]. For a model with its letterbox inside it (a 320x180 input padded to
/// 320), this is the 320 its boxes still live in.
pub fn square_side(raw_len: usize) -> usize {
    (((raw_len / STRIDE) as f32) * 1024.0 / 21.0).sqrt().round() as usize
}

fn iou(a: &[f32; 4], b: &[f32; 4]) -> f32 {
    let x0 = a[0].max(b[0]);
    let y0 = a[1].max(b[1]);
    let x1 = a[2].min(b[2]);
    let y1 = a[3].min(b[3]);
    let overlap = (x1 - x0).max(0.0) * (y1 - y0).max(0.0);
    let area = |r: &[f32; 4]| (r[2] - r[0]).max(0.0) * (r[3] - r[1]).max(0.0);
    let union = area(a) + area(b) - overlap;
    if union <= 0.0 { 0.0 } else { overlap / union }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_candidate_count_gives_the_square() {
        // 2100 candidates of 5 rows: the 320 model, padded from 320x180 or not.
        assert_eq!(square_side(2100 * 5), 320);
        assert_eq!(square_side(8400 * 5), 640);
    }

    /// A tall frame fits inside the square with grey left and right, and nothing stretches.
    ///
    /// The Zero 3W's frame is portrait once its quarter turn is undone — 720×1280 — and getting the
    /// padding wrong moves every box by a constant nobody notices until the robot reaches for a
    /// duck that is not there.
    #[test]
    fn a_portrait_frame_is_padded_left_and_right() {
        // 4×8 red, into a 8×8 square: scale 1.0, 2 columns of padding each side.
        let frame = vec![255u8; 4 * 8 * 3];
        let mut out = Vec::new();
        let fit = letterbox_rgb(&frame, 4, 8, 8, &mut out);
        assert_eq!(out.len(), 8 * 8 * 3);
        assert_eq!((fit.scale, fit.pad_x, fit.pad_y), (1.0, 2.0, 0.0));
        // Left column is padding, middle is the frame.
        assert_eq!(&out[0..3], &[PAD, PAD, PAD]);
        assert_eq!(&out[2 * 3..2 * 3 + 3], &[255, 255, 255]);
        // And the last column is padding again.
        assert_eq!(&out[7 * 3..7 * 3 + 3], &[PAD, PAD, PAD]);
    }

    /// A wide frame fits with grey above and below — the beta boards' case: their camera is
    /// upright, so the frame stays 1280×720 landscape.
    #[test]
    fn a_landscape_frame_is_padded_above_and_below() {
        // 8×4 white, into an 8×8 square: scale 1.0, 2 rows of padding top and bottom.
        let frame = vec![255u8; 8 * 4 * 3];
        let mut out = Vec::new();
        let fit = letterbox_rgb(&frame, 8, 4, 8, &mut out);
        assert_eq!(out.len(), 8 * 8 * 3);
        assert_eq!((fit.scale, fit.pad_x, fit.pad_y), (1.0, 0.0, 2.0));
        // The first two rows are padding, the middle four the frame, the last two padding again.
        let row = |r: usize| &out[r * 8 * 3..r * 8 * 3 + 3];
        assert_eq!(row(0), &[PAD, PAD, PAD]);
        assert_eq!(row(1), &[PAD, PAD, PAD]);
        assert_eq!(row(2), &[255, 255, 255]);
        assert_eq!(row(5), &[255, 255, 255]);
        assert_eq!(row(6), &[PAD, PAD, PAD]);
        assert_eq!(row(7), &[PAD, PAD, PAD]);
    }

    /// The layout of the head, which is the thing most likely to be read wrong.
    ///
    /// `[1, 5, N]` is *planar*: every cx, then every cy. Read as five-per-box it produces boxes
    /// that are almost plausible — the worst kind of wrong, because it looks like a bad model
    /// rather than a bad reader.
    #[test]
    fn the_head_is_planar_not_interleaved() {
        // Two candidates. Planar: cx = [10, 100], cy = [20, 200], w = [4, 40], h = [6, 60],
        // score = [0.9, 0.1].
        let raw = vec![10.0, 100.0, 20.0, 200.0, 4.0, 40.0, 6.0, 60.0, 0.9, 0.1];
        let fit = Letterbox {
            scale: 1.0,
            pad_x: 0.0,
            pad_y: 0.0,
        };
        let found = decode(&raw, fit, 0.5, 0.5);
        assert_eq!(found.len(), 1, "only the first candidate is over 0.5");
        let detection = found[0];
        assert_eq!(detection.score, 0.9);
        assert_eq!(detection.box_, [8.0, 17.0, 12.0, 23.0]);
    }

    /// One duck, twenty boxes, one survivor — and the padding undone on the way out.
    #[test]
    fn overlapping_candidates_collapse_and_map_back_to_the_frame() {
        // Five near-identical candidates around (160, 160) in a letterbox that scaled by 0.25 and
        // padded 40px on the left — i.e. a 1280-wide frame squeezed into 320.
        let count = 5;
        let mut raw = vec![0.0f32; count * STRIDE];
        for index in 0..count {
            raw[index] = 160.0 + index as f32; // cx
            raw[count + index] = 160.0; // cy
            raw[2 * count + index] = 40.0; // w
            raw[3 * count + index] = 80.0; // h
            raw[4 * count + index] = 0.9 - index as f32 * 0.01; // score
        }
        let fit = Letterbox {
            scale: 0.25,
            pad_x: 40.0,
            pad_y: 0.0,
        };
        let found = decode(&raw, fit, 0.5, 0.5);
        assert_eq!(found.len(), 1, "the cluster is one duck");
        let detection = found[0];
        // (160 - 40 - 20) / 0.25 = 400, and the width is 40 / 0.25 = 160.
        assert_eq!(detection.box_[0], 400.0);
        assert_eq!(detection.width(), 160.0);
        assert_eq!(detection.height(), 320.0);
        // A duck at x 400..560 of a 1280-wide frame is left of centre.
        assert!(detection.bearing(1280.0) < 0.0);
    }

    /// Two ducks far apart are two ducks, however much the head repeats itself about each.
    #[test]
    fn two_ducks_stay_two() {
        let count = 4;
        let mut raw = vec![0.0f32; count * STRIDE];
        let centres = [50.0, 52.0, 250.0, 248.0];
        for (index, centre) in centres.iter().enumerate() {
            raw[index] = *centre;
            raw[count + index] = 160.0;
            raw[2 * count + index] = 30.0;
            raw[3 * count + index] = 60.0;
            raw[4 * count + index] = 0.8;
        }
        let fit = Letterbox {
            scale: 1.0,
            pad_x: 0.0,
            pad_y: 0.0,
        };
        assert_eq!(decode(&raw, fit, 0.5, 0.5).len(), 2);
    }

    /// A model quantised with its boxes as fractions of the input decodes to the same pixels as
    /// the float model in pixels: the full 2100-candidate head, the anchor grid spanning the input.
    #[test]
    fn fractional_boxes_decode_to_the_same_pixels() {
        let candidates = 2100;
        let mut pixels = vec![0.0f32; candidates * STRIDE];
        for index in 0..candidates {
            // Anchor centres spread over the input, as the real grid's are.
            pixels[index] = (index % 40) as f32 * 8.0 + 4.0;
            pixels[candidates + index] = 160.0;
            pixels[2 * candidates + index] = 30.0;
            pixels[3 * candidates + index] = 60.0;
        }
        pixels[4 * candidates + 123] = 0.9; // one duck
        let mut fractions = pixels.clone();
        for value in &mut fractions[..4 * candidates] {
            *value /= 320.0;
        }
        assert_eq!(box_unit(&pixels, candidates), 1.0);
        assert_eq!(box_unit(&fractions, candidates), 320.0);

        let fit = Letterbox {
            scale: 0.25,
            pad_x: 0.0,
            pad_y: 70.0,
        };
        let from_pixels = decode(&pixels, fit, 0.5, 0.5);
        let from_fractions = decode(&fractions, fit, 0.5, 0.5);
        assert_eq!(from_pixels.len(), 1);
        assert_eq!(from_fractions.len(), 1);
        for (a, b) in from_pixels[0].box_.iter().zip(from_fractions[0].box_) {
            assert!((a - b).abs() < 1e-3, "{a} against {b}");
        }
    }

    /// The head is recognised from the shapes, and a multi-class one is refused by name.
    #[test]
    fn the_head_is_read_from_the_output_shapes() {
        assert_eq!(Head::of(&[&[1, 5, 2100]]), Ok(Head::Stock));
        let split: [&[usize]; 6] = [
            &[1, 64, 24, 40],
            &[1, 1, 24, 40],
            &[1, 64, 12, 20],
            &[1, 1, 12, 20],
            &[1, 64, 6, 10],
            &[1, 1, 6, 10],
        ];
        let head = Head::of(&split).unwrap();
        assert_eq!(head, Head::Split([(24, 40), (12, 20), (6, 10)]));
        assert_eq!(head.inner(0), (320, 192));
        assert!(
            Head::of(&[&[1, 84, 2100]])
                .unwrap_err()
                .contains("80-class")
        );
        let mut two_class = split;
        two_class[1] = &[1, 2, 24, 40];
        assert!(Head::of(&two_class).is_err());
    }

    /// The split head: planar NCHW logits, the right stride per scale, sides measured from the
    /// cell's centre, and the box taken out of the pad.
    #[test]
    fn the_split_head_decodes_one_cell_of_the_middle_scale() {
        // Grids of 2x4, 1x2, 1x1 cells: not square, so rows and columns cannot swap unnoticed.
        let grids = [(2, 4), (1, 2), (1, 1)];
        let len: usize = grids.iter().map(|(h, w)| 65 * h * w).sum();
        let mut raw = vec![0.0f32; len];
        // Stride 16, cell (row 0, column 1): centre (1.5, 0.5) cells = (24, 8) px.
        let start = 65 * 2 * 4;
        let cells = 2;
        let cell = 1;
        // A peaked softmax on bins 1, 0, 2, 1: left 1, top 0, right 2, bottom 1 cells.
        for (side, bin) in [1, 0, 2, 1].into_iter().enumerate() {
            raw[start + (side * 16 + bin) * cells + cell] = 30.0;
        }
        raw[start + 64 * cells + cell] = 0.8;
        let fit = Letterbox {
            scale: 1.0,
            pad_x: 0.0,
            pad_y: 2.0,
        };
        let found = decode_split(&raw, &grids, fit, 0.5, 0.5);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].score, 0.8);
        let expected = [
            (1.5 - 1.0) * 16.0,
            0.5 * 16.0 - 2.0,
            (1.5 + 2.0) * 16.0,
            1.5 * 16.0 - 2.0,
        ];
        for (a, b) in found[0].box_.iter().zip(expected) {
            assert!(
                (a - b).abs() < 1e-3,
                "{:?} against {expected:?}",
                found[0].box_
            );
        }
    }
}
