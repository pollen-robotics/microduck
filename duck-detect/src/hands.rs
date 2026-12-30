//! Hands: a palm detector, then 21 landmarks per palm — MediaPipe's two pretrained models,
//! converted to `.rknn`, and none of MediaPipe's code.
//!
//! The models are Google's `palm_detection_lite` (192×192 in, 2016 anchored candidates out) and
//! `hand_landmark_lite` (224×224 in, 21 points out), Apache 2.0, converted by
//! `scripts/hands-to-rknn.py`. Everything between a frame and a hand is here, transcribed from what
//! MediaPipe's graphs configure, because nothing on the robot links MediaPipe:
//!
//! * the anchors ([`anchors`]): SSD, strides 8 and 16, two and six anchors a cell, fixed size;
//! * the decode ([`decode_palms`]): offsets in input pixels from the anchor, sigmoid score, NMS;
//! * the hand crop ([`Crop::around_palm`]): a square 2.6 times the palm, shifted toward the fingers
//!   and turned so the wrist is at the bottom — the landmark model was trained on hands upright;
//! * the landmarks ([`Hand::from_raw`]): crop pixels, mapped back through the crop.
//!
//! **Both models take RGB in 0..1**; the conversion bakes the `/255` in, so they are fed bytes.
//!
//! Every coordinate a caller sees is in the *upright* frame's pixels — the picture the right way
//! up, as every other detection in `mediad` is reported.

/// The palm detector's input side.
pub const PALM_INPUT: usize = 192;
/// The landmark model's input side.
pub const LANDMARK_INPUT: usize = 224;
/// Candidates the palm detector emits, one per anchor.
pub const PALM_ANCHORS: usize = 2016;
/// Floats per candidate: a box (cx, cy, w, h) and seven keypoints.
const PALM_STRIDE: usize = 18;

/// The anchor centres, as fractions of the input. Box sizes are fixed (1×1), so a centre is all
/// an anchor is.
///
/// SSD with four layers at strides 8, 16, 16, 16 and two anchors per position per layer: the three
/// stride-16 layers share a 12×12 grid, so that is six per cell — 24·24·2 + 12·12·6 = 2016.
pub fn anchors() -> Vec<[f32; 2]> {
    let mut out = Vec::with_capacity(PALM_ANCHORS);
    for (stride, per_cell) in [(8, 2), (16, 6)] {
        let grid = PALM_INPUT / stride;
        for y in 0..grid {
            for x in 0..grid {
                for _ in 0..per_cell {
                    out.push([
                        (x as f32 + 0.5) / grid as f32,
                        (y as f32 + 0.5) / grid as f32,
                    ]);
                }
            }
        }
    }
    out
}

/// One palm, in the palm detector's input pixels (0..192).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Palm {
    pub score: f32,
    pub center: [f32; 2],
    pub size: [f32; 2],
    /// Wrist, the four finger roots (index to little), and two along the thumb — MediaPipe's order.
    pub keypoints: [[f32; 2]; 7],
}

impl Palm {
    fn iou(&self, other: &Palm) -> f32 {
        let lo = |p: &Palm, i: usize| p.center[i] - p.size[i] / 2.0;
        let hi = |p: &Palm, i: usize| p.center[i] + p.size[i] / 2.0;
        let w = (hi(self, 0).min(hi(other, 0)) - lo(self, 0).max(lo(other, 0))).max(0.0);
        let h = (hi(self, 1).min(hi(other, 1)) - lo(self, 1).max(lo(other, 1))).max(0.0);
        let inter = w * h;
        let union = self.size[0] * self.size[1] + other.size[0] * other.size[1] - inter;
        if union <= 0.0 { 0.0 } else { inter / union }
    }
}

fn sigmoid(x: f32) -> f32 {
    1.0 / (1.0 + (-x.clamp(-100.0, 100.0)).exp())
}

/// The palms over `threshold`, best first, overlaps suppressed.
///
/// `boxes` is the `[2016, 18]` regressor tensor and `scores` the `[2016, 1]` logits, both as the
/// runtime dequantised them.
pub fn decode_palms(
    anchors: &[[f32; 2]],
    boxes: &[f32],
    scores: &[f32],
    threshold: f32,
    iou_limit: f32,
) -> Vec<Palm> {
    let size = PALM_INPUT as f32;
    let mut found: Vec<Palm> = Vec::new();
    for (i, anchor) in anchors.iter().enumerate() {
        let Some(&logit) = scores.get(i) else { break };
        let score = sigmoid(logit);
        if score < threshold {
            continue;
        }
        let Some(raw) = boxes.get(i * PALM_STRIDE..(i + 1) * PALM_STRIDE) else {
            break;
        };
        let (ax, ay) = (anchor[0] * size, anchor[1] * size);
        let mut keypoints = [[0.0; 2]; 7];
        for (k, point) in keypoints.iter_mut().enumerate() {
            *point = [raw[4 + 2 * k] + ax, raw[5 + 2 * k] + ay];
        }
        found.push(Palm {
            score,
            center: [raw[0] + ax, raw[1] + ay],
            size: [raw[2], raw[3]],
            keypoints,
        });
    }
    found.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut kept: Vec<Palm> = Vec::new();
    for palm in found {
        if kept.iter().all(|k| k.iou(&palm) < iou_limit) {
            kept.push(palm);
        }
    }
    kept
}

/// A square region of the upright frame, possibly turned: what a model's input is cut from.
///
/// Crop pixel `(u, v)` of an `n`-pixel input is frame point
/// `center + side · R(angle) · ((u + ½)/n − ½, (v + ½)/n − ½)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crop {
    pub center: [f32; 2],
    pub side: f32,
    /// Radians, the crop's x axis from the frame's, clockwise on screen (y points down).
    pub angle: f32,
}

impl Crop {
    /// The whole frame, letterboxed: what the palm detector looks at when nothing narrows it.
    pub fn whole(width: usize, height: usize) -> Self {
        Self {
            center: [width as f32 / 2.0, height as f32 / 2.0],
            side: width.max(height) as f32,
            angle: 0.0,
        }
    }

    /// A box of the upright frame grown to a square by `margin` (1.0 = the longer side), unturned.
    pub fn around_box([x0, y0, x1, y1]: [f32; 4], margin: f32) -> Self {
        Self {
            center: [(x0 + x1) / 2.0, (y0 + y1) / 2.0],
            side: (x1 - x0).max(y1 - y0) * margin,
            angle: 0.0,
        }
    }

    /// Where a point of an `n`-pixel input made from this crop is in the frame.
    pub fn to_frame(&self, [u, v]: [f32; 2], n: usize) -> [f32; 2] {
        let (s, c) = self.angle.sin_cos();
        let (x, y) = (u / n as f32 - 0.5, v / n as f32 - 0.5);
        [
            self.center[0] + self.side * (x * c - y * s),
            self.center[1] + self.side * (x * s + y * c),
        ]
    }

    /// The landmark model's crop for a palm found in `self` (the palm detector's crop).
    ///
    /// MediaPipe's `palm_detection_detection_to_roi`: the turn that puts the wrist (keypoint 0)
    /// below the middle finger's root (keypoint 2), the centre moved half a palm toward the
    /// fingers, and a square 2.6 times the palm's longer side — a palm is a third of a hand.
    pub fn around_palm(&self, palm: &Palm) -> Crop {
        let n = PALM_INPUT;
        let wrist = self.to_frame(palm.keypoints[0], n);
        let middle = self.to_frame(palm.keypoints[2], n);
        let center = self.to_frame(palm.center, n);
        let scale = self.side / n as f32;
        let (w, h) = (palm.size[0] * scale, palm.size[1] * scale);
        let angle = normalise(
            std::f32::consts::FRAC_PI_2 - (-(middle[1] - wrist[1])).atan2(middle[0] - wrist[0]),
        );
        let (s, c) = angle.sin_cos();
        Crop {
            center: [center[0] + 0.5 * h * s, center[1] - 0.5 * h * c],
            side: w.max(h) * 2.6,
            angle,
        }
    }

    /// The crop the next look should use for a hand already found, so a tracked hand needs no
    /// palm detector: MediaPipe's `hand_landmark_landmarks_to_roi` — the box of [`CROP_POINTS`],
    /// turned wrist-down, grown 2.0×, shifted toward the fingers by a tenth.
    ///
    /// **Not of every point.** Two times a box that has the fingertips in it is a crop the hand
    /// fills half of, looser than the model was trained on: it answers with a bigger hand, whose
    /// box is a bigger crop. On a duck's pictures a hand that did not move grew 1.5× in five looks,
    /// its fingers scrambled; with these points it settles at 1.07× (2026-12-30, 59 hands).
    pub fn around_hand(points: &[[f32; 3]; 21]) -> Crop {
        let wrist = points[WRIST];
        // MediaPipe aims at the mean of the index and ring roots weighted toward the middle; the
        // middle root alone is within a few degrees of that.
        let middle = points[MIDDLE_MCP];
        let angle = normalise(
            std::f32::consts::FRAC_PI_2 - (-(middle[1] - wrist[1])).atan2(middle[0] - wrist[0]),
        );
        let (s, c) = angle.sin_cos();
        // Their extent along the turned axes.
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for p in CROP_POINTS.map(|i| points[i]) {
            let (x, y) = (p[0] * c + p[1] * s, -p[0] * s + p[1] * c);
            lo = [lo[0].min(x), lo[1].min(y)];
            hi = [hi[0].max(x), hi[1].max(y)];
        }
        let (mx, my) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
        let (w, h) = (hi[0] - lo[0], hi[1] - lo[1]);
        let center = [mx * c - my * s, mx * s + my * c];
        Crop {
            center: [center[0] + 0.1 * h * s, center[1] - 0.1 * h * c],
            side: w.max(h) * 2.0,
            angle,
        }
    }
}

fn normalise(angle: f32) -> f32 {
    use std::f32::consts::PI;
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

/// What [`Crop::around_hand`] boxes: the wrist, the thumb to its last joint, and each finger from
/// its root to its middle joint. MediaPipe's own choice.
const CROP_POINTS: [usize; 12] = [0, 1, 2, 3, 5, 6, 9, 10, 13, 14, 17, 18];

/// Landmark indices, MediaPipe's numbering.
pub const WRIST: usize = 0;
pub const THUMB_TIP: usize = 4;
pub const INDEX_MCP: usize = 5;
pub const INDEX_TIP: usize = 8;
pub const MIDDLE_MCP: usize = 9;
pub const PINKY_MCP: usize = 17;

/// One hand: 21 points in upright-frame pixels (z in the same scale, relative to the wrist).
#[derive(Debug, Clone, PartialEq)]
pub struct Hand {
    /// The landmark model's own belief that there is a hand in its crop, 0..1.
    pub presence: f32,
    /// 0..1, toward 1 for a right hand. MediaPipe trained on mirrored selfies, so this is the hand
    /// as a mirror would show it; nothing here uses it yet.
    pub handedness: f32,
    pub points: [[f32; 3]; 21],
    /// Where it was cut from, for the overlay and for tracking it into the next look.
    pub crop: Crop,
}

impl Hand {
    /// The landmark model's outputs (points `[63]`, presence `[1]`, handedness `[1]`) for `crop`.
    ///
    /// Presence and handedness come out of this model already squashed to 0..1.
    pub fn from_raw(points: &[f32], presence: f32, handedness: f32, crop: Crop) -> Option<Self> {
        if points.len() < 63 {
            return None;
        }
        let n = LANDMARK_INPUT;
        let scale = crop.side / n as f32;
        let mut out = [[0.0; 3]; 21];
        for (i, p) in out.iter_mut().enumerate() {
            let [x, y] = crop.to_frame([points[3 * i], points[3 * i + 1]], n);
            *p = [x, y, points[3 * i + 2] * scale];
        }
        Some(Self {
            presence,
            handedness,
            points: out,
            crop,
        })
    }

    /// The box around the points, `x0 y0 x1 y1`.
    pub fn bounds(&self) -> [f32; 4] {
        self.points.iter().fold(
            [f32::MAX, f32::MAX, f32::MIN, f32::MIN],
            |[x0, y0, x1, y1], p| [x0.min(p[0]), y0.min(p[1]), x1.max(p[0]), y1.max(p[1])],
        )
    }

    /// The palm's size in pixels: wrist to middle root. Steadier than the box, which a pointing
    /// finger doubles.
    pub fn palm_px(&self) -> f32 {
        dist(self.points[WRIST], self.points[MIDDLE_MCP])
    }

    /// What the hand is doing, from which fingers are straight.
    pub fn pose(&self) -> Pose {
        let p = &self.points;
        // A finger is out when its tip is well beyond its middle joint, seen from the wrist: a
        // curled finger's tip folds back toward the palm. 2D, so a finger pointing straight at the
        // camera reads as curled — the duck sees hands from below, and that is the price of not
        // trusting z.
        let out = |mcp: usize| {
            let (pip, tip) = (mcp + 1, mcp + 3);
            dist(p[WRIST], p[tip]) > 1.1 * dist(p[WRIST], p[pip])
                && dist(p[mcp], p[tip]) > 0.6 * self.palm_px()
        };
        let fingers = [out(INDEX_MCP), out(9), out(13), out(PINKY_MCP)];
        let count = fingers.iter().filter(|f| **f).count();
        // Before the rest: its other fingers are out, and the index can pass for either.
        if self.ring() && fingers[1..].iter().filter(|f| **f).count() >= 2 {
            return Pose::Circle;
        }
        if let Some(gun) = self.gun(fingers[0] && fingers[1]) {
            return gun;
        }
        if count < 4 && self.gun_into_lens() {
            return Pose::Gun;
        }
        // The thumb is out when its tip is far from the index root, measured in palms.
        let thumb = dist(p[THUMB_TIP], p[INDEX_MCP]) > 0.5 * self.palm_px()
            && dist(p[THUMB_TIP], p[INDEX_MCP]) > dist(p[3], p[INDEX_MCP])
            && dist(p[THUMB_TIP], p[PINKY_MCP]) > dist(p[3], p[PINKY_MCP]);
        match (count, fingers[0], thumb) {
            (4, _, _) => Pose::Open,
            (1, true, _) => Pose::Point,
            (0, _, true) => {
                // Up or down by where the tip is against the thumb's root, in frame terms: the
                // camera is level enough that up on screen is up in the room.
                let rise = p[2][1] - p[THUMB_TIP][1];
                if rise > 0.5 * self.palm_px() {
                    Pose::ThumbUp
                } else if rise < -0.5 * self.palm_px() {
                    Pose::ThumbDown
                } else {
                    Pose::Other
                }
            }
            (0, _, false) => Pose::Fist,
            _ => Pose::Other,
        }
    }

    /// Thumb and index make a ring: their tips meet, round a hole. The hole is the loop from the
    /// thumb's root round to the index's, by its area in palms and its roundness (4πA/P², 1 for a
    /// circle): a pinch shut flat, or a fist whose tips happen to meet, has none.
    ///
    /// Measured on a duck, 45 rings and 14 other hands: the tips of a ring are 0.05–0.27 palms
    /// apart, its loop 0.34–0.47 palms² and 0.71 round or more.
    fn ring(&self) -> bool {
        let p = &self.points;
        let palm = self.palm_px().max(1e-6);
        let around = [2, 3, THUMB_TIP, INDEX_TIP, 7, 6, INDEX_MCP].map(|i| p[i]);
        let (mut twice_area, mut length) = (0.0, 0.0);
        for (i, a) in around.iter().enumerate() {
            let b = around[(i + 1) % around.len()];
            twice_area += a[0] * b[1] - b[0] * a[1];
            length += dist(*a, b);
        }
        let area = twice_area.abs() / 2.0;
        dist(p[THUMB_TIP], p[INDEX_TIP]) < 0.35 * palm
            && area > 0.2 * palm * palm
            && 4.0 * std::f32::consts::PI * area > 0.6 * length * length
    }

    /// A finger gun aimed down at the duck: index and middle out side by side and pointing down the
    /// frame, the ring finger folded to about half their length. The thumb cocks it: laid on the
    /// index's root it has fired. `barrel` is index and middle both out.
    ///
    /// Measured on a duck, 37 looks at two-finger guns: the ring finger is 0.08–0.49 of the
    /// shorter barrel finger, where a hand that is not one has 0.6 or more; the thumb is 0.32–0.62
    /// palms from the index's root cocked and 0.05–0.22 dropped. Down the frame, because a gun held
    /// by anybody taller than a duck points down at it, and a V sign does not. The little finger is
    /// not asked: it reads half out in most of them.
    fn gun(&self, barrel: bool) -> Option<Pose> {
        let p = &self.points;
        let palm = self.palm_px();
        let finger = |mcp: usize| dist(p[mcp], p[mcp + 3]);
        let (index, middle) = (finger(INDEX_MCP), finger(MIDDLE_MCP));
        let down = |mcp: usize| p[mcp + 3][1] - p[mcp][1] > 0.5 * finger(mcp);
        let gun = barrel
            && palm > GUN_MIN_PALM_PX
            && finger(13) < 0.55 * index.min(middle)
            && down(INDEX_MCP)
            && down(MIDDLE_MCP)
            && dist(p[INDEX_TIP], p[MIDDLE_MCP + 3]) < 0.65 * index;
        gun.then(|| {
            if dist(p[THUMB_TIP], p[INDEX_MCP]) < 0.27 * palm {
                Pose::Bang
            } else {
                Pose::Gun
            }
        })
    }

    /// A finger gun with its barrel straight into the lens: the fingers hide behind their own tips and
    /// their landmarks are guesses, but the palm reads short and the thumb, cocked, sticks up far from
    /// it, the fingers going down past the wrist. An open hand held out to the duck looks close to it,
    /// so the caller asks for a finger folded.
    ///
    /// Measured on a duck, a gun held close: 20 looks, in runs of 6 and 14, the thumb 1.3–4.5 palms
    /// from the index's root; none of 391 other hands (an open one has 0.7–1.0) (2026-12-30).
    fn gun_into_lens(&self) -> bool {
        let p = &self.points;
        let palm = self.palm_px();
        let below = |tip: usize| p[tip][1] - p[WRIST][1] > 0.8 * palm;
        palm > GUN_LENS_MIN_PALM_PX
            && dist(p[THUMB_TIP], p[INDEX_MCP]) > 1.3 * palm
            && p[INDEX_MCP][1] - p[THUMB_TIP][1] > 0.7 * palm
            && below(INDEX_TIP)
            && below(MIDDLE_MCP + 3)
    }

    /// Where the index finger points, as a unit vector in the frame: root to tip.
    pub fn pointing(&self) -> [f32; 2] {
        let (a, b) = (self.points[INDEX_MCP], self.points[INDEX_TIP]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let n = (dx * dx + dy * dy).sqrt().max(1e-6);
        [dx / n, dy / n]
    }
}

fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

/// What a hand is doing, as far as straight and curled fingers can tell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pose {
    /// All four fingers out: a palm held out, a wave, a "come here".
    Open,
    /// The index alone.
    Point,
    ThumbUp,
    ThumbDown,
    Fist,
    /// Thumb and index in a ring, the other fingers out.
    Circle,
    /// A finger gun aimed at the duck, the thumb up; and with the thumb down, fired.
    Gun,
    Bang,
    Other,
}

/// Under this the landmarks of a hand are a scribble: palms of 2 px have been seen reading as guns.
const GUN_MIN_PALM_PX: f32 = 12.0;
/// The same for a gun into the lens, whose palm is foreshortened: only near.
const GUN_LENS_MIN_PALM_PX: f32 = 25.0;

impl Pose {
    pub fn name(self) -> &'static str {
        match self {
            Self::Open => "open",
            Self::Point => "point",
            Self::ThumbUp => "thumb_up",
            Self::ThumbDown => "thumb_down",
            Self::Fist => "fist",
            Self::Circle => "circle",
            Self::Gun => "gun",
            Self::Bang => "bang",
            Self::Other => "other",
        }
    }
}

/// How many samples a side to average per input pixel when a crop shrinks the picture by `step`.
///
/// **Averaged, not nearest, and that is a measured decision.** The palm detector sees the whole
/// 1280-pixel frame at 192: a hand 50 px across becomes 7, and a nearest-neighbour sample of that
/// is one pixel in seven, aliased. On 426 frames from the duck's camera the INT8 pipeline found
/// hands in 49 frames sampled nearest and the float reference, resized properly, in 100. Up to
/// 4×4 samples, because past that the extra taps cost more than they find.
pub fn taps(step: f32) -> usize {
    (step.round() as usize).clamp(1, 4)
}

/// Sample a crop of an upright RGB picture into an `n×n` RGB input, black outside the picture,
/// each input pixel the mean of [`taps`]² samples over its footprint.
///
/// For `hand-bench`, which reads JPEGs; `mediad` samples the camera's UYVY directly with
/// [`uyvy::crop_from_uyvy`], the same mapping.
pub fn crop_rgb(rgb: &[u8], width: usize, height: usize, crop: Crop, n: usize, out: &mut Vec<u8>) {
    out.clear();
    out.resize(n * n * 3, 0);
    let (s, c) = crop.angle.sin_cos();
    let step = crop.side / n as f32;
    let k = taps(step);
    let sub = step / k as f32;
    for v in 0..n {
        for u in 0..n {
            let mut sum = [0u32; 3];
            for j in 0..k {
                let y = v as f32 * step + (j as f32 + 0.5) * sub - crop.side / 2.0;
                for i in 0..k {
                    let x = u as f32 * step + (i as f32 + 0.5) * sub - crop.side / 2.0;
                    let fx = crop.center[0] + x * c - y * s;
                    let fy = crop.center[1] + x * s + y * c;
                    // Outside the picture is black, and counts toward the mean as black.
                    if fx < 0.0 || fy < 0.0 || fx >= width as f32 || fy >= height as f32 {
                        continue;
                    }
                    let from = ((fy as usize) * width + fx as usize) * 3;
                    sum[0] += rgb[from] as u32;
                    sum[1] += rgb[from + 1] as u32;
                    sum[2] += rgb[from + 2] as u32;
                }
            }
            let count = (k * k) as u32;
            let to = (v * n + u) * 3;
            for ch in 0..3 {
                out[to + ch] = (sum[ch] / count) as u8;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn there_is_one_anchor_per_candidate() {
        let a = anchors();
        assert_eq!(a.len(), PALM_ANCHORS);
        // The first cell of the 24×24 grid, twice, then the next.
        assert_eq!(a[0], [0.5 / 24.0, 0.5 / 24.0]);
        assert_eq!(a[1], a[0]);
        assert_eq!(a[2], [1.5 / 24.0, 0.5 / 24.0]);
        // The 12×12 grid starts after 1152 and has six a cell.
        assert_eq!(a[1152], [0.5 / 12.0, 0.5 / 12.0]);
        assert_eq!(a[1157], a[1152]);
        assert_eq!(a[2015], [11.5 / 12.0, 11.5 / 12.0]);
    }

    /// One confident candidate decodes to its anchor plus its offsets; overlapping weaker ones go.
    #[test]
    fn a_palm_decodes_and_its_duplicates_are_suppressed() {
        let a = anchors();
        let mut boxes = vec![0.0; PALM_ANCHORS * PALM_STRIDE];
        let mut scores = vec![-10.0; PALM_ANCHORS];
        for (i, logit) in [(1152usize, 4.0f32), (1153, 2.0)] {
            scores[i] = logit;
            let raw = &mut boxes[i * PALM_STRIDE..(i + 1) * PALM_STRIDE];
            raw[0] = 3.0;
            raw[2] = 40.0;
            raw[3] = 40.0;
        }
        let palms = decode_palms(&a, &boxes, &scores, 0.5, 0.3);
        assert_eq!(palms.len(), 1);
        assert!((palms[0].center[0] - (8.0 + 3.0)).abs() < 1e-4);
        assert!((palms[0].score - sigmoid(4.0)).abs() < 1e-6);
    }

    /// The crop and its inverse agree, and a whole-frame crop maps its corners to the letterbox.
    #[test]
    fn a_crop_maps_its_own_pixels_into_the_frame() {
        let whole = Crop::whole(720, 1280);
        let [x, y] = whole.to_frame([0.0, 0.0], 192);
        assert!((x - (360.0 - 640.0)).abs() < 1e-3 && y.abs() < 1e-3);
        let turned = Crop {
            center: [100.0, 200.0],
            side: 50.0,
            angle: std::f32::consts::FRAC_PI_2,
        };
        // A quarter turn: the crop's +x is the frame's +y.
        let [x, y] = turned.to_frame([224.0, 112.0], 224);
        assert!((x - 100.0).abs() < 1e-3 && (y - 225.0).abs() < 1e-3);
    }

    /// A palm with the fingers up gets an unturned crop, shifted up toward them.
    #[test]
    fn an_upright_palm_gets_an_upright_crop_toward_the_fingers() {
        let frame = Crop {
            center: [96.0, 96.0],
            side: 192.0,
            angle: 0.0,
        };
        let mut keypoints = [[96.0, 96.0]; 7];
        keypoints[0] = [96.0, 116.0]; // wrist below
        keypoints[2] = [96.0, 76.0]; // middle root above
        let palm = Palm {
            score: 0.9,
            center: [96.0, 96.0],
            size: [40.0, 40.0],
            keypoints,
        };
        let crop = frame.around_palm(&palm);
        assert!(crop.angle.abs() < 1e-5, "{}", crop.angle);
        assert!((crop.center[1] - 76.0).abs() < 1e-3);
        assert!((crop.side - 104.0).abs() < 1e-3);

        // Fingers to the right: a quarter turn.
        keypoints[0] = [76.0, 96.0];
        keypoints[2] = [116.0, 96.0];
        let crop = frame.around_palm(&Palm { keypoints, ..palm });
        assert!((crop.angle - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!((crop.center[0] - 116.0).abs() < 1e-3);
    }

    /// A synthetic upright hand, palm 100 px, fingers out or curled by name.
    fn hand(out: [bool; 4], thumb: Option<f32>) -> Hand {
        let mut p = [[0.0f32; 3]; 21];
        p[WRIST] = [0.0, 100.0, 0.0];
        // Finger roots across the top of the palm, at y = 0.
        for (f, x) in [-30.0f32, -10.0, 10.0, 30.0].into_iter().enumerate() {
            let mcp = 5 + 4 * f;
            p[mcp] = [x, 0.0, 0.0];
            if out[f] {
                p[mcp + 1] = [x, -30.0, 0.0];
                p[mcp + 2] = [x, -55.0, 0.0];
                p[mcp + 3] = [x, -75.0, 0.0];
            } else {
                p[mcp + 1] = [x, -25.0, 0.0];
                p[mcp + 2] = [x, -5.0, 0.0];
                p[mcp + 3] = [x, 15.0, 0.0];
            }
        }
        p[1] = [-40.0, 70.0, 0.0];
        p[2] = [-55.0, 45.0, 0.0];
        match thumb {
            // Out, its tip `rise` above its root.
            Some(rise) => {
                p[3] = [-65.0, 45.0 - rise / 2.0, 0.0];
                p[4] = [-70.0, 45.0 - rise, 0.0];
            }
            None => {
                p[3] = [-35.0, 25.0, 0.0];
                p[4] = [-20.0, 20.0, 0.0];
            }
        }
        Hand {
            presence: 1.0,
            handedness: 0.5,
            points: p,
            crop: Crop::whole(1, 1),
        }
    }

    #[test]
    fn poses_read_from_straight_and_curled_fingers() {
        assert_eq!(hand([true; 4], Some(40.0)).pose(), Pose::Open);
        assert_eq!(hand([true, false, false, false], None).pose(), Pose::Point);
        assert_eq!(hand([false; 4], None).pose(), Pose::Fist);
        assert_eq!(hand([false; 4], Some(90.0)).pose(), Pose::ThumbUp);
        assert_eq!(hand([false; 4], Some(-90.0)).pose(), Pose::ThumbDown);
        let point = hand([true, false, false, false], None).pointing();
        assert!(point[1] < -0.99, "{point:?}");
    }

    /// Two fingers aimed down with the rest folded is a gun, the thumb says whether it has fired. The
    /// same hand pointing up is a V sign or a scout's salute, spread fingers are no barrel, and a
    /// speck has no fingers to tell.
    #[test]
    fn a_finger_gun_points_down_and_its_thumb_fires_it() {
        let aim = |out: [bool; 4], thumb: Option<f32>, scale: f32| {
            let mut h = hand(out, thumb);
            for p in &mut h.points {
                p[0] *= scale;
                p[1] *= -scale;
            }
            h
        };
        let two = [true, true, false, false];
        assert_eq!(aim(two, Some(60.0), 1.0).pose(), Pose::Gun);
        let mut fired = aim(two, Some(60.0), 1.0);
        fired.points[THUMB_TIP] = fired.points[INDEX_MCP];
        assert_eq!(fired.pose(), Pose::Bang);

        let not = |h: Hand| !matches!(h.pose(), Pose::Gun | Pose::Bang);
        assert!(not(hand(two, Some(60.0))), "pointing up");
        assert!(not(aim([true; 4], Some(60.0), 1.0)), "an open hand");
        assert!(not(aim([true, false, false, false], Some(60.0), 1.0)));
        assert!(not(aim([false; 4], Some(90.0), 1.0)), "a thumb");
        assert!(not(aim(two, Some(60.0), 0.05)), "a speck");
        let mut spread = aim(two, Some(60.0), 1.0);
        spread.points[INDEX_TIP][0] -= 90.0;
        assert!(not(spread), "spread fingers");
    }

    /// The barrel straight into the lens, as landmarked on a duck (one look, 2026-12-30's recording):
    /// still a gun; with all its fingers out, a hand held out.
    #[test]
    fn a_gun_into_the_lens_is_known_by_its_thumb() {
        let mut h = hand([true, true, false, false], Some(60.0));
        // Fingers down, the thumb straight up and far from them.
        for p in &mut h.points {
            p[1] *= -1.0;
        }
        h.points[13 + 3] = h.points[MIDDLE_MCP + 3];
        let palm = h.palm_px();
        h.points[THUMB_TIP] = [
            h.points[INDEX_MCP][0] - 0.5 * palm,
            h.points[INDEX_MCP][1] - 1.6 * palm,
            0.0,
        ];
        assert!(h.gun_into_lens());
        for (mcp, x) in [(13, 0.0), (PINKY_MCP, 40.0)] {
            h.points[mcp + 3] = [x, h.points[MIDDLE_MCP + 3][1], 0.0];
        }
        assert_eq!(h.pose(), Pose::Open);
        // A thumbs up: the fingers do not go down past the wrist.
        let mut up = hand([false; 4], Some(90.0));
        up.points[THUMB_TIP][1] = up.points[INDEX_MCP][1] - 1.6 * palm;
        assert!(!up.gun_into_lens());
    }

    /// Thumb and index in a ring with the others out is the circle; the same ring in a fist is not,
    /// nor are tips that meet with no hole between the fingers.
    #[test]
    fn a_ring_is_a_circle_only_with_a_hole_and_the_other_fingers_out() {
        let ring = |out: [bool; 4], bulge: f32| {
            let mut h = hand(out, None);
            // Round from the thumb's root (-55, 45) to the index's (-30, 0), out to the left.
            h.points[3] = [-62.0 - bulge, 25.0, 0.0];
            h.points[THUMB_TIP] = [-70.0 - bulge, 0.0, 0.0];
            h.points[INDEX_TIP] = [-68.0 - bulge, -8.0, 0.0];
            h.points[7] = [-55.0 - bulge, -30.0, 0.0];
            h.points[6] = [-32.0, -35.0, 0.0];
            h.pose()
        };
        assert_eq!(ring([false, true, true, true], 20.0), Pose::Circle);
        assert_ne!(ring([false; 4], 20.0), Pose::Circle);
        // Flat: thumb laid along the index.
        let mut flat = hand([true; 4], None);
        flat.points[3] = [-32.0, -30.0, 0.0];
        flat.points[THUMB_TIP] = [-33.0, -65.0, 0.0];
        assert_ne!(flat.pose(), Pose::Circle);
    }

    /// The next crop does not depend on where the fingertips are: a finger stretched out would
    /// loosen it, and a loose crop makes the next one looser.
    #[test]
    fn the_next_crop_ignores_the_fingertips() {
        let h = hand([true; 4], Some(40.0));
        let mut long = h.points;
        for tip in [7, 8, 11, 12, 15, 16, 19, 20] {
            long[tip][1] -= 80.0;
        }
        assert_eq!(Crop::around_hand(&h.points), Crop::around_hand(&long));
    }

    /// Tracking a hand into the next look keeps it upright and around it.
    #[test]
    fn the_next_crop_surrounds_the_hand() {
        let h = hand([true; 4], Some(40.0));
        let crop = Crop::around_hand(&h.points);
        // The middle root is 10 px left of the wrist, so a slight turn.
        assert!(crop.angle.abs() < 0.15, "{}", crop.angle);
        let [x0, y0, x1, y1] = h.bounds();
        assert!(crop.side >= (x1 - x0).max(y1 - y0));
        assert!(crop.center[1] < 100.0 && crop.center[1] > -75.0);
    }
}
