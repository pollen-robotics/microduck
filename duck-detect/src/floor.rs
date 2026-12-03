//! Navette's floor segmentation model, on this crate's runtimes: which pixels are walkable floor.
//!
//! The model is Navette's (`v10c_crossdoor`, LR-ASPP / MobileNetV3-Small): 320×192 RGB in, three
//! logit planes out. Planes 0-1 are not-floor / floor, read with a softmax over those two; plane 2 is
//! "under" — floor with something low above it — read with a sigmoid. Walkable = floor above a
//! cutoff and under not above its own. Navette's `seg_probs` and `drive_mask`, here so that
//! `mediad`, `floor-bench` and `navd` read the model one way. `docs/project/floor-seg-npu.md` has
//! the model, the conversion and the numbers on a DVT.

/// The model's input, `(width, height)`. A 16:9 frame is stretched to it, as Navette does.
pub const INPUT: (usize, usize) = (320, 192);

/// ImageNet, RGB, in byte units: the model's normalisation. The `.rknn` carries the same numbers
/// (`scripts/floor_seg_to_rknn.py`); the CPU path applies them itself through
/// [`crate::onnx::Model::open_with`].
pub const MEAN: [f32; 3] = [123.675, 116.28, 103.53];
pub const STD: [f32; 3] = [58.395, 57.12, 57.375];

/// Logits (3 planes of `pixels`, channel-major) → walkable mask, written into `mask`; returns the
/// walkable fraction. `floor` gets each pixel's floor probability when given.
///
/// The cutoffs are compared in logit space — `softmax > t` is `z1 − z0 > ln(t / (1 − t))`, and
/// `sigmoid(u) <= t` is `u <= ln(t / (1 − t))` — the same test as Navette's without an `exp` per
/// pixel. NaN is not "under", as in numpy.
pub fn decode(
    logits: &[f32],
    pixels: usize,
    floor_threshold: f32,
    under_threshold: f32,
    mask: &mut Vec<bool>,
    mut floor: Option<&mut Vec<f32>>,
) -> f32 {
    let logit = |p: f32| (p / (1.0 - p)).ln();
    let (floor_l, under_l) = (logit(floor_threshold), logit(under_threshold));
    let (z0, rest) = logits.split_at(pixels.min(logits.len()));
    let (z1, z2) = rest.split_at(pixels.min(rest.len()));
    mask.clear();
    if let Some(floor) = floor.as_deref_mut() {
        floor.clear();
    }
    let mut walkable = 0usize;
    for ((&a, &b), &u) in z0.iter().zip(z1).zip(z2) {
        let m = b - a > floor_l && (u <= under_l || u.is_nan());
        walkable += m as usize;
        mask.push(m);
        if let Some(floor) = floor.as_deref_mut() {
            floor.push(1.0 / (1.0 + (a - b).exp()));
        }
    }
    if mask.is_empty() {
        0.0
    } else {
        walkable as f32 / mask.len() as f32
    }
}

/// A mask as alternating run lengths, row-major, starting with a run of *not* walkable (zero when
/// the first pixel is walkable). What the console draws from: a floor mask is a few runs a row, so
/// ~1–3 kB for 320×192 where the bits would be 7.7 kB and the bytes 61 kB.
pub fn runs(mask: &[bool]) -> Vec<u32> {
    let mut out = Vec::new();
    let mut current = false;
    let mut n = 0u32;
    for &m in mask {
        if m == current {
            n += 1;
        } else {
            out.push(n);
            current = m;
            n = 1;
        }
    }
    out.push(n);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Navette's cutoffs, on either side of each.
    #[test]
    fn decode_applies_the_floor_and_under_cutoffs() {
        // z1 - z0 just above / below logit(0.7) ≈ 0.847; under logit just below / above 0.
        let z0 = [0.0, 0.0, 0.0, 0.0];
        let z1 = [0.86, 0.83, 3.0, 3.0];
        let z2 = [-5.0, -5.0, -0.01, 0.01];
        let logits: Vec<f32> = z0.iter().chain(&z1).chain(&z2).copied().collect();
        let (mut mask, mut floor) = (Vec::new(), Vec::new());
        let fraction = decode(&logits, 4, 0.7, 0.5, &mut mask, Some(&mut floor));
        assert_eq!(mask, [true, false, true, false]);
        assert_eq!(fraction, 0.5);
        assert!((floor[2] - 1.0 / (1.0 + (-3.0f32).exp())).abs() < 1e-6);
    }

    #[test]
    fn runs_start_with_not_walkable_and_add_up() {
        assert_eq!(runs(&[true, true, false]), [0, 2, 1]);
        assert_eq!(runs(&[false, false, true, false]), [2, 1, 1]);
        assert_eq!(runs(&[]), [0]);
        let mask: Vec<bool> = (0..100).map(|i| i % 7 < 3).collect();
        assert_eq!(runs(&mask).iter().sum::<u32>(), 100);
    }
}
