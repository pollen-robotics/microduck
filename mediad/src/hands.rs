//! The `hand` detector of `media.detect`: a palm detector, then 21 landmarks a hand, on the NPU.
//!
//! The models and everything between a crop and a hand are `duck_detect::hands`; this is the part
//! that lives in a subscription — where the crops come from, and what goes out.
//!
//! **Only beside a person.** The stage runs on a look that found a person, or on one following a
//! look that found a hand; otherwise it costs nothing. A subscriber that did not ask for people
//! gets it on every look.
//!
//! **Tracked, MediaPipe's way.** A hand found in one look is looked for in the next at the crop
//! its own landmarks give ([`Crop::around_hand`]), with no palm detector: the landmark model's
//! presence says whether it is still there. The palm detector runs only while fewer than two
//! hands are tracked. That is cheaper, and it holds a hand the palm detector would lose — a small
//! one, or one turned edge-on — once it has been found.
//!
//! Measured on a duck (2026-12-18): palm 15 ms, landmarks 9 ms a hand on the NPU.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use duck_detect::hands::{self, Crop, Hand, LANDMARK_INPUT, PALM_INPUT};
use duck_detect::rknn::Model;
use duck_ipc_proto as proto;

/// Hands followed at once: a person has two.
const MAX_HANDS: usize = 2;
/// The landmark model's presence below which a crop holds no hand.
const PRESENCE: f32 = 0.5;
/// How much wider than a lost hand's crop to look for it again ([`HandStage::near`]): its crop is
/// twice the hand, so this is about three and a half hands across.
const NEAR: f32 = 1.8;
/// Two hands whose wrists are nearer than this share of a palm are one hand found twice.
const SAME_HAND_PALMS: f32 = 0.6;
/// The landmark model's file, beside the palm model, when `[hand_detector] model` names only the
/// palm.
pub const LANDMARKS_FILE: &str = "hand_landmarks.rknn";

/// The two models, and what a subscription keeps between looks.
pub struct HandStage {
    palm: Model,
    marks: Model,
    /// Which of the palm model's outputs is the boxes: told apart by size, not order.
    boxes_first: bool,
    anchors: Vec<[f32; 2]>,
    threshold: f32,
    /// Last look's hands, each with the palm score it was first found with.
    tracked: Vec<(f32, Crop)>,
    square: Vec<u8>,
    palm_out: Vec<Vec<f32>>,
    mark_out: Vec<Vec<f32>>,
}

impl HandStage {
    /// The palm model and the landmark model: both given, or the palm alone with the landmark
    /// model beside it.
    pub fn open(models: &[PathBuf], threshold: f32) -> Result<Self> {
        let palm_path = models.first().context("no hand model named")?;
        let marks_path = models.get(1).cloned().unwrap_or_else(|| {
            palm_path
                .parent()
                .unwrap_or(Path::new("."))
                .join(LANDMARKS_FILE)
        });
        let palm = Model::open(palm_path)?;
        let marks = Model::open(&marks_path)?;
        anyhow::ensure!(
            palm.input == (PALM_INPUT, PALM_INPUT, 3) && palm.outputs.len() == 2,
            "{} is not a palm detector: input {:?}, outputs {:?}",
            palm_path.display(),
            palm.input,
            palm.outputs
        );
        anyhow::ensure!(
            marks.input == (LANDMARK_INPUT, LANDMARK_INPUT, 3) && marks.outputs.len() >= 3,
            "{} is not a hand landmark model: input {:?}, outputs {:?}",
            marks_path.display(),
            marks.input,
            marks.outputs
        );
        tracing::info!(
            palm = %palm_path.display(),
            landmarks = %marks_path.display(),
            "hands on the npu"
        );
        Ok(Self {
            boxes_first: palm.outputs[0] > palm.outputs[1],
            palm_out: vec![Vec::new(); palm.outputs.len()],
            mark_out: vec![Vec::new(); marks.outputs.len()],
            palm,
            marks,
            anchors: hands::anchors(),
            threshold,
            tracked: Vec::new(),
            square: Vec::new(),
        })
    }

    /// Whether this look should look for hands: something to start from, or one to follow.
    pub fn wanted(&self, person_seen: bool) -> bool {
        person_seen || !self.tracked.is_empty()
    }

    /// Forget the hands followed: nobody is there to have them.
    pub fn forget(&mut self) {
        self.tracked.clear();
    }

    /// One look's hands, in upright pixels, each with its palm score.
    pub fn look(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        turn: uyvy::Turn,
    ) -> Vec<(f32, Hand)> {
        let (upright_w, upright_h) = turn.upright(width, height);
        let mut found: Vec<(f32, Hand)> = Vec::new();
        // A look that searched near a lost hand skips the whole-frame search: at most two palm
        // calls a look whatever happens, and a new hand waits a quarter of a second.
        let mut searched = false;
        for (score, crop) in std::mem::take(&mut self.tracked) {
            if let Some(hand) = self.landmarks(data, width, height, turn, crop) {
                push_unless_same(&mut found, score, hand);
            } else {
                searched = true;
                if let Some((score, hand)) = self.near(data, width, height, turn, crop) {
                    push_unless_same(&mut found, score, hand);
                }
            }
        }
        if found.len() < MAX_HANDS && !searched {
            let whole = Crop::whole(upright_w, upright_h);
            for palm in self.palms(data, width, height, turn, whole) {
                if found.len() >= MAX_HANDS {
                    break;
                }
                let crop = whole.around_palm(&palm);
                // A palm inside a hand already followed is that hand.
                if found.iter().any(|(_, h)| inside(crop.center, h.bounds())) {
                    continue;
                }
                if let Some(hand) = self.landmarks(data, width, height, turn, crop) {
                    push_unless_same(&mut found, palm.score, hand);
                }
            }
        }
        self.tracked = found
            .iter()
            .map(|(score, h)| (*score, Crop::around_hand(&h.points)))
            .collect();
        found
    }

    /// A hand that moved out of the crop its last landmarks drew, looked for again around where
    /// it was: the palm detector on a square [`NEAR`] times that crop, upright, where the hand is
    /// still a good part of the picture — on the whole frame it is a few pixels at two metres, and
    /// at four looks a second a waving hand leaves its crop often. One palm call, the cost of the
    /// whole-frame search it saves.
    fn near(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        turn: uyvy::Turn,
        lost: Crop,
    ) -> Option<(f32, Hand)> {
        let around = Crop {
            center: lost.center,
            side: lost.side * NEAR,
            angle: 0.0,
        };
        let palm = self
            .palms(data, width, height, turn, around)
            .into_iter()
            .max_by(|a, b| a.score.total_cmp(&b.score))?;
        let crop = around.around_palm(&palm);
        let hand = self.landmarks(data, width, height, turn, crop)?;
        Some((palm.score, hand))
    }

    fn palms(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        turn: uyvy::Turn,
        crop: Crop,
    ) -> Vec<hands::Palm> {
        uyvy::crop_from_uyvy(
            data,
            width,
            height,
            turn,
            (crop.center, crop.side, crop.angle),
            PALM_INPUT,
            &mut self.square,
        );
        if let Err(error) = self.palm.infer_all(&self.square, &mut self.palm_out) {
            tracing::warn!(error = %format!("{error:#}"), "palm detector failed");
            return Vec::new();
        }
        let (b, s) = if self.boxes_first { (0, 1) } else { (1, 0) };
        hands::decode_palms(
            &self.anchors,
            &self.palm_out[b],
            &self.palm_out[s],
            self.threshold,
            0.3,
        )
    }

    fn landmarks(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        turn: uyvy::Turn,
        crop: Crop,
    ) -> Option<Hand> {
        uyvy::crop_from_uyvy(
            data,
            width,
            height,
            turn,
            (crop.center, crop.side, crop.angle),
            LANDMARK_INPUT,
            &mut self.square,
        );
        if let Err(error) = self.marks.infer_all(&self.square, &mut self.mark_out) {
            tracing::warn!(error = %format!("{error:#}"), "hand landmarks failed");
            return None;
        }
        let presence = self.mark_out[1].first().copied().unwrap_or(0.0);
        if presence < PRESENCE {
            return None;
        }
        let handedness = self.mark_out[2].first().copied().unwrap_or(0.5);
        Hand::from_raw(&self.mark_out[0], presence, handedness, crop)
    }
}

fn inside([x, y]: [f32; 2], [x0, y0, x1, y1]: [f32; 4]) -> bool {
    (x0..=x1).contains(&x) && (y0..=y1).contains(&y)
}

/// Add a hand unless it is one already found — two crops that converged on the same hand.
fn push_unless_same(found: &mut Vec<(f32, Hand)>, score: f32, hand: Hand) {
    let wrist = hand.points[hands::WRIST];
    let same = found.iter().any(|(_, h)| {
        let w = h.points[hands::WRIST];
        ((w[0] - wrist[0]).powi(2) + (w[1] - wrist[1]).powi(2)).sqrt()
            < SAME_HAND_PALMS * h.palm_px().max(hand.palm_px())
    });
    if !same {
        found.push((score, hand));
    }
}

/// A hand as `media.detect` says it: a box round the landmarks, the ray at the palm's middle, the
/// wrist as the foot, and every landmark as a ray.
pub fn seen(
    score: f32,
    hand: &Hand,
    geometry: &crate::laser::Geometry,
    width: usize,
    height: usize,
) -> proto::SeenObject {
    let ray = |p: [f32; 3]| geometry.ray_upright(p[0] as f64, p[1] as f64, width, height);
    let (wrist, middle) = (hand.points[hands::WRIST], hand.points[hands::MIDDLE_MCP]);
    let palm = [
        (wrist[0] + middle[0]) / 2.0,
        (wrist[1] + middle[1]) / 2.0,
        0.0,
    ];
    proto::SeenObject {
        label: "hand".to_owned(),
        score,
        box_px: hand.bounds().map(f64::from),
        ray: ray(palm),
        foot_ray: ray(wrist),
        hand: Some(proto::SeenHand {
            pose: hand.pose().name().to_owned(),
            presence: hand.presence,
            rays: hand.points.iter().map(|p| ray(*p)).collect(),
            palm_px: hand.palm_px() as f64,
            points_px: hand
                .points
                .iter()
                .map(|p| [p[0] as f64, p[1] as f64])
                .collect(),
        }),
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hand_at(x: f32, palm: f32) -> Hand {
        let mut points = [[0.0f32; 3]; 21];
        for (i, p) in points.iter_mut().enumerate() {
            *p = [x, 100.0 - i as f32, 0.0];
        }
        points[hands::WRIST] = [x, 100.0, 0.0];
        points[hands::MIDDLE_MCP] = [x, 100.0 - palm, 0.0];
        Hand {
            presence: 0.9,
            handedness: 0.5,
            points,
            crop: Crop::whole(1, 1),
        }
    }

    /// Two crops that found the same hand make one hand; two hands apart stay two.
    #[test]
    fn a_hand_found_twice_is_one_hand() {
        let mut found = Vec::new();
        push_unless_same(&mut found, 0.9, hand_at(100.0, 50.0));
        push_unless_same(&mut found, 0.8, hand_at(110.0, 50.0));
        assert_eq!(found.len(), 1);
        push_unless_same(&mut found, 0.8, hand_at(300.0, 50.0));
        assert_eq!(found.len(), 2);
    }
}
