//! Finding AprilTags in the frames already on the tee — the ball detector's sibling, for the tag
//! stuck on the charging dock (`docs/robot/dock.md`).
//!
//! Everything about *how* it looks is [`crate::laser`]'s: frames read in place at the stream's own
//! exposure, directions leaving rather than pixels ([`Geometry`]), [`crate::laser::serve_looks`]
//! pacing it. What finds the tag is the reference AprilTag detector, on the frame's luma at full
//! resolution: the tags are small (56 and 20 mm) and the big one is first seen from as far as it can
//! be read, where halving the picture would halve that distance.
//!
//! **Corners, not a pose.** The answer is the four corners as camera rays. Whoever asked knows
//! which plane the tag lies on — `robotd` has the head's angles, the trunk's attitude and the
//! floor — and four rays met with a known plane are a better pose than one solved from the
//! perspective of a small square, whose tilt is mostly pixel noise.

use duck_ipc_proto::{SeenTag, TagDetectParams, TagsSeen};

use crate::laser::Geometry;

/// How many wrong cells the decoder may repair. 36h11 codes are 11 apart, and a false tag here
/// walks a robot.
const BITS_CORRECTED: usize = 1;

/// One tag, in the delivered frame's pixels: its corners in the printed tag's order — top left,
/// top right, bottom right, bottom left.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    pub id: u32,
    pub corners: [[f64; 2]; 4],
    pub margin: f32,
}

/// The detector and the grey picture it reads, kept between looks.
pub struct Finder {
    detector: apriltag::Detector,
    grey: Option<apriltag::Image>,
}

// SAFETY: the two C objects are this `Finder`'s alone, made in `new` and freed with it, and nothing
// in the library belongs to the thread that made them: no thread-locals, and its own workers (one,
// so none) are started and joined inside a `detect`. It is made on the subscriber's task and used
// on the thread that scans, never on both.
unsafe impl Send for Finder {}

impl Finder {
    pub fn new() -> anyhow::Result<Self> {
        let mut detector = apriltag::Detector::builder()
            .add_family_bits(apriltag::Family::tag_36h11(), BITS_CORRECTED)
            .build()
            .map_err(|e| anyhow::anyhow!("the AprilTag detector: {e}"))?;
        detector.set_decimation(1.0);
        detector.set_refine_edges(true);
        Ok(Self {
            detector,
            grey: None,
        })
    }

    /// Every tag in one `UYVY` frame, `width × height`, tightly packed.
    pub fn find(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        p: &TagDetectParams,
    ) -> Vec<Found> {
        if width < 2 || height < 2 || data.len() < width * height * 2 {
            return Vec::new();
        }
        if self
            .grey
            .as_ref()
            .is_none_or(|g| g.width() != width || g.height() != height)
        {
            self.grey = apriltag::Image::zeros_with_alignment(width, height, 16).ok();
        }
        let Some(grey) = self.grey.as_mut() else {
            return Vec::new();
        };
        let stride = grey.stride();
        for (out, row) in grey
            .as_slice_mut()
            .chunks_mut(stride)
            .zip(data.chunks_exact(width * 2))
        {
            // U Y0 V Y1
            for (o, px) in out.iter_mut().zip(row.as_chunks::<2>().0) {
                *o = px[1];
            }
        }
        self.detector
            .detect(grey)
            .iter()
            .filter(|d| d.decision_margin() >= p.min_margin)
            .map(|d| {
                // For a tag drawn by OpenCV the library starts at the top right and goes round by
                // the top left: it holds this family upside down to how OpenCV does. And it puts
                // a pixel's middle at a half, where the calibration has it at a whole number.
                let [tr, tl, bl, br] = d.corners().map(|[u, v]| [u - 0.5, v - 0.5]);
                Found {
                    id: d.id() as u32,
                    corners: [tl, tr, br, bl],
                    margin: d.decision_margin(),
                }
            })
            .collect()
    }
}

/// [`Finder::find`]'s answer, as the wire carries it.
pub fn seen(
    found: &[Found],
    geometry: &Geometry,
    width: usize,
    height: usize,
    hz: f64,
    took_ms: f64,
) -> TagsSeen {
    let (w, h) = geometry.turn.upright(width, height);
    TagsSeen {
        tags: found
            .iter()
            .map(|f| SeenTag {
                id: f.id,
                corners: f.corners.map(|[u, v]| geometry.ray(u, v)),
                px: f
                    .corners
                    .map(|[u, v]| geometry.upright_px(u, v, width, height)),
                margin: f.margin,
            })
            .collect(),
        frame: Some([w as u32, h as u32]),
        hz,
        took_ms,
    }
}

/// One look as the subscriber reads it.
pub fn notification(seen: &TagsSeen) -> String {
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": duck_ipc_proto::method::MEDIA_TAG_SEEN,
        "params": seen,
    })
    .to_string()
}

/// The local subscription: one [`duck_ipc_proto::method::MEDIA_TAG_SEEN`] per look until the
/// subscriber hangs up.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub async fn serve<R>(
    reader: R,
    write: tokio::net::unix::OwnedWriteHalf,
    frames: crate::pipeline::Frames,
    geometry: Geometry,
    params: TagDetectParams,
    watchers: tokio::sync::broadcast::Sender<std::sync::Arc<TagsSeen>>,
) -> anyhow::Result<()>
where
    R: tokio::io::AsyncRead + Unpin,
{
    tracing::info!(?params, "tag: looking");
    let looks = crate::laser::Looks {
        name: "tag",
        search_hz: params.search_hz,
        track_hz: params.track_hz,
        seen: |s: &TagsSeen| !s.tags.is_empty(),
        notification,
    };
    let mut finder = Finder::new()?;
    crate::laser::serve_looks(
        reader,
        write,
        frames,
        looks,
        watchers,
        move |data, w, h, hz| {
            let started = std::time::Instant::now();
            let found = finder.find(data, w, h, &params);
            let took_ms = started.elapsed().as_secs_f64() * 1e3;
            seen(&found, &geometry, w, h, hz, took_ms)
        },
    )
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    /// [`serve`] moves it to the scanning thread, and is only compiled where there is a camera.
    #[test]
    fn a_finder_can_be_moved_to_the_scanning_thread() {
        let finder = Finder::new().expect("the detector");
        std::thread::spawn(move || drop(finder))
            .join()
            .expect("the thread");
    }
    use uyvy::Turn;

    /// Tag 42 as OpenCV draws it (`generateImageMarker(DICT_APRILTAG_36h11, 42, 8)`), which is
    /// what `scripts/dock_tag_sheet.py` prints. Taken from OpenCV rather than from the library
    /// under test, so that a disagreement about which way is up fails here.
    const TAG_42: [&str; 8] = [
        "########", "#..#...#", "#.#...##", "##.#.#.#", "##.#####", "#.##.#.#", "###.#..#",
        "########",
    ];

    /// A white sheet with the tag on it: its middle at `centre`, `side` pixels wide, turned by
    /// `turn` clockwise in the picture, as UYVY.
    fn sheet(w: usize, h: usize, centre: [f64; 2], side: f64, turn: f64) -> Vec<u8> {
        let (s, c) = turn.sin_cos();
        let mut data = Vec::with_capacity(w * h * 2);
        for y in 0..h {
            for x in 0..w {
                let (dx, dy) = (x as f64 - centre[0], y as f64 - centre[1]);
                let (tx, ty) = (dx * c + dy * s, -dx * s + dy * c);
                let cell = |v: f64| (v / side + 0.5) * 8.0;
                let (i, j) = (cell(tx), cell(ty));
                let black = (0.0..8.0).contains(&i)
                    && (0.0..8.0).contains(&j)
                    && TAG_42[j as usize].as_bytes()[i as usize] == b'#';
                data.extend([128, if black { 30 } else { 200 }]);
            }
        }
        data
    }

    fn near(a: [f64; 2], b: [f64; 2], within: f64) -> bool {
        (a[0] - b[0]).hypot(a[1] - b[1]) < within
    }

    #[test]
    fn the_corners_come_in_the_printed_order_whichever_way_the_tag_lies() {
        let mut finder = Finder::new().unwrap();
        for degrees in [0.0f64, 30.0, 90.0, 180.0, 250.0] {
            let turn = degrees.to_radians();
            let frame = sheet(640, 480, [320.0, 240.0], 120.0, turn);
            let found = finder.find(&frame, 640, 480, &TagDetectParams::default());
            assert_eq!(found.len(), 1, "at {degrees}");
            assert_eq!(found[0].id, 42);
            let (s, c) = turn.sin_cos();
            let want = [[-60.0, -60.0], [60.0, -60.0], [60.0, 60.0], [-60.0, 60.0]]
                .map(|[x, y]: [f64; 2]| [320.0 + x * c - y * s, 240.0 + x * s + y * c]);
            for (got, want) in found[0].corners.iter().zip(want) {
                assert!(near(*got, want, 1.5), "at {degrees}: {got:?} for {want:?}");
            }
        }
    }

    #[test]
    fn a_sheet_with_no_tag_is_an_empty_look() {
        let mut finder = Finder::new().unwrap();
        let frame = [128, 200].repeat(640 * 480);
        assert!(
            finder
                .find(&frame, 640, 480, &TagDetectParams::default())
                .is_empty()
        );
        // And a frame shorter than it says is not read past its end.
        assert!(
            finder
                .find(&frame[..1000], 640, 480, &TagDetectParams::default())
                .is_empty()
        );
    }

    /// A camera mounted sideways: the rays are the upright camera's.
    #[test]
    fn the_rays_are_upright() {
        let mut finder = Finder::new().unwrap();
        let geometry = Geometry {
            fx: 500.0,
            fy: 500.0,
            cx: 320.0,
            cy: 240.0,
            distortion: Vec::new(),
            turn: Turn::Right,
        };
        // Delivered lying on its left side: a quarter turn clockwise stands it up.
        let frame = sheet(
            640,
            480,
            [320.0, 240.0],
            120.0,
            -std::f64::consts::FRAC_PI_2,
        );
        let found = finder.find(&frame, 640, 480, &TagDetectParams::default());
        let seen = seen(&found, &geometry, 640, 480, 4.0, 1.0);
        assert_eq!(seen.frame, Some([480, 640]));
        let [tl, tr, br, bl] = seen.tags[0].corners;
        let q = 60.0 / 500.0;
        for (got, want) in [(tl, [-q, -q]), (tr, [q, -q]), (br, [q, q]), (bl, [-q, q])] {
            assert!(near(got, want, 0.004), "{got:?} for {want:?}");
        }
    }
}
