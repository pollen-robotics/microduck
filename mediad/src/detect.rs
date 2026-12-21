//! Running the neural detectors — ducks, people — on the frames already on the tee.
//!
//! Two ways in, one model runtime:
//!
//! - **The overlay** ([`spawn_first`]): a detector whose `[<name>_detector] enabled` is on runs for
//!   the life of the daemon at its own `hz`, and its boxes go to every console as
//!   `media.detections`. Nothing on the robot acts on it.
//! - **A subscription** ([`serve_objects`], `media.detect`): `robotd`'s follower asks for the
//!   detectors it needs and gets one [`proto::ObjectsSeen`] per look, each box turned into the
//!   camera rays of its centre and its foot — the laser's subscription, for boxes. They run only
//!   while it is subscribed, whatever the overlay switches say.
//!
//! `architecture.md` §2 wants perception next to the sensor — deriving features rather than shipping
//! pixels to `robotd` — and §5.3 wants a frame on demand. The raw branch of the tee has existed for
//! both since the pipeline was written; this is the first thing to read it.
//!
//! **A thread, not a task.** Inference is 60 ms of blocking work per frame and the tokio runtime
//! here serves WebRTC signalling; a detector that occupied one of its workers for a tenth of every
//! second would make session setup stutter for no reason anybody could find.
//!
//! **Paced, and the pace is a thermal number.** Flat out on a Radxa Zero 3 the detector reaches
//! 95 °C and the CPU throttles to 408 MHz — a robot that walks badly to see well. Two looks a
//! second is plenty for "is there a duck over there" and costs about a tenth of one core.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use duck_detect::{Detection, decode};
use duck_ipc_proto as proto;
use tokio::sync::broadcast;
use uyvy::{Turn, letterbox_from_uyvy};

use crate::pipeline::Frames;

/// What one look found, and what it cost.
#[derive(Debug, Clone, PartialEq)]
pub struct Sighting {
    /// Which detector looked: `duck`, `person`.
    pub label: &'static str,
    /// The frame the boxes are in, so a consumer can scale them to whatever it is drawing on.
    pub width: u32,
    pub height: u32,
    pub found: Vec<Detection>,
    /// Inference plus decode, in milliseconds — on the frame, not averaged.
    pub took_ms: f64,
}

/// The published stream of sightings, and the counters `robot.health` style reporting wants.
#[derive(Clone)]
pub struct Detector {
    pub sightings: broadcast::Sender<Arc<Sighting>>,
    looks: Arc<AtomicU64>,
    seen: Arc<AtomicU64>,
}

impl Detector {
    /// How many times it has looked, and how many of those found something.
    pub fn counters(&self) -> (u64, u64) {
        (
            self.looks.load(Ordering::Relaxed),
            self.seen.load(Ordering::Relaxed),
        )
    }
}

/// How often to say out loud what the detector is seeing. 20 looks is ten seconds at 2 Hz.
///
/// **At info, and for [`crate::exposure`]'s `REPORT_TICKS` reason: the question "is the detector
/// alive?" should not need a browser.** A detector that finds nothing writes nothing, and from
/// outside the process that is indistinguishable from three different states — a thread that died,
/// a tee that went quiet, and a detector working perfectly in a room with no ducks in it. Only this
/// line separates them, and `starved` is what separates the middle one: looks that had no frame to
/// look at, which is otherwise a bare `continue`.
const REPORT_LOOKS: u64 = 20;

/// Which runtime is doing the work.
///
/// Chosen by the model's own extension rather than by a config switch: a `.rknn` only runs on the
/// NPU and an `.onnx` only runs on the CPU, so asking somebody to say both is asking them to
/// contradict themselves.
enum Backend {
    Npu(duck_detect::rknn::Model),
    Cpu(duck_detect::onnx::Model),
}

impl Backend {
    fn open(path: &Path) -> Result<Self> {
        let rknn = path.extension().is_some_and(|ext| ext == "rknn");
        if rknn {
            let model = duck_detect::rknn::Model::open(path)?;
            tracing::info!(
                model = %path.display(),
                api = %model.api_version,
                driver = %model.driver_version,
                "detector on the npu"
            );
            Ok(Self::Npu(model))
        } else {
            let model = duck_detect::onnx::Model::open(path)?;
            tracing::info!(
                model = %path.display(),
                "detector on the cpu — an .onnx model, or an .rknn the npu would not take"
            );
            Ok(Self::Cpu(model))
        }
    }

    fn input(&self) -> (usize, usize, usize) {
        match self {
            Self::Npu(model) => model.input,
            Self::Cpu(model) => model.input,
        }
    }

    fn infer(&mut self, frame: &[u8], out: &mut Vec<f32>) -> Result<()> {
        match self {
            Self::Npu(model) => model.infer(frame, out),
            Self::Cpu(model) => model.infer(frame, out),
        }
    }
}

/// Start looking, on its own thread. The handle is dropped by the caller to stop it.
///
/// Errors from *loading* are returned, because a detector that was asked for and cannot start is
/// worth refusing loudly. Errors from *inference* are logged and the loop carries on: a bad frame is
/// no reason for a robot to stop being able to see the next one.
pub fn spawn_first(
    label: &'static str,
    models: &[std::path::PathBuf],
    frames: Frames,
    hz: f64,
    threshold: f32,
    turn: Turn,
) -> Result<Detector> {
    let mut refused = Vec::new();
    for model in models {
        match spawn(label, model, frames.clone(), hz, threshold, turn) {
            Ok(detector) => return Ok(detector),
            Err(error) => {
                // Said at `warn` rather than swallowed: falling back to the CPU is a decision worth
                // seeing in a journal, because it is the difference between 60 ms and 60 ms of
                // *somebody else's* CPU.
                tracing::warn!(
                    model = %model.display(),
                    error = %format!("{error:#}"),
                    "that model will not load; trying the next"
                );
                refused.push(format!("{}: {error:#}", model.display()));
            }
        }
    }
    anyhow::bail!(
        "no {label} model would load ({}). A missing file means the set was never installed — \
         `sudo robotctl detector update {label}` fetches it from the Hub; for the NPU: \
         sudo /usr/local/sbin/robot-setup-npu",
        refused.join("; ")
    )
}

/// Start looking with one specific model.
pub fn spawn(
    label: &'static str,
    model: &Path,
    frames: Frames,
    hz: f64,
    threshold: f32,
    turn: Turn,
) -> Result<Detector> {
    let mut backend = Backend::open(model)?;
    let (height, width, channels) = backend.input();
    anyhow::ensure!(
        channels == 3 && width == height,
        "this detector wants a square RGB model, got {width}×{height}×{channels}"
    );

    let (sightings, _) = broadcast::channel(8);
    let detector = Detector {
        sightings: sightings.clone(),
        looks: Arc::new(AtomicU64::new(0)),
        seen: Arc::new(AtomicU64::new(0)),
    };
    let looks = Arc::clone(&detector.looks);
    let seen = Arc::clone(&detector.seen);
    let period = Duration::from_secs_f64(1.0 / hz.max(0.1));

    std::thread::Builder::new()
        .name(format!("detect-{label}"))
        .spawn(move || {
            let mut square = Vec::new();
            let mut raw = Vec::new();
            let mut next = Instant::now();
            let mut last_error: Option<String> = None;
            // Since the last report, not for ever: what matters is whether the tee is quiet *now*.
            let mut ticks = 0u64;
            let mut starved = 0u64;
            let mut took_ms = 0.0f64;
            let (mut reported_looks, mut reported_seen) = (0u64, 0u64);

            loop {
                // Paced from the deadline rather than by sleeping a period after the work, so a
                // slow inference eats its own slot instead of drifting the whole loop later.
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                }
                next += period;

                // The sender is the only thing keeping this thread alive: when the pipeline goes
                // away, so does the receiver count — but a broadcast with no receivers is not an
                // error, so the loop ends when the *sender* is dropped, which happens when the
                // `Detector` does.
                if sightings.receiver_count() == 0 && Arc::strong_count(&looks) == 1 {
                    tracing::debug!("nothing holds the detector; stopping");
                    return;
                }

                ticks += 1;
                if ticks >= REPORT_LOOKS {
                    // **Every count on this line is since the last one.** A heartbeat answers "is
                    // it seeing a duck *now*", and a cumulative `seen` cannot: one found twenty
                    // minutes ago and one found this second both read `seen=1`, for ever. The
                    // totals are on the end, named as totals, for the different question of how
                    // long this detector has been up.
                    let (looked, found) =
                        (looks.load(Ordering::Relaxed), seen.load(Ordering::Relaxed));
                    tracing::info!(
                        detector = label,
                        looks = looked - reported_looks,
                        seen = found - reported_seen,
                        starved,
                        took_ms = format!("{took_ms:.1}"),
                        total_looks = looked,
                        total_seen = found,
                        "detector"
                    );
                    (reported_looks, reported_seen) = (looked, found);
                    ticks = 0;
                    starved = 0;
                }

                // Asked for rather than taken: the tee only copies a frame somebody wants, and this
                // is the want — see [`crate::pipeline::Frames`]. `starved` now counts a tee that
                // did not answer within the timeout, which is the same fault it always meant and a
                // narrower one than "there was nothing there when I looked".
                let Some(frame) = frames.next_frame() else {
                    starved += 1;
                    continue;
                };
                if frame.format != crate::pipeline::CAPTURE_FORMAT {
                    tracing::warn!(
                        format = frame.format,
                        "the tee is not carrying {} any more; the detector only knows that one",
                        crate::pipeline::CAPTURE_FORMAT
                    );
                    return;
                }

                let started = Instant::now();
                // One pass from the tee's 4:2:2 straight into the model's square. Converting the
                // whole 720×1280 frame and shrinking it afterwards cost 345 ms of a 407 ms look.
                let fit = letterbox_from_uyvy(
                    &frame.data,
                    frame.width as usize,
                    frame.height as usize,
                    width,
                    turn,
                    &mut square,
                );
                match backend.infer(&square, &mut raw) {
                    Ok(()) => {
                        let found = decode(&raw, fit, threshold, 0.5);
                        looks.fetch_add(1, Ordering::Relaxed);
                        if !found.is_empty() {
                            seen.fetch_add(1, Ordering::Relaxed);
                        }
                        last_error = None;
                        // Ignored on purpose: nobody watching is the ordinary state of a robot with
                        // no console open, and it is not a reason to stop looking.
                        // Upright, because that is the space the boxes are in — a consumer
                        // scaling them against the *camera's* dimensions would have them sideways.
                        let (upright_w, upright_h) =
                            turn.upright(frame.width as usize, frame.height as usize);
                        took_ms = started.elapsed().as_secs_f64() * 1e3;
                        let _ = sightings.send(Arc::new(Sighting {
                            label,
                            width: upright_w as u32,
                            height: upright_h as u32,
                            found,
                            took_ms,
                        }));
                    }
                    Err(error) => {
                        // Once per distinct message: a failure that repeats at 2 Hz would be 7000
                        // identical lines an hour, which is how a journal stops being read.
                        let text = format!("{error:#}");
                        if last_error.as_deref() != Some(text.as_str()) {
                            tracing::error!(error = %text, "inference failed");
                            last_error = Some(text);
                        }
                    }
                }
            }
        })
        .context("cannot start the detector thread")?;

    Ok(detector)
}

/// What the video is, told to a peer once when its channel opens.
///
/// **The rotation is the point of this.** Nothing rotates pixels any more, so the stream a browser
/// receives is the picture the camera took — sideways on the Zero 3W, whose camera is mounted a
/// quarter turn off, and upright on the beta boards. The page has to be told by how much, because it cannot infer it: a 180° mount looks
/// exactly like an upright one from the aspect ratio alone.
pub fn video_notification(width: u32, height: u32, rotate_degrees: u32) -> String {
    format!(
        r#"{{"jsonrpc":"2.0","method":"media.video","params":{{"width":{width},"height":{height},"rotate":{rotate_degrees}}}}}"#
    )
}

/// One sighting as a JSON-RPC notification, for the console's control channel.
///
/// A notification, with no id: the page already treats an id-less line as something that streams —
/// `robot.state` is the other one — so this needs no new mechanism at either end. Boxes are in the
/// frame's own pixels and the frame's size comes with them, because the page is drawing on a video
/// element whose size is the browser's business, not ours.
pub fn notification(sighting: &Sighting) -> String {
    let boxes: Vec<String> = sighting
        .found
        .iter()
        .map(|detection| {
            format!(
                r#"{{"x0":{:.1},"y0":{:.1},"x1":{:.1},"y1":{:.1},"score":{:.3},"label":"{}"}}"#,
                detection.box_[0],
                detection.box_[1],
                detection.box_[2],
                detection.box_[3],
                detection.score,
                sighting.label
            )
        })
        .collect();
    // Hand-built rather than through serde: it is five numbers per box at 2 Hz, and the shape is
    // fixed. `source` is which stream this is — each detector sends its own, and the console keeps
    // one set of boxes per source so two detectors do not erase each other's.
    format!(
        r#"{{"jsonrpc":"2.0","method":"media.detections","params":{{"source":"{}","width":{},"height":{},"took_ms":{:.1},"boxes":[{}]}}}}"#,
        sighting.label,
        sighting.width,
        sighting.height,
        sighting.took_ms,
        boxes.join(",")
    )
}

/// A subscription's look as the console's overlay reads it: `media.detections`, under the source
/// `follow`, so what the follower is acting on is drawn beside — not over — the overlay's own.
/// One look of one `media.detect` subscription, as the console's overlay gets it: the look, and
/// which subscription it came from.
///
/// **The source is the subscription's detectors.** Two subscriptions run at once often enough —
/// `autod` looks for people, ducks and hands at 4 Hz while its held-object feed or `robotd`'s
/// object tracker looks for objects at up to 8 — and the console keeps one set of boxes per
/// source. Under one `follow` for all of them, each object look erased the people and hands drawn
/// a moment before, and the overlay blinked.
#[derive(Debug, Clone)]
pub struct Look {
    /// `follow:` and the detectors asked for, in the subscriber's order: `follow:person,duck,hand`.
    pub source: String,
    pub seen: proto::ObjectsSeen,
}

impl Look {
    pub fn source_of(detectors: &[String]) -> String {
        format!("follow:{}", detectors.join(","))
    }
}

pub fn objects_notification(look: &Look) -> String {
    let seen = &look.seen;
    let boxes: Vec<serde_json::Value> = seen
        .objects
        .iter()
        .map(|o| {
            let mut b = serde_json::json!({
                "x0": o.box_px[0], "y0": o.box_px[1], "x1": o.box_px[2], "y1": o.box_px[3],
                "score": o.score, "label": o.label,
            });
            // A hand's landmarks and pose, for the console to draw the skeleton (v93).
            if let Some(hand) = &o.hand {
                b["pose"] = hand.pose.clone().into();
                b["points"] = serde_json::json!(
                    hand.points_px
                        .iter()
                        // Whole pixels: a skeleton drawn over the video needs no better, and
                        // it is two hands' worth of numbers on every look.
                        .map(|p| [p[0].round() as i32, p[1].round() as i32])
                        .collect::<Vec<_>>()
                );
            }
            b
        })
        .collect();
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": "media.detections",
        "params": {
            "source": look.source,
            "width": seen.frame[0],
            "height": seen.frame[1],
            "took_ms": seen.took_ms,
            "boxes": boxes,
        },
    })
    .to_string()
}

/// What `media.detect` can run: every detector this build knows, where its models are and how
/// sure a box must be — from the config, read once at startup like the rest of `mediad`'s.
#[derive(Debug, Clone)]
pub struct Catalog {
    pub entries: Vec<CatalogEntry>,
    /// The sampler's turn: none when the pipeline already flipped the frames.
    pub turn: Turn,
}

#[derive(Debug, Clone)]
pub struct CatalogEntry {
    pub label: &'static str,
    /// Best first, as [`robotd_params::DetectorParams::models_for`] has them.
    pub models: Vec<PathBuf>,
    pub threshold: f32,
}

impl Catalog {
    pub fn from_params(params: &robotd_params::Params, turn: Turn) -> Self {
        let entries = robotd_params::DETECTORS
            .iter()
            .filter_map(|kind| {
                let section = params.detector(kind.name)?;
                Some(CatalogEntry {
                    label: kind.name,
                    models: section.models_for(kind),
                    threshold: section.threshold(kind),
                })
            })
            .collect();
        Self { entries, turn }
    }
}

/// One loaded model of a subscription.
struct Loaded {
    label: &'static str,
    backend: Backend,
    size: usize,
    threshold: f32,
}

/// Load what a subscription asked for: the first model of each that will load, and for each that
/// will not, why — which goes out with every look, so "nothing is ever seen" says its reason.
/// `hand` is not a box detector: its two models load as a [`crate::hands::HandStage`].
fn load(
    catalog: &Catalog,
    names: &[String],
) -> (Vec<Loaded>, Option<crate::hands::HandStage>, Vec<String>) {
    let mut loaded = Vec::new();
    let mut hands = None;
    let mut missing = Vec::new();
    for name in names {
        let Some(entry) = catalog.entries.iter().find(|e| e.label == name) else {
            missing.push(format!("{name}: no such detector in this mediad"));
            continue;
        };
        if entry.label == HANDS {
            match crate::hands::HandStage::open(&entry.models, entry.threshold) {
                Ok(stage) => hands = Some(stage),
                Err(error) => missing.push(format!(
                    "{name}: the hand models will not load ({error:#}) — \
                     `sudo robotctl detector update {name}`"
                )),
            }
            continue;
        }
        let mut why = Vec::new();
        let opened = entry
            .models
            .iter()
            .find_map(|path| match Backend::open(path) {
                Ok(backend) => Some(backend),
                Err(error) => {
                    why.push(format!("{}: {error:#}", path.display()));
                    None
                }
            });
        let Some(backend) = opened else {
            missing.push(format!(
                "{name}: no model would load ({}) — `sudo robotctl detector update {name}`",
                why.join("; ")
            ));
            continue;
        };
        let (height, width, channels) = backend.input();
        if channels != 3 || width != height {
            missing.push(format!(
                "{name}: wants a square RGB model, got {width}×{height}×{channels}"
            ));
            continue;
        }
        loaded.push(Loaded {
            label: entry.label,
            backend,
            size: width,
            threshold: entry.threshold,
        });
    }
    (loaded, hands, missing)
}

/// The detector that is two models and no boxes of its own: [`crate::hands`].
const HANDS: &str = "hand";

/// Whether a box reaches the bottom of the picture: its foot is below the frame.
const CLIPPED_PX: f64 = 2.0;

/// A subscription's models and what its looks reuse between frames.
struct Looker {
    models: Vec<Loaded>,
    /// Said with every look — see [`load`].
    missing: Vec<String>,
    geometry: crate::laser::Geometry,
    square: Vec<u8>,
    raw: Vec<f32>,
    /// The shape finder's working memory, kept between looks.
    shapes: uyvy::shape::ShapeFinder,
    /// Hands, when asked for: run beside a person ([`crate::hands`]).
    hands: Option<crate::hands::HandStage>,
}

impl Looker {
    /// One look: every loaded model on the same frame, the letterbox made once per input size,
    /// and every box turned into rays.
    fn look(&mut self, data: &[u8], width: usize, height: usize, hz: f64) -> proto::ObjectsSeen {
        let started = Instant::now();
        let turn = self.geometry.turn;
        let (upright_w, upright_h) = turn.upright(width, height);
        let mut objects = Vec::new();
        let mut letterboxed: Option<(usize, uyvy::Letterbox)> = None;
        for model in &mut self.models {
            let fit = match letterboxed {
                Some((size, fit)) if size == model.size => fit,
                _ => {
                    let fit = letterbox_from_uyvy(
                        data,
                        width,
                        height,
                        model.size,
                        turn,
                        &mut self.square,
                    );
                    letterboxed = Some((model.size, fit));
                    fit
                }
            };
            if let Err(error) = model.backend.infer(&self.square, &mut self.raw) {
                tracing::warn!(
                    detector = model.label,
                    error = %format!("{error:#}"),
                    "inference failed"
                );
                continue;
            }
            for found in decode(&self.raw, fit, model.threshold, 0.5) {
                let [x0, y0, x1, y1] = found.box_.map(f64::from);
                let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
                objects.push(proto::SeenObject {
                    label: model.label.to_owned(),
                    score: found.score,
                    box_px: [x0, y0, x1, y1],
                    ray: self.geometry.ray_upright(cx, cy, width, height),
                    foot_ray: self.geometry.ray_upright(cx, y1, width, height),
                    edge_rays: Some(
                        [[x0, cy], [cx, y0], [x1, cy], [cx, y1]]
                            .map(|[x, y]| self.geometry.ray_upright(x, y, width, height)),
                    ),
                    // Filled below, for one box of the look.
                    axis_rays: None,
                    colour: None,
                    clipped: y1 >= upright_h as f64 - CLIPPED_PX,
                    hand: None,
                });
            }
        }
        // The shape of one box a look, the surest `object`: it is what the fetch is after, and
        // the cost stays one call a look (a fraction of a millisecond on the board) however
        // many things are on the floor.
        if let Some(best) = objects
            .iter()
            .enumerate()
            .filter(|(_, o)| o.label == SHAPED)
            .max_by(|a, b| a.1.score.total_cmp(&b.1.score))
            .map(|(i, _)| i)
        {
            let box_px = objects[best].box_px;
            if let Some((rays, colour)) = self.axes(data, width, height, box_px) {
                objects[best].axis_rays = Some(rays);
                objects[best].colour = Some(colour.to_owned());
            }
        }
        // Hands last, from this look's people: a subscriber that did not ask for people gets
        // them every look.
        if let Some(stage) = self.hands.as_mut() {
            let looks_for_people = self.models.iter().any(|m| m.label == "person");
            let person = objects.iter().any(|o| o.label == "person");
            if stage.wanted(person || !looks_for_people) {
                for (score, hand) in stage.look(data, width, height, turn) {
                    objects.push(crate::hands::seen(
                        score,
                        &hand,
                        &self.geometry,
                        width,
                        height,
                    ));
                }
            }
        }
        proto::ObjectsSeen {
            objects,
            frame: [upright_w as u32, upright_h as u32],
            missing: self.missing.clone(),
            hz,
            took_ms: started.elapsed().as_secs_f64() * 1e3,
        }
    }

    /// The long and short axes of the thing in a box of the upright picture, as rays: the box
    /// taken back to the frame the camera delivered, where the pixels are
    /// ([`uyvy::shape::shape_in_box`]), and each end out through the lens.
    fn axes(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        [x0, y0, x1, y1]: [f64; 4],
    ) -> Option<([[f64; 2]; 4], &'static str)> {
        let a = self.geometry.source_px(x0, y0, width, height);
        let b = self.geometry.source_px(x1, y1, width, height);
        let source = [
            a[0].min(b[0]),
            a[1].min(b[1]),
            a[0].max(b[0]),
            a[1].max(b[1]),
        ];
        let shape = self.shapes.find(data, width, height, source)?;
        Some((
            [
                shape.major[0],
                shape.major[1],
                shape.minor[0],
                shape.minor[1],
            ]
            .map(|[u, v]| self.geometry.ray(u, v)),
            uyvy::shape::colour_name(shape.yuv),
        ))
    }
}

/// The detector whose boxes get their thing's axes: the small objects a beak picks up. A duck
/// or a person in a box is not lying on the floor in some direction.
const SHAPED: &str = "object";

/// The local subscription `media.detect`: answer, then one `media.detected` per look until the
/// subscriber hangs up — [`crate::laser::serve_looks`], with the models as the scan.
///
/// The models are loaded here, once, before the first look; one that will not load is named in
/// every answer's `missing` rather than refusing the subscription, so a follower of ducks and
/// people still follows ducks on a board whose person model was never installed.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub async fn serve_objects<R>(
    reader: R,
    write: tokio::net::unix::OwnedWriteHalf,
    frames: Frames,
    geometry: crate::laser::Geometry,
    params: proto::DetectParams,
    catalog: Catalog,
    watchers: broadcast::Sender<Arc<Look>>,
) -> Result<()>
where
    R: tokio::io::AsyncRead + Unpin,
{
    tracing::info!(?params, "detect: looking");
    let names = params.detectors.clone();
    let source = Look::source_of(&params.detectors);
    let (models, hands, missing) =
        tokio::task::spawn_blocking(move || load(&catalog, &names)).await?;
    for why in &missing {
        tracing::warn!(
            why,
            "detect: a detector the subscriber asked for is not running"
        );
    }
    let looks = crate::laser::Looks {
        name: "detect",
        search_hz: params.search_hz,
        track_hz: params.track_hz,
        seen: |s: &Look| !s.seen.objects.is_empty(),
        notification: |s: &Look| {
            serde_json::json!({
                "jsonrpc": "2.0",
                "method": proto::method::MEDIA_DETECTED,
                "params": &s.seen,
            })
            .to_string()
        },
    };
    let mut looker = Looker {
        models,
        missing,
        geometry,
        square: Vec::new(),
        raw: Vec::new(),
        shapes: uyvy::shape::ShapeFinder::default(),
        hands,
    };
    crate::laser::serve_looks(
        reader,
        write,
        frames,
        looks,
        watchers,
        move |data, w, h, hz| Look {
            source: source.clone(),
            seen: looker.look(data, w, h, hz),
        },
    )
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Grey stays grey, and the channels do not swap.
    ///
    /// The notification the console reads, in the shape it reads it.
    ///
    /// Hand-built JSON, so this is the only thing standing between a working overlay and a page
    /// that silently draws nothing: no id (it streams), boxes in the frame's own pixels, and the
    /// frame's size beside them so the page can scale without knowing anything about the camera.
    /// Two subscriptions at once draw side by side: each is its own source in the console, so the
    /// object feed's looks do not erase the people and hands another subscription found.
    #[test]
    fn each_subscription_is_its_own_source() {
        let seen = proto::ObjectsSeen {
            objects: Vec::new(),
            frame: [1280, 720],
            missing: Vec::new(),
            hz: 4.0,
            took_ms: 1.0,
        };
        let source = |names: &[&str]| {
            let look = Look {
                source: Look::source_of(&names.iter().map(|n| n.to_string()).collect::<Vec<_>>()),
                seen: seen.clone(),
            };
            let v: serde_json::Value =
                serde_json::from_str(&objects_notification(&look)).expect("json");
            v["params"]["source"].as_str().expect("a source").to_owned()
        };
        assert_eq!(
            source(&["person", "duck", "hand"]),
            "follow:person,duck,hand"
        );
        assert_ne!(source(&["person", "duck", "hand"]), source(&["object"]));
    }

    #[test]
    fn a_sighting_serialises_as_a_notification() {
        let sighting = Sighting {
            label: "duck",
            width: 720,
            height: 1280,
            found: vec![
                Detection {
                    score: 1.38,
                    box_: [10.0, 20.0, 110.0, 220.0],
                },
                Detection {
                    score: 0.51,
                    box_: [300.5, 400.25, 350.0, 500.0],
                },
            ],
            took_ms: 63.55,
        };
        let line = notification(&sighting);
        let parsed: serde_json::Value = serde_json::from_str(&line).expect("valid json");

        assert_eq!(parsed["jsonrpc"], "2.0");
        assert_eq!(parsed["method"], "media.detections");
        assert!(parsed.get("id").is_none(), "a notification carries no id");
        assert_eq!(parsed["params"]["width"], 720);
        assert_eq!(parsed["params"]["height"], 1280);
        let boxes = parsed["params"]["boxes"].as_array().expect("boxes");
        assert_eq!(boxes.len(), 2);
        assert_eq!(boxes[0]["x0"], 10.0);
        assert_eq!(boxes[0]["y1"], 220.0);
        assert_eq!(boxes[1]["score"], 0.51);
        assert_eq!(boxes[0]["label"], "duck");
        assert_eq!(parsed["params"]["source"], "duck");
    }

    /// Nothing found is still a message: the page has to clear its boxes.
    ///
    /// A detector that goes quiet when it sees nothing leaves the last duck drawn on screen for
    /// ever, which looks exactly like a duck that is still there.
    #[test]
    fn an_empty_sighting_is_still_sent() {
        let line = notification(&Sighting {
            label: "duck",
            width: 720,
            height: 1280,
            found: Vec::new(),
            took_ms: 60.0,
        });
        let parsed: serde_json::Value = serde_json::from_str(&line).expect("valid json");
        assert_eq!(parsed["params"]["boxes"].as_array().map(Vec::len), Some(0));
    }
}
