//! Navette's floor segmentation on the camera: which pixels of the picture are floor the duck can
//! walk on.
//!
//! One model, one thread, for the life of the daemon whenever a floor model is installed. It *looks*
//! all the time while `[floor_seg] enabled` is on — the overlay detectors' rule
//! ([`crate::detect::spawn_first`]) — and otherwise only while a `media.floorSubscribe` is open, so
//! `navd` works on a robot nobody configured; it idles, model loaded, the rest of the time. A look
//! is 38 ms of NPU
//! (fp16 `.rknn`) or ~87 ms of CPU (`.onnx`), blocking work that has no business on the runtime
//! serving WebRTC, paced at `[floor_seg] hz` because a board run flat out throttles. The set is
//! fetched at install by `scripts/seed-floor.sh`. Each look
//! is published once, on [`crate::laser::Hub::floor`], and read two ways:
//!
//! - **every console** gets it as `media.floor` ([`overlay_notification`]), the mask runs-encoded
//!   — a few runs a row, ~1–3 kB at 10 Hz — for the page to draw or not;
//! - **a local subscriber** — `navd` — asks `media.floorSubscribe` on `mediad`'s socket and gets
//!   one `media.floorSeen` per look ([`serve`]) with what it needs to project the mask onto the
//!   floor: the capture's `CLOCK_MONOTONIC` time and the camera's intrinsics in mask pixels
//!   ([`mask_intrinsics`]). Each subscriber may ask for fewer looks than the model makes, never
//!   more: there is one model, and the subscriber shares it.
//!
//! The model is not loaded per subscriber, unlike `media.detect`'s: the console wants the overlay
//! whether or not `navd` runs, and a second copy of the model for a second reader would be a second
//! 38 ms of NPU for the same answer.
//!
//! What the model is, its input and its decode are `duck_detect::floor`'s;
//! `docs/project/floor-seg-npu.md` has the numbers on a DVT.

use anyhow::Result;
use duck_ipc_proto as proto;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use uyvy::Turn;

use crate::laser::{Geometry, Hub};

/// The camera's intrinsics in a floor mask's own pixels.
///
/// `geometry` is the delivered frame's (`width × height`, as the camera took it) with the turn that
/// makes it upright; the mask covers the whole *upright* picture, stretched to `mask_w × mask_h`.
/// So: turn the intrinsics upright — a quarter turn swaps the axes, and every turn but none moves
/// the principal point and changes the signs of the tangential terms — then scale each axis on its
/// own, pixel centres to pixel centres (the stretch samples symmetrically inside each mask pixel's
/// footprint, so mask pixel `m` is centred on upright `(m + ½) / s − ½`).
pub fn mask_intrinsics(
    geometry: &Geometry,
    width: usize,
    height: usize,
    mask_w: usize,
    mask_h: usize,
) -> proto::FloorIntrinsics {
    let (w, h) = (width as f64 - 1.0, height as f64 - 1.0);
    let Geometry {
        fx,
        fy,
        cx,
        cy,
        ref distortion,
        turn,
    } = *geometry;
    // Upright pixel from delivered pixel, as `Geometry::upright_px` has it, applied to the
    // principal point; the focal lengths follow their axes. The tangential terms are the only part
    // of OpenCV's model that is not symmetric under a rotation of the normalised plane: with
    // upright `(x', y')` the rotated `(x, y)`, the model keeps its form with `(p1, p2)` rotated
    // the opposite way. Radial terms depend on `r` alone and are unchanged.
    let mut distortion = distortion.clone();
    let (p1, p2) = match distortion.as_slice() {
        [_, _, p1, p2, ..] => (*p1, *p2),
        _ => (0.0, 0.0),
    };
    let (ufx, ufy, ucx, ucy, (up1, up2)) = match turn {
        Turn::None => (fx, fy, cx, cy, (p1, p2)),
        Turn::Right => (fy, fx, h - cy, cx, (p2, -p1)),
        Turn::Half => (fx, fy, w - cx, h - cy, (-p1, -p2)),
        Turn::Left => (fy, fx, cy, w - cx, (-p2, p1)),
    };
    if distortion.len() >= 4 {
        distortion[2] = up1;
        distortion[3] = up2;
    }
    let (upright_w, upright_h) = turn.upright(width, height);
    let sx = mask_w as f64 / upright_w.max(1) as f64;
    let sy = mask_h as f64 / upright_h.max(1) as f64;
    proto::FloorIntrinsics {
        fx: ufx * sx,
        fy: ufy * sy,
        cx: (ucx + 0.5) * sx - 0.5,
        cy: (ucy + 0.5) * sy - 0.5,
        distortion,
    }
}

/// One look as the console reads it: `media.floor`, [`proto::FloorOverlay`].
pub fn overlay_notification(seen: &proto::FloorSeen) -> String {
    // Serialised from a borrowed copy of the overlay's fields, so the runs are not cloned once per
    // console.
    #[derive(serde::Serialize)]
    struct Overlay<'a> {
        width: u32,
        height: u32,
        runs: &'a [u32],
        walkable: f32,
        took_ms: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        rtp_ts: Option<u32>,
    }
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": proto::method::MEDIA_FLOOR,
        "params": Overlay {
            width: seen.width,
            height: seen.height,
            runs: &seen.runs,
            walkable: seen.walkable,
            took_ms: seen.took_ms,
            rtp_ts: seen.rtp_ts,
        },
    })
    .to_string()
}

/// One look as a subscriber reads it: `media.floorSeen`, [`proto::FloorSeen`] — its grey picture
/// only for a subscriber that asked for one (`gray`).
pub fn seen_notification(seen: &proto::FloorSeen, gray: bool) -> String {
    if gray || seen.gray.is_none() {
        return serde_json::json!({
            "jsonrpc": "2.0",
            "method": proto::method::MEDIA_FLOOR_SEEN,
            "params": seen,
        })
        .to_string();
    }
    // Without the picture, from a borrowed copy: the runs are not cloned per subscriber.
    #[derive(serde::Serialize)]
    struct Seen<'a> {
        t_ns: u64,
        width: u32,
        height: u32,
        runs: &'a [u32],
        walkable: f32,
        took_ms: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        intrinsics: Option<&'a proto::FloorIntrinsics>,
        #[serde(skip_serializing_if = "Option::is_none")]
        rtp_ts: Option<u32>,
    }
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": proto::method::MEDIA_FLOOR_SEEN,
        "params": Seen {
            t_ns: seen.t_ns,
            width: seen.width,
            height: seen.height,
            runs: &seen.runs,
            walkable: seen.walkable,
            took_ms: seen.took_ms,
            intrinsics: seen.intrinsics.as_ref(),
            rtp_ts: seen.rtp_ts,
        },
    })
    .to_string()
}

/// The grey picture's height for a width: the upright frame's aspect, rounded, at least 1.
pub fn gray_height(width: u32, upright_w: usize, upright_h: usize) -> u32 {
    ((width as f64 * upright_h as f64 / upright_w.max(1) as f64).round() as u32).max(1)
}

/// A subscription's claim on the grey picture ([`Hub::floor_gray`]): the width made while any is
/// held, nothing once the last is dropped.
struct GrayClaim<'a>(&'a Hub);

impl<'a> GrayClaim<'a> {
    /// Claim `width`, or say which width is already made for another subscriber.
    fn new(hub: &'a Hub, width: u32) -> std::result::Result<Self, u32> {
        let mut gray = hub.floor_gray.lock().unwrap_or_else(|e| e.into_inner());
        if gray.1 > 0 && gray.0 != width {
            return Err(gray.0);
        }
        *gray = (width, gray.1 + 1);
        Ok(Self(hub))
    }
}

impl Drop for GrayClaim<'_> {
    fn drop(&mut self) {
        let mut gray = self.0.floor_gray.lock().unwrap_or_else(|e| e.into_inner());
        gray.1 = gray.1.saturating_sub(1);
        if gray.1 == 0 {
            gray.0 = 0;
        }
    }
}

/// The largest grey picture a subscriber may ask for: the camera's own width.
pub const GRAY_WIDTH_MAX: u32 = 1280;

/// Which looks a subscriber gets: every one at the model's rate, or one every `1 / hz` for a
/// subscriber that asked for fewer.
///
/// Paced on the looks' own capture times rather than on when they arrive, and with half a model
/// period of slack: looks at 5 Hz are 200 ms apart give or take the capture's jitter, and a
/// subscriber asking for 5 Hz who got 2.5 because one gap came out at 199 ms would be a bug.
#[derive(Debug, Clone, Copy)]
struct Pace {
    min_gap_ns: u64,
    last: Option<u64>,
}

impl Pace {
    /// The pace for a subscriber asking `asked` of a model running at `rate`, and the rate it will
    /// actually get.
    fn new(asked: Option<f64>, rate: f64) -> (Self, f64) {
        let rate = rate.max(0.1);
        let hz = asked.map_or(rate, |asked| asked.min(rate));
        let gap = (1.0 / hz - 0.5 / rate).max(0.0);
        (
            Self {
                min_gap_ns: (gap * 1e9) as u64,
                last: None,
            },
            hz,
        )
    }

    fn admit(&mut self, t_ns: u64) -> bool {
        let due = self
            .last
            .is_none_or(|last| t_ns.saturating_sub(last) >= self.min_gap_ns);
        if due {
            self.last = Some(t_ns);
        }
        due
    }
}

/// One open `media.floorSubscribe`, counted on [`Hub::floor_subscribers`] for as long as it lives —
/// however the subscription ends, an error included.
struct Subscribed<'a>(&'a Hub);

impl<'a> Subscribed<'a> {
    fn new(hub: &'a Hub) -> Self {
        hub.floor_subscribers
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Self(hub)
    }
}

impl Drop for Subscribed<'_> {
    fn drop(&mut self) {
        self.0
            .floor_subscribers
            .fetch_sub(1, std::sync::atomic::Ordering::Relaxed);
    }
}

async fn respond<W: AsyncWrite + Unpin>(write: &mut W, response: proto::Response) -> Result<()> {
    let mut line = serde_json::to_vec(&response)?;
    line.push(b'\n');
    write.write_all(&line).await?;
    write.flush().await?;
    Ok(())
}

/// The local subscription `media.floorSubscribe`: answer `null`, then one `media.floorSeen` per
/// look — or per `1 / hz` — until the subscriber hangs up.
///
/// Refused with the reason when the model is not running (none installed, or none would load), so `navd` can say *why* it has no floor rather than waiting for looks that never come;
/// and refused for an `hz` that is not a positive number. A subscriber asking more than the model
/// makes gets the model's rate, logged.
///
/// Subscribed to the looks *before* the answer is written, so the first look after `null` is never
/// missed. A subscriber slower than the model loses the oldest looks, not the newest
/// (`broadcast`'s lag): a floor from a second ago is worth less than the current one.
pub async fn serve<R, W>(
    mut reader: R,
    mut write: W,
    id: Option<proto::Id>,
    params: proto::FloorSubscribeParams,
    hub: &Hub,
) -> Result<()>
where
    R: AsyncRead + Unpin,
    W: AsyncWrite + Unpin,
{
    let rate = match hub.floor_running.get() {
        Some(Ok(rate)) => *rate,
        Some(Err(why)) => {
            let message = format!("the floor model is not running: {why}");
            respond(
                &mut write,
                proto::Response::err(id, proto::Error::new(proto::code::INTERNAL_ERROR, message)),
            )
            .await?;
            return Ok(());
        }
        None => {
            respond(
                &mut write,
                proto::Response::err(
                    id,
                    proto::Error::new(
                        proto::code::INTERNAL_ERROR,
                        "the floor model has not started yet — mediad is still starting",
                    ),
                ),
            )
            .await?;
            return Ok(());
        }
    };
    if let Some(hz) = params.hz
        && !(hz.is_finite() && hz > 0.0)
    {
        respond(
            &mut write,
            proto::Response::err(
                id,
                proto::Error::new(
                    proto::code::INVALID_PARAMS,
                    format!("hz must be a positive number of looks per second, got {hz}"),
                ),
            ),
        )
        .await?;
        return Ok(());
    }
    let gray_width = params.gray_width.filter(|w| *w > 0);
    if let Some(width) = gray_width
        && width > GRAY_WIDTH_MAX
    {
        respond(
            &mut write,
            proto::Response::err(
                id,
                proto::Error::new(
                    proto::code::INVALID_PARAMS,
                    format!("gray_width must be at most {GRAY_WIDTH_MAX}, got {width}"),
                ),
            ),
        )
        .await?;
        return Ok(());
    }
    // Claimed before the answer, as the looks are subscribed: the first look after `null` has it.
    let _gray = match gray_width.map(|width| GrayClaim::new(hub, width)) {
        Some(Err(made)) => {
            respond(
                &mut write,
                proto::Response::err(
                    id,
                    proto::Error::new(
                        proto::code::INVALID_PARAMS,
                        format!(
                            "mediad makes one grey width at a time, and {made} is in use by \
                             another subscriber"
                        ),
                    ),
                ),
            )
            .await?;
            return Ok(());
        }
        Some(Ok(claim)) => Some(claim),
        None => None,
    };
    let (mut pace, hz) = Pace::new(params.hz, rate);
    if params.hz.is_some_and(|asked| asked > rate) {
        tracing::info!(
            asked = params.hz,
            rate,
            "floor: a subscriber asked for more looks than the model makes; it gets the model's"
        );
    }
    let mut looks = hub.floor.subscribe();
    let _counted = Subscribed::new(hub);
    respond(&mut write, proto::Response::ok(id, &())).await?;
    tracing::info!(hz, gray_width, "floor: subscribed");

    let mut scratch = [0u8; 256];
    loop {
        tokio::select! {
            look = looks.recv() => match look {
                Ok(seen) => {
                    if !pace.admit(seen.t_ns) {
                        continue;
                    }
                    let mut line = seen_notification(&seen, gray_width.is_some());
                    line.push('\n');
                    write.write_all(line.as_bytes()).await?;
                }
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => continue,
                Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
            },
            // Anything the subscriber sends is ignored; end of stream is it hanging up.
            read = reader.read(&mut scratch) => {
                if read? == 0 {
                    tracing::info!("floor: subscriber gone");
                    return Ok(());
                }
            }
        }
    }
}

/// Start the floor model whenever one is installed, and say on the hub whether it runs. It looks
/// continuously while `[floor_seg] enabled` is on, and otherwise only for a subscriber.
///
/// Never fails: a model that was asked for and will not load is a warning, and the rest of
/// `mediad` carries on without it — the detectors' rule. `turn` is the sampler's: none when the
/// pipeline already flipped the frames. `device` is the camera's capture node, where the shutter of
/// each look is read to date it; `None` for a source with no sensor.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub fn start(
    params: &robotd_params::FloorSegParams,
    frames: crate::pipeline::Frames,
    hub: std::sync::Arc<Hub>,
    turn: Turn,
    device: Option<String>,
) {
    // Every candidate that is there: an absent file is not a model that refused to load, and a
    // robot without the set says so once, at info, rather than warning on every start.
    let models: Vec<_> = params
        .models_for()
        .into_iter()
        .filter(|path| path.exists())
        .collect();
    if models.is_empty() {
        let why = if params.model.is_some() {
            "[floor_seg] model names no model that is there".to_owned()
        } else {
            format!(
                "no floor model is installed in {} (the next daemon update fetches it, \
                 scripts/seed-floor.sh)",
                robotd_params::FloorSegParams::dir().display()
            )
        };
        tracing::info!(why = %why, "floor segmentation off");
        let _ = hub.floor_running.set(Err(why));
        return;
    }
    let hz = params.hz().max(0.1);
    let mut refused = Vec::new();
    for path in &models {
        match runtime::Backend::open(path) {
            Ok(backend) => {
                let looker = runtime::Looker {
                    backend,
                    frames,
                    hub: std::sync::Arc::clone(&hub),
                    turn,
                    shutter: runtime::Shutter::new(device.clone()),
                    hz,
                    always: params.enabled,
                    floor_threshold: params.floor_threshold(),
                    under_threshold: params.under_threshold(),
                };
                match looker.spawn() {
                    Ok(()) => {
                        let _ = hub.floor_running.set(Ok(hz));
                    }
                    Err(error) => {
                        let why = format!("{error:#}");
                        tracing::warn!(error = %why, "the floor model will not start");
                        let _ = hub.floor_running.set(Err(why));
                    }
                }
                return;
            }
            Err(error) => {
                tracing::warn!(
                    model = %path.display(),
                    error = %format!("{error:#}"),
                    "that floor model will not load; trying the next"
                );
                refused.push(format!("{}: {error:#}", path.display()));
            }
        }
    }
    let why = format!(
        "no floor model would load ({}). The set lives in {}; for the NPU: sudo \
         /usr/local/sbin/robot-setup-npu",
        refused.join("; "),
        robotd_params::FloorSegParams::dir().display()
    );
    tracing::warn!(error = %why, "floor segmentation will not start; carrying on without it");
    let _ = hub.floor_running.set(Err(why));
}

#[cfg(any(target_os = "linux", feature = "gstreamer"))]
mod runtime {
    use std::fs::File;
    use std::path::Path;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use anyhow::{Context, Result, bail};
    use base64::Engine as _;
    use duck_detect::floor::{INPUT, MEAN, STD, decode, runs};
    use duck_ipc_proto as proto;
    use uyvy::{Turn, gray_from_uyvy, stretch_from_uyvy};

    use crate::laser::Hub;
    use crate::sensor::ImageTiming;

    /// How often to say what the floor model is doing, in looks: ten seconds at 10 Hz. At info, for
    /// the detectors' reason ([`crate::detect`]'s `REPORT_LOOKS`): "is it alive?" should not need a
    /// browser.
    const REPORT_LOOKS: u64 = 100;

    /// ONNX Runtime's threads for the CPU fallback: two, as the detectors' and as Navette on the
    /// CM4 — the other cores are `robotd`'s and GStreamer's.
    const CPU_THREADS: usize = 2;

    /// Which runtime is doing the work, by the model's extension, as `floor-bench` opens it.
    pub(super) enum Backend {
        Npu(duck_detect::rknn::Model),
        Cpu(duck_detect::onnx::Model),
    }

    impl Backend {
        pub(super) fn open(path: &Path) -> Result<Self> {
            let backend = match path.extension().and_then(|e| e.to_str()) {
                // The `.rknn` carries its normalisation (`scripts/floor_seg_to_rknn.py`).
                Some("rknn") => {
                    let model = duck_detect::rknn::Model::open(path)?;
                    tracing::info!(
                        model = %path.display(),
                        api = %model.api_version,
                        driver = %model.driver_version,
                        "floor model on the npu"
                    );
                    Self::Npu(model)
                }
                Some("onnx") => {
                    let model = duck_detect::onnx::Model::open_with(path, CPU_THREADS, MEAN, STD)?;
                    tracing::info!(
                        model = %path.display(),
                        threads = CPU_THREADS,
                        "floor model on the cpu"
                    );
                    Self::Cpu(model)
                }
                _ => bail!(
                    "{}: expected a .rknn (NPU) or a .onnx (CPU)",
                    path.display()
                ),
            };
            let (height, width, channels) = backend.input();
            let (want_w, want_h) = INPUT;
            if (width, height, channels) != (want_w, want_h, 3) {
                bail!(
                    "{}: wants {width}×{height}×{channels}, not Navette's floor model's \
                     {want_w}×{want_h}×3",
                    path.display()
                );
            }
            Ok(backend)
        }

        /// `(height, width, channels)`.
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

    /// How often the shutter is read: it moves with the light, not with the frame.
    const SHUTTER_EVERY: Duration = Duration::from_millis(500);

    /// When the picture was taken: the driver's `stamp_ns` moved to the middle of the exposure when
    /// the sensor has been measured and its shutter is known, and left alone otherwise.
    pub(super) fn dated(
        stamp_ns: u64,
        timing: Option<ImageTiming>,
        lines: Option<u32>,
        now_ns: u64,
    ) -> u64 {
        match (timing, lines) {
            (Some(timing), Some(lines)) => timing.image_time(stamp_ns, lines, now_ns),
            _ => stamp_ns,
        }
    }

    /// The sensor's shutter, read off the capture node at most every [`SHUTTER_EVERY`].
    pub(super) struct Shutter {
        device: Option<String>,
        file: Option<File>,
        read_at: Option<Instant>,
        lines: Option<u32>,
        /// The last failure said, so a node that stays unreadable is said once.
        warned: Option<String>,
    }

    impl Shutter {
        pub(super) fn new(device: Option<String>) -> Self {
            Self {
                device,
                file: None,
                read_at: None,
                lines: None,
                warned: None,
            }
        }

        /// The shutter in lines, or `None` when there is no node or it cannot be read now — and
        /// then the look keeps its stamp.
        fn lines(&mut self) -> Option<u32> {
            self.device.as_ref()?;
            if self.read_at.is_some_and(|at| at.elapsed() < SHUTTER_EVERY) {
                return self.lines;
            }
            self.read_at = Some(Instant::now());
            self.lines = match self.read() {
                Ok(lines) => {
                    self.warned = None;
                    Some(lines)
                }
                Err(error) => {
                    let text = error.to_string();
                    if self.warned.as_deref() != Some(text.as_str()) {
                        tracing::warn!(
                            error = %text,
                            "the sensor's exposure cannot be read; looks keep the driver's stamp"
                        );
                        self.warned = Some(text);
                    }
                    // Opened again next time, in case the node itself went away.
                    self.file = None;
                    None
                }
            };
            self.lines
        }

        #[cfg(target_os = "linux")]
        fn read(&mut self) -> std::io::Result<u32> {
            let file = match &self.file {
                Some(file) => file,
                None => self
                    .file
                    .insert(File::open(self.device.as_deref().unwrap_or_default())?),
            };
            crate::exposure::exposure_lines(file)
        }

        /// `exposure` is Linux's V4L2; elsewhere there is no sensor to read.
        #[cfg(not(target_os = "linux"))]
        fn read(&mut self) -> std::io::Result<u32> {
            Err(std::io::Error::other("no V4L2 here"))
        }
    }

    pub(super) struct Looker {
        pub backend: Backend,
        pub frames: crate::pipeline::Frames,
        pub hub: Arc<Hub>,
        pub turn: Turn,
        pub shutter: Shutter,
        pub hz: f64,
        /// `[floor_seg] enabled`: look whether or not anybody subscribed, for the overlay.
        pub always: bool,
        pub floor_threshold: f32,
        pub under_threshold: f32,
    }

    impl Looker {
        pub(super) fn spawn(self) -> Result<()> {
            std::thread::Builder::new()
                .name("floor".into())
                .spawn(move || self.run())
                .context("cannot start the floor thread")?;
            Ok(())
        }

        fn run(mut self) {
            let (mask_w, mask_h) = INPUT;
            let pixels = mask_w * mask_h;
            let period = Duration::from_secs_f64(1.0 / self.hz);
            let (mut rgb, mut raw, mut mask) = (Vec::new(), Vec::new(), Vec::new());
            let mut gray = Vec::new();
            let mut next = Instant::now();
            let mut last_error: Option<String> = None;
            // Since the last report, as the detectors count.
            let (mut ticks, mut looks, mut starved) = (0u64, 0u64, 0u64);
            let (mut took_ms, mut walkable) = (0.0f64, 0.0f32);
            tracing::info!(
                hz = self.hz,
                always = self.always,
                "floor segmentation ready (always: for the overlay; else for a subscriber)"
            );

            loop {
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                }
                // From the deadline, so a slow look eats its own slot — but never queued behind a
                // stall: a camera that went quiet for a second does not owe five looks.
                next = (next + period).max(Instant::now());

                // Off for the overlay and nobody subscribed: idle at the model's period, the NPU
                // left alone, until `navd` asks.
                if !self.always
                    && self
                        .hub
                        .floor_subscribers
                        .load(std::sync::atomic::Ordering::Relaxed)
                        == 0
                {
                    continue;
                }

                ticks += 1;
                if ticks >= REPORT_LOOKS {
                    tracing::info!(
                        looks,
                        starved,
                        took_ms = format!("{took_ms:.1}"),
                        walkable = format!("{walkable:.2}"),
                        "floor"
                    );
                    (ticks, looks, starved) = (0, 0, 0);
                }

                // The stretch reads the frame where it lies rather than copying 1.8 MiB first;
                // what leaves the closure is the 184 kB the model reads.
                // A subscriber's grey picture, made from the same frame, only while one is asked for.
                let gray_width = self
                    .hub
                    .floor_gray
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
                let turn = self.turn;
                let mut gray_size = None;
                let looked = self.frames.inspect_next(|frame| {
                    if frame.format != crate::pipeline::CAPTURE_FORMAT {
                        return None;
                    }
                    let (w, h) = (frame.width as usize, frame.height as usize);
                    stretch_from_uyvy(&frame.data, w, h, mask_w, mask_h, turn, &mut rgb);
                    if gray_width > 0 {
                        let (upright_w, upright_h) = turn.upright(w, h);
                        let gh = super::gray_height(gray_width, upright_w, upright_h);
                        gray_from_uyvy(
                            &frame.data,
                            w,
                            h,
                            gray_width as usize,
                            gh as usize,
                            turn,
                            &mut gray,
                        );
                        gray_size = Some((gray_width, gh));
                    }
                    Some((frame.captured_t_ns, frame.running_ns, w, h))
                });
                let (stamp_ns, running_ns, width, height) = match looked {
                    Some(Some(look)) => look,
                    Some(None) => {
                        tracing::warn!(
                            "the tee is not carrying {} any more; the floor model only knows that \
                             one",
                            crate::pipeline::CAPTURE_FORMAT
                        );
                        return;
                    }
                    None => {
                        starved += 1;
                        continue;
                    }
                };

                // Dated now, close to the frame, whatever the model takes. The shutter is the last
                // read, up to `SHUTTER_EVERY` old: after a 40 -> 8 ms change, dates are up to 16 ms
                // off until the next read. A sensor with no timing has its exposure not read at
                // all. `FloorSeen.t_ns` is when the picture was taken; the stamp is not, and
                // `rtp_ts` is the stream's own and stays as it was.
                let timing = crate::pipeline::sensor().and_then(|found| found.sensor.timing);
                let t_ns = dated(
                    stamp_ns,
                    timing,
                    timing.and_then(|_| self.shutter.lines()),
                    duck_ipc_proto::clock::monotonic_ns(),
                );

                let started = Instant::now();
                let result = self.backend.infer(&rgb, &mut raw).and_then(|()| {
                    if raw.len() != 3 * pixels {
                        bail!(
                            "expected 3 × {mask_h} × {mask_w} logits, got {} — not the floor + \
                             under model",
                            raw.len()
                        );
                    }
                    Ok(decode(
                        &raw,
                        pixels,
                        self.floor_threshold,
                        self.under_threshold,
                        &mut mask,
                        None,
                    ))
                });
                match result {
                    Ok(fraction) => {
                        took_ms = started.elapsed().as_secs_f64() * 1e3;
                        walkable = fraction;
                        looks += 1;
                        last_error = None;
                        let intrinsics = self.hub.geometry.get().map(|geometry| {
                            super::mask_intrinsics(geometry, width, height, mask_w, mask_h)
                        });
                        // Nobody listening is the ordinary state of a robot with no console open
                        // and no `navd`, and not a reason to stop.
                        let _ = self.hub.floor.send(Arc::new(proto::FloorSeen {
                            t_ns,
                            width: mask_w as u32,
                            height: mask_h as u32,
                            runs: runs(&mask),
                            walkable: fraction,
                            took_ms,
                            intrinsics,
                            rtp_ts: running_ns.map(crate::pipeline::rtp_timestamp),
                            gray: gray_size.map(|(width, height)| proto::FloorGray {
                                width,
                                height,
                                data: base64::engine::general_purpose::STANDARD.encode(&gray),
                            }),
                        }));
                    }
                    Err(error) => {
                        // Once per distinct message, as the detectors log it.
                        let text = format!("{error:#}");
                        if last_error.as_deref() != Some(text.as_str()) {
                            tracing::error!(error = %text, "floor inference failed");
                            last_error = Some(text);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use tokio::io::{AsyncBufReadExt, BufReader};

    fn geometry(turn: Turn) -> Geometry {
        Geometry {
            fx: 900.0,
            fy: 910.0,
            cx: 650.0,
            cy: 350.0,
            distortion: vec![-0.2, 0.05, 0.002, -0.001, 0.01],
            turn,
        }
    }

    /// The DVT's case by hand: an upright 1280×720 camera, stretched to 320×192.
    #[test]
    fn an_upright_camera_scales_each_axis_on_its_own() {
        let k = mask_intrinsics(&geometry(Turn::None), 1280, 720, 320, 192);
        let (sx, sy) = (320.0 / 1280.0, 192.0 / 720.0);
        assert!((k.fx - 900.0 * sx).abs() < 1e-9);
        assert!((k.fy - 910.0 * sy).abs() < 1e-9);
        assert!((k.cx - ((650.0 + 0.5) * sx - 0.5)).abs() < 1e-9);
        assert!((k.cy - ((350.0 + 0.5) * sy - 0.5)).abs() < 1e-9);
        assert_eq!(k.distortion, geometry(Turn::None).distortion);
    }

    /// **The test that matters**: a mask pixel unprojected with the mask's intrinsics is the ray
    /// of the upright pixel it was sampled from — for every mount, distortion included. A wrong
    /// case here puts `navd`'s floor in the wrong place with no error anywhere.
    #[test]
    fn a_mask_pixel_unprojects_to_the_ray_of_the_picture_it_came_from() {
        let (w, h) = (1280usize, 720usize);
        let (mw, mh) = (320usize, 192usize);
        for turn in [Turn::None, Turn::Right, Turn::Half, Turn::Left] {
            let camera = geometry(turn);
            let k = mask_intrinsics(&camera, w, h, mw, mh);
            // The mask's own camera: already upright.
            let mask_camera = Geometry {
                fx: k.fx,
                fy: k.fy,
                cx: k.cx,
                cy: k.cy,
                distortion: k.distortion.clone(),
                turn: Turn::None,
            };
            let (uw, uh) = turn.upright(w, h);
            if matches!(turn, Turn::Right | Turn::Left) {
                assert!(
                    (k.fx - 910.0 * mw as f64 / uw as f64).abs() < 1e-9,
                    "{turn:?}: a quarter turn swaps the axes"
                );
            }
            for (mu, mv) in [(0.0, 0.0), (37.0, 150.0), (319.0, 191.0), (160.0, 96.0)] {
                // The upright pixel at this mask pixel's centre.
                let ux = (mu + 0.5) * uw as f64 / mw as f64 - 0.5;
                let uy = (mv + 0.5) * uh as f64 / mh as f64 - 0.5;
                let [ax, ay] = camera.ray_upright(ux, uy, w, h);
                let [bx, by] = mask_camera.ray(mu, mv);
                assert!(
                    (ax - bx).abs() < 1e-6 && (ay - by).abs() < 1e-6,
                    "{turn:?} ({mu},{mv}): {ax},{ay} vs {bx},{by}"
                );
            }
        }
    }

    #[test]
    fn a_subscriber_gets_at_most_what_it_asked_for() {
        const MS: u64 = 1_000_000;
        // At the model's rate: every look, jitter and all.
        let (mut pace, hz) = Pace::new(None, 5.0);
        assert_eq!(hz, 5.0);
        let at = [0, 199, 401, 598, 800];
        assert!(at.iter().all(|t| pace.admit(t * MS)));
        // Half of it: every other look.
        let (mut pace, hz) = Pace::new(Some(2.5), 5.0);
        assert_eq!(hz, 2.5);
        let got: Vec<bool> = at.iter().map(|t| pace.admit(t * MS)).collect();
        assert_eq!(got, [true, false, true, false, true]);
        // More than the model makes: the model's rate.
        let (mut pace, hz) = Pace::new(Some(30.0), 5.0);
        assert_eq!(hz, 5.0);
        assert!(at.iter().all(|t| pace.admit(t * MS)));
    }

    fn look(t_ns: u64) -> proto::FloorSeen {
        proto::FloorSeen {
            t_ns,
            width: 4,
            height: 2,
            runs: vec![0, 3, 5],
            walkable: 0.375,
            took_ms: 40.0,
            intrinsics: Some(proto::FloorIntrinsics {
                fx: 1.0,
                fy: 1.0,
                cx: 2.0,
                cy: 1.0,
                distortion: Vec::new(),
            }),
            rtp_ts: None,
            gray: None,
        }
    }

    /// A look carrying a grey picture, as the model thread makes it while one is asked for.
    fn gray_look(t_ns: u64) -> proto::FloorSeen {
        proto::FloorSeen {
            gray: Some(proto::FloorGray {
                width: 2,
                height: 1,
                data: "AP8=".into(),
            }),
            ..look(t_ns)
        }
    }

    /// The grey picture goes to the subscriber that asked for it, at the width it asked for, and is
    /// claimed while it is open: the model thread makes it only then.
    #[tokio::test]
    async fn the_grey_picture_goes_only_to_who_asked_and_only_while_asked() {
        let hub = Arc::new(Hub::default());
        hub.floor_running.set(Ok(5.0)).unwrap();
        let (mut plain, plain_task) = subscribe(
            hub.clone(),
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe"}"#,
        )
        .await;
        assert!(line(&mut plain).await["result"].is_null());
        assert_eq!(*hub.floor_gray.lock().unwrap(), (0, 0)); // nobody asked: none made
        let (mut grey, grey_task) = subscribe(
            hub.clone(),
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe","params":{"gray_width":640}}"#,
        )
        .await;
        assert!(line(&mut grey).await["result"].is_null());
        assert_eq!(*hub.floor_gray.lock().unwrap(), (640, 1));
        // another width while 640 is made: refused, by name
        let (mut other, other_task) = subscribe(
            hub.clone(),
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe","params":{"gray_width":320}}"#,
        )
        .await;
        let refused = line(&mut other).await;
        assert_eq!(refused["error"]["code"], proto::code::INVALID_PARAMS);
        assert!(
            refused["error"]["message"]
                .as_str()
                .unwrap()
                .contains("640")
        );
        other_task.await.unwrap().unwrap();
        assert_eq!(*hub.floor_gray.lock().unwrap(), (640, 1));

        hub.floor.send(Arc::new(gray_look(1_000_000_000))).unwrap();
        let with: proto::FloorSeen =
            serde_json::from_value(line(&mut grey).await["params"].clone()).unwrap();
        assert_eq!(with, gray_look(1_000_000_000));
        let without = line(&mut plain).await;
        assert!(without["params"].get("gray").is_none());
        let without: proto::FloorSeen = serde_json::from_value(without["params"].clone()).unwrap();
        assert_eq!(without, look(1_000_000_000)); // everything else as it was

        drop(grey);
        grey_task.await.unwrap().unwrap();
        assert_eq!(*hub.floor_gray.lock().unwrap(), (0, 0)); // the last one gone: none made
        drop(plain);
        plain_task.await.unwrap().unwrap();
    }

    #[tokio::test]
    async fn a_grey_width_above_the_camera_is_refused() {
        let hub = Arc::new(Hub::default());
        hub.floor_running.set(Ok(5.0)).unwrap();
        let (mut client, task) = subscribe(
            hub.clone(),
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe","params":{"gray_width":4000}}"#,
        )
        .await;
        assert_eq!(
            line(&mut client).await["error"]["code"],
            proto::code::INVALID_PARAMS
        );
        task.await.unwrap().unwrap();
        assert_eq!(*hub.floor_gray.lock().unwrap(), (0, 0));
    }

    /// The picture keeps the upright frame's aspect: 640 wide is 360 high upright, 1138 sideways.
    #[test]
    fn the_grey_height_keeps_the_upright_aspect() {
        assert_eq!(gray_height(640, 1280, 720), 360);
        assert_eq!(gray_height(640, 720, 1280), 1138);
        assert_eq!(gray_height(1, 1280, 720), 1);
    }

    /// The console's line: `media.floor`, no id, and the overlay's fields and no others.
    #[test]
    fn the_overlay_is_a_media_floor_notification() {
        let line = overlay_notification(&look(7));
        let parsed: serde_json::Value = serde_json::from_str(&line).unwrap();
        assert_eq!(parsed["method"], proto::method::MEDIA_FLOOR);
        assert!(parsed.get("id").is_none());
        let overlay: proto::FloorOverlay =
            serde_json::from_value(parsed["params"].clone()).unwrap();
        assert_eq!(
            overlay,
            proto::FloorOverlay {
                width: 4,
                height: 2,
                runs: vec![0, 3, 5],
                walkable: 0.375,
                took_ms: 40.0,
                rtp_ts: None,
            }
        );
        assert!(parsed["params"].get("intrinsics").is_none());
        assert!(parsed["params"].get("t_ns").is_none());
    }

    async fn subscribe(
        hub: Arc<Hub>,
        request: &str,
    ) -> (
        BufReader<tokio::net::UnixStream>,
        tokio::task::JoinHandle<Result<()>>,
    ) {
        let (client, server) = tokio::net::UnixStream::pair().unwrap();
        let params: proto::Request = serde_json::from_str(request).unwrap();
        let params = params
            .params
            .map(|p| serde_json::from_value(p).unwrap())
            .unwrap_or_default();
        let task = tokio::spawn(async move {
            let (read, write) = server.into_split();
            serve(read, write, Some(proto::Id::Number(1)), params, &hub).await
        });
        (BufReader::new(client), task)
    }

    async fn line(reader: &mut BufReader<tokio::net::UnixStream>) -> serde_json::Value {
        let mut text = String::new();
        tokio::time::timeout(
            std::time::Duration::from_secs(5),
            reader.read_line(&mut text),
        )
        .await
        .expect("a line in time")
        .unwrap();
        serde_json::from_str(&text).unwrap()
    }

    /// `null`, then one `media.floorSeen` per look at the subscriber's own rate, until it hangs up.
    #[tokio::test]
    async fn a_subscription_is_answered_then_streams_looks() {
        let hub = Arc::new(Hub::default());
        hub.floor_running.set(Ok(5.0)).unwrap();
        let (mut client, task) = subscribe(
            hub.clone(),
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe","params":{"hz":2.5}}"#,
        )
        .await;
        let answer = line(&mut client).await;
        assert_eq!(answer["id"], 1);
        assert!(answer["result"].is_null() && answer.get("error").is_none());
        // Counted while open: what wakes a model whose overlay is off.
        assert_eq!(
            hub.floor_subscribers
                .load(std::sync::atomic::Ordering::Relaxed),
            1
        );

        // 200 ms apart at 5 Hz; a 2.5 Hz subscriber gets the first and the third.
        for t in [1_000_000_000u64, 1_200_000_000, 1_400_000_000] {
            hub.floor.send(Arc::new(look(t))).unwrap();
        }
        let first = line(&mut client).await;
        assert_eq!(first["method"], proto::method::MEDIA_FLOOR_SEEN);
        assert!(first.get("id").is_none());
        let seen: proto::FloorSeen = serde_json::from_value(first["params"].clone()).unwrap();
        assert_eq!(seen, look(1_000_000_000));
        let second = line(&mut client).await;
        assert_eq!(second["params"]["t_ns"], 1_400_000_000u64);

        drop(client);
        tokio::time::timeout(std::time::Duration::from_secs(5), task)
            .await
            .expect("hanging up ends the subscription")
            .unwrap()
            .unwrap();
        assert_eq!(
            hub.floor_subscribers
                .load(std::sync::atomic::Ordering::Relaxed),
            0
        );
    }

    /// A model that is not running is a refusal that says why — not an answer followed by silence.
    #[tokio::test]
    async fn a_subscription_without_a_model_is_refused_with_the_reason() {
        let hub = Arc::new(Hub::default());
        hub.floor_running
            .set(Err("no floor model is installed".into()))
            .unwrap();
        let (mut client, task) = subscribe(
            hub,
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe"}"#,
        )
        .await;
        let answer = line(&mut client).await;
        assert_eq!(answer["error"]["code"], proto::code::INTERNAL_ERROR);
        assert!(
            answer["error"]["message"]
                .as_str()
                .unwrap()
                .contains("no floor model is installed")
        );
        task.await.unwrap().unwrap();
    }

    #[tokio::test]
    async fn a_rate_that_is_not_positive_is_refused() {
        let hub = Arc::new(Hub::default());
        hub.floor_running.set(Ok(5.0)).unwrap();
        let (mut client, task) = subscribe(
            hub,
            r#"{"jsonrpc":"2.0","id":1,"method":"media.floorSubscribe","params":{"hz":0}}"#,
        )
        .await;
        let answer = line(&mut client).await;
        assert_eq!(answer["error"]["code"], proto::code::INVALID_PARAMS);
        task.await.unwrap().unwrap();
    }

    #[cfg(any(target_os = "linux", feature = "gstreamer"))]
    #[test]
    fn a_look_keeps_its_stamp_without_a_timing_or_an_exposure() {
        let t = crate::sensor::GC2093.timing;
        assert_eq!(runtime::dated(5_000, None, Some(270), 1_000_000_000), 5_000);
        assert_eq!(runtime::dated(5_000, t, None, 1_000_000_000), 5_000);
        assert_eq!(
            runtime::dated(5_000, t, Some(270), 1_000_000_000),
            32_009_000
        );
    }
}
