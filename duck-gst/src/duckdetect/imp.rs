//! `duckdetect`: an in-place, pass-through transform that runs the model on every buffer.
//!
//! Its input is the model's own input, already scaled: RGB, packed, `width`x`height` exactly as the
//! `.rknn` declares. Negotiation enforces that, so an upstream `rgavideoconvert` scales to it. A
//! dmabuf goes to the NPU by fd ([`duck_detect::rknn::Model::infer_fd`]); anything else is mapped
//! and copied in, which is the fallback rather than the point.
//!
//! The rate is upstream's business (`videorate`): this looks at every frame it is given.

use std::path::PathBuf;
use std::sync::{LazyLock, Mutex};
use std::time::Instant;

use duck_detect::rknn::Model;
use duck_detect::{Letterbox, SPLIT_STRIDES, decode, decode_split, square_side};
use gst::glib;
use gst::prelude::*;
use gst::subclass::prelude::*;
use gst_base::prelude::*;
use gst_base::subclass::prelude::*;
use gstreamer as gst;
use gstreamer_base as gst_base;
use gstreamer_video as gst_video;

use super::{Look, OnLook};

const DMABUF: &str = "memory:DMABuf";

// Two functions of libgstallocators rather than the gstreamer-allocators crate: its pkg-config file
// requires libdrm, and Debian's libdrm wants glibc 2.38, above the 2.31 floor `cargo board` links
// against. Neither function touches DRM.
#[link(name = "gstallocators-1.0")]
unsafe extern "C" {
    fn gst_is_dmabuf_memory(mem: *mut gst::ffi::GstMemory) -> glib::ffi::gboolean;
    fn gst_dmabuf_memory_get_fd(mem: *mut gst::ffi::GstMemory) -> std::ffi::c_int;
}

/// The dmabuf fd behind `memory`, if it is one.
fn dmabuf_fd(memory: &gst::MemoryRef) -> Option<i32> {
    let raw = memory.as_mut_ptr();
    // SAFETY: `raw` is a live GstMemory for the borrow; both calls only read it.
    unsafe { (gst_is_dmabuf_memory(raw) != 0).then(|| gst_dmabuf_memory_get_fd(raw)) }
}

static CAT: LazyLock<gst::DebugCategory> = LazyLock::new(|| {
    gst::DebugCategory::new(
        "duckdetect",
        gst::DebugColorFlags::empty(),
        Some("Detector on the NPU"),
    )
});

/// Same as `[duck_detector] threshold`'s default in `robotd_params`: INT8 scores are on their own
/// scale, so this is tuned against the board, not the float model.
const DEFAULT_THRESHOLD: f32 = 0.35;
/// Boxes overlapping more than this are one duck.
const IOU_LIMIT: f32 = 0.5;

struct Settings {
    model: Option<PathBuf>,
    threshold: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            model: None,
            threshold: DEFAULT_THRESHOLD,
        }
    }
}

struct State {
    model: Model,
    raw: Vec<f32>,
    width: u32,
    height: u32,
    /// The last inference error, so a failure repeating at 20 Hz is said once.
    last_error: Option<String>,
    said_path: bool,
}

#[derive(Default)]
pub struct DuckDetect {
    settings: Mutex<Settings>,
    state: Mutex<Option<State>>,
    pub(super) on_look: Mutex<Option<OnLook>>,
}

#[glib::object_subclass]
impl ObjectSubclass for DuckDetect {
    const NAME: &'static str = "DuckDetect";
    type Type = super::DuckDetect;
    type ParentType = gst_base::BaseTransform;
}

impl ObjectImpl for DuckDetect {
    fn properties() -> &'static [glib::ParamSpec] {
        static PROPERTIES: LazyLock<Vec<glib::ParamSpec>> = LazyLock::new(|| {
            vec![
                glib::ParamSpecString::builder("model")
                    .nick("Model")
                    .blurb("The .rknn to run; its input size is the size this element takes")
                    .mutable_ready()
                    .build(),
                glib::ParamSpecFloat::builder("threshold")
                    .nick("Threshold")
                    .blurb("Lowest score kept, on the quantised model's own scale")
                    .minimum(0.0)
                    .maximum(1.0)
                    .default_value(DEFAULT_THRESHOLD)
                    .mutable_playing()
                    .build(),
            ]
        });
        PROPERTIES.as_ref()
    }

    fn set_property(&self, _id: usize, value: &glib::Value, pspec: &glib::ParamSpec) {
        let mut settings = self.settings.lock().unwrap();
        match pspec.name() {
            "model" => {
                settings.model = value
                    .get::<Option<String>>()
                    .expect("type checked upstream")
                    .map(PathBuf::from)
            }
            "threshold" => settings.threshold = value.get().expect("type checked upstream"),
            _ => unimplemented!(),
        }
    }

    fn property(&self, _id: usize, pspec: &glib::ParamSpec) -> glib::Value {
        let settings = self.settings.lock().unwrap();
        match pspec.name() {
            "model" => settings
                .model
                .as_ref()
                .map(|p| p.display().to_string())
                .to_value(),
            "threshold" => settings.threshold.to_value(),
            _ => unimplemented!(),
        }
    }

    fn constructed(&self) {
        self.parent_constructed();
        // It only reads the frames: they go downstream untouched.
        self.obj().set_passthrough(true);
    }
}

impl GstObjectImpl for DuckDetect {}

impl ElementImpl for DuckDetect {
    fn metadata() -> Option<&'static gst::subclass::ElementMetadata> {
        static META: LazyLock<gst::subclass::ElementMetadata> = LazyLock::new(|| {
            gst::subclass::ElementMetadata::new(
                "Duck detector",
                "Filter/Analyzer/Video",
                "Runs an RKNN detector on the NPU over RGB frames, reading dmabufs by fd",
                "Pollen Robotics",
            )
        });
        Some(&*META)
    }

    fn pad_templates() -> &'static [gst::PadTemplate] {
        static TEMPLATES: LazyLock<Vec<gst::PadTemplate>> = LazyLock::new(|| {
            let caps = gst::Caps::builder("video/x-raw")
                .features([DMABUF])
                .field("format", "RGB")
                .build();
            let mut caps = caps;
            caps.merge(
                gst::Caps::builder("video/x-raw")
                    .field("format", "RGB")
                    .build(),
            );
            [gst::PadDirection::Src, gst::PadDirection::Sink]
                .into_iter()
                .map(|direction| {
                    let name = if direction == gst::PadDirection::Src {
                        "src"
                    } else {
                        "sink"
                    };
                    gst::PadTemplate::new(name, direction, gst::PadPresence::Always, &caps)
                        .expect("static template")
                })
                .collect()
        });
        TEMPLATES.as_ref()
    }
}

impl BaseTransformImpl for DuckDetect {
    const MODE: gst_base::subclass::BaseTransformMode =
        gst_base::subclass::BaseTransformMode::AlwaysInPlace;
    const PASSTHROUGH_ON_SAME_CAPS: bool = false;
    const TRANSFORM_IP_ON_PASSTHROUGH: bool = true;

    fn start(&self) -> Result<(), gst::ErrorMessage> {
        let Some(path) = self.settings.lock().unwrap().model.clone() else {
            return Err(gst::error_msg!(
                gst::LibraryError::Settings,
                ["no model: set the `model` property to a .rknn"]
            ));
        };
        let model = Model::open(&path)
            .map_err(|error| gst::error_msg!(gst::LibraryError::Init, ["{error:#}"]))?;
        let (height, width, channels) = model.input;
        if channels != 3 {
            return Err(gst::error_msg!(
                gst::LibraryError::Settings,
                [
                    "{} wants {channels} channels, this element feeds RGB",
                    path.display()
                ]
            ));
        }
        gst::info!(
            CAT,
            imp = self,
            "{} on the npu: {width}x{height} in, runtime {} driver {}",
            path.display(),
            model.api_version,
            model.driver_version
        );
        *self.state.lock().unwrap() = Some(State {
            raw: Vec::with_capacity(model.output_len),
            model,
            width: width as u32,
            height: height as u32,
            last_error: None,
            said_path: false,
        });
        Ok(())
    }

    fn stop(&self) -> Result<(), gst::ErrorMessage> {
        *self.state.lock().unwrap() = None;
        Ok(())
    }

    /// Fix the size to the model's input, so whatever scales upstream scales to it.
    fn transform_caps(
        &self,
        _direction: gst::PadDirection,
        caps: &gst::Caps,
        filter: Option<&gst::Caps>,
    ) -> Option<gst::Caps> {
        let mut caps = caps.clone();
        if let Some(state) = self.state.lock().unwrap().as_ref() {
            let caps = caps.make_mut();
            for structure in caps.iter_mut() {
                structure.set("width", state.width as i32);
                structure.set("height", state.height as i32);
            }
        }
        Some(match filter {
            Some(filter) => filter.intersect_with_mode(&caps, gst::CapsIntersectMode::First),
            None => caps,
        })
    }

    fn set_caps(&self, incaps: &gst::Caps, _outcaps: &gst::Caps) -> Result<(), gst::LoggableError> {
        let info = gst_video::VideoInfo::from_caps(incaps)
            .map_err(|_| gst::loggable_error!(CAT, "cannot read {incaps}"))?;
        let mut state = self.state.lock().unwrap();
        let state = state
            .as_mut()
            .ok_or_else(|| gst::loggable_error!(CAT, "caps before start"))?;
        if info.width() != state.width || info.height() != state.height {
            return Err(gst::loggable_error!(
                CAT,
                "frames are {}x{}, the model takes {}x{}",
                info.width(),
                info.height(),
                state.width,
                state.height
            ));
        }
        if info.stride()[0] as u32 != info.width() * 3 {
            return Err(gst::loggable_error!(
                CAT,
                "rows of {} bytes; the model reads packed rows of {}",
                info.stride()[0],
                info.width() * 3
            ));
        }
        Ok(())
    }

    fn transform_ip_passthrough(
        &self,
        buffer: &gst::Buffer,
    ) -> Result<gst::FlowSuccess, gst::FlowError> {
        let threshold = self.settings.lock().unwrap().threshold;
        let mut guard = self.state.lock().unwrap();
        let Some(state) = guard.as_mut() else {
            return Err(gst::FlowError::Flushing);
        };
        let started = Instant::now();
        let (width, height) = (state.width as usize, state.height as usize);

        // One dmabuf memory whose rows are packed (a VideoMeta can say otherwise): by fd.
        let packed = buffer
            .meta::<gst_video::VideoMeta>()
            .is_none_or(|meta| meta.stride()[0] as usize == width * 3);
        let dmabuf = (buffer.n_memory() == 1 && packed)
            .then(|| buffer.peek_memory(0))
            .and_then(|memory| dmabuf_fd(memory).map(|fd| (fd, memory.offset(), memory.size())));
        let zero_copy = dmabuf.is_some();
        let result = match dmabuf {
            Some((fd, offset, size)) => match buffer.map_readable() {
                // The runtime wants the mapping too; for a dmabuf it is an mmap, not a copy.
                // SAFETY: the fd and the mapping are this buffer's, which we hold readable for
                // the call.
                Ok(map) => unsafe {
                    state.model.infer_fd(
                        fd,
                        offset,
                        size,
                        map.as_ptr() as *mut std::ffi::c_void,
                        &mut state.raw,
                    )
                },
                Err(_) => Err(anyhow::anyhow!("the buffer would not map")),
            },
            None => match buffer.map_readable() {
                Ok(map) => match map.as_slice().get(..width * height * 3) {
                    Some(frame) => state.model.infer(frame, &mut state.raw),
                    None => Err(anyhow::anyhow!(
                        "frame is {} bytes, the model wants {}",
                        map.size(),
                        width * height * 3
                    )),
                },
                Err(_) => Err(anyhow::anyhow!("the buffer would not map")),
            },
        };
        if !state.said_path {
            state.said_path = true;
            gst::info!(
                CAT,
                imp = self,
                "first frame {}",
                if zero_copy {
                    "read by the npu from its dmabuf: no copy"
                } else {
                    "mapped and copied in: not a dmabuf, or not packed"
                }
            );
        }
        if let Err(error) = result {
            let text = format!("{error:#}");
            if state.last_error.as_deref() != Some(&text) {
                gst::warning!(CAT, imp = self, "inference failed: {text}");
                state.last_error = Some(text);
            }
            // A bad frame is no reason to stop the stream, or to stop seeing the next one.
            return Ok(gst::FlowSuccess::Ok);
        }
        state.last_error = None;

        // The boxes are in what the model pads its input to; take them back into this frame.
        let inner = match state.model.grids {
            Some(grids) => (grids[0].1 * SPLIT_STRIDES[0], grids[0].0 * SPLIT_STRIDES[0]),
            None => (square_side(state.raw.len()), square_side(state.raw.len())),
        };
        let fit = Letterbox {
            scale: 1.0,
            pad_x: (inner.0.saturating_sub(width) / 2) as f32,
            pad_y: (inner.1.saturating_sub(height) / 2) as f32,
        };
        let found = match &state.model.grids {
            Some(grids) => decode_split(&state.raw, grids, fit, threshold, IOU_LIMIT),
            None => decode(&state.raw, fit, threshold, IOU_LIMIT),
        };
        let took_ms = started.elapsed().as_secs_f64() * 1e3;
        gst::debug!(
            CAT,
            imp = self,
            "{} found in {took_ms:.1} ms (zero copy: {zero_copy}): {:?}",
            found.len(),
            found
        );
        let look = Look {
            width: state.width,
            height: state.height,
            found,
            took_ms,
            zero_copy,
        };
        drop(guard);
        if let Some(on_look) = self.on_look.lock().unwrap().as_ref() {
            on_look(look);
        }
        Ok(gst::FlowSuccess::Ok)
    }
}
