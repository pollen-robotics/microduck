//! `rknninference`: run an `.rknn` on every frame, and attach its outputs as a `GstTensorMeta`.
//!
//! Its input is the model's own input, already scaled: RGB, packed, `width`x`height` exactly as the
//! `.rknn` declares. Negotiation enforces that, so an upstream `rgavideoconvert` scales to it. A
//! dmabuf goes to the NPU by fd ([`duck_detect::rknn::Model::infer_fd`]); anything else is mapped
//! and copied in, which is the fallback rather than the point.
//!
//! The frame goes downstream untouched, with one tensor per model output: float32, the dims the
//! runtime reports (NCHW), the output's name as its id. What they mean is the next element's
//! business. The rate is upstream's (`videorate`): this looks at every frame it is given.

use std::path::PathBuf;
use std::sync::{LazyLock, Mutex};
use std::time::Instant;

use duck_detect::rknn::Model;
use gst::glib;
use gst::prelude::*;
use gst::subclass::prelude::*;
use gst_analytics::{Tensor, TensorDataType, TensorDimOrder, TensorMeta};
use gst_base::subclass::prelude::*;
use gstreamer as gst;
use gstreamer_analytics as gst_analytics;
use gstreamer_base as gst_base;
use gstreamer_video as gst_video;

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
        "rknninference",
        gst::DebugColorFlags::empty(),
        Some("An RKNN model on the NPU"),
    )
});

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
pub struct RknnInference {
    model: Mutex<Option<PathBuf>>,
    state: Mutex<Option<State>>,
}

#[glib::object_subclass]
impl ObjectSubclass for RknnInference {
    const NAME: &'static str = "RknnInference";
    type Type = super::RknnInference;
    type ParentType = gst_base::BaseTransform;
}

impl ObjectImpl for RknnInference {
    fn properties() -> &'static [glib::ParamSpec] {
        static PROPERTIES: LazyLock<Vec<glib::ParamSpec>> = LazyLock::new(|| {
            vec![
                glib::ParamSpecString::builder("model")
                    .nick("Model")
                    .blurb("The .rknn to run; its input size is the size this element takes")
                    .mutable_ready()
                    .build(),
            ]
        });
        PROPERTIES.as_ref()
    }

    fn set_property(&self, _id: usize, value: &glib::Value, pspec: &glib::ParamSpec) {
        match pspec.name() {
            "model" => {
                *self.model.lock().unwrap() = value
                    .get::<Option<String>>()
                    .expect("type checked upstream")
                    .map(PathBuf::from)
            }
            _ => unimplemented!(),
        }
    }

    fn property(&self, _id: usize, pspec: &glib::ParamSpec) -> glib::Value {
        match pspec.name() {
            "model" => self
                .model
                .lock()
                .unwrap()
                .as_ref()
                .map(|p| p.display().to_string())
                .to_value(),
            _ => unimplemented!(),
        }
    }
}

impl GstObjectImpl for RknnInference {}

impl ElementImpl for RknnInference {
    fn metadata() -> Option<&'static gst::subclass::ElementMetadata> {
        static META: LazyLock<gst::subclass::ElementMetadata> = LazyLock::new(|| {
            gst::subclass::ElementMetadata::new(
                "RKNN inference",
                "Filter/Analyzer/Video",
                "Runs an RKNN model on the NPU over RGB frames, reading dmabufs by fd, and attaches \
                 its outputs as tensor metas",
                "Pollen Robotics",
            )
        });
        Some(&*META)
    }

    fn pad_templates() -> &'static [gst::PadTemplate] {
        static TEMPLATES: LazyLock<Vec<gst::PadTemplate>> = LazyLock::new(|| {
            let mut caps = gst::Caps::builder("video/x-raw")
                .features([DMABUF])
                .field("format", "RGB")
                .build();
            caps.merge(
                gst::Caps::builder("video/x-raw")
                    .field("format", "RGB")
                    .build(),
            );
            [
                (gst::PadDirection::Src, "src"),
                (gst::PadDirection::Sink, "sink"),
            ]
            .into_iter()
            .map(|(direction, name)| {
                gst::PadTemplate::new(name, direction, gst::PadPresence::Always, &caps)
                    .expect("static template")
            })
            .collect()
        });
        TEMPLATES.as_ref()
    }
}

impl BaseTransformImpl for RknnInference {
    const MODE: gst_base::subclass::BaseTransformMode =
        gst_base::subclass::BaseTransformMode::AlwaysInPlace;
    const PASSTHROUGH_ON_SAME_CAPS: bool = false;
    const TRANSFORM_IP_ON_PASSTHROUGH: bool = false;

    fn start(&self) -> Result<(), gst::ErrorMessage> {
        let Some(path) = self.model.lock().unwrap().clone() else {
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
            "{} on the npu: {width}x{height} in, outputs {:?}, runtime {} driver {}",
            path.display(),
            model.outputs,
            model.api_version,
            model.driver_version
        );
        *self.state.lock().unwrap() = Some(State {
            raw: Vec::new(),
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

    fn transform_ip(
        &self,
        buffer: &mut gst::BufferRef,
    ) -> Result<gst::FlowSuccess, gst::FlowError> {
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
        let result = match (dmabuf, buffer.map_readable()) {
            (_, Err(_)) => Err(anyhow::anyhow!("the buffer would not map")),
            // The runtime wants the mapping too; for a dmabuf it is an mmap, not a copy.
            // SAFETY: the fd and the mapping are this buffer's, which we hold readable for the
            // call.
            (Some((fd, offset, size)), Ok(map)) => unsafe {
                state.model.infer_fd(
                    fd,
                    offset,
                    size,
                    map.as_ptr() as *mut std::ffi::c_void,
                    &mut state.raw,
                )
            },
            (None, Ok(map)) => match map.as_slice().get(..width * height * 3) {
                Some(frame) => state.model.infer(frame, &mut state.raw),
                None => Err(anyhow::anyhow!(
                    "frame is {} bytes, the model wants {}",
                    map.size(),
                    width * height * 3
                )),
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
            // A bad frame is no reason to stop the stream: it goes on, with no tensors.
            return Ok(gst::FlowSuccess::Ok);
        }
        state.last_error = None;

        let mut tensors = Vec::with_capacity(state.model.outputs.len());
        let mut start = 0;
        for output in &state.model.outputs {
            let len: usize = output.dims.iter().product();
            let floats = &state.raw[start..start + len];
            start += len;
            let mut data = gst::Buffer::with_size(len * 4).map_err(|_| gst::FlowError::Error)?;
            {
                let data = data.get_mut().expect("just allocated");
                let mut map = data.map_writable().map_err(|_| gst::FlowError::Error)?;
                for (bytes, value) in map.chunks_exact_mut(4).zip(floats) {
                    bytes.copy_from_slice(&value.to_ne_bytes());
                }
            }
            tensors.push(Tensor::new_simple(
                glib::Quark::from_str(&output.name),
                TensorDataType::Float32,
                data,
                TensorDimOrder::RowMajor,
                &output.dims,
            ));
        }
        TensorMeta::add(buffer).set(tensors.into());
        gst::debug!(
            CAT,
            imp = self,
            "inference in {:.1} ms (zero copy: {zero_copy})",
            started.elapsed().as_secs_f64() * 1e3
        );
        Ok(gst::FlowSuccess::Ok)
    }
}
