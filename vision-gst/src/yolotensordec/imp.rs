//! `yolotensordec`: a one-class YOLO head's tensors in, GStreamer object-detection metas out.
//!
//! Reads the `GstTensorMeta` an inference element attached (`rknninference`), recognises the head
//! from the tensors' shapes ([`duck_detect::Head`]: the stock `[1, 5, N]` export or Rockchip's
//! split one), and adds one `GstAnalyticsODMtd` per object, in this frame's pixels, labelled with
//! `label`. A frame with no tensors, or tensors it cannot read, passes with no detections and no
//! relation meta, so a consumer can tell "nothing found" from "nothing decoded".
//!
//! Boxes come back in what the model padded its input to; a model with its letterbox in the graph
//! (`pad_onnx.py`) is unpadded here, centred, as the pad was. Everything else (a frame the 2D engine
//! stretched, a picture turned before it) is the consumer's to map back.

use std::sync::{LazyLock, Mutex};

use duck_detect::{Head, Letterbox};
use gst::glib;
use gst::prelude::*;
use gst::subclass::prelude::*;
use gst_analytics::{
    AnalyticsRelationMeta, AnalyticsRelationMetaODExt, TensorDataType, TensorMeta,
};
use gst_base::subclass::prelude::*;
use gstreamer as gst;
use gstreamer_analytics as gst_analytics;
use gstreamer_base as gst_base;
use gstreamer_video as gst_video;

static CAT: LazyLock<gst::DebugCategory> = LazyLock::new(|| {
    gst::DebugCategory::new(
        "yolotensordec",
        gst::DebugColorFlags::empty(),
        Some("YOLO tensors to object-detection metas"),
    )
});

/// INT8 scores are on their own scale, so this is tuned against the board, not the float model.
const DEFAULT_THRESHOLD: f32 = 0.35;
/// Boxes overlapping more than this are one object.
const IOU_LIMIT: f32 = 0.5;
const DEFAULT_LABEL: &str = "object";

struct Settings {
    label: String,
    threshold: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            label: DEFAULT_LABEL.to_owned(),
            threshold: DEFAULT_THRESHOLD,
        }
    }
}

#[derive(Default)]
struct State {
    size: (usize, usize),
    raw: Vec<f32>,
    /// The last error, so one repeating every frame is said once.
    last_error: Option<String>,
}

#[derive(Default)]
pub struct YoloTensorDec {
    settings: Mutex<Settings>,
    state: Mutex<State>,
}

#[glib::object_subclass]
impl ObjectSubclass for YoloTensorDec {
    const NAME: &'static str = "YoloTensorDec";
    type Type = super::YoloTensorDec;
    type ParentType = gst_base::BaseTransform;
}

impl ObjectImpl for YoloTensorDec {
    fn properties() -> &'static [glib::ParamSpec] {
        static PROPERTIES: LazyLock<Vec<glib::ParamSpec>> = LazyLock::new(|| {
            vec![
                glib::ParamSpecString::builder("label")
                    .nick("Label")
                    .blurb("What the model's one class is, e.g. duck: the detections' type")
                    .default_value(Some(DEFAULT_LABEL))
                    .mutable_playing()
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
            "label" => {
                settings.label = value
                    .get::<Option<String>>()
                    .expect("type checked upstream")
                    .unwrap_or_else(|| DEFAULT_LABEL.to_owned())
            }
            "threshold" => settings.threshold = value.get().expect("type checked upstream"),
            _ => unimplemented!(),
        }
    }

    fn property(&self, _id: usize, pspec: &glib::ParamSpec) -> glib::Value {
        let settings = self.settings.lock().unwrap();
        match pspec.name() {
            "label" => settings.label.to_value(),
            "threshold" => settings.threshold.to_value(),
            _ => unimplemented!(),
        }
    }
}

impl GstObjectImpl for YoloTensorDec {}

impl ElementImpl for YoloTensorDec {
    fn metadata() -> Option<&'static gst::subclass::ElementMetadata> {
        static META: LazyLock<gst::subclass::ElementMetadata> = LazyLock::new(|| {
            gst::subclass::ElementMetadata::new(
                "YOLO tensor decoder",
                "Tensordecoder/Video",
                "Decodes a one-class YOLO head's tensors into object-detection metas",
                "Pollen Robotics",
            )
        });
        Some(&*META)
    }

    fn pad_templates() -> &'static [gst::PadTemplate] {
        static TEMPLATES: LazyLock<Vec<gst::PadTemplate>> = LazyLock::new(|| {
            // Any video, in any memory: this reads metas, never pixels.
            let caps = gst::Caps::builder("video/x-raw").any_features().build();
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

impl BaseTransformImpl for YoloTensorDec {
    const MODE: gst_base::subclass::BaseTransformMode =
        gst_base::subclass::BaseTransformMode::AlwaysInPlace;
    const PASSTHROUGH_ON_SAME_CAPS: bool = false;
    const TRANSFORM_IP_ON_PASSTHROUGH: bool = false;

    fn set_caps(&self, incaps: &gst::Caps, _outcaps: &gst::Caps) -> Result<(), gst::LoggableError> {
        let info = gst_video::VideoInfo::from_caps(incaps)
            .map_err(|_| gst::loggable_error!(CAT, "cannot read {incaps}"))?;
        self.state.lock().unwrap().size = (info.width() as usize, info.height() as usize);
        Ok(())
    }

    fn transform_ip(
        &self,
        buffer: &mut gst::BufferRef,
    ) -> Result<gst::FlowSuccess, gst::FlowError> {
        let (label, threshold) = {
            let settings = self.settings.lock().unwrap();
            (glib::Quark::from_str(&settings.label), settings.threshold)
        };
        let mut state = self.state.lock().unwrap();
        let state = &mut *state;
        let Some(meta) = buffer.meta::<TensorMeta>() else {
            return Ok(gst::FlowSuccess::Ok);
        };

        let tensors = meta.as_slice();
        let dims: Vec<&[usize]> = tensors.iter().map(|t| t.dims()).collect();
        // Float32 and exactly its dims' worth, or the frame is skipped: another producer's int8
        // or float16 tensors read as floats would slice past the end and panic the pipeline.
        let unreadable = tensors.iter().find_map(|t| {
            let wanted = t.dims().iter().product::<usize>() * 4;
            (t.data_type() != TensorDataType::Float32 || t.data().size() != wanted).then(|| {
                format!(
                    "tensor {} is {:?}, {} bytes for dims {:?}: only float32 decodes",
                    t.id().as_str(),
                    t.data_type(),
                    t.data().size(),
                    t.dims()
                )
            })
        });
        let head = match unreadable.map_or_else(|| Head::of(&dims), Err) {
            Ok(head) => head,
            Err(text) => {
                if state.last_error.as_deref() != Some(&text) {
                    gst::warning!(CAT, imp = self, "{text}");
                    state.last_error = Some(text);
                }
                return Ok(gst::FlowSuccess::Ok);
            }
        };
        state.raw.clear();
        for tensor in tensors {
            let map = tensor
                .data()
                .map_readable()
                .map_err(|_| gst::FlowError::Error)?;
            state.raw.extend(
                map.as_chunks::<4>()
                    .0
                    .iter()
                    .map(|b| f32::from_ne_bytes(*b)),
            );
        }
        state.last_error = None;

        let (width, height) = state.size;
        let inner = head.inner(state.raw.len());
        let fit = Letterbox {
            scale: 1.0,
            pad_x: (inner.0.saturating_sub(width) / 2) as f32,
            pad_y: (inner.1.saturating_sub(height) / 2) as f32,
        };
        let found = head.decode(&state.raw, fit, threshold, IOU_LIMIT);
        gst::debug!(CAT, imp = self, "{} found: {:?}", found.len(), found);

        let mut relations = AnalyticsRelationMeta::add(buffer);
        for detection in &found {
            let [x0, y0, x1, y1] = detection.box_.map(|v| v.round() as i32);
            relations
                .add_od_mtd(label, x0, y0, x1 - x0, y1 - y0, detection.score)
                .map_err(|_| gst::FlowError::Error)?;
        }
        Ok(gst::FlowSuccess::Ok)
    }
}
