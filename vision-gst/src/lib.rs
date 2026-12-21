//! Microduck's GStreamer elements: a detector on the NPU, in two parts.
//!
//! ```text
//! tee. ! queue leaky=downstream max-size-buffers=1 ! videorate drop-only=true max-rate=10
//!      ! rgavideoconvert output-memory=dmabuf ! video/x-raw(memory:DMABuf),format=RGB,width=320,height=192
//!      ! rknninference model=duck_detect-rk-320x192.rknn
//!      ! yolotensordec label=duck threshold=0.35
//!      ! fakesink sync=false
//! ```
//!
//! * `rknninference` runs any `.rknn` on the frames passing through it and attaches the outputs as
//!   a standard `GstTensorMeta`. The 2D engine scales and converts, the NPU reads its output by fd,
//!   and the CPU touches no pixel.
//! * `yolotensordec` turns a one-class YOLO head (the stock export, or Rockchip's split one) into
//!   standard object-detection metas (`GstAnalyticsODMtd`), in the frame's pixels, with a label.
//!
//! **The duck detector is one model through them, not what they are.** A YOLO retrained on
//! anything else (pollen-robotics/duck_detector is the recipe: capture, label, train,
//! `rk_head_onnx.py`, `to_rknn.py`) runs through the same two elements with another `model` and
//! `label`; another kind of model gets another decoder after the same `rknninference`. The metas
//! are GStreamer's own, so their stock consumers (`objectdetectionoverlay`, trackers) read them
//! too.
//!
//! `mediad` links this crate and registers the elements with [`register_static`]; the `cdylib`
//! is the same elements for `gst-launch-1.0` on a board.

#![cfg(any(target_os = "linux", feature = "gstreamer"))]

mod rknninference;
mod yolotensordec;

use gst::glib;
pub use gstreamer as gst;

/// Register the elements for this process, without a plugin file.
pub fn register_static() -> Result<(), glib::BoolError> {
    rknninference::register(None)?;
    yolotensordec::register(None)
}

fn plugin_init(plugin: &gst::Plugin) -> Result<(), glib::BoolError> {
    rknninference::register(Some(plugin))?;
    yolotensordec::register(Some(plugin))
}

gst::plugin_define!(
    microduckvision,
    env!("CARGO_PKG_DESCRIPTION"),
    plugin_init,
    env!("CARGO_PKG_VERSION"),
    "Apache 2.0",
    env!("CARGO_PKG_NAME"),
    env!("CARGO_PKG_NAME"),
    "https://github.com/pollen-robotics/microduck"
);
