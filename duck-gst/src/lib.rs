//! Microduck's GStreamer elements.
//!
//! `duckdetect` runs a detector on the NPU over the frames passing through it:
//!
//! ```text
//! tee. ! queue leaky=downstream max-size-buffers=1 ! videorate drop-only=true max-rate=10
//!      ! rgavideoconvert output-memory=dmabuf ! video/x-raw(memory:DMABuf),format=RGB,width=320,height=180
//!      ! duckdetect model=duck_detect-320x180.rknn ! fakesink sync=false
//! ```
//!
//! The 2D engine scales and converts, the NPU reads its output by fd, and the CPU touches no
//! pixel. The model takes the camera's aspect with its letterbox inside the graph
//! (`pad_onnx.py` in pollen-robotics/duck_detector), because the RGA cannot pad.
//!
//! `mediad` links this crate and registers the elements with [`register_static`]; the `cdylib`
//! is the same elements for `gst-launch-1.0` on a board.

#![cfg(any(target_os = "linux", feature = "gstreamer"))]

mod duckdetect;

pub use duckdetect::{DuckDetect, Look, OnLook};

use gst::glib;
pub use gstreamer as gst;

/// Register the elements for this process, without a plugin file.
pub fn register_static() -> Result<(), glib::BoolError> {
    duckdetect::register(None)
}

fn plugin_init(plugin: &gst::Plugin) -> Result<(), glib::BoolError> {
    duckdetect::register(Some(plugin))
}

gst::plugin_define!(
    duckgst,
    env!("CARGO_PKG_DESCRIPTION"),
    plugin_init,
    env!("CARGO_PKG_VERSION"),
    "Apache 2.0",
    env!("CARGO_PKG_NAME"),
    env!("CARGO_PKG_NAME"),
    "https://github.com/pollen-robotics/microduck"
);
