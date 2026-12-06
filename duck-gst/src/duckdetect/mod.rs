use gst::glib;
use gst::prelude::*;
use gst::subclass::prelude::*;
use gstreamer as gst;

mod imp;

/// One look: what the detector found in one frame.
#[derive(Debug, Clone)]
pub struct Look {
    /// The frame the boxes are in: the element's input, e.g. 320x180.
    pub width: u32,
    pub height: u32,
    pub found: Vec<duck_detect::Detection>,
    /// Inference plus decode, in milliseconds.
    pub took_ms: f64,
    /// Whether the NPU read the frame by fd (no copy) rather than from a mapped buffer.
    pub zero_copy: bool,
}

/// Called on the streaming thread after every look. Keep it short: the next frame waits.
pub type OnLook = Box<dyn Fn(Look) + Send + Sync>;

glib::wrapper! {
    pub struct DuckDetect(ObjectSubclass<imp::DuckDetect>)
        @extends gstreamer_base::BaseTransform, gst::Element, gst::Object;
}

impl DuckDetect {
    /// Where the looks go. A Rust callback rather than bus messages: `mediad`'s bus thread
    /// logs errors, and a detector at 20 Hz would be the bulk of what it reads.
    pub fn set_on_look(&self, on_look: OnLook) {
        *self.imp().on_look.lock().unwrap() = Some(on_look);
    }
}

pub(crate) fn register(plugin: Option<&gst::Plugin>) -> Result<(), glib::BoolError> {
    gst::Element::register(
        plugin,
        "duckdetect",
        gst::Rank::NONE,
        DuckDetect::static_type(),
    )
}
