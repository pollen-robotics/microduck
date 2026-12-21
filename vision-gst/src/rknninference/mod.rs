use gst::glib;
use gst::prelude::*;
use gstreamer as gst;

mod imp;

glib::wrapper! {
    pub struct RknnInference(ObjectSubclass<imp::RknnInference>)
        @extends gstreamer_base::BaseTransform, gst::Element, gst::Object;
}

pub(crate) fn register(plugin: Option<&gst::Plugin>) -> Result<(), glib::BoolError> {
    gst::Element::register(
        plugin,
        "rknninference",
        gst::Rank::NONE,
        RknnInference::static_type(),
    )
}
