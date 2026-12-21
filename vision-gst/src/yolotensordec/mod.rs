use gst::glib;
use gst::prelude::*;
use gstreamer as gst;

mod imp;

glib::wrapper! {
    pub struct YoloTensorDec(ObjectSubclass<imp::YoloTensorDec>)
        @extends gstreamer_base::BaseTransform, gst::Element, gst::Object;
}

pub(crate) fn register(plugin: Option<&gst::Plugin>) -> Result<(), glib::BoolError> {
    gst::Element::register(
        plugin,
        "yolotensordec",
        gst::Rank::NONE,
        YoloTensorDec::static_type(),
    )
}
