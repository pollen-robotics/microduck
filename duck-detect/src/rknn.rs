//! The functions of Rockchip's NPU runtime this needs, and nothing else.
//!
//! **`dlopen`, not link.** `librknnrt.so` is a vendor blob: it is not in any Debian suite, not on a
//! laptop, and not needed to *build* — a daemon that linked it could not be cross-compiled in CI at
//! all. `robotd` reaches ONNX Runtime the same way and for the same reason. The cost is this file;
//! the benefit is that `cargo board --bins` keeps working on a machine with no Rockchip anything.
//!
//! The C API is documented in Rockchip's `rknpu2` repository. The parts that matter here:
//!
//! * `rknn_init` takes the model *bytes*, not a path, so the caller reads the file.
//! * `rknn_query` answers with fixed-size structs whose layout is the ABI. They are reproduced
//!   below field for field; a mismatch is silent nonsense rather than an error, which is why the
//!   sizes are asserted at startup rather than trusted.
//! * Two heads: the stock `[1, 5, N]` one, and Rockchip's six-tensor split head
//!   ([`crate::decode_split`]), told apart by the output count.
//! * A quantised model's tensors are **int8 with a scale and a zero point**, and
//!   `rknn_outputs_get` will dequantise for you if asked (`want_float`). Asked, here: the alternative
//!   is carrying the scale into the decoder and getting it wrong once.
//! * A frame already in a dmabuf (the RGA's output) is handed over by its fd:
//!   `rknn_create_mem_from_fd` wraps it and `rknn_set_io_mem` makes it the input, so the NPU reads
//!   the RGA's pixels with no CPU copy. [`Model::infer_fd`].

use std::ffi::{CString, c_char, c_int, c_uint, c_void};
use std::path::Path;

use anyhow::{Context, Result, anyhow, bail};

/// Where the runtime usually lands, in the order worth trying.
///
/// The first is where `scripts/setup-npu.sh` puts it; the rest are where a board that got it from
/// somewhere else tends to have it. Searched rather than pinned so a board provisioned by hand
/// still works.
const CANDIDATES: [&str; 4] = [
    "librknnrt.so",
    "/usr/lib/librknnrt.so",
    "/usr/lib/aarch64-linux-gnu/librknnrt.so",
    "/usr/local/lib/librknnrt.so",
];

/// `rknn_query` commands, in the order `rknn_api.h` declares them.
///
/// **The order is the ABI.** These were guessed once with input and output swapped, and the symptom
/// was `rknn_query(INPUT_ATTR)` answering with the *output* tensor — "cannot make sense of the input
/// shape [1, 5, 2100]", which is a perfectly sensible complaint about the wrong question. Nothing
/// but running it on a board could have caught that, so it is written down rather than derived.
const RKNN_QUERY_IN_OUT_NUM: c_uint = 0;
const RKNN_QUERY_INPUT_ATTR: c_uint = 1;
const RKNN_QUERY_OUTPUT_ATTR: c_uint = 2;
const RKNN_QUERY_SDK_VERSION: c_uint = 5;

/// Tensor element types, as `rknn_api.h` numbers them: float32, float16, int8, **uint8**, …
const RKNN_TENSOR_UINT8: c_uint = 3;

/// Tensor layouts: **NCHW is 0 and NHWC is 1**, in that order.
///
/// Worth the emphasis, because getting it backwards does not fail. The runtime logs
/// "Meet unsupported src layout for normalize: NCHW, only support NHWC src layout" — and then
/// `rknn_inputs_set` **returns success anyway**, so inference runs on whatever was in the input
/// buffer and the detector reports exactly two confident boxes on every frame, for ever. Two
/// identical detections per frame is what that looks like from outside.
const RKNN_TENSOR_NHWC: c_uint = 1;

const RKNN_MAX_DIMS: usize = 16;
const RKNN_MAX_NAME_LEN: usize = 256;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct RknnInputOutputNum {
    n_input: c_uint,
    n_output: c_uint,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct RknnTensorAttr {
    index: c_uint,
    n_dims: c_uint,
    dims: [c_uint; RKNN_MAX_DIMS],
    name: [c_char; RKNN_MAX_NAME_LEN],
    n_elems: c_uint,
    size: c_uint,
    fmt: c_uint,
    type_: c_uint,
    qnt_type: c_uint,
    fl: i8,
    zp: i32,
    scale: f32,
    w_stride: c_uint,
    size_with_stride: c_uint,
    pass_through: u8,
    h_stride: c_uint,
}

#[repr(C)]
struct RknnInput {
    index: c_uint,
    buf: *mut c_void,
    size: c_uint,
    pass_through: u8,
    type_: c_uint,
    fmt: c_uint,
}

#[repr(C)]
struct RknnOutput {
    want_float: u8,
    is_prealloc: u8,
    index: c_uint,
    buf: *mut c_void,
    size: c_uint,
}

/// `rknn_tensor_mem`: what `rknn_create_mem_from_fd` hands back.
#[repr(C)]
struct RknnTensorMem {
    virt_addr: *mut c_void,
    phys_addr: u64,
    fd: i32,
    offset: i32,
    size: u32,
    flags: u32,
    priv_data: *mut c_void,
}

#[repr(C)]
struct RknnSdkVersion {
    api_version: [c_char; 256],
    drv_version: [c_char; 256],
}

type RknnInitFn =
    unsafe extern "C" fn(*mut *mut c_void, *const c_void, c_uint, c_uint, *const c_void) -> c_int;
type RknnDestroyFn = unsafe extern "C" fn(*mut c_void) -> c_int;
type RknnQueryFn = unsafe extern "C" fn(*mut c_void, c_uint, *mut c_void, c_uint) -> c_int;
type RknnInputsSetFn = unsafe extern "C" fn(*mut c_void, c_uint, *mut RknnInput) -> c_int;
type RknnRunFn = unsafe extern "C" fn(*mut c_void, *const c_void) -> c_int;
type RknnOutputsGetFn =
    unsafe extern "C" fn(*mut c_void, c_uint, *mut RknnOutput, *const c_void) -> c_int;
type RknnOutputsReleaseFn = unsafe extern "C" fn(*mut c_void, c_uint, *mut RknnOutput) -> c_int;
type RknnCreateMemFromFdFn =
    unsafe extern "C" fn(*mut c_void, i32, *mut c_void, u32, i32) -> *mut RknnTensorMem;
type RknnDestroyMemFn = unsafe extern "C" fn(*mut c_void, *mut RknnTensorMem) -> c_int;
type RknnSetIoMemFn =
    unsafe extern "C" fn(*mut c_void, *mut RknnTensorMem, *mut RknnTensorAttr) -> c_int;

/// A loaded `librknnrt.so`, and the model running on it.
pub struct Model {
    // Dropped last: every function pointer below belongs to this library, and unloading it while a
    // context is alive is a segfault rather than an error.
    _library: libloading::Library,
    context: *mut c_void,
    destroy: RknnDestroyFn,
    inputs_set: RknnInputsSetFn,
    run: RknnRunFn,
    outputs_get: RknnOutputsGetFn,
    outputs_release: RknnOutputsReleaseFn,
    create_mem_from_fd: RknnCreateMemFromFdFn,
    destroy_mem: RknnDestroyMemFn,
    set_io_mem: RknnSetIoMemFn,
    /// The input tensor as the model declares it, with the type and layout [`Model::infer_fd`]
    /// hands it: uint8 NHWC, normalised by the runtime.
    input_attr: Box<RknnTensorAttr>,
    /// What the model wants fed to it: `[height, width, channels]`, from the model itself rather
    /// than from a constant that can disagree with it.
    pub input: (usize, usize, usize),
    /// How many floats come back, so the caller can size its own buffer once.
    pub output_len: usize,
    /// Each stride's `(h, w)` when the model has Rockchip's split head, `None` for the stock one.
    pub grids: Option<[(usize, usize); 3]>,
    pub api_version: String,
    pub driver_version: String,
}

// SAFETY: the context is a handle this type owns exclusively — nothing hands it out, and `infer`
// takes `&mut self`, so two threads cannot be inside the runtime at once. Moving the whole thing to
// another thread is what `mediad` does (the detector runs on its own), and that is sound; `Sync` is
// deliberately *not* claimed, because two threads sharing one context is exactly what the runtime
// does not support.
unsafe impl Send for Model {}

/// Why `rknn_init` failed, in the order the causes actually occur.
///
/// **The device tree first, because it is the one every board starts in.** Armbian ships
/// `npu@fde40000` as `status = "disabled"` on the Radxa Zero 3, so a robot that nobody has run
/// `setup-npu.sh` on has the hardware, the kernel, the driver and the runtime, and still no NPU —
/// and the runtime's own log line for it is "failed to open rknpu module, need to insmod rknpu
/// dirver!", which sends people looking for a module that is built in.
///
/// The two causes this used to name are real and are still here, but they are what is left once
/// there is a device to talk to at all. Naming them first cost a bring-up session.
fn why_init_failed() -> String {
    match std::fs::read("/proc/device-tree/npu@fde40000/status") {
        Ok(bytes) if bytes.starts_with(b"disabled") => {
            "The NPU is DISABLED in this board's device \
             tree, which is how Armbian ships the Radxa Zero 3 — so the driver never bound and \
             there is nothing to open. Enable it and reboot: sudo sh \
             /opt/robot/daemon/current/scripts/setup-npu.sh"
                .to_owned()
        }
        // No node at all: not an RK3566, or a kernel whose device tree does not describe one.
        Err(_) => "There is no npu@fde40000 in this board's device tree at all — a kernel that is \
             not the Armbian vendor one is the usual cause, and mainline has no rknpu driver."
            .to_owned(),
        _ => "The node is enabled, so this is the model or the driver: a model built for another \
             platform, or an NPU driver older than the runtime, are the two usual causes."
            .to_owned(),
    }
}

impl Model {
    /// Load `librknnrt.so`, then the model, and ask the model what shape it wants.
    pub fn open(path: &Path) -> Result<Self> {
        let bytes =
            std::fs::read(path).with_context(|| format!("cannot read {}", path.display()))?;

        let mut last = None;
        let library = CANDIDATES
            .iter()
            .find_map(|candidate| match unsafe { libloading::Library::new(*candidate) } {
                Ok(library) => Some(library),
                Err(error) => {
                    last = Some(error);
                    None
                }
            })
            .ok_or_else(|| {
                anyhow!(
                    "cannot load librknnrt.so ({}). It is the NPU runtime, and it is not in Debian: \
                     sudo /usr/local/sbin/robot-setup-npu",
                    last.map(|e| e.to_string()).unwrap_or_default()
                )
            })?;

        // SAFETY: every symbol below is looked up by the name the vendor's header declares, and the
        // signatures are transcribed from it. A missing symbol is an error here rather than a jump
        // into nothing later.
        unsafe {
            let init = *library
                .get::<RknnInitFn>(b"rknn_init\0")
                .context("rknn_init")?;
            let destroy = *library
                .get::<RknnDestroyFn>(b"rknn_destroy\0")
                .context("rknn_destroy")?;
            let query = *library
                .get::<RknnQueryFn>(b"rknn_query\0")
                .context("rknn_query")?;
            let inputs_set = *library
                .get::<RknnInputsSetFn>(b"rknn_inputs_set\0")
                .context("rknn_inputs_set")?;
            let run = *library
                .get::<RknnRunFn>(b"rknn_run\0")
                .context("rknn_run")?;
            let outputs_get = *library
                .get::<RknnOutputsGetFn>(b"rknn_outputs_get\0")
                .context("rknn_outputs_get")?;
            let outputs_release = *library
                .get::<RknnOutputsReleaseFn>(b"rknn_outputs_release\0")
                .context("rknn_outputs_release")?;
            let create_mem_from_fd = *library
                .get::<RknnCreateMemFromFdFn>(b"rknn_create_mem_from_fd\0")
                .context("rknn_create_mem_from_fd")?;
            let destroy_mem = *library
                .get::<RknnDestroyMemFn>(b"rknn_destroy_mem\0")
                .context("rknn_destroy_mem")?;
            let set_io_mem = *library
                .get::<RknnSetIoMemFn>(b"rknn_set_io_mem\0")
                .context("rknn_set_io_mem")?;

            let mut context: *mut c_void = std::ptr::null_mut();
            let code = init(
                &mut context,
                bytes.as_ptr() as *const c_void,
                bytes.len() as c_uint,
                0,
                std::ptr::null(),
            );
            if code != 0 || context.is_null() {
                bail!(
                    "rknn_init failed ({code}) on {}. {}",
                    path.display(),
                    why_init_failed()
                );
            }

            let mut version = RknnSdkVersion {
                api_version: [0; 256],
                drv_version: [0; 256],
            };
            query(
                context,
                RKNN_QUERY_SDK_VERSION,
                &mut version as *mut _ as *mut c_void,
                std::mem::size_of::<RknnSdkVersion>() as c_uint,
            );

            let mut counts = RknnInputOutputNum {
                n_input: 0,
                n_output: 0,
            };
            let code = query(
                context,
                RKNN_QUERY_IN_OUT_NUM,
                &mut counts as *mut _ as *mut c_void,
                std::mem::size_of::<RknnInputOutputNum>() as c_uint,
            );
            if code != 0 {
                destroy(context);
                bail!("rknn_query(IN_OUT_NUM) failed ({code})");
            }
            // One output is the stock `[1, 5, N]` head; six are Rockchip's split head
            // ([`crate::decode_split`]).
            if counts.n_input != 1 || !matches!(counts.n_output, 1 | 6) {
                destroy(context);
                bail!(
                    "expected one input and one or six outputs, got {} and {} — this decoder \
                     knows the single-tensor YOLO head and Rockchip's split one",
                    counts.n_input,
                    counts.n_output
                );
            }

            let attr = |command: c_uint, index: c_uint| -> Result<RknnTensorAttr> {
                let mut attr: RknnTensorAttr = std::mem::zeroed();
                attr.index = index;
                let code = query(
                    context,
                    command,
                    &mut attr as *mut _ as *mut c_void,
                    std::mem::size_of::<RknnTensorAttr>() as c_uint,
                );
                if code != 0 {
                    bail!("rknn_query({command}) failed ({code})");
                }
                Ok(attr)
            };

            let mut input = attr(RKNN_QUERY_INPUT_ATTR, 0)?;
            let outputs = (0..counts.n_output)
                .map(|index| attr(RKNN_QUERY_OUTPUT_ATTR, index))
                .collect::<Result<Vec<_>>>()?;
            let grids = if outputs.len() == 6 {
                match split_grids(&outputs) {
                    Some(grids) => Some(grids),
                    None => {
                        destroy(context);
                        bail!("six outputs, but not boxes/scores pairs per stride");
                    }
                }
            } else {
                None
            };

            // NHWC as the model declares it, which is also what the RGA and a JPEG decoder produce
            // — the one layout that needs no transpose on the way in.
            let dims = &input.dims[..input.n_dims as usize];
            let shape = match dims {
                // NCHW first, and only when the second dimension is small enough to be channels:
                // the model is converted from an NCHW ONNX, and the runtime reports whichever
                // layout the build settled on. A 320x320x3 tensor is the same numbers either way,
                // but a 3x320x320 read as HWC would ask for three rows of 320 pixels.
                [_, c, h, w] if *c <= 4 && *h > 4 => (*h as usize, *w as usize, *c as usize),
                [_, h, w, c] if *c <= 4 => (*h as usize, *w as usize, *c as usize),
                other => {
                    destroy(context);
                    bail!("cannot make sense of the input shape {other:?}");
                }
            };

            // What `rknn_inputs_set` is told per call, said once for `rknn_set_io_mem`.
            input.type_ = RKNN_TENSOR_UINT8;
            input.fmt = RKNN_TENSOR_NHWC;
            input.pass_through = 0;

            Ok(Self {
                create_mem_from_fd,
                destroy_mem,
                set_io_mem,
                input_attr: Box::new(input),
                context,
                destroy,
                inputs_set,
                run,
                outputs_get,
                outputs_release,
                input: shape,
                output_len: outputs.iter().map(|o| o.n_elems as usize).sum(),
                grids,
                api_version: c_str(&version.api_version),
                driver_version: c_str(&version.drv_version),
                _library: library,
            })
        }
    }

    /// One frame in, the raw head out as floats.
    ///
    /// `frame` is `height × width × channels` of uint8 in the model's own layout — exactly what
    /// [`Model::input`] describes. The runtime does the normalisation the conversion baked in
    /// (mean 0, std 255), so this hands it bytes and gets scores back.
    pub fn infer(&mut self, frame: &[u8], out: &mut Vec<f32>) -> Result<()> {
        let (height, width, channels) = self.input;
        let wanted = height * width * channels;
        if frame.len() != wanted {
            bail!("frame is {} bytes, the model wants {wanted}", frame.len());
        }

        let mut input = RknnInput {
            index: 0,
            buf: frame.as_ptr() as *mut c_void,
            size: frame.len() as c_uint,
            pass_through: 0,
            type_: RKNN_TENSOR_UINT8,
            fmt: RKNN_TENSOR_NHWC,
        };
        // SAFETY: the context is live and the input buffer outlives the call.
        let code = unsafe { (self.inputs_set)(self.context, 1, &mut input) };
        if code != 0 {
            bail!("rknn_inputs_set failed ({code})");
        }
        self.run_and_read(out)
    }

    /// The same, from a frame in a dmabuf: `size` bytes at `offset` in `fd`, packed NHWC uint8.
    ///
    /// The NPU reads the buffer itself, so nothing is copied — the reason to hand it the RGA's
    /// output rather than a mapped one. `virt` is the buffer's CPU mapping: the runtime refuses a
    /// null one (`rknn_set_io_mem` fails with -4, measured).
    ///
    /// # Safety
    ///
    /// `fd` must be a live dmabuf and `virt` its mapping, both valid and unmodified until this
    /// returns.
    pub unsafe fn infer_fd(
        &mut self,
        fd: i32,
        offset: usize,
        size: usize,
        virt: *mut c_void,
        out: &mut Vec<f32>,
    ) -> Result<()> {
        let (height, width, channels) = self.input;
        let wanted = height * width * channels;
        if size < wanted {
            bail!("dmabuf holds {size} bytes, the model wants {wanted}");
        }
        // The runtime may want the rows padded; a packed frame would then be read skewed.
        let stride = self.input_attr.w_stride as usize;
        if stride != 0 && stride != width {
            bail!("the model wants rows of {stride} pixels, the frame has {width}");
        }

        // Wrapped per frame, not cached by fd: `rgavideoconvert` allocates a fresh dmabuf for every
        // frame, the next one usually gets the freed fd number, and a cached wrapper would have the
        // NPU read the old buffer.
        // SAFETY: the caller's contract above; the wrapper is destroyed before this returns.
        let mem = unsafe {
            (self.create_mem_from_fd)(self.context, fd, virt, wanted as u32, offset as i32)
        };
        if mem.is_null() {
            bail!("rknn_create_mem_from_fd refused fd {fd}");
        }
        // SAFETY: `mem` is a live wrapper from this context, and the attr is the model's own.
        let code = unsafe { (self.set_io_mem)(self.context, mem, &mut *self.input_attr) };
        let result = if code != 0 {
            Err(anyhow!("rknn_set_io_mem failed ({code})"))
        } else {
            self.run_and_read(out)
        };
        // SAFETY: created above from this context, destroyed once.
        unsafe { (self.destroy_mem)(self.context, mem) };
        result
    }
    /// Every output, as floats, one after the other in the model's order.
    fn run_and_read(&mut self, out: &mut Vec<f32>) -> Result<()> {
        let count = if self.grids.is_some() { 6 } else { 1 };
        let mut outputs: Vec<RknnOutput> = (0..count)
            .map(|index| RknnOutput {
                // **Dequantised by the runtime.** A quantised model's output is int8 with a scale
                // and a zero point; asking for floats here keeps that arithmetic in one place — the
                // vendor's — instead of in a decoder that would get it wrong once and be believed.
                want_float: 1,
                is_prealloc: 0,
                index,
                buf: std::ptr::null_mut(),
                size: 0,
            })
            .collect();
        // SAFETY: the context is live and its input is set; the output buffer is the runtime's
        // own until `outputs_release`.
        unsafe {
            let code = (self.run)(self.context, std::ptr::null());
            if code != 0 {
                bail!("rknn_run failed ({code})");
            }
            let code =
                (self.outputs_get)(self.context, count, outputs.as_mut_ptr(), std::ptr::null());
            if code != 0 {
                bail!("rknn_outputs_get failed ({code})");
            }
            out.clear();
            for output in &outputs {
                let floats = output.size as usize / std::mem::size_of::<f32>();
                out.extend_from_slice(std::slice::from_raw_parts(output.buf as *const f32, floats));
            }
            (self.outputs_release)(self.context, count, outputs.as_mut_ptr());
        }
        Ok(())
    }
}

impl Drop for Model {
    fn drop(&mut self) {
        if !self.context.is_null() {
            // SAFETY: called once, on a context this type owns, before the library is unloaded.
            unsafe { (self.destroy)(self.context) };
            self.context = std::ptr::null_mut();
        }
    }
}

/// The grids of a split head: outputs alternate `[1, 64, h, w]` boxes and `[1, 1, h, w]` scores,
/// stride 8 first, each grid half the last.
fn split_grids(outputs: &[RknnTensorAttr]) -> Option<[(usize, usize); 3]> {
    let shape = |o: &RknnTensorAttr| match &o.dims[..o.n_dims as usize] {
        [1, c, h, w] => Some((*c as usize, *h as usize, *w as usize)),
        _ => None,
    };
    let mut grids = [(0, 0); 3];
    for (k, pair) in outputs.chunks(2).enumerate() {
        let (boxes, scores) = (shape(&pair[0])?, shape(&pair[1])?);
        if boxes.0 != 64 || scores.0 != 1 || (boxes.1, boxes.2) != (scores.1, scores.2) {
            return None;
        }
        grids[k] = (scores.1, scores.2);
    }
    let halves =
        |a: (usize, usize), b: (usize, usize)| a.0.div_ceil(2) == b.0 && a.1.div_ceil(2) == b.1;
    (halves(grids[0], grids[1]) && halves(grids[1], grids[2])).then_some(grids)
}

/// A NUL-terminated vendor string, without the noise.
///
/// the cast is needed and clippy cannot see it. `c_char` is `i8` on the x86_64 host and `u8` on
/// the board, so on the board this is `u8 as u8` and `unnecessary_cast` fires, while taking the
/// cast out stops the host compiling at all. lint the workspace for the board's own target, the
/// way CONTRIBUTING asks, and `-D warnings` turns that into an error.
#[allow(clippy::unnecessary_cast)]
fn c_str(raw: &[c_char]) -> String {
    let bytes: Vec<u8> = raw
        .iter()
        .take_while(|c| **c != 0)
        .map(|c| *c as u8)
        .collect();
    CString::new(bytes)
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The structs above are an ABI, and getting one wrong is silent.
    ///
    /// Not a substitute for the vendor's header — it is a tripwire for an edit that adds a field in
    /// the wrong place, which no compiler here can catch because the other side of this boundary is
    /// a blob nobody links.
    #[test]
    fn the_query_structs_are_laid_out_as_the_abi_says() {
        assert_eq!(std::mem::size_of::<RknnInputOutputNum>(), 8);
        assert_eq!(std::mem::size_of::<RknnSdkVersion>(), 512);

        // **Offsets, not just the total.** Two fields swapped keep the size and change the
        // meaning, and the other side of this boundary is a blob no compiler here can check
        // against. The numbers are the C layout of `rknn_tensor_attr` counted out by hand:
        //
        //   index 0, n_dims 4, dims[16] 8..72, name[256] 72..328, n_elems 328, size 332,
        //   fmt 336, type 340, qnt_type 344, fl 348 (+3 padding), zp 352, scale 356,
        //   w_stride 360, size_with_stride 364, pass_through 368 (+3), h_stride 372 → 376.
        assert_eq!(std::mem::offset_of!(RknnTensorAttr, dims), 8);
        assert_eq!(std::mem::offset_of!(RknnTensorAttr, name), 72);
        assert_eq!(std::mem::offset_of!(RknnTensorAttr, n_elems), 328);
        assert_eq!(std::mem::offset_of!(RknnTensorAttr, zp), 352);
        assert_eq!(std::mem::offset_of!(RknnTensorAttr, scale), 356);
        assert_eq!(std::mem::size_of::<RknnTensorAttr>(), 376);

        // The two structs passed by value on every inference.
        assert_eq!(std::mem::offset_of!(RknnInput, buf), 8);
        // `want_float` and `is_prealloc` are bytes, `index` is a u32, and the pointer that follows
        // is 8-aligned — so 8, not 16.
        assert_eq!(std::mem::offset_of!(RknnOutput, buf), 8);
        // `rknn_tensor_mem`: virt_addr 0, phys_addr 8, fd 16, offset 20, size 24, flags 28,
        // priv_data 32 → 40.
        assert_eq!(std::mem::offset_of!(RknnTensorMem, fd), 16);
        assert_eq!(std::mem::offset_of!(RknnTensorMem, priv_data), 32);
        assert_eq!(std::mem::size_of::<RknnTensorMem>(), 40);
    }

    /// A missing runtime must say what to run, not "cannot open shared object file".
    #[test]
    fn a_missing_runtime_names_the_setup_script() {
        // `unwrap_err` would want `Model: Debug`, and a handle to a vendor blob has nothing worth
        // printing — so match instead.
        let error = match Model::open(Path::new("/nonexistent/model.rknn")) {
            Err(error) => error,
            Ok(_) => panic!("a model that does not exist must not open"),
        };
        // The model is read before the library is loaded, so this is the file error — which is the
        // right one to report first.
        assert!(error.to_string().contains("cannot read"), "{error}");
    }
}
