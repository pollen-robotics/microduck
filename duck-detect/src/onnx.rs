//! The same detector on the CPU, for a board whose NPU is switched off.
//!
//! **Why this exists at all.** The RK3566 has an NPU, the vendor kernel has the driver — and on
//! this board the device tree ships `npu@fde40000` as `disabled`, with the only overlay Armbian
//! offers being one that disables it further. Enabling it is an overlay and a reboot, which is a
//! decision about somebody's robot rather than a detail of a detector. So the detector runs on four
//! A55 cores until that happens, and moves to the NPU by changing one config value.
//!
//! ONNX Runtime is already on every provisioned board — `setup-board.sh` installs it for robotd's
//! policies — and `ort` dlopens it, so this costs no new dependency on the robot.

use std::path::Path;

use anyhow::{Context, Result, bail};
use ort::session::{Session, builder::GraphOptimizationLevel};
use ort::value::Tensor;

/// A model on the CPU: the YOLO detector by default, or any one-input RGB model given its own
/// normalisation ([`Model::open_with`] — `floor-bench` runs Navette's floor model this way).
pub struct Model {
    session: Session,
    /// The graph's input name, read from the graph (the detector's is `images`, the floor model's
    /// `input`).
    name: String,
    /// Per channel, RGB: `(byte - mean) / std`. The detector's export wants 0..1, so 0 and 255.
    mean: [f32; 3],
    std: [f32; 3],
    /// `[height, width, channels]`, as the graph declares it.
    pub input: (usize, usize, usize),
}

impl Model {
    pub fn open(path: &Path) -> Result<Self> {
        // **Two threads, not four.** The other two belong to `robotd`'s control loop and to
        // GStreamer; a detector that takes the whole SoC to find a duck 3 m away has taken
        // something more important than it gave.
        Self::open_with(path, 2, [0.0; 3], [255.0; 3])
    }

    /// `threads` intra-op threads, idle ones not spinning (an idle spinner burns the CPU the rest
    /// of the board needs, and Navette measured no gain from it on the CM4); `mean` / `std` per RGB
    /// channel, in byte units.
    pub fn open_with(path: &Path, threads: usize, mean: [f32; 3], std: [f32; 3]) -> Result<Self> {
        let session = Session::builder()
            .context("ort session builder")?
            .with_optimization_level(GraphOptimizationLevel::Level3)
            .context("ort optimisation level")?
            .with_intra_threads(threads)
            .context("ort threads")?
            .with_intra_op_spinning(false)
            .context("ort spinning")?
            .commit_from_file(path)
            .with_context(|| format!("cannot load {}", path.display()))?;

        // NCHW, as exported: [1, 3, H, W].
        let shape = session
            .inputs()
            .first()
            .and_then(|input| input.dtype().tensor_shape().map(|dims| dims.to_vec()))
            .unwrap_or_default();
        let input = match shape.as_slice() {
            [_, c, h, w] if *c == 3 => (*h as usize, *w as usize, *c as usize),
            other => bail!("expected a [1, 3, H, W] input, got {other:?}"),
        };
        let name = session
            .inputs()
            .first()
            .map(|input| input.name().to_owned())
            .unwrap_or_default();
        Ok(Self {
            session,
            name,
            mean,
            std,
            input,
        })
    }

    /// One RGB frame in (letterboxed, for the detector), the raw output out — the same layout the
    /// NPU path returns, so [`crate::decode`] does not care which one produced it.
    pub fn infer(&mut self, frame: &[u8], out: &mut Vec<f32>) -> Result<()> {
        let (height, width, channels) = self.input;
        if frame.len() != height * width * channels {
            bail!(
                "frame is {} bytes, the model wants {}",
                frame.len(),
                height * width * channels
            );
        }

        // HWC bytes to NCHW floats, normalised the way the export expects. The NPU runtime does
        // this itself from the mean/std baked into the .rknn; here it is ours to do.
        let mut planar = vec![0.0f32; frame.len()];
        for y in 0..height {
            for x in 0..width {
                for c in 0..channels {
                    planar[c * height * width + y * width + x] =
                        (frame[(y * width + x) * channels + c] as f32 - self.mean[c]) / self.std[c];
                }
            }
        }

        let tensor = Tensor::from_array((
            [1_usize, channels, height, width],
            planar.into_boxed_slice(),
        ))
        .context("building the input tensor")?;
        let outputs = self
            .session
            .run(ort::inputs![self.name.as_str() => tensor])
            .context("inference failed")?;
        let (_, data) = outputs[0]
            .try_extract_tensor::<f32>()
            .context("the output is not f32")?;
        out.clear();
        out.extend_from_slice(data);
        Ok(())
    }
}
