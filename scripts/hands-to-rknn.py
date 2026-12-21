"""MediaPipe's hand models → INT8 `.rknn` for the RK3566 NPU: what `pollen-robotics/microduck-hand-detector` holds.

    python scripts/hands-to-rknn.py --calibration DIR [DIR ...] --out OUT

Downloads Google's `palm_detection_lite.tflite` and `hand_landmark_lite.tflite` (Apache 2.0), turns
them into ONNX with tf2onnx, puts an NCHW input in front (rknn-toolkit2 reads every ONNX input as
NCHW; tf2onnx keeps TFLite's NHWC), and quantises each for `rk3566` with mean 0 / std 255, so the
robot feeds them bytes. Writes `hand_palm.rknn` and `hand_landmarks.rknn` into OUT — the names
`robotd_params::DETECTORS` expects — and publishing them is `hf upload` plus a version tag.

**Linux only, two interpreters.** rknn-toolkit2 publishes manylinux wheels for cp310–cp312 and
refuses `.tflite` on arm64; tf2onnx needs TensorFlow, whose NumPy fights the toolkit's. On a Mac, in
Colima's aarch64 VM, with TensorFlow in a venv of its own (`/opt/tf`). Colima shares the home folder
only, so run it from a checkout under it:

    docker run --rm -v "$PWD":/work -w /work python:3.12-slim bash -c '
      apt-get update -qq && apt-get install -y -qq libgl1 libglib2.0-0 >/dev/null
      python -m venv /opt/tf && /opt/tf/bin/pip install -q tf2onnx tensorflow
      pip install -q "rknn-toolkit2==2.3.2" pillow "setuptools<81" "onnx==1.16.1" "numpy<2"
      python scripts/hands-to-rknn.py --calibration frames/ --out out/'

**Calibration is where a small hand is lost or kept.** Give it JPEGs from a duck's own camera —
people near it, hands in some — and photos of hands. The palm detector is calibrated on whole
frames letterboxed to 192 (KL divergence, which kept a few more small hands than `normal` on a
duck's frames); the landmark model on crops round hands. A crop needs a hand found first, so
landmark calibration uses the float palm model through onnxruntime; frames with no hand found give
it nothing, and a set with none at all is refused.

The decode, the crop and the landmarks are `duck-detect/src/hands.rs`; what each step does to the
numbers there must agree with what is done to the pictures here. In particular the crop pads with
black, not the letterbox grey.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

MODELS = "https://storage.googleapis.com/mediapipe-assets/{}.tflite"
PALM, LANDMARKS = "palm_detection_lite", "hand_landmark_lite"
PALM_INPUT, LANDMARK_INPUT = 192, 224
TF_PYTHON = "/opt/tf/bin/python"


def fetch(name: str, into: Path) -> Path:
    path = into / f"{name}.tflite"
    urllib.request.urlretrieve(MODELS.format(name), path)
    return path


def to_onnx(tflite: Path) -> Path:
    """tflite → ONNX, then an NCHW input in front of the NHWC one."""
    import onnx
    from onnx import TensorProto, helper

    out = tflite.with_suffix(".onnx")
    subprocess.run(
        [TF_PYTHON, "-m", "tf2onnx.convert", "--tflite", str(tflite), "--output", str(out), "--opset", "13"],
        check=True,
    )
    model = onnx.load(out)
    old = model.graph.input[0]
    _, h, w, c = (d.dim_value for d in old.type.tensor_type.shape.dim)
    new = helper.make_tensor_value_info("image", TensorProto.FLOAT, [1, c, h, w])
    model.graph.node.insert(0, helper.make_node("Transpose", ["image"], [old.name], perm=[0, 2, 3, 1]))
    model.graph.input.remove(old)
    model.graph.input.insert(0, new)
    onnx.checker.check_model(model)
    onnx.save(model, out)
    return out


def letterbox(image: Image.Image, size: int) -> Image.Image:
    """Scale to fit and pad black: the palm detector's input, resized properly (the robot averages)."""
    scale = min(size / image.width, size / image.height)
    w, h = max(1, round(image.width * scale)), max(1, round(image.height * scale))
    canvas = Image.new("RGB", (size, size))
    canvas.paste(image.resize((w, h)), ((size - w) // 2, (size - h) // 2))
    return canvas


def anchors() -> np.ndarray:
    out = []
    for stride, per in ((8, 2), (16, 6)):
        grid = PALM_INPUT // stride
        for y in range(grid):
            for x in range(grid):
                out += [((x + 0.5) / grid, (y + 0.5) / grid)] * per
    return np.array(out, np.float32)


def hand_crops(image: Image.Image, session, anchor: np.ndarray) -> list[Image.Image]:
    """The landmark model's crops for the palms the float palm model finds: `Crop::around_palm`."""
    box = letterbox(image, PALM_INPUT)
    scale = min(PALM_INPUT / image.width, PALM_INPUT / image.height)
    pad_x = (PALM_INPUT - round(image.width * scale)) // 2
    pad_y = (PALM_INPUT - round(image.height * scale)) // 2
    x = (np.asarray(box, np.float32) / 255.0).transpose(2, 0, 1)[None]
    reg, cls = session.run(None, {"image": x})
    reg, score = reg.reshape(-1, 18), 1 / (1 + np.exp(-np.clip(cls.reshape(-1), -100, 100)))
    crops = []
    for i in np.argsort(-score)[:2]:
        if score[i] < 0.5:
            break
        r = reg[i] / PALM_INPUT
        ax, ay = anchor[i]
        to = lambda u, v: ((u * PALM_INPUT - pad_x) / scale, (v * PALM_INPUT - pad_y) / scale)  # noqa: E731
        cx, cy = to(r[0] + ax, r[1] + ay)
        w, h = r[2] * PALM_INPUT / scale, r[3] * PALM_INPUT / scale
        (wx, wy), (mx, my) = to(r[4] + ax, r[5] + ay), to(r[8] + ax, r[9] + ay)
        angle = math.pi / 2 - math.atan2(-(my - wy), mx - wx)
        cx, cy = cx + 0.5 * h * math.sin(angle), cy - 0.5 * h * math.cos(angle)
        side = max(w, h) * 2.6
        crops.append(turned_crop(image, (cx, cy), side, angle))
    return crops


def turned_crop(image: Image.Image, centre, side: float, angle: float) -> Image.Image:
    src = np.asarray(image, np.uint8)
    u = (np.arange(LANDMARK_INPUT) + 0.5) / LANDMARK_INPUT - 0.5
    uu, vv = np.meshgrid(u, u)
    c, s = math.cos(angle), math.sin(angle)
    fx = np.floor(centre[0] + side * (uu * c - vv * s)).astype(int)
    fy = np.floor(centre[1] + side * (uu * s + vv * c)).astype(int)
    ok = (fx >= 0) & (fy >= 0) & (fx < src.shape[1]) & (fy < src.shape[0])
    out = np.zeros((LANDMARK_INPUT, LANDMARK_INPUT, 3), np.uint8)
    out[ok] = src[fy[ok], fx[ok]]
    return Image.fromarray(out)


def build(onnx_path: Path, listing: Path, algorithm: str, out: Path) -> None:
    from rknn.api import RKNN

    rknn = RKNN(verbose=False)
    rknn.config(
        mean_values=[[0, 0, 0]],
        std_values=[[255, 255, 255]],
        target_platform="rk3566",
        quantized_algorithm=algorithm,
    )
    if rknn.load_onnx(model=str(onnx_path)) != 0:
        sys.exit(f"rknn: cannot load {onnx_path}")
    if rknn.build(do_quantization=True, dataset=str(listing)) != 0:
        sys.exit(f"rknn: cannot build {onnx_path}")
    if rknn.export_rknn(str(out)) != 0:
        sys.exit(f"rknn: cannot write {out}")
    rknn.release()
    print(f"wrote {out}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--calibration", nargs="+", type=Path, required=True, help="directories of JPEGs")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=150, help="calibration frames at most")
    args = parser.parse_args()

    import onnxruntime

    frames = sorted(p for d in args.calibration for p in d.rglob("*.jpg"))
    if not frames:
        sys.exit("no calibration JPEGs")
    step = max(1, len(frames) // args.count)
    frames = frames[::step][: args.count]
    args.out.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        palm_onnx = to_onnx(fetch(PALM, work))
        marks_onnx = to_onnx(fetch(LANDMARKS, work))
        session = onnxruntime.InferenceSession(str(palm_onnx))
        anchor = anchors()

        palm_list, marks_list = [], []
        for i, path in enumerate(frames):
            image = Image.open(path).convert("RGB")
            p = work / f"palm_{i:04d}.jpg"
            letterbox(image, PALM_INPUT).save(p, quality=95)
            palm_list.append(str(p))
            for j, crop in enumerate(hand_crops(image, session, anchor)):
                p = work / f"hand_{i:04d}_{j}.jpg"
                crop.save(p, quality=95)
                marks_list.append(str(p))
        if not marks_list:
            sys.exit("no hand found in any calibration frame: the landmark model has nothing to calibrate on")
        print(f"calibration: {len(palm_list)} frames, {len(marks_list)} hand crops")
        (work / "palm.txt").write_text("\n".join(palm_list) + "\n")
        (work / "hands.txt").write_text("\n".join(marks_list) + "\n")

        build(palm_onnx, work / "palm.txt", "kl_divergence", args.out / "hand_palm.rknn")
        build(marks_onnx, work / "hands.txt", "normal", args.out / "hand_landmarks.rknn")


if __name__ == "__main__":
    main()
