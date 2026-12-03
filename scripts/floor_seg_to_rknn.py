"""Navette's floor segmentation model, ONNX -> RKNN (INT8, rk3566), checked against the float model.

The model is Navette's (`SteveNguyen/reachy-mini-floor-seg-dev`, `v10c_crossdoor/floor.onnx`): LR-ASPP /
MobileNetV3-Small, input "input" 1x3x192x320 RGB with ImageNet normalisation, output "logits" 1x3x192x320.
Channels 0-1 are floor / not floor (softmax over those two, floor = channel 1), channel 2 is "under" (sigmoid:
floor with something low above it). Drivable = floor > 0.7 and under <= 0.5, Navette's cutoffs.

Quantisation is where a model that worked on a laptop stops working, so this does three things: builds the
INT8 model against real DVT frames, runs it on the toolkit's simulator, and compares its drivable mask with
the float model's (onnxruntime) on frames the calibration never saw. A conversion that builds and then calls
the whole room an obstacle is the failure worth catching here.

Preprocessing is Navette's: the frame resized to 320x192 (area filter, so a 16:9 DVT frame is squashed
slightly, as the Reachy Mini's are), RGB. The mean / std go into the RKNN config, so the robot feeds the
model uint8 RGB, NHWC.

Linux only (rknn-toolkit2's wheels are manylinux, cp310-cp312). On a Mac, in a container:

    docker run --rm -v "$PWD/scripts":/scripts:ro -v <model dir>:/model -v <frames root>:/frames:ro \
        -v duck-rknn-pip:/root/.cache/pip python:3.12-slim bash -c '
      apt-get update -qq && apt-get install -y -qq libgl1 libglib2.0-0 >/dev/null
      pip install -q "rknn-toolkit2==2.3.2" pillow onnxruntime "setuptools<81" "onnx==1.16.1"
      python -I /scripts/floor_seg_to_rknn.py /model/floor.onnx --frames /frames/<session> ...'
"""

from __future__ import annotations

import argparse
import random
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

W, H = 320, 192
MEAN = [123.675, 116.28, 103.53]  # ImageNet, RGB, in 0..255
STD = [58.395, 57.12, 57.375]
TARGET = "rk3566"
FLOOR_THR, UNDER_THR = 0.7, 0.5


def load(path: Path) -> np.ndarray:
    """uint8 RGB (H, W, 3) at the model's size, area-filtered as Navette's cv2.INTER_AREA."""
    return np.asarray(Image.open(path).convert("RGB").resize((W, H), Image.BOX))


def probs(z: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Logits (3, H, W) -> (floor prob, under prob), Navette's seg_probs."""
    z = z.astype(np.float64)
    floor = 1.0 / (1.0 + np.exp(z[0] - z[1]))
    under = 1.0 / (1.0 + np.exp(-z[2]))
    return floor, under


def drive(z: np.ndarray) -> np.ndarray:
    floor, under = probs(z)
    return (floor > FLOOR_THR) & (under <= UNDER_THR)


def iou(a: np.ndarray, b: np.ndarray) -> float:
    union = (a | b).sum()
    return 1.0 if union == 0 else float((a & b).sum() / union)


def overlay(img: np.ndarray, mask: np.ndarray) -> np.ndarray:
    out = img.astype(np.float32).copy()
    out[mask] = 0.45 * out[mask] + 0.55 * np.array([0, 220, 0])
    return out.astype(np.uint8)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("onnx", type=Path)
    p.add_argument("--frames", type=Path, nargs="+", required=True, help="session folders of .jpg frames")
    p.add_argument("--out", type=Path, help="the .rknn (default: beside the .onnx)")
    p.add_argument("--calib", type=int, default=100, help="frames for quantisation")
    p.add_argument("--check", type=int, default=60, help="held-out frames compared with the float model")
    p.add_argument("--report", type=Path, help="folder for side-by-side images (float | int8) of the worst frames")
    p.add_argument("--algorithm", default="normal", choices=["normal", "mmse", "kl_divergence"])
    p.add_argument("--fp16", action="store_true", help="no quantisation: the NPU runs it in fp16")
    a = p.parse_args()

    from rknn.api import RKNN
    import onnxruntime as ort

    frames = sorted(f for d in a.frames for f in d.glob("*.jpg"))
    if len(frames) < a.calib + a.check:
        print(f"{len(frames)} frames, need {a.calib + a.check}", file=sys.stderr)
        return 1
    random.Random(0).shuffle(frames)
    calib, check = frames[: a.calib], frames[a.calib : a.calib + a.check]
    out = a.out or a.onnx.with_suffix(".rknn")

    rknn = RKNN(verbose=False)
    with tempfile.TemporaryDirectory() as tmp:
        listing = Path(tmp) / "dataset.txt"
        paths = []
        for i, f in enumerate(calib):
            q = Path(tmp) / f"{i:04d}.png"
            Image.fromarray(load(f)).save(q)
            paths.append(str(q))
        listing.write_text("\n".join(paths) + "\n")

        rknn.config(mean_values=[MEAN], std_values=[STD], target_platform=TARGET,
                    quantized_algorithm=a.algorithm)
        if rknn.load_onnx(model=str(a.onnx), inputs=["input"], input_size_list=[[1, 3, H, W]]) != 0:
            print("load_onnx failed", file=sys.stderr)
            return 1
        if rknn.build(do_quantization=not a.fp16, dataset=str(listing)) != 0:
            print("build failed", file=sys.stderr)
            return 1
    if rknn.export_rknn(str(out)) != 0:
        print("export failed", file=sys.stderr)
        return 1
    kind = "fp16" if a.fp16 else f"int8 {a.algorithm}, {len(calib)} calibration frames"
    print(f"wrote {out} ({out.stat().st_size / 1e6:.2f} MB), {TARGET}, {kind}")

    if rknn.init_runtime() != 0:  # no target: the toolkit's simulator
        print("simulator init failed", file=sys.stderr)
        return 1
    sess = ort.InferenceSession(str(a.onnx), providers=["CPUExecutionProvider"])
    mean, std = np.array(MEAN, np.float32), np.array(STD, np.float32)

    rows = []
    for f in check:
        img = load(f)
        x = ((img.astype(np.float32) - mean) / std).transpose(2, 0, 1)[None].copy()
        zf = sess.run(None, {"input": x})[0][0]
        zq = np.asarray(rknn.inference(inputs=[img[None]], data_format="nhwc")[0])[0]
        df, dq = drive(zf), drive(zq)
        pf, pq = probs(zf)[0], probs(zq)[0]
        rows.append((f, img, df, dq, iou(df, dq), float((df != dq).mean()), float(np.abs(pf - pq).mean()),
                     float(df.mean()), float(dq.mean()), float((dq & ~df).mean()), float((df & ~dq).mean())))
    rknn.release()

    ious = np.array([r[4] for r in rows])
    dis = np.array([r[5] for r in rows])
    mad = np.array([r[6] for r in rows])
    ff = np.array([r[7] for r in rows])
    fq = np.array([r[8] for r in rows])
    print(f"\n{len(rows)} held-out frames, drivable mask quantised vs float:")
    print(f"  IoU            median {np.median(ious):.3f}  p10 {np.percentile(ious, 10):.3f}  min {ious.min():.3f}")
    print(f"  pixels differ  median {100 * np.median(dis):.2f} %  max {100 * dis.max():.2f} %")
    print(f"  |floor prob| diff, mean over pixels: median {np.median(mad):.4f}  max {mad.max():.4f}")
    print(f"  drivable fraction  float {100 * ff.mean():.1f} %  quantised {100 * fq.mean():.1f} %")
    ff_, mf_ = np.array([r[9] for r in rows]), np.array([r[10] for r in rows])
    print(f"  false floor (quantised drivable, float not), % of pixels: mean {100 * ff_.mean():.2f}  max {100 * ff_.max():.2f}")
    print(f"  missed floor (float drivable, quantised not), % of pixels: mean {100 * mf_.mean():.2f}  max {100 * mf_.max():.2f}")
    worst = sorted(rows, key=lambda r: r[4])[:5]
    print("  worst frames:")
    for r in worst:
        print(f"    {r[0].parent.name}/{r[0].name}  IoU {r[4]:.3f}  float {100 * r[7]:.1f} %  int8 {100 * r[8]:.1f} %")

    if a.report:
        a.report.mkdir(parents=True, exist_ok=True)
        picks = worst + [r for r in rows if r not in worst][:5]
        for k, r in enumerate(picks):
            side = np.concatenate([overlay(r[1], r[2]), np.full((H, 4, 3), 255, np.uint8), overlay(r[1], r[3])], 1)
            name = f"{k:02d}_{'worst' if k < len(worst) else 'sample'}_{r[0].parent.name[:15]}_{r[0].stem}.png"
            Image.fromarray(side).save(a.report / name)
        print(f"  side-by-side (float | int8, green = drivable): {a.report}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
