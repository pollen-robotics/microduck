# Navette's floor model on the NPU

An experiment: does [Navette](https://github.com/pollen-robotics/Navette)'s floor segmentation model —
the one that turns a camera frame into "where can I drive" for the Reachy Mini on its rolling base —
run on a DVT's RK3566 NPU, and does it still find the floor once it is there? The NPU itself, the
runtime and `setup-npu.sh` are [`npu-bringup.md`](npu-bringup.md)'s; this page is only the model.

## The model

`SteveNguyen/reachy-mini-floor-seg-dev`, folder `v10c_crossdoor` (Navette's current choice):
LR-ASPP on MobileNetV3-Small, ~1 M parameters, 4.3 MB ONNX. 320×192 RGB in, ImageNet
normalisation; three logit planes out. Planes 0-1 are not-floor / floor (softmax over the two),
plane 2 is "under" — floor with something low above it (sigmoid). Drivable = floor > 0.7 and
under ≤ 0.5. Trained on ProcTHOR renders from a camera ~0.2-0.3 m up; it has never seen a duck's
view.

Every op in it (Conv, HardSwish, HardSigmoid, GlobalAveragePool, Mul, Add, Relu, linear Resize)
is one the RK3566 NPU runs. On the Mini's CM4 it takes 60 ms on the CPU with two threads; an A55
would be slower than that and would compete with `robotd`'s loop, which is the reason to try the NPU.

## Conversion: INT8 is not good enough as it stands

`scripts/floor_seg_to_rknn.py` builds the `.rknn` against DVT frames and compares it on the
toolkit's simulator with the float model, on 60 frames the calibration never saw (the three
`cream-dvt-antoine` sessions of `duck_detector/datasets/raw`, 100 calibration frames):

| build | size | IoU vs float, median / p10 / min | false floor, mean / max | missed floor, mean / max |
|---|---|---|---|---|
| INT8, `normal` | 2.0 MB | 0.899 / 0.735 / 0.156 | 2.81 % / 35.2 % | 1.60 % / 13.5 % |
| INT8, `mmse` | 2.0 MB | 0.944 / 0.812 / 0.270 | 0.73 % / 6.3 % | 1.39 % / 14.2 % |
| INT8, `kl_divergence` | 2.0 MB | 0.916 / 0.752 / 0.265 | 1.39 % / 8.9 % | 1.90 % / 13.9 % |
| fp16 | 3.2 MB | 0.999 / 0.998 / 0.992 | 0.01 % / 0.07 % | 0.01 % / 0.08 % |

False floor (the quantised model says drivable, the float one does not) is the direction that
drives a duck into something; it is in % of a frame's pixels. On the float model, by eye, the DVT
frames segment well: open floor green, chairs, desks, bags and ducks not.

The `normal` build's worst frame called a radiator, a desk and a chair floor (35 % of the frame); its
easy frames are identical to float. `mmse` removes most of that; its worst frame is a motion-blurred
one where it misses most of the floor, which is the safe direction. fp16 is the float model.

**So the question for the board is fp16's speed.** The RK3566 NPU runs fp16 at a fraction of its
INT8 rate; if fp16 fits the loop's budget there is nothing to tune. If it does not, the next things
to try are a hybrid build (the head and the last blocks in fp16) and more calibration frames
before retraining with quantisation in mind.

```bash
docker run --rm -v "$PWD/scripts":/scripts:ro -v <dir with floor.onnx>:/model \
    -v <duck_detector>/datasets/raw:/frames:ro -v duck-rknn-pip:/root/.cache/pip python:3.12-slim bash -c '
  apt-get update -qq && apt-get install -y -qq libgl1 libglib2.0-0 >/dev/null
  pip install -q "rknn-toolkit2==2.3.2" pillow onnxruntime "setuptools<81" "onnx==1.16.1"
  python -I /scripts/floor_seg_to_rknn.py /model/floor.onnx --frames /frames/*dvt* \
      --algorithm mmse --out /model/floor_mmse.rknn --report /model/report'
```

The toolkit pins are `duck_detector`'s (`docs/pipeline.md` there says why each one). Colima only
shares your home directory with the VM: a model under `/tmp` is "not found" in the container.

## On the board

`floor-bench` (in `duck-detect`, beside `duck-bench`, and like it never in a release) runs the
`.rknn` on a directory of JPEGs, paced at 5 Hz by default, and reports inference, decode and resize
apart, this process's CPU, the SoC temperature and the mean drivable fraction. `--save <dir>` writes
every frame's mask over its picture.

```bash
docker run --rm --platform linux/arm64 -v "$PWD:/src" -w /src \
    -v duck-dev-cargo-registry:/usr/local/cargo/registry -e CARGO_TARGET_DIR=/src/target/docker \
    duck-dev-build cargo build --release --target aarch64-unknown-linux-gnu -p duck-detect --bins
scp target/docker/aarch64-unknown-linux-gnu/release/floor-bench floor_*.rknn microduck@<robot>:/var/tmp/
scp -r <a DVT session> microduck@<robot>:/var/tmp/frames
```

```bash
/var/tmp/floor-bench --model /var/tmp/floor_fp16.rknn --frames /var/tmp/frames --save /var/tmp/masks-fp16
/var/tmp/floor-bench --model /var/tmp/floor_mmse.rknn --frames /var/tmp/frames --save /var/tmp/masks-mmse
```

(`cargo board` does the same with `cargo-zigbuild` instead of the container.)

The resize in the bench is the CPU's, from a decoded JPEG; on a robot it would be `mediad`'s UYVY
sampler or the RGA, which is why it is reported on its own line.

## Not answered yet

- fp16 and INT8 latency on a DVT, and the CPU they leave.
- Whether the masks are right from a duck's height, which only a person looking at `--save`'s
  output (and later driving) can say. The frames used here are the duck detector's sessions, not
  navigation.
- Navette also needs the camera's height and pose to turn a mask into distances; nothing here does
  that yet.
