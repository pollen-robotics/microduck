# The NPU, and the duck detector on it

The RK3566 has a small INT8 NPU — 0.8 TOPS, one core. This is the record of putting a trained duck
detector on it: what to run, what to expect, and what is still missing before a behaviour can use it.

The model is trained in [duck_detector](https://github.com/pollen-robotics/duck_detector) and comes
here as a quantised `.rknn`. First model, for reference: `yolo11n` at 320×320, one class, 150 frames
from three sessions, mAP50 0.976 on a held-out session — and 3.9 MB after INT8 quantisation, which
kept 2 of 2 detections at 95% box overlap against the float model on the desk.

## Where the model comes from

**The Hub, the way the policies do.** `duck_detector` publishes every run to
[`pollen-robotics/microduck-duck-detector`](https://huggingface.co/pollen-robotics/microduck-duck-detector)
— `duck_detect.rknn` for the NPU and `duck_detect.onnx` for the CPU fallback, at the repo root under
fixed names, one tag per run. Nothing in this repository carries the weights: `mediad` reads them
from `/opt/robot/detector/duck/current` (`/opt/robot/detector/current` until 2026-11, when a second
detector arrived and the seeder moved the set under `duck/`), and what fills that is

| | |
|---|---|
| `scripts/seed-detector.sh` | run by the release's postinstall hook; installs the pin in `[workspace.metadata.detector]` on a board that has nothing, and never touches a set it did not install |
| `robotctl detector check` | what is installed against what the repo offers |
| `sudo robotctl detector update [--version <tag>]` | installs a revision and restarts `mediad` onto it |

**A person detector joined it in 2026-11**: Ultralytics' COCO `yolo11n` with its head cut to the
person class, so its output is this model's `[1, 5, N]` and the same code runs it
(`pollen-robotics/microduck-person-detector`, made by `scripts/person_onnx.py` in `duck_detector`).
~22 ms a look on the NPU, like the duck's; 97% of the float model's people kept after INT8 on 1,181
of a duck's own frames. Not seeded: `updaterd` fetches it, and keeps it and the duck's on the newest
version, at every start. It calls a distant duck a person, which is why `[follow]` runs both. `robotd_params::DETECTORS` is the list.

It is `seed-policies.sh` and `robotctl policy check/update` with a different root and a fixed file
list, served by the same `updaterd` calls (`detector.check`, `detector.install`), and
`docs/design/policy-channel-design.md` §9 has the reasoning that carries over: the pin is a floor,
nothing partial goes live, a retrain is a tag rather than a daemon release.

Two things worth knowing. The model repo **shares its name with the dataset repo**; the robot only
ever addresses the model (`…/resolve/<rev>/…`, `api/models/…`), and the dataset lives under
`datasets/`, so nothing on the robot can land on a frame by accident. And `update`'s "newest" is
decided by **version tags** (`v2` sorts above `v1`; a name like `experimental` never counts), so a
run meant for robots wants a `vN` tag. The first run was tagged `duck-v1`, fine to install by name
but not a version `check` can rank; `v2` (September) is the last model quantised with its boxes in
pixels; `v3` — the pin — is the first trained on the DVT/beta camera and the first with fractional
boxes (below).

## What is here

| | |
|---|---|
| `duck-detect` | The letterbox, the runtime binding, and the decode — plus `duck-bench`. |
| `scripts/setup-npu.sh` | Enables the NPU node, installs `librknnrt.so`, and reports on the driver. |

Two decisions worth knowing before reading either:

**`dlopen`, not link.** `librknnrt.so` is a vendor blob in no Debian suite, and a crate that linked
it could not be cross-compiled in CI. `robotd` reaches ONNX Runtime the same way. The cost is
`duck-detect/src/rknn.rs`; the benefit is that `cargo board --bins` still works on a laptop.

**The runtime dequantises.** A quantised model's output tensor is int8 with a scale and a zero
point. `rknn_outputs_get` will convert to float if asked, and it is asked — the alternative is
carrying the scale into the decoder and getting it wrong once, quietly.

**One scale for the whole head, so the boxes are fractions from v3 on.** The output is one
`[1, 5, 2100]` tensor, box rows and score row together, and INT8 gives a tensor one scale. With the
boxes in pixels (up to ~450) a step is ~1.8 and every score below ~0.9 rounds to zero: duck-v1's
"every detection reads about 1.3" was that, and v3 quantised in pixels kept 2 of the 25 held-out ducks
its float model found. `duck_detector`'s `to_rknn.py` now divides the head's stride constant by the
input side before quantising, so the `.rknn` emits boxes as fractions of the input, scores keep
their real 0..1 values, and the same model kept 27 of 30. `decode` (`box_unit`) tells pixel and
fractional models apart from the data — a pixel model's anchor centres reach ~316, a fractional
one's ~1 — so duck-v1, v2, v3 and the pixel-unit `.onnx` CPU fallback all decode. A daemon without
it reads v3's fractions as pixels and boxes every duck in the top-left corner.

## Running the benchmark

The driver is the gate: it is part of the vendor kernel, mainline has none, and nothing in userspace
can work around its absence.

**An ordinary `robotctl update` does this.** `hooks/preinstall` runs the release's own copy beside
`setup-gstreamer.sh` and `setup-rkaiq.sh`, never fatally, with its report in the update log — so a
board provisioned before the NPU existed is fixed by an update rather than by somebody remembering
a command. Running it by hand is a retry:

```bash
sudo sh /opt/robot/daemon/current/scripts/setup-npu.sh
```

**Expect the first update carrying this to ask for a reboot.** Armbian ships `npu@fde40000` as
`status = "disabled"` on every Radxa Zero 3, so a stock board has the hardware, the kernel and the
driver and still no NPU. The script writes the overlay that fixes it and says so; the node binds on
the next boot. `--no-enable-node` installs only the runtime, and `dmesg | grep rknpu` is how you
confirm afterwards.

Run the release copy rather than `/usr/local/sbin/robot-setup-npu`: the overlay source lives beside
the script, and the copy left in `/usr/local/sbin` has nothing beside it on a first run.

Then, from a clone on your machine:

```bash
cargo board --bins -p duck-detect
scp target/aarch64-unknown-linux-gnu/release/duck-bench microduck@<robot>:/var/tmp/
scp <the>.rknn microduck@<robot>:/var/tmp/duck.rknn
scp -r datasets/raw/<a-session> microduck@<robot>:/var/tmp/frames
```

`duck-bench` is not in a release: it is a measuring tool, and packaging it would put it on every
robot for the benefit of two people. It goes over `scp` until there is a behaviour that needs the
detector, at which point what ships is the detector inside `mediad`, not this.

```bash
/var/tmp/duck-bench --model /var/tmp/duck.rknn --frames /var/tmp/frames
```

It answers three questions in the order they matter:

1. **Does it run?** A runtime that will not load, a model built for another platform, or a driver
   older than the runtime all fail here rather than inside a daemon.
2. **Does it still see ducks?** It reports detections per frame, because a model that runs and
   detects nothing looks exactly like one that works.
3. **What does it cost?** Latency percentiles and the CPU *this process* burned — the reason to use
   the NPU is to leave `robotd`'s 50 Hz loop alone, and that is a claim to measure.

`--threshold` is the flag to reach for first. **The quantised model's scores are on their own
scale** — the float model's 0.5 is not this model's 0.5 — so a run that detects nothing is more
likely a threshold than a broken conversion. Try `0.2` before believing the worst.

## Numbers

From a Radxa Zero 3, `duck-bench` at the paced 2 Hz, 30 frames over 3 passes:

| | measured | notes |
|---|---|---|
| driver / runtime | 0.9.8 / 2.3.2 | `setup-npu.sh` prints both |
| latency p50 / p95 | 25.7 ms / 58.4 ms | inference plus decode, not JPEG decoding |
| cpu per frame | 20.7 ms | see below — this is not all inference |
| detections | | against frames a person has already labelled |
| soc temp | 63 °C | at the end of a paced run |

**The CPU figure is not the NPU's cost, and the way it is reported invites reading it as one.**
The latency column times `infer` + `decode`; the CPU column is the whole loop's process CPU divided
by frames, so it also carries `letterbox_rgb` — a 1280×720 → 320×320 resample that runs on the CPU
and is not in the latency at all. Whether the remainder means `rknn_run` busy-waits (charging NPU
wait to the CPU) is not yet known. At 2 Hz it is 4% of one core either way; before anyone quotes
that as the price of perception, the two should be measured apart.

**Measured apart (2026-12-06): most of it is the model's own CPU ops.** `rknn_run` takes 16 ms of
the calling thread's CPU for a 27 ms look (`CLOCK_THREAD_CPUTIME_ID` around the call), and the
runtime's per-op profile (`RKNN_FLAG_COLLECT_PERF_MASK`, `RKNN_QUERY_PERF_DETAIL`) says why: of
yolo11n's 26–28 ms, 15–20 ms run on the NPU and 8–11 ms run on the CPU, inside the runtime. Duck
v3 at 320×320:

| op on the CPU | ms per look |
|---|---|
| `exSoftmax13` ×2 (the DFL head, and the attention block's softmax) | 6.5 |
| `Transpose` ×3, `Reshape` ×10 | 1.4 |

The letterbox and the copy into the runtime are small beside that. Making looks cheaper is a model
export question — Rockchip's YOLO exports leave the DFL out of the graph and decode it on the CPU
for well under a millisecond — not a frame-path one.

## The detector on the NPU branch

A detector whose model takes the picture's aspect runs inside the pipeline instead of on a thread
over the raw tap (`pipeline::NpuBranch`, the elements in `vision-gst`):

```text
tee ─ queue(leaky,1) ─ videorate max-rate=hz ─ rgavideoconvert ─ RGB 320x192 (memory:DMABuf)
    ─ rknninference model=… ─ yolotensordec label=duck ─ fakesink
```

The RGA turns, scales and converts; the NPU reads the RGA's dmabuf by fd
(`rknn_create_mem_from_fd` + `rknn_set_io_mem`, `Model::infer_fd`); no pixel crosses the CPU, and
`videorate` drops frames before the RGA sees them. The RGA cannot pad, so the model either carries
its letterbox as a `Pad` in the graph (`pad_onnx.py` in duck_detector) or takes a slightly
stretched picture (below); `detect::npu_model` picks the branch for a non-square `.rknn` within 10%
of the picture's aspect, and anything else stays on the thread. Looks publish through the same
`Detector` as the thread's, so consumers do not change.

**The duck is an example, not the design.** `rknninference` runs any `.rknn` and attaches its
outputs as a standard `GstTensorMeta`; `yolotensordec` turns a one-class YOLO head (stock or split)
into standard `GstAnalyticsODMtd` boxes with a `label`. A YOLO retrained on something else, through
duck_detector's recipe, needs another model and label and no code; another kind of model needs
another decoder after the same inference element. mediad reads the boxes off the decoder's src pad.
Splitting the element cost nothing measurable: 12.5% of a core at 10 Hz before and after, the same
detections frame for frame on the labelled batch. The metas come from libgstanalytics (-bad), which
mediad now links, so the OS image ships it (`packagegroup-microduck-media`): **a daemon release
with this needs an OS image with that package**, and on one without it mediad does not start.

Measured on the face board (mediad 0.23.2 sideloaded, no WebRTC viewer, 60 s per row):

| | mediad, % of a core | SoC |
|---|---|---|
| detector off | 4.3 | 58 °C |
| thread, v3 square, 2 Hz | 8.1 | 59 °C |
| thread, v3 square, 10 Hz | 23.1 | 59 °C |
| NPU branch, 2 Hz | 8.4 | 59 °C |
| NPU branch, 10 Hz | 22.7 | 59 °C |
| NPU branch, 20 Hz | 40.2 | 60 °C |
| NPU branch, 30 Hz (25 looks/s reached) | 48.7 | 59 °C |

So the branch reaches 20 looks a second where the thread was never run past 10, and it costs the
same per look: about 1.8% of a core per Hz, for the reason above. Its `Pad` runs on the CPU too
(3.1 ms), which takes back what the CPU letterbox cost. What it buys is the rate and a path with no
copy, not CPU.

Two things worth knowing:

- **`rknn_set_io_mem` wants the buffer's CPU mapping as well as its fd.** With a null `virt_addr`
  it fails with -4; with the mapping (an mmap for a dmabuf, not a copy) it works, and its
  detections match the copy path bit for bit.
- **The wrapper is made per frame, never cached by fd.** `rgavideoconvert` allocates a fresh
  dmabuf for every frame, and the next one usually gets the freed fd number back. Cached by fd, the
  NPU kept reading two old buffers: 35 different frames gave 2 distinct results. Made per frame,
  they give 27, frame by frame the copy path's.
- **The padded model detects like the square one on the NPU**: 37 against 36 boxes at threshold
  0.2, 27 against 30 at 0.35, over the 35 labelled frames (49 boxes) of a held-out session; same
  boxes, shifted by the pad.

### Rockchip's split head: the CPU ops out of `rknn_run`

Rockchip's own YOLO11 export (airockchip/ultralytics_yolo11) stops the graph before the DFL: per
stride, `[1, 64, h, w]` box logits and `[1, 1, h, w]` sigmoid scores, six outputs.
`rk_head_onnx.py` in duck_detector exports that; `duck_detect::decode_split` thresholds the scores
and runs the softmax only on the cells that pass; `rknn::Model` reads either head, told apart by
the output count. With no anchors in the graph the model also exports at 320x192, and the RGA
stretches the 16:9 picture into it (6.7%) instead of a `Pad`, which costs 2.6 ms of CPU per look
whatever its size. `detect::npu_model` takes a model within 10% of the picture's aspect, and the
boxes are scaled back per axis.

Per look on the face board, from the runtime's per-op profile (same weights, through the RGA):

| | CPU ops | NPU ops |
|---|---|---|
| stock head, 320x180 padded to 320 | 14.2 ms | 18.8 ms |
| split head, 320x180 padded to 320 | 5.8 ms | 16.4 ms |
| split head, 320x192 stretched, no pad | 1.1 ms | 12.4 ms |

mediad with the last, same measurement as the table above: off 5.3%, 2 Hz 7.0%, 10 Hz 12.5%,
20 Hz 19.6%, 30 Hz 26.4% of a core with all 30 looks a second; about 0.7% of a core per Hz, and a
look takes 10-12 ms.

Detection, float, on the 93 labelled ducks in landscape frames: letterboxed 320x320 found 74%,
letterboxed 320x192 75%, stretched 320x192 82%. On portrait frames stretching loses (75% against
99%), but the branch only takes landscape. INT8 on the simulator kept every duck the float model
found (34 of 34). Live, the robot looking at itself on a phone screen at 10 Hz: the split head found
it in about 136 of 202 looks (score ~0.5); the stock head from the same weights in 0 of 212.

On the board, INT8, through both real pipelines, against the labels (2026-12-07; every labelled
landscape frame, 149 frames and 93 ducks; same `duck-v2` weights; IoU ≥ 0.5; threshold 0.35):

| | old: thread, CPU letterbox 320x320 | new: RGA 320x192, split head |
|---|---|---|
| held out (`2ducks2`, never trained on) | 25/49 found, 13 false | 34/49 found, 2 false |
| trained on (`2ducks`) | 44/44, 1 false | 44/44, 3 false |
| no duck (`empty`, 49 frames) | 0 false | 1 false |
| all | 69/93, 14 false | 78/93, 6 false |

Same direction at 0.25 and 0.5. Each matches its float numbers above, so INT8 costs neither
anything here and the gain is the 320x192 input. One held-out session is still a small sample.

## What is still missing

`mediad` has a raw tee branch that exists precisely for this — `architecture.md` §5.3. Two ways
forward, and they are not exclusive:

- **`media.frame`** — **done.** A call that answers with one frame, on `mediad`'s own unix socket
  (`/run/mediad/media.sock`), group-readable like the other observation sockets. Useful for far
  more than perception (a snapshot in the console, a still for a bug report), and it means capturing
  a dataset no longer has to stop `mediad` to take the camera. It answers a JSON-RPC header naming
  a byte count, then those bytes: a raw frame is ~1.8 MiB, which is not something to base64 into a
  control reply. It asks the tee for the *next* frame rather than taking a cached one, so a reader
  cannot be handed the frame a stopped camera stopped on.
- **The detector inside `mediad`**: subscribe to the raw branch, run the model at a few Hz, and
  publish detections on the state stream. This is where it ends up — perception next to the sensor,
  deriving features rather than shipping pixels — and it is what a behaviour would consume.

Once detections exist as state, the behaviours in `docs/ideas/autonomous_behavior.md` that currently
key on Bluetooth ("a duck is *nearby*") can key on sight ("a duck is *there*"): approaching,
following, facing, and a chorale where the ducks look at each other while they sing.

### Taking a snapshot

On the robot, `robotctl frame --output frame.uyvy` saves one fresh packed UYVY frame and prints
its JSON metadata to stderr: width, height, bytes, capture timestamp, and `rotate` — degrees
clockwise the camera is mounted from upright, the same number `media.video` tells a WebRTC peer.
Use those dimensions when converting it, and apply that turn, for example `ffmpeg -f rawvideo
-pixel_format uyvy422 -video_size 1280x720 -i frame.uyvy -frames:v 1 -vf transpose=1 frame.png`
for a 1280×720 capture off a 90° mount; do not assume either number after changing the camera
mode or the mount. The file is written only after the full response arrives.

**The pixels are the ones the sensor delivered, and `rotate` is reported rather than applied** —
the pipeline stopped turning frames because `videoflip` cost the encoder its zero-copy path and
the board 22 fps, so every consumer turns for itself. Omit the `-vf` above and the picture is
sideways with nothing in it to say why, which is exactly what `rotate` exists to prevent. It is
`0` when `--flip-in-pipeline` already turned them.

From a browser on the robot's LAN, open `http://<robot>:8080/frame`, or save it with
`curl --fail http://<robot>:8080/frame -o frame.png`. This returns an **upright** PNG, with
`Cache-Control: no-store`. That route is the exception to the paragraph above, because a PNG has
nowhere to carry an angle: a quarter-turn mount swaps its width and height against the capture
geometry, and the cost is one rotation per request rather than one per frame. A stopped or unavailable camera returns HTTP 503, never the
last good picture. PNG preserves the RGB conversion without JPEG compression; it is not a
byte-for-byte replacement for the raw UYVY data. This has the same LAN access boundary as the
existing console and camera stream; there is no additional authentication on this route.

The local endpoint supports `hello`, then `media.frame` on the same connection. Its socket is
configurable with `mediad --frame-socket <path>` and `robotctl --media-socket <path> frame`.
Failure to claim the socket aborts startup; an existing file or live listener is left intact.
There are at most 16 local connections, each limited to five seconds, and at most four HTTP
snapshot jobs. HTTP capture has a three-second deadline and response metadata is capped at
4 KiB. Invalid geometry and payloads larger than 16 MiB are refused by both clients.

`media.frame` intentionally has no `Call`/service-lane route: its JSON header is followed by a
binary tail. Neither the WebRTC control datachannel nor `duckctl`'s current BLE transport
carries snapshots. Use the local socket or the console's HTTP route; remote video transport is
separate. A future shared socket-group helper can replace the existing duplicated ownership
code without coupling this feature to a multi-daemon refactor.
