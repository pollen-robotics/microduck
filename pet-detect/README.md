# pet-detect

A tiny audio classifier that hears when the robot's head is being scratched (the onboard
mic sits there). ~20 KB CNN over 40-band log-mel windows, sub-millisecond inference.

Ported from `apirrone/microduck_pet_detect`; the arecord worker and the ambient sound
sentry from the prototype's `pet_worker.rs` live here too, so everything that listens to
the mic is one crate. `robotd` runs the worker (see `[audio]` in `deploy/robotd.toml`) and
coos when petting starts — with `audio.pet_detect` on, off by default until the model stops
hearing petting that is not there. It logs every classifier score from 0.5 up (`pet score`), the live view when tuning.

- **Library**: `PettingDetector` (streaming, hysteresis) and `worker::PetHandle`
  (arecord subprocess + event channels).
- **`pet-detect`** (binary): pipe `arecord -D plughw:aic3104,0 -f S16_LE -r 16000 -c 1 -t raw`
  into it and watch the probability while you scratch the head.
- **`pet-replay`** (binary): a raw recording (`arecord ... -t raw > take.pcm`) through the
  worker exactly as `robotd` runs it on the mic — the sound sentry, its gate and the classifier —
  printing each petting, voice and noise event. How the hearing is tested without a duck.
- **`pet-features`** (binary): dumps log-mel features of a WAV — the training side of the
  train/infer parity contract.
- **`models/pet_detect.onnx`**: the trained model, shipped in the release as
  `models/pet_detect.onnx`.

## Retraining

`training/train.py` (PyTorch) extracts features THROUGH the `pet-features` binary — the
same code path the robot runs, so there is no train/infer drift. Record on the duck's own mic,
from this machine:

```bash
DUCK=microduck@192.168.1.22 training/record.sh
```

a guided session of takes into `data/petting/` and `data/normal/` (quiet, room, walking, its own
voice, handling, bumps — anything that isn't petting). For lots of data, `training/record.sh
normal autonomous` records until Ctrl-C in 30 s pieces while the duck lives its life, and
`training/record.sh petting autonomous` while you pet it the whole time; autod never opens the
mic. `training/record.sh <label> <name> <seconds>` records one take. A model only knows the mic and shell it was trained on: the shipped
one dates from the alpha's HAT, so a new board or head means new recordings. The recordings are
not vendored here. Then:

```bash
cargo build --release -p pet-detect --bin pet-features
uv run --with torch --with onnx training/train.py
```

and commit the refreshed `models/pet_detect.onnx`.
