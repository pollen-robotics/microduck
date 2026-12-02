# Exercises

Small, runnable scripts. Each rebuilds one real piece of the duck in miniature and ends with a
**"Your turn"** list. Run them from this folder.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

| Script | Stage | What it teaches | Real code it mirrors | Runtime |
|---|---|---|---|---|
| `ex01_gravity.py` | 1, 2 | quaternions → projected gravity (obs 3..6) | `duck-control/src/imu.rs` | instant |
| `ex02_servo_and_lowpass.py` | 3 | PD servo, 50 Hz loop, low-pass trade-off | `robotd/src/control.rs` | instant |
| `ex03_observation.py` | 6 | the 61-float observation; 14 → 15 action scatter | `duck-control/src/obs.rs` | instant |
| `ex04_onnx_policy.py` | 5, 6 | PyTorch → ONNX, validate like robotd, time it | `duck-control/src/policy.rs` | seconds |
| `ex05_ppo_from_scratch.py` | 4 | PPO + GAE + domain randomisation, from scratch | what `rsl_rl` + mjlab do | ~1 min on CPU |
| `ex06_make_emotion.py` | 10 | create a new emotion (keyframes + sound) — a new action with no training | `robotd/src/emotion.rs` | instant |

Expected results: ex05 reaches 100% survival in roughly 30–50 iterations. ex04's ONNX matches
PyTorch to about 1e-7.

Generated files (`*.onnx`, `*.png`, `my_emotions/`) are git-ignored.
