# Stage 5 — Train a duck policy

Training lives next door, in **[microduck_rl](https://github.com/pollen-robotics/microduck_rl)**.
This page is a guided route through it. Its own `README.md` and `AGENTS.md` are the reference, and
win if they disagree with this page.

**Needs:** an NVIDIA GPU with CUDA, Python 3.12 and `uv` (see [Stage 0](00-setup.md)). No GPU?
Add `--hf-jobs` to a train command to run it on Hugging Face Jobs.

## 5.1 Find your way around

```text
microduck_rl/
  src/mjlab_microduck/
    robot/microduck/          MJCF models and scenes (exported from Onshape)
    robot/microduck_constants.py
    tasks/mdp.py              observations, rewards, terminations   ← read this first
    tasks/microduck_*_env_cfg.py   one config per task: DR switches, reward weights
    bam_servos.py, actuator/  the BAM XL330 actuator model
    export.py                 PyTorch → ONNX (bakes in the obs normaliser)
    sim/body_server.py        `duck-body`: the sim body that this repo's robotd drives
  scripts/                    export, infer_policy (CPU MuJoCo), sim2real comparison
  tests/                      CPU-only tests
```

Built on **mjlab** (MuJoCo Warp, GPU) and **rsl_rl** (PPO).

## 5.2 First run: the smoke test

Always run this first. It checks the whole pipeline in a minute:

```bash
uv run list-envs
uv run train Mjlab-Velocity-Flat-MicroDuck --env.scene.num-envs 64 --agent.max_iterations 5
```

## 5.3 A real walking policy

```bash
uv run train Mjlab-Velocity-Flat-MicroDuck --env.scene.num-envs 4096
```

About 1–2 hours to a usable gait. Watch the curves (Weights & Biases): mean reward should rise,
episode length should grow toward the timeout, and the velocity-tracking error should fall.
Gaits typically want 4000–6000 iterations; simple one-off tricks about 1000.

Other tasks you will meet (each has `Flat` / `Rough` variants where it makes sense):

| Task | What it learns | Slot on the robot |
|---|---|---|
| `Mjlab-Velocity-*` | walk at a commanded velocity and head pose | `walk` |
| `Mjlab-SitStand-*` | sit and stand on command | `sitstand` |
| `Mjlab-StandUp-*` / `VelStand-*` | get up after a fall | — |
| `Mjlab-GroundPick-*` | touch the floor with the beak | `ground_pick` |
| `Mjlab-BallKick-Flat-*` | kick a ball | `kick_left/right` |
| `Mjlab-Roulade-Flat-*` | forward roll | `roulade` |
| `*-Rollers`, `Roller*` | roller-skate mode | roller mode |

## 5.4 Watch it, then export it

```bash
uv run play Mjlab-Velocity-Flat-MicroDuck --wandb-run-path <entity/project/run_id>
uv run scripts/export.py Mjlab-Velocity-Flat-MicroDuck --wandb-run-path <entity/project/run_id>
```

**Always export with the script.** It bakes the running observation normaliser into the ONNX, so
the robot can feed raw observations. Hand-converting a checkpoint skips that, and the policy will
silently misbehave.

## 5.5 Check it before it goes near a robot

1. **Shape.** It must be `obs [1,61] → actions [1,14]`. Load it with the
   `validate_like_robotd` function from [`exercises/ex04_onnx_policy.py`](exercises/ex04_onnx_policy.py).
2. **CPU rehearsal**, in plain MuJoCo with the BAM servos:
   `uv run scripts/infer_policy.py --walking output.onnx`. Then try `--no-bam` and
   `--no-bam-delay` to see how much the policy depends on the actuator model and the delay.
3. **On the real daemons**: [Stage 7](07-simulation.md).

## 5.6 Understand what you trained

Now read `tasks/mdp.py` and the velocity env config properly, and answer:

- Which observation terms make up the 61? Check them against `duck-control/src/obs.rs`. They
  must agree index for index.
- What are the reward terms and their weights? Which ones reward the task, and which ones only
  regularise (energy, joint acceleration, action rate)?
- Which domain randomisations are switched on (`ENABLE_*` at the top of the config)?
- Where is `HOME_FRAME`? Compare it with `DEFAULT_POSITION` in `duck-control/src/model.rs`.

## 5.7 Share it

`uv run publish --onnx output.onnx --repo <user>/microduck-<name> --kind episodic --duration-s 4.0`
pushes a Hugging Face Hub repo with `policy.onnx`, `manifest.json` and a README. The manifest's
fields are defined in [`docs/policy-manifest.md`](../docs/policy-manifest.md), and how a robot
installs it from the Hub in
[`docs/design/policy-channel-design.md`](../docs/design/policy-channel-design.md).

## Checkpoint

- [ ] Smoke test passes; full training reaches a gait that walks in `play`
- [ ] Your exported ONNX passes `validate_like_robotd`
- [ ] You can list the reward terms and say what each discourages or encourages
- [ ] You verified the 61-D layout matches `obs.rs`, index by index

Next: [Stage 6 — Tour of the brain](06-codebase-tour.md)
