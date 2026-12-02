# Stage 9 — Make it yours: projects, beginner to advanced

You can now train, run and change the duck. Pick projects that stretch you one notch at a time.
Each one says which stage it builds on and where to start.

Before anything bigger than a bug fix, read [`docs/project/roadmap.md`](../docs/project/roadmap.md)
(what exists, and what is designed but not built) and the "Open" section at the end of
[`robotd-design.md`](../docs/design/robotd-design.md). Those are real problems people want solved.

## Level 1 — Beginner: get your hands dirty

| Project | Builds on | Start here |
|---|---|---|
| Add a missing unit test to `duck-control` (e.g. the mouth-scatter bug from ex03) | 6 | `duck-control/src/obs.rs` tests |
| Write a Python client that talks JSON-RPC to `robotd` on the sim duck and walks a square | 6, 7 | `duck-ipc-proto/src/lib.rs`, `docs/faq.md` |
| A new emotion: a head-motion JSON plus a sound | 2 | [Stage 10, path A](10-adding-new-actions.md), `ex06` |
| Plot a `robotctl monitor` recording: joint targets vs measured, sim vs real | 3, 7 | `robotctl/` |
| Improve a doc page that confused you while following this course | any | `docs/` |

## Level 2 — Intermediate: change how it learns

| Project | Builds on | Start here |
|---|---|---|
| Retrain walking with a reward term you designed (e.g. foot clearance, style) and compare gaits | 4, 5 | `microduck_rl/.../tasks/mdp.py` |
| Ablate domain randomisation: train without command delay; quantify the sim2real drop | 4, 5, 7 | env config `ENABLE_*` flags |
| A new episodic skill (a bow, a wiggle), published with a manifest and loaded as a skill slot | 5 | `docs/policy-manifest.md`, `[[policy.skill]]` |
| Train on `Rough` terrain and test on the sim duck with obstacles | 5, 7 | `Mjlab-Velocity-Rough-MicroDuck` |
| Measure inference and tick timing on the board; is pre-binding ONNX tensors worth it? (the design doc says "measure first") | 6, 8 | `duck-control/src/policy.rs` |

## Level 3 — Advanced: change what it can do

| Project | Builds on | Start here |
|---|---|---|
| A recurrent (LSTM) walking policy: train, export, rehearse offline, run | 4–7 | [`docs/recurrent-policies.md`](../docs/recurrent-policies.md) |
| A new autonomous behaviour in `autod` (follow, explore, return home) using ToF and the map | 6, 7 | `docs/design/autonomous.md`, `docs/ideas/autonomous_behavior.md` |
| Vision: a detector on the NPU, wired into behaviour | 6, 8 | `docs/project/npu-bringup.md`, `pet-detect/` |
| Better state estimation: improve odometry from foot contacts and the IMU, and validate against MuJoCo ground truth | 1, 6, 7 | `odometry/`, `mapd/`, `maploc/` |
| One policy for walk + stand + recover (`VelStand`) replacing the priority chain for those cases | 4–6 | `robotd/src/control.rs`, `Mjlab-VelStand-*` |
| A system-identification bench: fit the actuator model to *your* servos and retrain | 3–5, 8 | BAM (Rhoban) |

## Level 4 — Contributing upstream

When something works and is general, give it back. Read
[`CONTRIBUTING.md`](../CONTRIBUTING.md) (conventions, the Rust version ceiling, release process)
and [`AGENTS.md`](../AGENTS.md). Keep changes small, include tests, and update the doc that
*owns* the mechanism you changed. Open a PR against
[`pollen-robotics/microduck`](https://github.com/pollen-robotics/microduck).

## Keep a lab notebook

For every experiment: what you changed, why, the command, the result, and what you will try next.
In RL most experiments fail, and the notebook is how a failed experiment still teaches you
something.

Next: [Stage 10 — Adding new actions](10-adding-new-actions.md)
