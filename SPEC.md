# Pep's polite bow

What we are building on top of the upstream Microduck stack, what exists so far, and what is next.
This page is for anyone working in this repo. Personal setup (which machine trains, local
launchers, what is pushed) lives in `SPEC.local.md`, which git ignores. Last updated 2026-12-17.

## Goal

Agent Pep (a Pollen Microduck) performs a polite bow on request: from standing, lean the trunk
forward about 37.5° (between a polite bow and an apology), head turning down towards the bottom of
the bow, **hold it** while the flag is on, and rise again. It is a trained policy (reinforcement
learning in simulation), given to the robot as a skill named `bow`.

## The pieces

| What | Where |
|---|---|
| Robot software (daemon, `pep` CLI, simulator twin) | this repo, `Bits-Technology/quack-your-customer`, fork of `pollen-robotics/microduck` |
| Training code | `Bits-Technology/pep-compliance-training`, fork of `pollen-robotics/microduck_rl`, branch `pep-view`. Checked out beside this repo, which is where `scripts/duck-sim` looks for it |

Training needs an NVIDIA GPU. The twin (`pep wake`) does not.

## The training task

Task id `Mjlab-PoliteBow-Flat-MicroDuck`, in the training fork:

- `src/mjlab_microduck/tasks/microduck_polite_bow_env_cfg.py` — the environment and rewards
- the bow section at the end of `src/mjlab_microduck/tasks/mdp.py` — reward functions
- `tests/test_polite_bow_cfg.py`, `tests/test_body_view.py`

The command is a two-state flag (0 = stand, 1 = bow) in the first twist slot, built on the
sit-stand task's flag-and-slew.

Train, with a video clip every 100 iterations (`MUJOCO_GL=egl` is what lets the recorder get an
OpenGL context on a headless run):

```sh
MUJOCO_GL=egl uv run train Mjlab-PoliteBow-Flat-MicroDuck \
    --env.scene.num-envs 4096 --agent.max-iterations 1500 \
    --agent.logger tensorboard --agent.run-name bow-vN \
    --video True --video-length 200 --video-interval 100
```

Watch a checkpoint (viser, in the browser at `http://localhost:8080`):

```sh
uv run play Mjlab-PoliteBow-Flat-MicroDuck --checkpoint-file <model_N.pt> --num-envs 4 --viewer viser
```

Runs land in `logs/rsl_rl/polite_bow/<timestamp>_<run-name>/`. The tests need
`uv run --with pytest pytest tests/...`; pytest is not in the venv.

### Runs so far (1500 iterations each, on the 14-joint robot)

| Run | Result |
|---|---|
| bow-v1 | L1 pitch term had the wrong sign |
| bow-v2 | Sign fixed. Learned a *kneeling* bow: 38° tilt but trunk at 36 mm, because standing height was only an additive reward |
| bow-v3 | Bow rewards gated on standing height (training fork commit `0b508dea`). A standing bow: 37.5°, trunk 113–115 mm, no falls under shoves. Flaw: the head goes down by one full neck swing (−1.58 rad) instead of the neck/head split the reward asks for |

**These checkpoints no longer load.** Upstream gave the robot a 15th actuated joint (the mouth):
observations went from 61 to 64 and actions from 14 to 15. The bow has to be retrained.

## Putting a trained bow on the twin

Export with `scripts/export.py <task> --checkpoint-file …` in the training fork (writes
`output.onnx`, normaliser baked in), then:

```sh
pep ctl policy add bow <path/to/bow.onnx> --hold 3 --command 1,0,0 --unwind 1.5
pep do bow
```

`scripts/duck-sim` carries `policy add` skills across a `pep wake`. The durable home is the Hub:
`uv run publish --repo <org/name> --onnx … --kind perpetual --unwind-s 1.5` (needs
`hf auth login`).

These options were checked against the code after the December merge (`robotctl policy add`,
`mjlab_microduck/export.py`, `mjlab_microduck/publish/cli.py`); they have not been run end to end
on the 15-joint robot. Two things are new since bow-v3. Export and publish take `--mouth`, which
says who drives the beak: `robot` (the default, the daemon) or `policy`. The bow leaves it at
`robot`. And `policy add` takes `--entry-pose`, standing unless told otherwise, which is what the
bow wants.

## Relationship to upstream

- **This repo** tracks `pollen-robotics/microduck` `main` through the `upstream` remote. Last
  merged on 2026-12-17 at upstream `7454b917`.
- **The training fork** tracks `pollen-robotics/microduck_rl` `develop` (remote `origin` there;
  ours is `bits`). Last merged on 2026-12-17 at `5cb94acc`.
- The two move together: the daemon and the simulator body in the training fork must agree on the
  joint count.

**There is no daemon-side bow.** An earlier choreographed bow (the ground pick run partway and
back) was dropped at the December merge, because upstream reworked how moves start in exactly
that code. `robotd`, `robotd-params` and `deploy/robotd.toml` are kept identical to upstream so
that catching up stays cheap; the bow is a `policy add` skill and nothing else.

What this repo adds over upstream: the `pep` CLI, the Nix shell (`flake.nix`), changes to
`scripts/duck-sim` and `robotctl`, and the README.

## Next steps

1. Start the merged twin (`pep wake`) and check it stands and walks. `scripts/duck-sim drive`
   defaults to 0.3 m/s, a number measured on the old simulator; re-check it.
2. Retrain as bow-v4 on the 15-joint robot, fixing the head/neck split.
3. Export, add to the twin, check it with `pep`.
4. Publish to the Hub.
