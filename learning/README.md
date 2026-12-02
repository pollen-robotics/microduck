# Microduck — a learning path, from zero to a duck that walks on your policy

This folder is a **self-study course** built around this repository. It assumes you are a
beginner and takes you, stage by stage, to the point where you can train your own policy, run it on
the simulated duck, put it on a real robot, and change the daemons that drive it.

It does not replace the project docs ([`docs/`](../docs/README.md)); it is a **reading order** for
them, plus the background they assume and exercises to check you understood.

## The big picture in one diagram

```text
   ┌───────────────────────── TRAINING (PC with GPU) ─────────────────────────┐
   │  microduck_rl  (Python)                                                  │
   │                                                                          │
   │  MuJoCo model of the duck ──► 4096 simulated ducks in parallel           │
   │        + BAM servo model          │                                      │
   │        + domain randomisation     ▼                                      │
   │                             PPO (rsl_rl) learns a policy:                │
   │                             observation[61] ──► neural net ──► action[14]│
   │                                                     │                    │
   │                                         export ──► policy.onnx           │
   └─────────────────────────────────────────────────────┼────────────────────┘
                                                         │ copy / Hugging Face Hub
   ┌───────────────────────── RUNNING (on the robot) ─────▼───────────────────┐
   │  microduck  (Rust — THIS repo)                                           │
   │                                                                          │
   │  robotd, 50 times a second:                                              │
   │     read 15 servos + IMU ─► build obs[61] ─► ONNX ─► action[14]          │
   │        ─► target = home + 0.9·action ─► low-pass ─► safety clamp ─► servos│
   │                                                                          │
   │  around it: padd (gamepad), mediad (camera/WebRTC), btd (Bluetooth),     │
   │             configd (wifi), updaterd (safe updates), autod (autonomy)…   │
   └──────────────────────────────────────────────────────────────────────────┘
```

Two repositories, one contract: **a 61-number observation in, 14 joint actions out, at 50 Hz.**
Most of what you will learn is either *how that contract is produced* (training) or *how it is
honoured* (this repo).

## The stages

| # | Stage | You will be able to… | Rough time |
|---|-------|----------------------|-----------|
| 0 | [Set up your machine](00-setup.md) | build this repo, run its tests, run the exercises | ½ day |
| 1 | [Foundations](01-foundations.md) | read the maths, Python, Rust and Linux this project uses | 3–6 weeks |
| 2 | [Meet the robot](02-the-robot.md) | name every joint, sensor and board, and say what each does | 2–3 days |
| 3 | [Control basics](03-control.md) | explain a 50 Hz loop, a PD servo, a low-pass filter | 1 week |
| 4a | [How RL works — beginner's explanation](04a-rl-explained.md) | explain the RL loop, policy, critic, advantage and PPO in plain words | 2–3 days |
| 4 | [Reinforcement learning](04-reinforcement-learning.md) | explain MDPs, rewards, PPO, sim2real; train PPO yourself | 3–4 weeks |
| 5 | [Train a duck policy](05-training.md) | train, export and check a walking policy in `microduck_rl` | 1–2 weeks |
| 6 | [Tour of the brain](06-codebase-tour.md) | follow one tick through `robotd` and `duck-control` | 1–2 weeks |
| 7 | [The simulated duck](07-simulation.md) | run the real daemons against MuJoCo and drive it | 2–3 days |
| 8 | [A real robot](08-real-robot.md) | install a dev build on a board and drive it safely | 1 week |
| 9 | [Make it yours](09-make-it-yours.md) | pick and ship your own improvements, beginner to advanced | ongoing |
| 10 | [Adding new actions](10-adding-new-actions.md) | add emotions, train new skills, bind them to buttons, call them from code | 1–2 weeks |

The times assume a few hours a day. Skip what you already know, but **do the checkpoint at the
end of every stage**: if you can answer it, move on; if not, that stage is where your time goes.

## Exercises

[`exercises/`](exercises/README.md) holds small, runnable Python scripts. Each one rebuilds a
real piece of the duck in miniature — projected gravity, the servo plus low-pass loop, the
61-float observation, the ONNX export, and PPO from scratch with domain randomisation. Every
script ends with a **"Your turn"** list of changes to make.

## How to use this branch

```bash
git switch learning-path          # this branch
git switch -c my-work             # your own experiments branch off it
```

Keep notes as you go: add a `learning/notes/` folder and write down what confused you and what
answered it. Explaining a thing in your own words is the fastest test of whether you know it.

`main` keeps moving upstream. To pull new work into your branch:

```bash
git fetch upstream                # after: git remote add upstream https://github.com/pollen-robotics/microduck.git
git merge upstream/main
```

## Progress checklist

- [ ] 0 — `cargo test -p duck-control` passes on my machine; all five exercises run
- [ ] 1 — I can rotate a vector with a quaternion and write a Rust struct + trait + test
- [ ] 2 — I can list the 15 joints in wire order and say which index the mouth is
- [ ] 3 — I can explain why the legs' low-pass alpha must match training
- [ ] 4 — I trained `ex05` and can explain each of: advantage, clipping, GAE, domain randomisation
- [ ] 5 — I trained `Mjlab-Velocity-Flat-MicroDuck` and exported an ONNX that passes `ex04`'s check
- [ ] 6 — I can trace one tick from `sync_read` to `sync_write` naming every file it passes through
- [ ] 7 — `scripts/duck-sim` runs and `scripts/duck-sim drive` walks the duck on my policy
- [ ] 8 — I pushed a branch build to a board with `scripts/dev-push.sh` and drove it
- [ ] 9 — I shipped one improvement from the "make it yours" list
- [ ] 10 — I added my own emotion and my own trained skill, and bound one to a button
