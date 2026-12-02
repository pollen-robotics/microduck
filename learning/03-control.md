# Stage 3 — Control basics

The neural network is only one box in a control loop. This stage covers the loop.

## 3.1 Closed-loop control

Sense → decide → act → repeat. "Closed loop" means each decision uses fresh measurements of what
the last action did. The duck closes **two** loops, one inside the other:

```text
  ┌──────── 50 Hz: robotd ───────────────────────────────────────┐
  │ read sensors → policy → position targets ──┐                 │
  └────────────────────────────────────────────┼─────────────────┘
                                               ▼
                         ┌──── ~kHz: inside every servo ────┐
                         │ error = target − position         │
                         │ motor voltage ≈ Kp·error − Kd·vel │
                         └───────────────────────────────────┘
```

**Why 50 Hz?** A walking step lasts a few hundred milliseconds, so 20 ms is fast enough to react
within a step, and slow enough that reading 16 devices, running the network and writing targets
fits on a small ARM CPU. The policies are *trained* at 50 Hz, so the robot must run at 50 Hz.

## 3.2 PD control

A **P**roportional term pulls toward the target like a spring; a **D**erivative term resists
velocity like a damper. Too much P overshoots and oscillates; too much D is sluggish. The servo's
P gain is a parameter (`gain` in `robotd-params`), and standing runs at a softer fraction of it
(`standing_gain_ratio`).

**Learn from:** Brian Douglas's *Control Systems Lectures* and *Understanding PID Control*
(MATLAB channel on YouTube); *Feedback Systems* by Åström & Murray (free) for depth.

## 3.3 From action to target

In `robotd/src/control.rs`:

```rust
targets[joint] = DEFAULT_POSITION[joint] + scale * offsets[joint];   // scale 0.9 walking
```

The network outputs **offsets around the home pose**, not absolute angles. That keeps its
outputs near zero, which is easy to learn, and makes "do nothing" mean "stand at home".

## 3.4 Low-pass filter

```rust
target = alpha * target + (1.0 - alpha) * previous;   // legs 0.7, head 0.5
```

A first-order low-pass filter, also called an exponential moving average. It smooths jitter from
the network at the cost of a little lag. The comment in `robotd-params` is the most important
lesson in this stage: these alphas are "the value the alpha policies are *trained* with, so it
must match or transfer degrades." **Anything that sits between the network and the motors is part
of the world the policy learned in.** Change it on the robot, and you have changed the world.

**Do:** [`exercises/ex02_servo_and_lowpass.py`](exercises/ex02_servo_and_lowpass.py), then its
"Your turn" items, especially the command delay.

## 3.5 Safety is a layer, not a feature

`duck-control/src/safety.rs` owns the only handle that can write to the motors. Every target
passes through it:

- non-finite targets (`NaN`, infinity) are **refused**, not clamped
- targets are clamped to the actuator range
- a **deadman**: if commands stop arriving, velocity goes to zero, so the duck *stands*. "Stop is
  not limp." For a biped, standing is the safe state.

The fall detector *reports* a fall but does not block commands, because a fallen robot is exactly
when you need commands to work. Read §2.4 of
[`robotd-design.md`](../docs/design/robotd-design.md) for the reasoning; it is a good lesson in
safety design.

## Checkpoint

- [ ] Draw the two nested loops, with their rates
- [ ] What happens to the duck if the gamepad disconnects mid-walk? Which file decides?
- [ ] From `ex02`: what does lowering alpha trade away, and what does it buy?
- [ ] Why must the filter on the robot match the one in training?

Next: [How reinforcement learning works](04a-rl-explained.md), then [Stage 4 — Reinforcement learning](04-reinforcement-learning.md)
