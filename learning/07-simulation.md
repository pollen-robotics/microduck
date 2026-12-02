# Stage 7 — The simulated duck

The bridge between training and hardware: **the real daemons, unchanged, driving a body in
MuJoCo.** Only the servo bus is replaced, by `duck_control::sim::RemoteIo` speaking TCP to
`duck-body` from `microduck_rl`. Everything above that seam (control loop, policy, safety, IPC,
`robotctl`) is the code a robot runs.

The full guide is [`docs/robot/simulation.md`](../docs/robot/simulation.md), and the design is
[`docs/design/simulation.md`](../docs/design/simulation.md). This page is the minimum route.

## 7.1 Run it

Needs: this repo (Stage 0) and `microduck_rl` checked out **beside** it, with its environment
created (Stage 0 §3). The simulator itself runs on CPU; no GPU is needed for this stage.

```bash
scripts/duck-sim                # MuJoCo window opens, the duck stands up
scripts/duck-sim status         # health, and whether it is standing
scripts/duck-sim drive          # walk forward for 8 s   (args: vx vyaw)
scripts/duck-sim monitor        # live joints, IMU, ToF, sticks
scripts/duck-sim ctl health     # any robotctl command, aimed at the sim duck
scripts/duck-sim log            # robotd's log
scripts/duck-sim down
```

## 7.2 Run YOUR policy on it

`duck-sim` writes a params file naming the policies in this repo. Point the walking slot at the
ONNX you exported in Stage 5 (the knobs are listed under "Knobs" in
[`docs/robot/simulation.md`](../docs/robot/simulation.md); `robotctl policy` commands work too),
restart, and `drive`.

Compare it with the shipped walk:

- Does it track `vx` (forward speed) as well? Use `monitor`.
- Does it stay upright when you change direction sharply?
- Look at `robotd`'s log: any slow ticks?

## 7.3 What sim can and cannot tell you

**Good for:** IPC, `robotctl`, the console, the updater, policies standing and walking, mapping.
**Blind to:** anything in a driver. The Dynamixel bus, BLE, camera ISP, NPU and hardware encoder
are absent, not modelled. A policy that walks here can still fail on hardware: real servos,
backlash and battery sag are the last gap.

`up` (plain processes) is for control loop, policy and client work; `boot N` (systemd containers)
is for systemd, updater and multi-duck work. See the table in the guide.

## Checkpoint

- [ ] The duck stands and walks with the shipped policy
- [ ] It walks with **your** policy from Stage 5
- [ ] You can explain where the seam between "daemon" and "body" is, naming the trait

Next: [Stage 8 — A real robot](08-real-robot.md)
