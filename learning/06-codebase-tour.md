# Stage 6 — Tour of the brain

This repo is a Rust workspace of about 40 crates. You do not read it front to back. Follow
**one tick of the control loop**, then branch out.

## 6.1 The map

From [`docs/design/architecture.md`](../docs/design/architecture.md): a handful of daemons talk
**JSON-RPC 2.0 over Unix sockets**. Every client (phone app, gamepad, CLI, your script) sends the
same calls.

| Daemon | Owns | Start reading at |
|---|---|---|
| `robotd` | the 50 Hz loop and the motor bus | `robotd/src/main.rs`, `control.rs` |
| `padd` | gamepad → intents | `padd/` |
| `updaterd` | signed, health-gated, reversible updates | `updater/`, `docs/design/updater-design.md` |
| `configd` | wifi and identity | `configd/` |
| `btd` | Bluetooth LE for the phone app | `btd/` |
| `mediad` | camera over WebRTC | `mediad/` |
| `tofd` | depth sensor | `tof/` |
| `autod` | autonomous behaviour | `autod/`, `docs/design/autonomous.md` |
| `mapd` | onboard map | `mapd/`, `maploc/` |

Libraries with no process of their own: `duck-control` (everything between reading the bus and
writing it), `duck-ipc-proto` (the wire contract), `kinematics`, `odometry`, `robotd-params`.

## 6.2 One tick, file by file

Read in this order, with go-to-definition open:

| # | Step | File | What to notice |
|---|---|---|---|
| 1 | The trait every body implements | `duck-control/src/io.rs` | `RobotIo`, `Sensors`, `FakeIo` |
| 2 | The real body | `duck-control/src/bus.rs` | one `sync_read` for 16 devices; why `return_delay_time = 0` matters |
| 3 | The simulated body | `duck-control/src/sim.rs` | `RemoteIo` speaks TCP to MuJoCo; same trait |
| 4 | IMU → gravity | `duck-control/src/imu.rs` | the quaternion maths from ex01, plus a median filter |
| 5 | **Observation** | `duck-control/src/obs.rs` | 61 floats; mouth skipped; body order z, roll, pitch |
| 6 | **Policy** | `duck-control/src/policy.rs` | ONNX via `ort`; shape check at load; warm-up; LSTM support |
| 7 | Which network runs | `robotd/src/control.rs` | roulade > kick > ground pick > sit/rise > stand > walk; scale; low-pass |
| 8 | **Safety** | `duck-control/src/safety.rs` | owns the only `RobotIo`; refuse NaN, clamp, fall verdict |
| 9 | The loop itself | `robotd/src/main.rs` | big file: search for where `read`, `infer` and `apply` are called |
| 10 | The API | `duck-ipc-proto/src/lib.rs` | intents in (`robot.move`…), state out (`robot.state`) |

[`docs/design/robotd-design.md`](../docs/design/robotd-design.md) §1.4 has the tick drawn out.
Keep it open beside the code.

**Do:** [`exercises/ex03_observation.py`](exercises/ex03_observation.py) mirrors steps 5 and 7
in Python. Then do its "Your turn" items.

## 6.3 Habits this codebase teaches

The code is unusually well commented: the comments explain *why*, and many record a bug that
happened. Patterns worth copying into your own work:

- **Make wrong states unrepresentable.** Fixed-size arrays so widths are checked by the compiler;
  `safety` owning the write handle so nothing else *can* move a motor.
- **Validate at load, not mid-stride.** A bad policy is refused at startup, not discovered when
  the duck is mid-step.
- **One source of truth per fact**, with compile-time assertions linking copies
  (`OBS_LEN == duck_ipc_proto::POLICY_OBS_LEN`).
- **Test the failure paths with real faults.** `updater/tests/apply.rs` drives the real engine
  with injected failures, not mocks of it.
- **Docs own mechanisms.** [`AGENTS.md`](../AGENTS.md) and [`docs/README.md`](../docs/README.md)
  explain the rule.

## 6.4 Talk to it

Even without a robot, you can run `robotd` against the fake body and poke it over its socket.
In Stage 7 you get the full simulated duck, and `robotctl` (`robotctl/`) is the CLI for both.
Read [`docs/robot/cheatsheet.md`](../docs/robot/cheatsheet.md) to see the API from the user's
side, then find two of those commands' handlers in `robotd/src/main.rs`.

## Checkpoint

- [ ] Trace one tick from `sync_read` to `sync_write`, naming each function and file
- [ ] Why can the policy never send a target straight to the servos? Show the line that enforces it
- [ ] What happens at startup if the ONNX is 51-wide? Find the error message in the code
- [ ] Add a test to `duck-control` that would catch the "forgot to skip the mouth" bug, and run it

Next: [Stage 7 — The simulated duck](07-simulation.md)
