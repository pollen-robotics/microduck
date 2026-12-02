# Stage 2 — Meet the robot

About 25 cm tall and 800 g. Before code, know the body.

## 2.1 The compute

A **Radxa Zero 3W** board with a **Rockchip RK3566** (4× ARM Cortex-A55, aarch64), running Linux.
It has a small NPU (used for the duck detector, `docs/project/npu-bringup.md`) and a hardware
video encoder (used by `mediad`). It is a low-power CPU: the whole control loop, including
neural-net inference, has a **20 ms** budget per tick.

## 2.2 The servos and the bus

Fifteen **Dynamixel XL330** servos and one IMU board share **one serial bus** (UART,
`/dev/ttyS2`, 1 Mbps, Dynamixel protocol 2.0). Each device has an ID:

```text
  id 200       20–24                30–34                10–14
 imu_to_dxl   left leg        neck · head · mouth     right leg
```

Read the picture in [`docs/design/robotd-design.md` §1.1](../docs/design/robotd-design.md).

A Dynamixel servo is **not** a simple motor. You send it a *goal position* and its own
microcontroller runs a fast position loop (a PID) to get there. That is why the policy outputs
**position targets**, not torques. Five joints use metal-gear servos (both hip pitches, both
knees, the neck pitch), the rest plastic, and the training simulator models both.

## 2.3 The joints

The wire order, from `duck-ipc-proto/src/lib.rs` (`JOINT_NAMES`). Memorise the shape of it:

| index | joint | | index | joint |
|---|---|---|---|---|
| 0 | left_hip_yaw | | 8 | head_roll |
| 1 | left_hip_roll | | **9** | **mouth** — no policy controls it |
| 2 | left_hip_pitch | | 10 | right_hip_yaw |
| 3 | left_knee | | 11 | right_hip_roll |
| 4 | left_ankle | | 12 | right_hip_pitch |
| 5 | neck_pitch | | 13 | right_knee |
| 6 | head_pitch | | 14 | right_ankle |
| 7 | head_yaw | | | |

Five joints per leg, four for the neck and head, one for the beak. Policies see **14**: the mouth
is skipped, and everything after index 9 shifts down by one. Notice too that the left and right
legs' home angles have opposite signs (`DEFAULT_POSITION` in `duck-control/src/model.rs`): the
servos are mounted mirrored.

## 2.4 The sensors

- **IMU** (on the `imu_to_dxl` board): a gyroscope (angular velocity, rad/s) and an on-chip
  fusion that outputs an orientation quaternion. The duck turns that into **projected gravity**
  (`duck-control/src/imu.rs`).
- **Servo feedback**: each servo reports its position, velocity, current, voltage and temperature.
- **Time-of-flight depth sensor** (8×8 depth grid, served by `tofd`): used for obstacle avoidance
  and mapping.
- **Camera** (H.264 over WebRTC, served by `mediad`).
- **NFC reader** in the head, a **gamepad** over Bluetooth, face **LEDs**, and a **speaker**.

## 2.5 The robot as data

Open **`kinematics/assets/alpha/`**. That is the MJCF file, MuJoCo's XML description of the
robot: links, joints, masses and meshes. The training simulator uses an MJCF of the same robot,
and the `kinematics` crate parses this one to compute where the feet and head are. Its test
`kinematics/tests/fk_against_mujoco.rs` checks the Rust forward kinematics against MuJoCo.

## Read

1. The [README](../README.md) and its videos.
2. [`docs/robot/cheatsheet.md`](../docs/robot/cheatsheet.md): skim it, to see what a user can do.
3. [`docs/design/robotd-design.md`](../docs/design/robotd-design.md) §1.1–1.3.
4. `duck-control/src/model.rs`: all of it. It is short and every number has a story.

## Checkpoint

- [ ] Draw the duck and label all 15 joints with their indices
- [ ] Why does the policy output positions instead of torques?
- [ ] Why are there 14 actions and not 15?
- [ ] What is ID 200, and why is it read in the same bus transaction as the servos?

Next: [Stage 3 — Control basics](03-control.md)
