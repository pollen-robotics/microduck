# navd — navigation on the floor the camera sees

`navd` runs [Navette](https://github.com/pollen-robotics/Navette) on a duck: the floor segmentation
model (`[floor_seg]`, run by `mediad`) says which pixels are walkable floor, and Navette's runtime
turns each look into a virtual laser scan, an occupancy grid, frontier exploration or a path to a
goal, and a speed and turn rate through a collision monitor. It is the same runtime Navette runs on
its other robots (`navette-runtime`, pure Rust, pinned to a commit in `navd/Cargo.toml`): the loop,
the controller and its dead-man, the survey, the explorer. `navd` is the duck under it and the ways
in.

This page owns the mechanism. The service is `navd`; the wire is `nav.*` and
`media.floorSubscribe` (`duck-ipc-proto`, whose doc comments are the contract); the duck's Navette
config is `navd/navette.toml` (built in, each number argued there) and `[nav]` in `robotd.toml`
overrides it per duck (`deploy/robotd.toml` comments each key). The model and its cost on the NPU
are [`../project/floor-seg-npu.md`](../project/floor-seg-npu.md)'s.

**Nothing to switch on.** Every daemon update installs the floor model from
`pollen-robotics/floor_seg` (`scripts/seed-floor.sh`, pinned in `Cargo.toml`), and `mediad` runs it
whenever `navd` subscribes, `[floor_seg] enabled` or not — that key is the console's always-on
overlay only. A fresh robot on a build with `navd` can be put in `watch` from the console.

**A second navigation stack, not a replacement.** `mapd` maps from the ToF where the duck stops
([`mapping-design.md`](mapping-design.md)); `autod` is the duck on its own
([`autonomous.md`](autonomous.md)). `navd` shares neither's map nor brain: the two approaches are
compared on the same robot, not merged.

## 1. The pieces

- **`navd/src/duck.rs`** — the duck behind Navette's robot contract (`navette_runtime::interfaces`):
  - the **camera** is `mediad`'s floor looks, each with the camera pose from `robot.state`'s
    kinematics at its capture;
  - the **IMU** is the head IMU (`head_imu.stream`), rotated into the camera frame;
  - Navette's "up" is the chip's own orientation (`HeadImuFrame.quat`, in `navd/src/up.rs`), not
    its attitude filter on the accelerometer, which the steps shake; the robot meta counts the
    looks dated after the newest IMU sample (`looks_before_imu`);
  - the **base** is the legs (`robot.move`; odometry from `robot.state`);
  - the **head** is held at the navigation pose and turned by the survey.
- **`navd/src/session.rs`** — the mode, and the runtime's life (§2).
- **`navd/src/server.rs`** — `nav.*` on `/run/navd/nav.sock`, from the runtime's status. This is
  the way in: the console's navigation panel (through `mediad`, like everything else on it) and
  `robotctl nav` switch the mode, set a goal, and draw the map, the scan and the plan. The
  console's floor overlay on the video is the mask navd is fed. Navette's own status page is not
  served on the duck.
- **`navd/src/config.rs`** — the Navette config: the built-in file (or `[nav] config`), with `[nav]`'s
  keys written over it.
- **`navd/src/slam.rs`** — what Navette's SLAM shadow reads (§1.1).

### 1.1 The SLAM, in shadow

`[slam]` in `navd/navette.toml` runs Navette's SLAM shadow (`live = false`): it maps the home from the
looks taken standing still, saves the map in `/var/lib/navd/maps`, and relocalises at a START, while the
navigator plans on its own map as before (Navette's `docs/SLAM.md` owns the SLAM). What `navd` adds:

- **The picture.** Place recognition needs images, and the floor feed carries masks. With `[slam]
  enabled`, `navd` asks `media.floorSubscribe` for `gray_width = 640`: each `media.floorSeen` then
  carries the same capture in grey, 640 × 360, base64 (`FloorSeen::gray`, v75). `navd` hands it to
  Navette as the frame's picture. `mediad` makes it only while a subscriber asks, one width at a time.
- **The files**, under `StateDirectory` (`/var/lib/navd`): the ORB vocabulary, shipped in the binary
  and written at start to `[slam] vocab`; the camera's calibration for the grey picture, written to
  `[adapter] calib` when the duck is opened, from the first look's intrinsics scaled from the mask's
  pixels to the picture's. One that cannot be written, or looks without a picture, is a warning and the
  SLAM off: navigation never waits on it. No ONNX runtime (`reloc = "votes"`), so
  `MemoryDenyWriteExecute` holds.
- **Relocalising from the head.** `reloc_look = "sweep"`: the START survey's head sweep is the look;
  only if that is not accepted does the duck turn in place (`look_deg` 180). Offline on goto6 (a map
  from the first lap, ten sweeps of the second): a sweep alone 7 of 10, with the turn 9 of 10, no
  false match.
- **A picture changes one more thing**: Navette's stuck check ("wheels turning, view still") needs one,
  so it runs on the duck from this build (`docs/project/navette-handoff.md` has what was measured).

The robot code started as Navette's Python adapter for the duck (Navette branch `microduck-python`),
which ran the same runtime from a laptop over an ssh tunnel. The behaviour below was tuned there, on
the DVT, on 2026-12-04.

## 2. The modes

- **`off`**: no runtime.
  - No subscription, so the floor model costs the NPU nothing.
  - The head is left alone.
- **`watch`**: the duck is opened and Navette's runtime is up and IDLE.
  - Every look is stepped and mapped while the duck stands still.
  - The legs get nothing. The head is held at the navigation pose.
- **`explore` / `goto`**: a run, a START in that mode.
  - `goto` walks to `nav.goal`'s point, in the runtime's odometry frame.

The runtime stays up from the first non-`off` mode until `off`, so the map carries over between
`watch` and runs. Navette keeps the map across a START only with SLAM, which the duck does not run,
so navd sets the runtime's `keep_map_without_slam`: without it, exploring then `goto` set off with
an empty map. The mode is read back from the runtime, not remembered, so a halt, the pad taking over
and a run that ended all show in `nav.status` as they happen.

**No page dead-man.** Navette halts a run when its page goes quiet; the console has no heartbeat,
so navd's config turns that off (`[page] timeout_s = 0`). The duck's stops are the pad,
`nav.mode off` (console, `robotctl nav mode off`) and `robotd`'s deadman if navd dies — as for the
first navd.

## 3. What the duck taught Navette

Each of these was measured on the DVT and is now a setting, either in `navd/navette.toml` or in
the adapter.

- **The walking camera shakes.** Walking, the camera pitches and rolls about ±7° at about 1.5 Hz.
  A frame taken mid-step puts the floor tens of centimetres off, because 1° of pitch at 0.24 m is
  that much at 1–2 m. So the map comes from standing still (`[survey]`):
  - Frames go into the map only once the legs have been still for 1 s (odometry under 2 cm/s and
    3°/s).
  - At START and every 1.5 m driven, the duck stops and does a survey:
    1. it maps straight ahead;
    2. it sweeps the head 90° to each side at 60°/s;
    3. it turns 180° in place;
    4. it sweeps again.
  - With the camera's wide view, one survey sees all around in about 20 s.
  - `[nav] map_moving = true` maps while walking too, for a gait that holds the head steady.
- **Odometry holds well**, so the duck walks 1.5 m at up to 0.3 m/s between surveys.
- **Each camera sits a little differently.** The DVT's camera looks 0.81° further down than the
  kinematics say. That puts a wall 6–7 cm too far at 1 m and about 20 cm too far at 1.5 m.
  - `[nav] camera_pitch_deg` corrects it per duck, and `[nav] camera_roll_deg` the roll: Ducky's
    camera is turned +2.0° against its head IMU, which put walls at the image sides too far on one
    side and too near on the other (goto6, 2026-12-26).
  - Measure it facing a wall with Navette's `tools/microduck/tof_check.py --fit`, which compares the
    camera's floor geometry with the head ToF.
  - With it set, the camera agrees with the ToF within about 1 cm from 0.5 m to 1.5 m.
  - `[adapter] camera_roll_deg` does the same for a camera turned about its own axis, which puts the
    floor too high on one side of the picture. Ducky's recordings (2026-12-16) fit best at 1.6°: with
    it the standing looks to the side agree better with the ones ahead. Not confirmed by a run yet.
- **The head ToF's range convention is open.** The DVT's wall tests (2026-12-04) fit a distance
  along the sensor's axis better than one along each zone's beam, which is how
  `kinematics/src/tof.rs` reads it; ST's forum answers on the VL53L5CX/L8CX say the same. Not
  settled: more measurements first, and nothing in navd depends on it (the ToF only checked the
  camera's pitch).
- **Timing.**
  - A look's `t_ns` is when its picture was taken: the driver's stamp, moved to the middle of the
    exposure. The stamp is a fixed lag before the middle row, so the instant is
    `stamp + lag - exposure / 2`. Measured on the GC2093 against the head IMU (2026-12-15):
    `lag` 36 ms, one line 29.6 µs. `mediad` applies it, reading the sensor's `exposure` at most every
    500 ms. The IMX219 is not measured and keeps the stamp as it is.
  - `robot.state` is stamped about 21 ms earlier than the head IMU for the same motion
    (`[adapter] state_lead_s`). Measured on Ducky (2026-12-15), head rate from the encoders against
    the head IMU's gyro: 21-24 ms on nod, roll and turn. Looks, dated at mid-exposure, are on the
    IMU's timing, so one value serves both.
  - Everything is `CLOCK_MONOTONIC`, the runtime's clock too.
- **The head.** `robotd`'s idle look-around starts after 2 s without a head command, so `navd`
  resends the navigation pose at 20 Hz while the runtime is up. Until the runtime is up the head
  is `robotd`'s, so opening the duck waits, up to 4 s, for the head to be still at the navigation
  pose before the runtime gets it: on Ducky (2026-12-31) an `explore` from `off` had the first
  look 17° off the base's axis and the START look-down on a head still rising.
  - The survey turns the head. The yaw joint sits after the pitches, so on a lowered head the turn
    also rolls the camera: 20-33° at 60-75° of yaw with the head 0.48 rad down (measured on Ducky,
    2026-12-16). There the floor model called up to 20 % of the floor an obstacle, against 1-2 %
    straight ahead. `navd` rolls the head back, up to the joint's 25°.
  - **It looks down** by `[adapter] glance_pitch` (rad, on top of `head_nav`; 0 = never, as shipped)
    at the ground the camera does not see at the navigation pose: at START, where a never-seen blind
    zone stops the duck, and where the explorer has stood 1 s with no way forward. That last case is
    for a false obstacle mapped at the picture's bottom edge, which blocks every path from where the
    duck stands (Ducky, 2026-12-16). Not tried on a duck yet, so no angle is recommended.
  - `is_back` reads the measured head yaw, and after a look-down the head pitch, against the pitch
    measured before it, once the head had been still at the navigation pose for 0.8 s (yaw and
    pitch within 0.05 rad). A look-down asked of a head still moving keeps the last such pitch, or
    reads the yaw alone if there is none yet.
- **The head IMU's "up" settled** by about 0.6° over its first ~10 s with Navette's own filter;
  the chip's fusion that replaced it is not measured. Give a fresh `watch` that long before
  trusting far ranges.

## 4. The legs, and who else has them

`navd` adds no arbitration. `robotd`'s twist slot is last-writer-wins and expires with the
deadman, and `robot.state.movement.source` names whoever filled it
([`architecture.md`](architecture.md) §6). `navd` says `hello` as `navd`.

**Refused at START, a FAULT once running.** A START is refused, and a run already going halts with a
FAULT that says why, when:
- **the duck on its own is on**;
- **someone else's twist is live** (`source` is not `navd` and the deadman has not fired): the pad,
  `netpadd`, a console.
  - **A connected pad holds the legs even at rest**: `padd` heartbeats a zero twist every 100 ms, so
    switch the pad off first;
- **the robot is down or not walking** (`policy` other than `walk`/`stand`). `navd` never stands the
  robot up.

**How the legs are driven.** While running, the runtime sends its `(v, w)` at `controller.cmd_hz`.
- **A turn on the spot** (`v` = 0) goes out at 1.5 rad/s or more, whatever the runtime's `w` and
  `w_max`: from a settled stand the gait may ignore a slower one. Measured on one duck (2026-12-16):
  0.6 rad/s never turned it, 1.2 only to the right, 1.5 both ways (at about 0.8 rad/s). The run's
  `commands.csv` and `nav.status` show the runtime's `w`, not this one.
  - **A frozen turn is kicked.** Even 1.5 rad/s is ignored now and then (one left turn in ten from a
    stand). A turn that gained under 4° in 0.8 s gets 0.4 s the other way, then is asked again, before
    Navette's own "cannot turn" stop. Turns that work gain 8° or more. Not tried on a duck yet.
- **On a stop**, the base sends **one** zero `robot.move`, then nothing, so it does not fight the pad
  that just took over.
- **Leaving `navd`** (SIGTERM) stops the run.
- **Dying without a stop** leaves `robotd`'s deadman to stop the duck within `[safety] deadman_ms`.

## 5. Not done, not known

- **The gait's stopping distance** (`lag_s`, `decel`) is not measured. Measure it as the Mini's was:
  stop commands at three speeds, the distance travelled, a least-squares fit.
- **`camera_pitch_deg` is per duck and set by hand.** The idea for later is a calibration: face a
  wall, let the ToF give the distance, fit the offset, keyed on `system.info`'s serial.
- **The SLAM is a shadow.** It saves a map and relocalises, but the navigator still plans on odometry:
  drift is still navigation's drift.
- **`goto`'s frame** is the runtime's odometry frame, not one re-based where navigation was switched
  on.

[`NavPose`]: ../../duck-ipc-proto/src/lib.rs
