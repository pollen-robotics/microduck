# Navette: map while walking — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Floor scans good enough to go into Navette's map while the duck walks.

**Architecture:** The camera's tuning file caps the shutter. `mediad` dates each floor look at mid-exposure.
`robotd` drains the head IMU more often, and `navd` gives Navette the chip's orientation through a new optional
hook. Each part is measured on Ducky before the next relies on it.

**Tech Stack:** Rust 2024 workspace (`mediad`, `robotd`, `navd`), Navette's Rust workspace, rkaiq's JSON tuning
file, Python measurement scripts on the laptop.

**Spec:** `docs/superpowers/specs/2026-12-15-navette-map-while-walking-design.md`. Read it first.

## Global Constraints

- **microduck:** branch `navette-map-walking`, worktree `microduck-wt-navette`. **Navette:** a new branch
  `up-filter-option` from `origin/microduck-rust` (`c27385b`). Commit per task; push nothing without Steve's go.
- **Checks on each crate touched:** `cargo +1.94.1 check --workspace`, `cargo fmt --all`,
  `RUSTFLAGS="-D warnings" cargo clippy -p <crate> --all-targets`, `cargo test -p <crate>`.
- **Navette's other robots:** default behaviour unchanged, no golden file modified.
- **No wire change:** `FloorSeen.t_ns` keeps its meaning, `rtp_ts` is untouched, `API_VERSION` does not move.
- **Values:** GC2093 lag 36 ms, line 29.6 µs; shutter 8 ms; `WAKE_HZ` 30.
- **Anything that moves the duck, or that Steve must do, needs his "go" first.** The duck cannot walk backward.
- Recordings and camera images are never committed or uploaded.

## Review Focus

1. Auto-exposure that never starts after a restart (seen once on 2026-12-15): noticed, not mistaken for a working
   shutter cap. → Task 1.
2. The exposure cannot be read: looks keep today's stamp and the journal says so once. → Task 2.
3. A sensor with no measured lag (IMX219, simulation): stamps unchanged. → Task 2.
4. A look dated later than now, or not after the previous one when the shutter jumps: never in the future; `navd`
   already drops a look that is not newer. → Task 2.
5. The chip's quaternion is missing or not finite: no "up" for that sample, so Navette takes no step rather than
   using a wrong one. → Task 5.

---

### Task 1: Cap the shutter (tuning file, on Ducky)

**Files:**
- Modify on Ducky: `/etc/iqfiles/gc2093_SIDB205300385-VA_default.json`, `LinearAeCtrl` → `Route` (line 229)
- Later, in `microduck_yocto` (not cloned here): the same file

**Interfaces:**
- Produces: a shutter of about 270 lines (8 ms) in room light; Task 6 measures with it.

- [ ] **Step 1: Back the file up and change the route.** Steve runs it (`sudo`). Keep a `.orig` beside the file.
  In `LinearAeCtrl.Route` only:

  ```
  "TimeDot": [0, 0.008, 0.008, 0.008, 0.0114, 0.0229],
  "GainDot": [1, 1, 4, 8, 11, 16],
  ```

- [ ] **Step 2: Restart and read the sensor.** `sudo systemctl restart mediad`, then
  `v4l2-ctl -d /dev/video0 -C exposure,analogue_gain`.
  Expected in room light: exposure ≤ 275, gain above 64, and **not** 385 / 256, which are `mediad`'s starting
  values and mean the loop never ran.
- [ ] **Step 3: Check that the loop follows the light.** Cover the lens by hand for 5 s, then uncover it.
  Expected: the gain rises, then returns to within 20 % of its first value.
- [ ] **Step 4: Check that it starts reliably.** Repeat Step 2 after five `mediad` restarts and one reboot.
  A reboot closes Wi-Fi SSH, so Steve reopens it.
  Expected: never 385 / 256. If it is even once, stop: the spec's approach B is back on the table.
- [ ] **Step 5: Look at the floor mask and the console picture** in daylight, room light and a dim room, standing.
  Record 10 s in each and compare brightness, noise and mask flicker with `compare.py`.
  Expected: flickering pixels ≤ 3 % (2.0 % measured at 8 ms, 0.9 % at 40 ms); Steve accepts the picture.
  If only the dim room fails, try `0.012` for the three `0.008` and repeat Steps 2, 3 and 5.
- [ ] **Step 6: Record the values kept** in the spec §4.1 and commit. The `microduck_yocto` change waits for Task 7.

To undo: copy `.orig` back and restart `mediad`.

---

### Task 2: Date looks at mid-exposure (`mediad`)

**Files:**
- Modify: `mediad/src/sensor.rs` (the `Sensor` struct, `IMX219`, `GC2093`)
- Modify: `mediad/src/exposure.rs` (reading the control)
- Modify: `mediad/src/floor.rs` (`start`, `runtime::Looker`, where `FloorSeen` is built), `mediad/src/main.rs:599`
- Modify: `docs/design/navd-design.md`, "Timing"
- Test: the `tests` modules of `sensor.rs` and `floor.rs`

**Interfaces:**
- Produces:
  - `pub struct ImageTiming { pub lag_ns: u64, pub line_ns: u64 }` and `Sensor::timing: Option<ImageTiming>`
  - `impl ImageTiming { pub fn image_time(&self, stamp_ns: u64, exposure_lines: u32, now_ns: u64) -> u64 }`
  - `pub fn exposure_lines(device: &std::fs::File) -> std::io::Result<u32>` in `exposure.rs`

- [ ] **Step 1: Write the failing tests** in `sensor.rs`:

  ```rust
  #[test]
  fn a_look_is_dated_at_mid_exposure() {
      let t = GC2093.timing.expect("measured");
      let (stamp, later) = (10_000_000_000, 11_000_000_000);
      // 270 lines = 7.992 ms: 36 - 3.996; 1350 lines = 39.96 ms: 36 - 19.98
      assert_eq!(t.image_time(stamp, 270, later), stamp + 32_004_000);
      assert_eq!(t.image_time(stamp, 1350, later), stamp + 16_020_000);
  }

  #[test]
  fn a_look_is_never_dated_in_the_future() {
      let t = GC2093.timing.expect("measured");
      assert_eq!(t.image_time(10_000_000_000, 270, 10_005_000_000), 10_005_000_000);
  }

  #[test]
  fn a_sensor_nobody_measured_has_no_timing() {
      assert!(IMX219.timing.is_none());
  }
  ```

- [ ] **Step 2: Run them.** `cargo test -p mediad --lib sensor`. Expected: does not compile, no field `timing`.
- [ ] **Step 3: Implement `ImageTiming`.** GC2093: `lag_ns: 36_000_000, line_ns: 29_600`. The comment says where
  36 ms comes from (Ducky, 2026-12-15: +16 ms at 40 ms of shutter, +31 ms at 8 ms) and that it is mid-row.
- [ ] **Step 4: Implement `exposure_lines`** with `VIDIOC_G_CTRL` (`0xC008_561B`) on
  `#[repr(C)] struct { id: u32, value: i32 }`, id `V4L2_CID_EXPOSURE` = `0x0098_0911`. An ioctl rather than
  `v4l2-ctl`, which costs ~43 ms of CPU a call. Same `cfg(target_os = "linux")` as the other capture code.
- [ ] **Step 5: Write the failing test of the fallback** in `floor.rs`, for a pure helper
  `fn dated(stamp_ns: u64, timing: Option<ImageTiming>, lines: Option<u32>, now_ns: u64) -> u64`:

  ```rust
  #[test]
  fn a_look_keeps_its_stamp_without_a_timing_or_an_exposure() {
      let t = crate::sensor::GC2093.timing;
      assert_eq!(dated(5_000, None, Some(270), 1_000_000_000), 5_000);
      assert_eq!(dated(5_000, t, None, 1_000_000_000), 5_000);
      assert_eq!(dated(5_000, t, Some(270), 1_000_000_000), 32_009_000);
  }
  ```

- [ ] **Step 6: Use it in the looker.** `floor::start` and `Looker` take `device: Option<String>`, the camera's
  capture node from `main.rs` (`None` for the test and simulated sources). The looker reads the exposure at most
  every 500 ms, right after taking a frame. A failed read gives `None`, warned once per distinct message. Only
  `FloorSeen.t_ns` changes; `rtp_ts` still comes from `running_ns`.
- [ ] **Step 7: Run the tests and the Global Constraints checks** for `mediad`. Expected: all pass.
- [ ] **Step 8: Correct `navd-design.md`** "Timing": replace the ±5 ms line with the formula, what it was measured
  on, and that `mediad` applies it.
- [ ] **Step 9: Commit.** `mediad: date floor looks at mid-exposure`

---

### Task 3: Drain the head IMU at 30 Hz (`robotd`)

**Files:**
- Modify: `robotd/src/head_imu.rs:37-38`, the module comment (line 13) and the `MAX_WORDS` comment
- Modify: `navd/navette.toml`, the comment above `imu_max_age_s`

**Interfaces:**
- Produces: samples at most ~33 ms old when they reach `navd`, instead of ~67 ms.

- [ ] **Step 1: Set `WAKE_HZ` to 30** and correct the comments: two samples a wakeup, not four. `SAMPLE_HZ` stays 60.
- [ ] **Step 2: Run the Global Constraints checks** for `robotd`. Expected: all pass.
- [ ] **Step 3: Commit.** `robotd: drain the head IMU at 30 Hz`

The CPU cost is measured on the robot in Task 6.

---

### Task 4: An optional attitude filter (Navette)

**Files:**
- Modify: `crates/navette-runtime/src/up.rs`, `crates/navette-runtime/src/runtime.rs` (`Options`, `Runtime::spawn`)
- Test: `crates/navette-runtime/tests/end_to_end.rs`

**Interfaces:**
- Produces: `pub type SharedMakeFilter = Arc<dyn Fn(f64) -> Box<dyn UpFilter> + Send + Sync>` in `up.rs`, and
  `Options::up_filter: Option<SharedMakeFilter>`. `None` means `default_up_filter`. `Arc`, because `Options` is
  `Clone`.

- [ ] **Step 1: Run the whole suite before any change** and keep the result:
  `cargo test --release --workspace --exclude navette-py`.
- [ ] **Step 2: Write the failing test** `the_options_up_filter_is_the_one_used`, beside the existing
  `Runtime::spawn` test (`end_to_end.rs:530`): pass a factory that sets an `AtomicBool` and returns
  `default_up_filter(g)`; assert that the flag is set once the run has stepped.
- [ ] **Step 3: Run it.** Expected: does not compile, no field `up_filter`.
- [ ] **Step 4: Implement:** default `None` in `Options::new`; in `spawn`, box the given factory, or
  `default_up_filter` as today. No config key, no Python option.
- [ ] **Step 5: Run the whole suite again.** Expected: Step 1's result plus the new test, and
  `git diff --stat origin/microduck-rust` lists no golden file.
- [ ] **Step 6: Commit.** `runtime: an optional attitude filter, the default unchanged`

---

### Task 5: The chip's orientation (`navd`)

**Files:**
- Create: `navd/src/up.rs`
- Modify: `navd/src/duck.rs` (`on_imu`, `open`), `navd/src/session.rs` (`open`), `navd/src/main.rs` (the module),
  `navd/Cargo.toml` (Navette's `rev`)
- Test: the `tests` modules of `up.rs` and `duck.rs`

**Interfaces:**
- Consumes: Task 4's `Options::up_filter`.
- Produces:
  - `pub struct ChipUp`, shared through an `Arc`, with `push(&self, t: f64, up: [f64; 3])`,
    `at(&self, t: f64) -> Option<[f64; 3]>` (the sample pushed at exactly `t`), and
    `filter(self: &Arc<Self>) -> SharedMakeFilter`
  - `pub fn up_in_camera(quat: [f64; 4], imu_to_camera: &M3) -> Option<[f64; 3]>`
  - `duck::open` also returns the `Arc<ChipUp>`

Navette's `UpFilter::update` receives only `t`, gyro and accel, so the chip's "up" travels beside the sample, found
by its time. The filter returns `at(t)` and ignores the rest.

- [ ] **Step 1: Write the failing tests** in `up.rs`:
  - `level_is_up_along_z`: quaternion `[1, 0, 0, 0]` and an identity mount give `[0, 0, 1]`.
  - `a_roll_turns_up`: +90° about x, `[FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0, 0]`, gives `[0, 1, 0]` within 1e-9. The
    quaternion takes sensor axes to the world, so "up" is the third row of its matrix.
  - `no_quaternion_no_up`: a zero quaternion and one holding a NaN give `None`.
  - `a_sample_with_no_up_gives_none`: `update` at a time never pushed returns `None`.
  - `old_ups_are_forgotten`: after 5 s of pushes at 60 Hz, the first one is gone.
- [ ] **Step 2: Run them.** `cargo test -p navd up`. Expected: does not compile.
- [ ] **Step 3: Implement `up.rs`**, keeping 2 s of history. Confirm the quaternion's order (w first) against
  `HeadImuFrame`'s doc.
- [ ] **Step 4: Wire it.** `on_imu` pushes the "up" before the sample it belongs to, so the filter never finds a
  sample without it. `session.rs` sets `options.up_filter = Some(chip.filter())`.
- [ ] **Step 5: Count looks newer than the IMU.** `DuckCamera::read` compares each look's `t_ns` with the newest
  sample's. `Hooks::meta` reports the count as `looks_before_imu` next to `frames_dropped`; `navd` logs it once a
  minute when it is not zero. Test in `duck.rs`: a look 20 ms after the newest sample counts, one before it does not.
- [ ] **Step 6: Point Navette's `rev` at Task 4's commit.** It must be on GitHub, so this needs Steve's go to push
  `up-filter-option`. Until then, build with a local `[patch]`, not committed.
- [ ] **Step 7: Run the Global Constraints checks** for `navd`. Expected: all pass.
- [ ] **Step 8: Commit.** `navd: Navette's up is the chip's orientation`

---

### Task 6: Measure on Ducky

**Files:**
- Scripts: `bench_data_backup/shake-2026-12-15/` (outside the repo)
- Modify: the spec, §2 and §5, with the results

**Interfaces:**
- Consumes: Tasks 1, 2, 3 and 5, installed as a dev build. Installing on Ducky needs Steve's go.

- [ ] **Step 1: Measure the scripts' clock offset again**; it changes at every boot: `date` minus `/proc/uptime`.
- [ ] **Step 2: Teach the scripts the new stamp.** They date images from `media.frame`, which Task 2 leaves alone.
  Add an option that takes the looks' `t_ns` instead.
- [ ] **Step 3: Head test (go needed: the head moves ±7° for 75 s)**, once at 8 ms and once at about 15 ms.
  Expected: 0 ± 5 ms left in nod and turn, both times.
- [ ] **Step 4: Three walks towards the board (go needed: Steve drives, forward only).**
  Expected: the board readable in ≥ 70 % of images above 1 rad/s; pitch ≤ 0.6° and roll ≤ 1° rms.
- [ ] **Step 5: A 60 s walk with `nav.mode watch`.** Expected: `looks_before_imu` at 0. Also compare `robotd`'s CPU
  with the build before Task 3; more than 1 point of a core is a question for Steve.
- [ ] **Step 6: Looks against the measured `head_yaw`, during a survey head sweep (go needed: the head moves).**
  Expected: no heading offset that grows with the sweep rate. Must pass before `map_moving`.
- [ ] **Step 7: Standing, compare the chip's "up" with Navette's own filter.** Expected: under 0.2° apart. More
  means `camera_pitch_deg`, fitted with Navette's filter, must be refitted.
- [ ] **Step 8: Restart `robotd` during `nav.mode watch` and look at the first samples.** Expected: no "up"
  about 90° off.
- [ ] **Step 9: Write the results in the spec and commit.** A check that fails stops the plan here.

---

### Task 7: Map while walking, then hand over

**Files:**
- Modify on Ducky: `robotd.toml`, `[nav] map_moving = true`
- Modify: `docs/design/navd-design.md`, `docs/project/navette-handoff.md`, the comments in `navd/navette.toml`

- [ ] **Step 1: Measure the stopping distance (go needed: the duck walks)**: five stops from 0.3 m/s. Put the
  measured `decel` and `base_lag_s` in `navd/navette.toml`. Do this before the duck drives itself.
- [ ] **Step 2: Map the same room twice (go needed)**, stop-and-look then walking, and record how long each took.
  Expected: walls agree within 10 cm, no phantom obstacle across the path.
- [ ] **Step 3: Steve decides the default** of `map_moving` in `navette.toml` from those maps.
- [ ] **Step 4: Update the two docs** with what was measured, and commit.
- [ ] **Step 5: Propose the pull requests**, each needing Steve's go: the tuning file to `microduck_yocto`,
  `up-filter-option` to Navette, `navette-map-walking` to `navette`.

## Not in this plan

Consolidating Navette's other branches into its `main`, per-row timing, and the 240 Hz IMU. The merges are
independent of this work and deserve their own short plan.
