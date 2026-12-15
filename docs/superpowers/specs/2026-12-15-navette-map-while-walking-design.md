# Navette: map while walking — design

Status: draft, for Steve's approval. Branch `navette-map-walking`, from `navette` (`d312b09f`).

## 1. Why

Navette runs on the duck but maps only standing still: a ~20 s survey every 1.5 m
([`navette-handoff.md`](../../project/navette-handoff.md)). The walking camera shakes ±7°, and a frame taken
mid-step puts the floor at the wrong distance. That is too slow to be useful.

**Goal:** scans good enough to go into the map while the duck walks.

**Non-goals:** SLAM on the duck, a new gait, a camera gimbal, replacing `mapd`.

**Anti-goals:** changing how Navette behaves on its other robots; a console picture that is unusable indoors.

## 2. What we measured

Ducky (`face-board-v1`, build `dc0d1703`), 2026-12-15, against an ArUco board (85 mm markers).

| What | Result |
|---|---|
| Shutter chosen by auto-exposure | 1350 lines, ~40 ms; the camera drops to 25 fps |
| Board readable while walking, head above 1 rad/s | 40 ms shutter: 1 image of 49. 8 ms: 39 of 54 |
| Image instant, mid-row, against its stamp | +16 ms at a 40 ms shutter, +31 ms at 8 ms (nodding head) |
| Rolling shutter, top to bottom | 29 ± 2 ms (the sensor's numbers give ~32) |
| Walking tilt error, 8 ms shutter, timing as today | pitch 1.07°, roll 2.1° rms |
| The same, +31 ms | pitch 0.45°, roll 0.7° rms |
| The same, with Navette's own filter instead of the chip's orientation | pitch 0.50°, roll 1.2° rms |

+31 ms came from the head test; the walk's own best fit is +30 ms. At 0.24 m of camera height, 0.45° of pitch
is ~3.5 cm at 1 m and ~13 cm at 2 m.

**Weak points.** One walk, 52 usable images (43 for pitch), one room. Above 3 rad/s only 4 of 13 images were
fully readable, so the fastest moments are under-represented. Tilt was measured, not the map. The floor mask at
8 ms was judged by eye, standing: good, but image noise went from 1.3 to about 10 grey levels.

### Two causes

1. **Blur.** The sensor's tuning file, `/etc/iqfiles/gc2093_SIDB205300385-VA_default.json`, spends shutter before
   gain: `TimeDot [0, 0.04, 0.04, 0.04, 0.05, 0.05]` against `GainDot [1, 1, 4, 8, 10, 16]`. `mediad`'s own loop
   stops at 11.4 ms before adding gain, so that a walking robot's picture is not smeared (`mediad/src/sensor.rs`),
   but it does not run on this board: exposure there is rkaiq's (`Metering::Rkaiq`).
2. **Timing.** A look is dated by its driver stamp. The picture's real instant is later and depends on the shutter:

       t_image = stamp + 36 ms − exposure / 2        (mid-row)

   At 1.4 rad/s, 30 ms is 2.4° of tilt.

## 3. Approaches

**Shutter**

| | For | Against |
|---|---|---|
| **A. Change rkaiq's exposure route (recommended)** | One line of tuning; still one writer on the sensor; noise reduction keeps following the gain | Applies to the console's picture too; the file belongs to the OS image (`microduck_yocto`) |
| B. Turn rkaiq's AE off, run `mediad`'s loop | The loop exists, with the right caps; could change at run time | Also needs the tuning file changed; noise reduction may no longer follow the gain; two loops fought here before |
| C. Fixed shutter while navigating | Simplest to test, as we did | No adaptation to light: wrong in the next room |

**Timing**

| | For | Against |
|---|---|---|
| **A. `mediad` dates each look at mid-exposure (recommended)** | It owns the sensor and its exposure; no wire change; every reader of a look is right | `mediad` must know the current exposure |
| B. `navd` adds a constant | One line | Wrong as soon as the shutter moves |
| C. Send the exposure, `navd` computes | Explicit | API bump, and sensor facts in a navigation daemon |

## 4. Design

### 4.1 Shutter (`microduck_yocto`, tuning file)

Proposed route: shutter to 8 ms, gain to 8×, then both, never past 22.9 ms (`mediad`'s hard cap, which also keeps
30 fps).

    TimeDot  [0, 0.008, 0.008, 0.008, 0.0114, 0.0229]
    GainDot  [1, 1,     4,     8,     11,     16]

Tried first by hand on Ducky, with the original file kept beside it. The file goes into the image only once §5
passes.

### 4.2 Timing (`mediad`)

- The GC2093 profile in `sensor.rs` gets its measured lag (36 ms) and line time (29.6 µs).
- `mediad` reads the sensor's exposure about twice a second. It must not start a `v4l2-ctl` per look: one call
  costs ~43 ms of CPU.
- `FloorSeen.t_ns` becomes `stamp + lag − exposure / 2`. Its meaning, when the picture was taken, is unchanged.
  `rtp_ts` is untouched, so the console's overlay still matches its frame.
- A sensor with no measured lag keeps today's stamp.

### 4.3 IMU (`robotd`, `navd`)

- **The sample must have arrived.** `robotd` drains the head IMU every ~67 ms. With looks dated ~31 ms later, the
  sample after a look may not be there yet, and Navette then silently uses the last one it has. `WAKE_HZ` goes from
  15 to 30, and `navd` logs how often a look was newer than the newest sample.
- **The chip's orientation.** Navette's runtime always builds its own filter (`runtime.rs`, `default_up_filter`).
  It gets an option to be given another; the default stays what it is. `navd` passes one that returns the chip's
  "up". This is the only change in Navette.

### 4.4 Mapping

`[nav] map_moving = true`, on Ducky only, until §5 passes. The survey stays available.

### Not now

- Rows timed one by one in Navette: for roll it changed nothing measurable.
- The head IMU at 240 Hz: worth trying if fast steps remain the main error.
- `TiltTrust` ignoring the head's rotation rate (`navigator.rs:440` passes `None`): the natural next step if bad
  frames still reach the map.

## 5. Steps and checks

Each step is checked before the next. Every one that moves the duck needs a go from the person beside it.

1. **Shutter.** → the board is readable in at least 70 % of walking images above 1 rad/s; the floor mask and the
   console's picture are acceptable in daylight, in room light and in a dim room.
2. **Timing.** → unit tests on the dating formula; on the robot, the head test finds 0 ± 5 ms left, at two
   different shutters.
3. **IMU.** → no look newer than the newest sample over a 60 s walk; walking pitch error ≤ 0.6° and roll ≤ 1° rms,
   over at least three walks.
4. **Map.** → the same room mapped twice, walking and stop-and-look: walls agree within 10 cm, no phantom obstacle
   across the path, and the time each took.
5. **Navette.** → its test suite passes with no golden file changed, before the option is merged.

Before the duck drives itself while mapping, measure its stopping distance: `decel` and `base_lag_s` are assumed
values and the collision monitor relies on them.

## 6. Open

- **rkaiq's auto-exposure may not always start.** After `rkaiq_3A` and `mediad` were restarted on 2026-12-15, the
  sensor stayed at exactly `mediad`'s starting values (385 lines, gain 256) for over two minutes, both services
  active. Cause not known. §4.1 relies on that loop, so step 1 also checks that it runs after a restart and after
  a boot. If it is not reliable, shutter approach B comes back.

- **Noise in dim rooms.** If the floor model fails at high gain, the choice is a longer shutter (12 ms) or fewer
  mapped frames. Step 1 decides.
- **Does the 36 ms hold on every `face-board-v1`?** It should, as the sensor and driver are the same. Check it on a
  second duck.
- **The handoff says camera and head IMU agree within ±5 ms.** This measurement disagrees. When step 2 passes,
  correct `navd-design.md` and the comments in `navd/src/duck.rs`.
