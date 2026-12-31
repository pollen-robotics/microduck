# Navette on the Microduck: handoff

For Steve, 2026-12-15. Where the work stands, how to run it, what was measured, and what to do next.
How it works is [`navd-design.md`](../design/navd-design.md)'s; the model on the NPU is
[`floor-seg-npu.md`](floor-seg-npu.md)'s. This page doesn't repeat them.

## In short

- **Navette runs entirely on the duck, in Rust.** A daemon, `navd`, embeds `navette-runtime`. `mediad`
  runs your floor model on the RK3566's NPU (fp16, ~38 ms a look, 10 Hz). No Python on the duck, no
  laptop, no tunnel: the robot's console shows the map and switches the modes.
- **It has explored on a real duck**: one short run on 2026-12-08 surveyed, then drove. Your Python
  runtime, with a duck adapter on a laptop, was tested more and works well.
- **The last fix has not been tried on a robot.** In that run the console's map stayed empty. The fix is
  built and published. Start there ([Next steps](#next-steps)).
- **The duck maps only while standing still**, because the camera shakes too much when it walks.
- Nothing is merged: two pull requests are waiting for you on Navette, and the microduck branch has none.

## Runs on Ducky, 2026-12-30 and 31: branch `navette-proto`

This section supersedes the ones below where they disagree. The Navette commits are on its
`microduck-proto` branch. Each is behind a setting whose default keeps the old behaviour, and
`navd/navette.toml` turns it on.

**Fixed, and checked on Ducky:**

- **The map no longer takes the walking frames.** With a saved map, Navette's relocalisation wrapper
  (`RelocLook`) did not pass the "map only when still" switch to the navigator. That added about 1,000
  shaky frames to the map in 3 minutes. Fixed in Navette 9c2cb70; the 31st's run added none.
- **`[explore] target_timeout_s = 90`**: the duck gets more time per exploration target.
- **`[perception] pitch_check_deg = 14`**: the duck's camera pitches 13-29° while it walks, so the default
  check (6°) fired on almost every frame.
- **The head settle (navd)**: a look down now judges the head from where it settled, and the start waits
  up to 4 s for the head to reach the navigation pose.

**Built, not yet checked on Ducky:**

- **`[slam] vote_yaw`**: an image vote now takes the yaw between the view and the map image it matched.
  From mark 2 the votes had disagreed by 30-66° and relocalisation failed. Offline it is accepted within
  0.14 m, with no false accept once the nearby map images are removed.
- **Relocalisation: sweep, turn, sweep** (`sweep_view_deg = 15`, `look_net`, `look_sweeps = 3`,
  `look_deg = 120`). The head sweep had given only 3 directions, and the walk's sway made the turn
  count 222° for a 142° turn. The duck now takes a view every 15° of a ±60° head sweep, turns 120° by
  net heading, stops, and sweeps again, up to 3 sweeps (360°). The turn is capped (logged).
- **The dog bed loop**: a low plastic rim with carpet inside. The rim is dotted in the grid, so targets
  behind it look reachable. `[explore] blocked_ban_n = 2` bans a target blocked twice, and
  `slow_m = 0.45` slows down when an obstacle lies within 0.45 m along the chosen path (only the path,
  so passage walls don't slow it in doorways).
- **After a carry the duck relocalises.** Turning navigation off and on restarts Navette's runtime, so
  the next START relocalises. "START: keeps this session's map" only keeps the cells seen in watch mode
  since that restart.

**Open:**

- **The rim gaps themselves**: free-space tracing likely erases the rim's cells. The fix is in the grid
  (Navette's `NEAR_M`, today a constant), not in the planner.
- **"no way forward" in doorways**: likely the near band at the image corners. Not proven.
- A carry while navigation stays on relies on Navette's head-IMU handling detector. robotd's `[pickup]`
  detector could feed it instead.
- SLAM live, the ToF, and per-duck settings in the user layer (`robotctl configure`).

## SLAM in shadow, 2026-12-26: branch `navette-proto`

This section supersedes the rest of the page where they disagree. How it works is
[`navd-design.md`](../design/navd-design.md) §1.1's.

**What changed:** Navette's SLAM runs on the duck, in shadow. It builds a map of the home from the looks
taken standing still, saves it in `/var/lib/navd/maps`, and relocalises at a START. The navigator still
plans on odometry, as before. `mediad` sends `navd` each floor look's picture in grey for place
recognition (`media.floorSubscribe gray_width`, API v75: install `mediad` and `navd` together).

**Relocalising from the head first.** At a START that needs it (a saved map at the first START, or after a
handling), the START survey's head sweep is the look. The duck turns in place (180°) only if the sweep is
not accepted, and the turn's views are added to the sweep's. If that fails too, the run maps on unplaced,
as before. Measured offline on goto6 (map from the first lap, ten sweeps of the second, ORB votes):

| Look | Relocalised | Error against odometry |
|---|---|---|
| Head sweep alone (±60°) | 7 of 10 | 0.03-0.37 m, up to 21° |
| Sweep + turn at the same spot | 9 of 10 | 0.03-0.34 m, up to 19° |
| Sweeps away from a 60 s map | 0 of 19 accepted | none false |

Most of the heading error is the odometry's own drift (about 15° by the end of the run): three sweeps at
one spot agree with each other.

**Known limits:**

- **About 10% of the SLAM's scan matches are accepted** (goto6: 6 of 60); the shadow's map corrections are
  rough.
- **Doubled walls** in the maps are mostly false floor on a shiny low kitchen appliance (floor_seg), not
  drift.
- **A relocalisation puts the duck at the matched keyframe's position**: within the keyframe spacing
  (0.5 m).
- **The handling detector** (a lifted duck starts a new map chunk) was checked on only 53 s of standing on
  goto6: no false event, peak 0.50 m/s² against a 0.8 threshold.
- **Navette's stuck check now runs** (it needs a picture): on goto6 it never came near firing (the image
  changed by at least 7.9, threshold 4, over 1223 checks), so it will not catch a stumble either.
- **The ToF is still not used.**
- **`[nav] survey = false` switches the SLAM off** too: it maps from the survey's still looks.

**To do, in order:**

1. **Try it on Ducky:** a run to save a map, then a second run from another spot: does the sweep
   relocalise, and how long does the relocalisation take on the board (laptop: about 0.5 s)?
2. **Pickup detection** pauses a duck stepping off from standing (below).
3. **SLAM live** (the navigator follows the corrections) once the matches are trusted.
4. **floor_seg** at doors and on shiny low furniture, and **the ToF** for close obstacles.
5. **Merge `main`** into the branch: the API versions (now 75 here) are renumbered then.

## The prototype, 2026-12-18: branch `navette-proto`

**What works on Ducky:** explore a room for a few minutes without falling, then **goto** a point on the map
and back to where it started, arriving within a few centimetres. The map is kept between modes (explore,
then goto), but not when navigation is switched off or `navd` restarts.

**What it runs:** microduck `navette-proto`, with Navette `microduck-proto` (pinned in `navd/Cargo.toml`).
Its built-in `navd/navette.toml` holds the settings Ducky ran with, so a duck needs no settings file. Only
the camera's `camera_pitch_deg` and `camera_roll_deg` are per duck: 0 until measured
([below](#calibrate-a-camera)).

**Install**, on a dev board: `sudo robotctl update apply daemon --ref navette-proto`.

- **This exact build has not run on a robot yet.** Ducky ran the same Navette and the same settings,
  built on a laptop with the settings in a file under `/etc`; the CI build with its built-in settings was
  not tried before this handoff.
- **A dev board's six-hourly update check can replace it** with the newest `daemon-dev-main`, which has
  no Navette changes ([`updater-design.md`](../design/updater-design.md)). Check that
  `robotctl nav status` answers before a test, and apply the branch again if it doesn't.
- **On 2026-12-26 neither `duckctl` nor the phone app got past the PIN check** on Ducky over
  Bluetooth (`system.authenticate`, no reply within 15 s; the same after a reboot and after forgetting the
  bond on the laptop). Cause not found. Join the duck to the test network before taking it somewhere new.

Then:

1. **Switch off pickup detection** while testing navigation:
   in the `sudo robotctl configure` editor, turn `[pickup] enabled` off. It mistakes a start from standing
   for being lifted (to-do below), and Navette starts from standing at every stop.
2. Switch off autonomous mode and the gamepad, stand the duck up, and use the console's navigation
   panel, or on the duck:

```bash
robotctl nav mode explore                            # explore; robotctl nav mode off to stop
robotctl nav goal 1.0 0.5 --heading 90             # x y in metres; then mode goto; --heading optional
robotctl nav status                                 # mode, pose, and why it isn't driving
```

**Known limits:**

- **floor_seg** takes some door bottoms and plinths for floor, and sometimes sees a false obstacle at a
  doorway. A false narrowing on a path not yet walked can still make a goal "unreachable".
- **No SLAM**: odometry drift goes straight into the map. No relocalisation, no saved map. (Shadow SLAM
  since 2026-12-26, above.)
- **Mapping only standing still**: the duck stops to look every metre (about a third of the time).
- **The ToF is not used.**
- **Goto's search is bounded, not yet tried on the duck**: it plans on what is known and 3 m around it
  (`[perception] goal_margin_m`), not the whole 24 m map, whose search took up to 1 s and tripped the 0.6 s
  watchdog (goto4). On goto4's replay the paths are the same and the plans 3-5x faster.
- **The final heading** was ~20° off once, on 2026-12-17; the test script may have parked the duck before
  the final turn ended (the mode line of `robotctl nav status` ends in `DONE` once it has). Not yet measured again.

**To do, in order:**

1. **Pickup detection pauses a duck stepping off from standing.** On 2026-12-16 it fired twice, both
   0.45 s after navigation started walking a standing Ducky (0.3 m/s plus a turn), paused the policy for
   0.35 s, and once made it stumble (30° lean, recovered). Recordings `runs-2026-12-16/explore4` (40.3 s)
   and `explore6` (105.6 s). The classifier needs step-offs from standing in its training.
2. **SLAM on the duck**, looks taken standing still only: drift correction, saved maps, relocalisation.
3. **floor_seg** at doors, and **the ToF** for close obstacles.
4. **Merge `main`** into the branch: the API versions (now 74 here) are renumbered then.

## Where the code is

### [pollen-robotics/Navette](https://github.com/pollen-robotics/Navette)

| Branch | What it is | State |
|---|---|---|
| `rust-runtime` | The Python runtime ported to Rust | [PR 1](https://github.com/pollen-robotics/Navette/pull/1), into `main`, open |
| `rust-everywhere` | The SLAM in Rust too; the Python package becomes bindings | [PR 2](https://github.com/pollen-robotics/Navette/pull/2), into `rust-runtime`, open |
| `microduck-rust` | **What `navd` uses.** Adds the survey changes and the status page in Rust | No PR. Has 6 commits `rust-everywhere` lacks, and lacks 6 of its newer ones; they merge cleanly |
| `microduck-python` | The Python adapter for the duck, its config, and `tools/microduck/tof_check.py` | No PR. From `main`; still needed to calibrate a camera |

Behaviour changes are behind parameters whose defaults keep the old behaviour, and no golden file was
regenerated.

### [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck), branch `navette`

Last code commit `dc0d1703`, CI green. It pins Navette to commit `c27385b` in `navd/Cargo.toml`.

| Where | What |
|---|---|
| `navd/src/duck.rs` | The duck behind your robot contract: camera, IMU, base, head. Start here |
| `navd/src/session.rs` | The modes, and starting and stopping the runtime |
| `navd/src/server.rs` | What the console and `robotctl nav` read: status, map, goal |
| `navd/navette.toml` | The duck's Navette config, with the reason for each number |
| `mediad/src/floor.rs` | Runs the floor model, only while someone needs it |
| `mediad/webclient/index.html` | The console, with its navigation panel |
| `scripts/seed-floor.sh` | Installs the floor model from `pollen-robotics/floor_seg` at each update |

## Run it

Ask Antoine for a duck and its address.

**1. Install**, on the duck:

```bash
sudo robotctl update apply daemon --ref navette
```

This also downloads the floor model if none is there. Check with
`ls /opt/robot/detector/floor/current/`: `floor_seg.rknn` and `floor_seg.onnx`.

**2. Watch.** Stand the duck up, open its console, and pick **watch** in the navigation panel. The legs
don't move, but the head goes to its navigation pose. You should see the floor overlay on the video, the
scan, and the map once the duck has been still for a second.

**3. Explore or goto.** First switch off autonomous mode (`robotctl autonomous off`) and switch off the
gamepad: a connected pad holds the legs even at rest. If something blocks a start, the panel says what.
**explore** begins with a survey of about 20 s (head sweep, half turn, second sweep), then drives and
surveys again every 1.5 m. For **goto**, click a point on the map.

**4. Stop** with **off** in the panel, or `robotctl nav mode off`. **Closing the console does not stop the
duck**: Navette's page dead-man is off, because the console sends no heartbeat.

On the duck:

| | |
|---|---|
| `robotctl nav status` | Mode, pose, command, and why it isn't driving |
| `robotctl nav show` | Draws the map in the terminal, without going through the console |
| `robotctl nav record DIR --seconds 30` | Records what navigation is fed, to check offline |
| `sudo journalctl -u navd -f` | navd's log |
| `/var/lib/navd/runs/` | The last 10 runs: `steps.csv`, `commands.csv`, `meta.json`, keyframes |

Settings for one duck go under `[nav]` in `/etc/robot/robotd.toml`; `deploy/robotd.toml` describes each key.
navd reads them when it starts: `sudo systemctl restart navd`.

## Change it

- **On the microduck side:** push to `navette`. CI builds and publishes it, then run the install command
  again. `cargo test -p navd` runs on a laptop, against a fake duck. Most of `mediad`'s camera code builds
  only where GStreamer is installed, so CI is its real check.
- **On the Navette side:** push to `microduck-rust`, then put the new commit in both `rev =` lines of
  `navd/Cargo.toml`. To try a local checkout first, without editing anything:

```bash
N=~/path/to/Navette/crates
P='patch."https://github.com/pollen-robotics/Navette"'
cargo test -p navd --config "$P.navette-core.path=\"$N/navette-core\"" \
    --config "$P.navette-runtime.path=\"$N/navette-runtime\""
```

This edits `Cargo.lock`; undo that with `git checkout Cargo.lock`.

Navette's rules hold here too: nobody moves a robot without a go from the person next to it, and recorded
runs are never committed or uploaded.

## What we measured

On one DVT duck on 2026-12-04, unless noted.

| What | Result | What we did |
|---|---|---|
| Camera while walking | Pitch and roll ±7° at ~1.5 Hz, head gyro peaks of 5–7 rad/s | Map only standing still |
| Camera height, standing | ~0.24 m | – |
| Camera and head IMU clocks | Agree within ±5 ms | Superseded: looks are now dated at mid-exposure, see [`navd-design.md`](../design/navd-design.md) Timing |
| `robot.state` (joints, odometry) | Stamped ~21 ms earlier than both for the same motion | `state_lead_s = 0.021`. Superseded: earlier than the head IMU, not "both", see [`navd-design.md`](../design/navd-design.md) Timing |
| Camera pitch on this duck | 0.81° further down than the model says | `camera_pitch_deg = 0.81` |
| Camera roll on Ducky (2026-12-26, goto6) | +2.0° against its head IMU: walls on one side of the picture too far, on the other too near; constant over 10 days and 40–44 °C, so the mount, not IMU drift. Pitch +0.2°, lens fine | `[nav] camera_roll_deg = 2.0` in Ducky's `robotd.toml`. A replay with it: SLAM accepts 13 of 62 matches instead of 5 of 60, and they agree |
| Wall distance, camera minus ToF | Before: about +1, +7, +20 cm at 0.5, 1, 1.5 m. After: +0.7, −1.2, +0.9 cm | – |
| Head IMU's "up" | Drifts ~0.6° over its first 10 s | Wait 10 s before trusting far ranges |
| Floor model, fp16 on the NPU | Same masks as the CPU (IoU 1.000), 38 ms against 87 ms | Used |
| Floor model, INT8 | 21 ms, but marks up to 10% false floor | Rejected |

## Next steps

In this order.

1. **Check that the map now shows in the console.**
   - **What happened:** the runtime mapped during the survey, but the console said "nothing mapped yet".
   - **Likely cause:** navd sent the whole 480 × 480 map, ~230 kB in one message, probably more than the
     console's WebRTC channel carries. The first navd cropped the map and did show it; the rewrite had
     lost the crop. `dc0d1703` puts it back. This explanation has not been confirmed on a robot.
   - **If it is still empty,** compare with `robotctl nav show`. A map there means the problem is between
     navd and the console. No map there means the duck isn't mapping: see step 2.
2. **Check that `watch` maps on a real duck.** A frame is mapped only after 1 s with the legs' odometry
   under 2 cm/s and about 3°/s. If a standing duck's odometry is noisier than that, `watch` never maps.
   The limits are `still_v` and `still_w` in `navd/navette.toml`.
3. **Calibrate every other duck's camera, pitch and roll.** The one used on 2026-12-08 has the first duck's
   0.81° pitch copied into its config, and no duck but Ducky has had its roll checked (Ducky's: +2.0°). Both
   differ from one camera to the next, so measure them ([below](#calibrate-a-camera), and
   [the roll](#check-the-roll-too-on-every-duck)).
4. **Look into a start that stopped by itself.** In the 2026-12-08 run, the first explore start ended after
   0.6 s with "watchdog: no navigator output for 0.6 s". The second start, 4 s later, worked. Not explained.
5. **Review PRs 1 and 2**, then bring `microduck-rust` up to date with `rust-everywhere` and open its PR.
   `navd` should then pin a commit of Navette's `main`.
6. **Merge `main` into the microduck branch.** It is 51 commits behind. The one conflict is in
   `duck-ipc-proto/src/lib.rs`: both sides used API version 73. `main` is now at 77, so navigation becomes
   the next free number.
7. **Measure how the duck stops.** `decel` and `base_lag_s` are assumed, not measured, and the collision
   monitor relies on them. Until then, stay next to the duck when it drives.

## Open questions

- **Does the head ToF give distance along its axis, or along each beam?** Our wall tests and ST's forum
  answers point to its axis; `kinematics/src/tof.rs` assumes each beam. Antoine isn't convinced yet, so leave
  that file alone until there are more measurements. The 0.81° fit assumed "along its axis"; navd itself
  doesn't use the ToF. One more measurement for "along its axis": on goto6 (2026-12-26) the floor the ToF
  sees is flatter read that way (4.4 mm rms) than per beam (6.1 mm).
- **Which way is up?** Standing still, the head IMU and the trunk IMU plus kinematics disagreed by ~3.3° in
  one recording. Navette uses the head IMU. A box at a taped distance would settle it. On Ducky's goto6
  (2026-12-26) the gap splits into a part fixed to the head (roll −3.3°, pitch −0.8°) and one fixed to the
  trunk (pitch −3.6°), the same over 10 days. The camera agrees with the head IMU but for its +2.0° roll
  ([measured](#what-we-measured)), so navigation is right to use the head IMU; the trunk part (the body
  IMU's mount or bias, or a neck joint's zero) may matter to the gait or the odometry, unchecked.
- **Are the masks good from a duck's height?** The model was trained from a similar height but never on a
  duck's view, and we compared it only with itself, mostly in one office.

## Later

- **Mapping while walking.** Antoine is training a walking policy that keeps the head steady. Then try
  `map_moving = true` under `[nav]`: the code is ready.
- **SLAM on the duck.** It is ported to Rust but off, so odometry drift goes straight into the map, and
  switching navigation off loses the map.
- **Automatic camera calibration:** face a wall, let the ToF give the distance, store the result per duck.
- **Navette or the existing mapper?** `mapd` already maps with the ToF. Both stay for now, to compare them on
  the same robot and keep the better one.

## Calibrate a camera

This needs the Python adapter: Navette's `microduck-python` branch, on a laptop. Stand the duck 0.8–1.5 m
from a wall with some floor in front, and set navigation to **off**. The tool moves only the head.

1. In `robots/microduck.toml`, set `camera_pitch_deg` to the value on that duck (0 for a new one).
2. Open the tunnel and leave it running:

```bash
ssh -N -o StreamLocalBindUnlink=yes -L /tmp/duck-robotd.sock:/run/robotd.sock \
    -L /tmp/duck-mediad.sock:/run/mediad/media.sock -L /tmp/duck-tof.sock:/run/tofd/tof.sock microduck@<duck>
```

3. In the Navette checkout:

```bash
uv run python tools/microduck/tof_check.py robots/microduck.toml --fit --seconds 30
```

4. It prints the new `camera_pitch_deg`. Put it in `robots/microduck.toml` and run again without `--fit`, at
   0.5, 1 and 1.5 m: camera and ToF should agree within about 1 cm.
5. Put it under `[nav]` in the duck's `/etc/robot/robotd.toml`, and restart navd.

### Check the roll too, on every duck

`tof_check.py --fit` fits the pitch only. Ducky's camera turned out to be rolled +2.0° against its head IMU,
and nothing showed it until SLAM's matches kept contradicting each other: the walls at the sides of the
picture land too far on one side and too near on the other, so every wall is doubled when the head sweeps.
A ChArUco board close to the duck had said 1.2°; measure at the navigation head pose and at range.

What measured Ducky's on 2026-12-30: a tiled floor, its grout lines a grid of known spacing (20 cm tiles,
5 mm joints: 20.5 cm), recorded at four fixed head poses and fitted offline.

1. Stand the duck on the tiles, toes on a grout line, facing along the grid (a few degrees off is fitted),
   with the policy enabled (`robotctl robot enable`) so it holds the head.
2. Record about 30 s at each pose: `robotctl robot look 0.58 0.30 -0.12` (left), `0.58 -0.30 -0.12` (right),
   `0.30 0 -0.155` (glance, head pitch about 0.85), `0.58 0 -0.12` (straight, near the navigation pose).
   **Re-send the look about twice a second** while recording: a `look` is set once, and after a short while
   with no head command robotd's idle look-around takes the head back (random glances and tilts).
3. Fit, per pose, the grid's yaw and offset plus a roll and pitch correction on top of navd's "up", so the
   projected grout lines come out straight, square and at their spacing.
4. A correction that stays the same at every pose belongs to the camera: set `[nav] camera_roll_deg`
   (degrees, clockwise seen from behind) and `[nav] camera_pitch_deg` in the duck's
   `/etc/robot/robotd.toml`, and restart navd. Ducky: roll +2.0° at every pose (1.6–2.2°), pitch +0.6° at
   the navigation pose (±0.5° between left and right, the floor's or the IMU's, not the mount's); no extra
   3° at the glance pose.

Without tiles: a straight tape line flat on the floor, square to the duck at 1.0, 1.5 and 2.0 m, must stay
straight, square and put in the console's map while the head turns. 1° of roll moves the ends of a line at
1.5 m by several centimetres in opposite directions.

The fit (`t8_grid.py`/`t9_grid.py`, and the side-against-centre check that first found the roll on goto6)
is not in a repository yet: making it a tool, like `tof_check.py`, is on the to-do.
