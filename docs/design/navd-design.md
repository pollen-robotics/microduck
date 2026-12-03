# navd — navigation on the floor the camera sees

`navd` runs [Navette](https://github.com/pollen-robotics/Navette)'s navigation on a duck: the floor
segmentation model (`[floor_seg]`, run by `mediad`) says which pixels are walkable floor, and
Navette's core turns that into a virtual laser scan, an occupancy grid, frontier exploration or a
path to a goal, and a speed and turn rate through a collision monitor. `navd` is the glue: the
camera geometry, the pairing with the robot state, the sockets, and the legs.

This page owns the mechanism. The algorithm is `navette-core` (pure Rust, pinned to a commit in
`navd/Cargo.toml`); the service is `navd`; the wire is `nav.*` and `media.floorSubscribe`
(`duck-ipc-proto`, API v73, whose doc comments are the contract); the tunables are `[nav]` in
`robotd.toml` (`deploy/robotd.toml` comments each). The model and its cost on the NPU are
[`../project/floor-seg-npu.md`](../project/floor-seg-npu.md)'s.

**A second navigation stack, not a replacement.** `mapd` maps from the ToF where the duck stops
([`mapping-design.md`](mapping-design.md)); `autod` is the duck on its own
([`autonomous.md`](autonomous.md)). `navd` shares neither's map nor brain: the two approaches are
compared on the same robot, not merged.

## 1. The loop

Four threads share one state (`navd/src/shared.rs`):

- **the state feed** subscribes to `robot.state` at 25 Hz and keeps the last two seconds of samples
  — head joints, trunk gravity, odometry — and the newest state's switches (who drives, the policy,
  the duck on its own).
- **the floor feed** holds a `media.floorSubscribe` on `mediad`'s local socket **only while
  navigation is on**: the subscription is what runs the model, so `off` costs the NPU nothing. A
  `mediad` without the method is named ("update the robot"), never routed around.
- **the navigator** steps Navette once per look: the look is paired with the state sample nearest
  its capture time (`FloorSeen::t_ns` and `RobotState::t_ns` share `CLOCK_MONOTONIC`; a look with no
  sample within 100 ms is not stepped), the mask is decoded, the scan computed, and
  `Navigator::step` returns what to send — Navette's `pose_at_capture`, as `autod` pairs a ToF frame.
- **the drive thread** sends that, at `[nav] cmd_hz`, as an ordinary `robot.move` — or nothing (§4).

The mode (`nav.mode`) decides the navigator's life. `off`: no navigator, no subscription. Switched on
from `off`, a fresh navigator: an empty map whose frame starts where the duck stands. Between
`watch`, `explore` and `goto` the same navigator carries on, so a map watched into being is the map
explored from. A `robotd` that restarted is a new odometry, so it also starts a fresh one. Nothing
is kept across a restart of `navd` itself.

- `watch` steps everything and sends nothing: `command` is zero and `request` says what it would ask.
- `explore` is Navette's frontier exploration.
- `goto` walks to `nav.goal`'s point, then turns to face the way it walked and stands (Navette's goal
  mode: the plan treats unknown cells as traversable). Setting a goal while on switches to `goto`;
  while off it is only remembered.

`nav.status` and every `nav.state` say what is happening, including `why` it is not navigating
although asked to: no floor looks, `robotd` not answering, the duck on its own on, someone else
driving, the head turned away, a look too old.

## 2. Geometry

Navette takes, per look: a viewing ray per mask pixel, "up" in the camera frame, and the camera's
height above the floor (`navette-core`'s `geometry.rs` defines its frames). Here
(`navd/src/geometry.rs`):

- **Camera frame** is OpenCV's: x right, y down, z along the optical axis — what `FramesState::camera`
  and `HeadFk::camera_in_trunk_cv2` already speak.
- **Rays** come from the `FloorIntrinsics` `mediad` sends with every look, already in the mask's own
  pixels. Pixel `(u, v)`'s centre is at integer coordinates, its lower edge at `v + 0.5` (Navette's
  `mask_rays(dv=0.5)`; obstacle pixels are projected through their lower edge, where they touch the
  floor). Each is undistorted with Brown–Conrady `k1 k2 p1 p2 k3` by OpenCV's fixed-point iteration
  (20 rounds), and computed again only when the size or the intrinsics change. A look without
  intrinsics cannot be projected and says so.
- **Up** is the trunk's measured gravity (`safety.gravity`, trunk frame) negated and normalised, then
  rotated into the camera by the head chain's forward kinematics at the measured head joints.
- **Height** is the trunk's height above the floor (odometry's z; the model's standing height while
  odometry has none) plus the camera's position in the trunk measured *along up* — how
  `kinematics::tof` puts the ToF sensor above the floor, so a trunk leaning forward lowers the camera.
- **Heading.** Navette's scan is in the camera's heading frame. The navigator is given the pose of
  the camera's foot point (the trunk pose plus the camera's horizontal offset in the trunk), heading
  the trunk's yaw plus the optical axis's heading in the trunk — Navette's runtime does the same with
  the heading, and the offset is kept because the duck's camera sits far enough ahead of the trunk
  that dropping it would smear the map by twice it whenever the duck turned round. Navette takes
  "straight ahead in the picture" for the direction the legs walk, so with the head turned more than
  `max_head_yaw_deg` off the trunk the look is mapped but not driven.
- **Navigation's frame** ([`NavPose`]) is odometry re-based on the first sample after switching on:
  x ahead of where the duck stood, y left. `nav.goal [1, 0]` is a metre ahead of that.

The unit tests pin each convention: the ray through the principal point of a camera pitched down by
`p` at height `h` lands `h / tan p` ahead; undistortion inverts the forward model at a strong
barrel lens's corner; and the whole chain — the duck's own head kinematics, a synthetic mask of a
wall 0.8 m ahead, Navette's scan — finds the wall at 0.8 m straight ahead.

## 3. Navette's parameters

Built in one place, `navigator_params` in `navd/src/navigator.rs`, from three sources:

- **`[nav]`**, the duck's numbers: speed caps, footprint, how the gait stops, how stale a look may
  drive, the blind disk, range, map size.
- **The Reachy Mini's tuned behaviour switches** (`robots/reachy_poussah.toml` upstream, where each
  is argued from robot runs): the arcs use the collision monitor's near rule, turns in place latch
  and lead, "blocked" means no progress for 3 s, a near sector counts when near in 2 of 3 looks,
  frontiers are weighed by their width, and a wrongly-marked doorway is looked at again before
  exploration gives up.
- **The core's defaults** for everything else.

What differs from the Mini, and why:

| | Mini | duck | why |
|---|---|---|---|
| speed cap | 0.15 m/s, monitor planned to 0.4 | 0.15 m/s, monitor planned to it | the arcs choose among speeds the duck really walks |
| turn | 1.2 rad/s planned, 0.5 sent | `w_max` (0.6) planned and sent | a capped arc is a different arc |
| stopping | lag 0.63 s, decel 0.64 | lag 0.3 s, decel 0.5 | a balancing base rolls on after a stop; legs stop where they stand. **Not measured on a duck.** |
| perception age | 0.9 s | 0.6 s | 5 looks a second at ~40 ms of NPU, against the Mini's ~8 Hz CPU loop with ~0.4 s outputs |
| resume | 4 looks, +0.10 m | 2 looks, +0.05 m | the hysteresis exists for a base's post-stop roll |
| footprint | 0.13 + 0.05 m | 0.15 + 0.05 m around the camera's foot | the circle reaches back over the tail from a camera ahead of the trunk |
| floor range | 2.5 m | 2.0 m | a camera ~0.25 m up: a degree of pitch moves a 2 m point by ~30 cm |
| full looks | every 5 m | never | they feed the Mini's SLAM, which `navd` does not run |

With these, the collision monitor plans a stop from 0.15 m/s in 0.15 × 0.9 + 0.15² / 1.0 ≈ 0.16 m.

## 4. The legs, and who else has them

`navd` adds no arbitration: `robotd`'s twist slot is last-writer-wins and expires with the deadman,
and `robot.state.movement.source` names whoever filled it ([`architecture.md`](architecture.md)
§6). `navd` says `hello` as `navd`, and in `explore` or `goto`:

- **The duck on its own is on** — `autod` has the legs. `navd` sends nothing at all and says so.
- **Someone else's twist is live** (`source` is not `navd` and the deadman has not fired) — the pad,
  `netpadd`, a console. `navd` stands aside, and stays aside for a second after their last twist, as
  `autod` does for the pad. **A connected pad holds the legs even at rest**: `padd` heartbeats a
  zero twist every 100 ms, which fills the slot exactly as driving does, so `navd` does not walk
  while a pad is connected and awake. Treating those zeros as "nobody" would interleave `navd`'s
  twists with the pad's zeros at the same rate. `autod` does not meet this because `padd` keeps
  quiet while the duck on its own is on; giving `navd` the same courtesy is a change to `padd`
  (or an owner in `robotd`'s slot), and is the open question, not something to route around here.
- **The robot is down, or not walking** (`policy` other than `walk`/`stand`). `navd` never stands
  the robot up: a policy that is off is somebody's choice.
- **The newest look is older than `stale_s`** — no fresh perception, no motion.

Otherwise it sends Navette's `(v, w)`, scaled together under `v_max`/`w_max` so the arc is kept.
When it stops driving for any reason but someone else taking over, it sends **one** zero
`robot.move` and then nothing; yielding, it sends not even that, because a zero would interrupt
the twist that just took over. Leaving `navd` (SIGTERM) sends the stop on the way out; dying
without one leaves the deadman to stop the duck within `[safety] deadman_ms`.

## 5. Not done, not known

- **Nothing here has run on a duck.** The geometry is pinned by tests against the kinematic model;
  whether the camera's height and pitch it computes match the floor is what `floor-seg-npu.md`
  could not say either. The first thing to do on a robot is `watch` with a tape measure, as the Mini
  was checked (door bases at 0.5 / 1.0 / 1.5 m).
- **The gait's stopping distance** (`lag_s`, `decel`) is a guess. Measure it as the Mini's was: stop
  commands at three speeds, the distance travelled, a least-squares fit.
- **Walking sway.** The trunk rocks with every step; gravity is read at the look's instant, so the
  scan is levelled by it, but how much a step's sway moves far ranges is unmeasured. Navette's tilt
  trust gets the measured `v` and `w` and no acceleration term.
- **The head.** `navd` does not move it. With it turned by someone else it maps but does not walk.
- **No map across restarts, no SLAM.** Odometry drift is navigation's drift.

[`NavPose`]: ../../duck-ipc-proto/src/lib.rs
