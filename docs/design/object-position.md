# Where the object on the floor is

The `object` detector (`mediad`, [`robotd-design.md`](robotd-design.md) for who subscribes to
what) draws a box round a small thing on the floor. The object grasp is asked with a position:
`robot do object-grasp --command X,Y,0`. This page owns what is between the two — `robotd`'s
`object` module, the `robot.object` route, the `object` block of `robot.state`, the `[object]`
section, and `robotctl robot object`.

It estimates and shows. It walks nothing and triggers no grasp.

## 1. The frame

The grasp's `[x, y]` is the object's place **on the floor, from the trunk origin, in the robot's
heading frame**: x ahead, y to the left, metres, with the trunk's roll and pitch taken out (yaw
only). The estimator publishes exactly that, so the two numbers it prints are the two the grasp
takes.

The trunk origin is inside the robot and cannot be pointed at with a ruler. At the standing pose:

| | from the trunk origin |
|---|---|
| floor | 0.12 m below |
| foot sites (ankle) | x −0.031, y ±0.051 |
| front of the toes | x ≈ +0.005 — the toes are half a centimetre ahead of the origin |
| camera, head level | x 0.07, 0.25 m above the floor |
| camera, looking at the floor 10 cm ahead | x 0.08, **0.17 m above the floor**, almost straight down |

So "10 cm ahead" in the grasp's frame is about 9.5 cm ahead of the toes, on the midline between
the feet. The estimator computes the toe line from the leg joints at each tick and publishes it
(`toes_m`), and `robotctl robot object` prints the position from the toes beside the position
from the trunk. That is the reference a measurement by hand uses (§6).

The grasp works for x in 0.07..0.13 and y in −0.06..+0.04. `in_range` is the range the fetch's
grasp skill declares (`[fetch] skill`, [`fetch.md`](../robot/fetch.md)) — and that rectangle,
two constants in `robotd/src/object.rs`, on a robot whose skill declares none. Since API 80;
before, it was the constants.

## 2. Asking

`robot.object {hold_ms, head, truth_m}` is a lease, not a switch: the estimator runs until
`hold_ms` (default 3 s, at most 60 s) after the last ask, and `hold_ms: 0` stops it now. A client
that goes away stops costing NPU time without anybody cleaning up. While it runs `robotd` holds
one `media.detect` subscription for the `object` detector, at `search_hz` with nothing in sight
and `track_hz` with something; while it does not, there is no subscription and `robot.state` has
no `object` block.

`head` is what the head does meanwhile, and only while nothing else is posing it (a client's head
command, an emotion, the laser all win):

| | |
|---|---|
| `off` | nothing. The default: asking changes no behaviour |
| `track` | look at the estimate; with none, at the floor `search_m` ahead |
| `down` | look at the floor `down_m` ahead — the pose the object is under at grasp distance |

API v79. An older `robotd` answers METHOD_NOT_FOUND. `mediad` from the same release sends the
box's four mid-edge rays (`SeenObject::edge_rays`); with an older `mediad` the estimator falls
back to the centre of the box, which is worse on long objects (§5) — **both daemons need this
release**, which an ordinary install gives.

## 3. From a box to a place

**Which point of the box.** For a duck or a person the bottom of the box is where it stands, and
that is what `follow` projects. For a 2 cm object seen from 17 cm above it is not: the bottom
edge is the object's near *side*, and for a pen lying across the view the box is mostly floor.
Simulated, the bottom of the box is 3.6 cm off on average at grasp distance, the centre 0.6 cm
(1.9 worst, pens), and this is what is done instead, 0.4 cm (1.3 worst):

- the bottom edge's midpoint goes on the floor, the top edge's on the plane at `height_m`: the
  near foot and the far top of the object. Their middle is the place along the view.
- the left and right edges' midpoints go on the plane at half height; their middle gives the
  place across the view.

A box cut by the picture's edge has an edge that is not the object's. It is still used — a cut
box is better than none — at three times the uncertainty, and `clipped` says so. A box whose
edge is more than 45° off the optical axis is treated the same: the lens model is a polynomial
fitted near the middle and stops being invertible at 58°.

**Several boxes.** With a track: the box nearest the estimate, if it is within `gate_m` plus
twice both uncertainties. Boxes but none in the gate, three looks running: the object was moved,
and the track starts again on the one nearest the trunk. With no track: nearest the trunk. One
object is tracked; `boxes` says how many were seen.

**When.** `media.detected` carries no timestamp. A look is taken to have been captured
`took_ms + latency_ms` before it arrived, and it is projected with the head and trunk pose of
that moment, interpolated from 1.5 s of history. `latency_ms` (60) is an estimate; it matters
only while the head or the robot moves.

**The filter.** The object does not move, so the state is its position in the odometry's world
frame and nothing else: a 2×2 Kalman filter with no velocity. Each look's covariance comes from
its geometry — `angle_sigma_deg` and 3 px of box noise, through the distance to the camera and
the grazing angle, more off axis — so a look from straight above outweighs ten from half a metre.
The covariance never goes below half of one look's: looks share their bias (the camera's mount),
and averaging does not remove it. Between looks it grows with distance walked (2.5 % of it) and
slowly with time.

**Out of sight.** At grasp distance the object is under the beak and the camera may not see it at
all. The estimate is kept in the odometry frame and re-expressed in the trunk's at every tick, so
it follows the robot's steps. It is dropped `memory_ms` after the last look, or
`close_memory_ms` if it was within `close_m` — close is exactly where it disappears.
`seen` and `age_ms` say which it is.

## 4. What is published

`robot.state.object`, while asked: `target_m` (the two numbers), `odom_m` (the same place in the
odometry's world frame, which is what a footstep goal is aimed with), `sigma_m`, `seen`, `age_ms`,
`in_range`, `clipped`, `score`, `boxes`, `looks`, `px` (where the estimate is in the picture now,
as fractions, absent when outside it), `toes_m`, the head mode and whether the estimator has the
head, and with a truth given: `truth_m`, `error_m`, `suggest_deg`.

While a footstep walk runs, the same estimate is in `robot.state.footsteps.object`, in the
odometry frame the soles are in ([`../robot/footsteps.md`](../robot/footsteps.md)).

```
$ robotctl robot object --watch --head track
x +0.104 y -0.012 m ±0.6 cm · IN RANGE · seen · 0.83 · from the toes 9.9 cm ahead, 1.2 cm right
```

The console draws a ring on the video where the estimate is, green when in range, dashed when
remembered, with the numbers; and a diamond on the footsteps panel.

`robot.state.camera_view` is this section's camera handed to a client, while a footstep walk or
a fetch runs: the camera's centre and world-to-camera rotation in the odometry frame (the mount
correction of §3 folded in), the intrinsics with their distortion terms, the ray radius past
which the lens model has no pixel, and the floor's height. The console projects the planned
footsteps into the video with it ([`../robot/footsteps.md`](../robot/footsteps.md), *In the
picture*). Since API 82.

### How it lies

A pen and a bottle cap make boxes of the same kind; what to do with them is not the same (the
fetch stands across a long one, [`../robot/fetch.md`](../robot/fetch.md), *Where it stands*). So
the estimate also says how the object lies on the floor:

- **In the picture** (`mediad`, `uyvy::shape::ShapeFinder`) — classical, no model: the box
  and a band round it (35 % of its longer side) are sampled on a grid of at most 48 × 48; the
  floor is the band, its colour learnt with a mean and a spread (twice, the second time without
  what was far from the first — a neighbour object, a table leg); a sample inside the box that
  differs from it by more than 3.2 spreads (luma counting for 0.6 of chroma) is the object; the
  largest connected patch of those is its silhouette, and its second moments give its long and
  short axes. The ends of each axis (3 % and 97 % of the patch along it) go out as four rays,
  `SeenObject::axis_rays`. **One box a look**: the surest `object` box, on a look that has one —
  no other label, no other box. No patch, or one under 8 % of the box — a box that is all floor,
  all object, or a smear — sends none.
- **On the floor** (`robotd`): each end is put on a plane — the half height of the object for
  the ends of an axis across the line of sight, higher for the far end and lower for the near
  end of an axis along it (the far end of the patch is the top's far edge, the near end the
  base's near edge). The longer of the two on the floor is the long axis: its direction, its
  length, and the width is the short axis's part across it.
- **Over looks**: the direction is averaged as a doubled angle (a line has no head), each look
  weighed by how close it was taken; length and width by a running mean. A look from a box cut by
  the picture's edge is not used.

Published in `robot.state.object`: `extent_m` (`[length, width]`), `elongation` (length over
width), and, when `elongation` is at least `[object] long_min` (2.0), `axis_odom` (the long
axis's direction in the odometry's world, `[0, π)`) and `angle` — the same direction in the
robot's heading frame, from its lateral axis, wrapped to `[-π/2, π/2)`: 0 across the beak, ±π/2
pointing straight ahead. That is the number a grasp skill that takes an angle is sent. Since API 83. A thing
once long stays long until its elongation is under `long_min` − 0.5: one measured on the edge
(a pen read 9.5 by 4 cm) would otherwise say long and compact by turns.

**What it costs.** On the robot's board (RK3566, Cortex-A55), over 146 boxes of 24 captured
frames run 100 times each: **0.18 ms a call at the median, 0.32 ms at the 99th percentile**
(`uyvy/examples/shape_bench.rs`, built for `aarch64-unknown-linux-musl` and run on the board
while `robotd` and `mediad` were running). At the 8 looks a second of a fetch that is one call
a look, under 0.3 % of one core. The board's memory is the cost, not its arithmetic — which is
why the finder keeps its buffers between looks: allocating them each call made it 1.7 ms.

**How wrong.** On 80 boxes of two captured sessions the picture's axis is right on pens,
screwdrivers, servos and lighters; compact things read 1.1–1.5 long over wide, under
`long_min`. Both floors are wood with a visible grain, a light oak and a darker board, and the
grain never makes the axis: it is stripes of luma with hardly any colour, which the floor's own
spread absorbs and luma's smaller weight keeps under the threshold — pens lying across the grain,
along it and diagonal to it all come out along the pen. It gives nothing (rather than a wrong
axis) on a blurred frame, on a brown object on a brown floor, and on a pen lost in the glare of a
window; it can be wrong on two objects in one box (one patch round both) and on a hand holding
the object. Counted: a shape in 40 of 40 boxes on the light oak in daylight, in 27 of 40 on the
darker floor of a sunlit room, the rest blurred or in glare. No shape is a compact object to
the fetch — walked straight at, as before this existed. A tall
compact thing seen from far stretches along the line of sight; the planes above take most of
that out, and in the simulator a 14 cm pen comes out within 6° and 2.5 cm from 15 to 40 cm away
whichever way it lies. On a robot's floor the projection is not yet measured: a pen on a sheet
with a ruled line and `robotctl robot object --watch` (with `--json`, `angle`) is the check.

**Its colour.** The same patch gives the thing's colour: the median of its samples' luma and two
chromas, so its shadow and a highlight do not pull it, named in a word by `uyvy::shape::colour_name`
— `red`, `orange`, `brown`, `yellow`, `green`, `blue`, `purple`, `pink`, `white`, `grey`, `black` —
by turning it into RGB and reading the hue family (BT.601 limited range, as the camera sends it).
Coarse on purpose: the white balance and the room's light leave the family of a colour, not its
shade. Each look says it (`SeenObject::colour`, API 89), and `robot.state.object.colour` is the
word that more than half of the recent looks said, older ones counting less as for the shape;
absent while they disagree. `robotctl robot object --watch` prints it. Not yet checked against
real objects on a robot's camera: the names are only as good as that check.

## 5. How wrong it is

`robotd/src/object_sim.rs` is the measurement off the robot: objects (a bottle cap, a 2 cm cube,
a pen at four angles) from 7 to 60 cm ahead and ±20 cm to the side, seen through the real lens
model and the real head, boxed, and put through the estimator's own code.
`cargo test -p robotd object_error_map -- --nocapture` prints this — one look, error on the
floor, **mean / worst in cm**:

| head on the object | 7–13 cm | 13–25 cm | 25–40 cm | 40–60 cm |
|---|---|---|---|---|
| perfect box, all shapes | 0.4 / 1.3 | 0.5 / 1.4 | 0.7 / 1.5 | 1.0 / 1.6 |
| — cap and cube only | 0.3 / 0.5 | 0.3 / 0.5 | 0.5 / 0.7 | 0.7 / 1.0 |
| — pens only | 0.5 / 1.3 | 0.6 / 1.4 | 0.9 / 1.5 | 1.2 / 1.6 |
| — centre of the box instead | 0.6 / 1.9 | 0.8 / 1.9 | 1.0 / 1.9 | 1.2 / 2.0 |
| — bottom of the box instead | 3.6 / 7.5 | 3.5 / 7.1 | 3.4 / 7.2 | 3.4 / 7.2 |
| box edges ±3 px | 0.4 / 1.4 | 0.5 / 1.5 | 0.7 / 1.7 | 1.0 / 1.9 |
| ±3 px and up to 20 % loose | 0.7 / 2.4 | 0.7 / 2.3 | 0.8 / 2.5 | 1.0 / 2.4 |
| + camera yaw 3°, not corrected | 1.4 / 4.6 | 1.6 / 4.4 | 2.1 / 5.0 | 2.9 / 4.5 |
| + camera yaw 6°, not corrected | 2.7 / 7.7 | 3.1 / 6.9 | 3.9 / 7.8 | 5.5 / 7.7 |
| + camera yaw 6°, corrected | 0.7 / 2.3 | 0.7 / 2.3 | 0.8 / 2.5 | 1.0 / 2.4 |
| + camera pitch 2°, not corrected | 0.8 / 2.5 | 1.1 / 4.1 | 1.9 / 4.8 | 3.8 / 8.4 |
| + trunk 5 mm higher than believed | 0.7 / 2.1 | 0.8 / 2.8 | 1.1 / 3.0 | 1.7 / 3.4 |

Inside the grasp's sideways range only (y −6..+4 cm), ±3 px and 20 % loose:

| | 7–13 cm | 13–25 cm |
|---|---|---|
| head tracking | 0.5 / 2.0 | 0.6 / 1.9 |
| head tracking, camera yaw 6° | 2.0 / 4.4 | 2.4 / 4.7 |
| head down | 0.5 / 1.9 | 0.4 / 1.3 |
| head down, camera yaw 6° | 1.9 / 3.7 | 2.0 / 3.5 |

What it says:

- **Where the camera points is the error.** At grasp distance the camera is 17 cm above the
  object: one degree is 3 mm on the floor. A 6° mount error is 2 cm on average — the whole budget
  — and correcting it gives all of it back. Pitch matters less close in (it moves the point along
  a view that is nearly vertical) and takes over with distance.
- **Then the box on long objects.** A pen at an angle fills a corner of its box; the worst cases
  above are all pens. 20 % of looseness on a 14 cm pen is more than a centimetre.
- **The assumed height hardly matters** near straight down. Neither does a few millimetres of
  trunk height.
- The filter takes box noise down (a cap in range: 2.2 mm one look, 1.4 mm after eight) and does
  nothing for the mount error.

2 cm at grasp distance is reachable when the camera's pointing is known to about 3° in total.
That is a measurement, §6, not an assumption.

**What this does not cover**: the real detector's boxes (how loose, how often it misses, what it
does with a pen); this unit's lens against the family solve; neck backlash and the head pose
under load; the beak in the picture; motion blur while walking; the true capture latency; and
with the head fixed down, most of the ±20 cm band is cut by the picture (60 % of boxes in the
7–13 cm band, 22 % inside the grasp's own range) — tracking keeps the object in the middle, 7 %.

## 6. The camera's mount, and measuring it on a robot

**The default is the fleet's.** The real camera looks about 3° left of where the head model puts
it, on every production robot measured, so `[object] camera_yaw_deg` defaults to 3.0 and
`camera_pitch_deg` to 0 — nobody has to measure their own. Measured 2026-12-15 on a tag sheet
(36h11 #2) the robot stood on, the tag's AprilTag pose against head and leg FK in the frame of
the feet, 7 head poses per placement:

| robot | camera yaw |
|---|---|
| one | 2.6° |
| another | 2.0° |
| a third, three placements | 5.5, 3.7, 5.6° (4.9°) |

Placing a robot by hand repeats within about a degree. The mean is about 3.2°: 3.0 leaves every
unit measured within about 2° (6 mm at grasp distance), where 0 left 6 to 15 mm. The pitch had
no consistent error. The numbers are kept with `FLEET_CAMERA_YAW_DEG` in `robotd-params`; a new
fleet measurement changes them there.

**Per unit is optional:** for checking one robot, or one that grasps off to a side. What is
written in the user layer overrides the default for that robot, and stays across updates. Ten
minutes:

Needs: a robot on this release standing on a flat floor (**Start** pressed), the `object`
detector fetched (`sudo robotctl detector update object`), a bottle cap, a ruler, and tape.

1. **Mark the frame.** Put a strip of tape along the front of both toes, and mark its middle
   between the feet. Distances below are from that mark: ahead of the tape, left positive.
2. **One point, to check the reading.** Cap 10 cm ahead of the tape, on the midline.

   ```
   robotctl robot object --watch --head down --truth-from-toes 0.10,0
   ```

   Each line is the estimate, the truth and the error. Ctrl-C after ten seconds prints the
   average and the `camera_yaw_deg` / `camera_pitch_deg` that would cancel it.
3. **Five points.** The same with the cap at `0.07,0`, `0.13,0`, `0.10,0.04`, `0.10,-0.06` —
   the grasp's range and its corners. Note the average error of each.
4. **Read it.** The same sideways error everywhere is camera yaw; an error along x that grows
   with distance is camera pitch (or floor height). If the five suggestions agree within a
   degree, it is the mount: write their mean.

   `sudo robotctl configure`, section `object`, keys `camera_yaw_deg` and `camera_pitch_deg`
   (`ctrl+f` finds them).

   Both apply live. The suggestion is the value to write, not an increment to add.
5. **Again.** Repeat step 3. What is left is what the grasp will be given: under 1 cm everywhere
   is good, over 2 cm anywhere is not, and a pattern that changes from point to point is not a
   mount angle — it is the lens or the neck, and belongs in an issue with the five numbers.
6. **Farther, tracking.** Cap at 25 and 40 cm, `--head track --truth-from-toes 0.25,0`: the
   approach will start from there.
7. **A pen.** Once, at 10 cm, across and at 45°: the case the simulation says is worst.

`--truth X,Y` takes the truth in the grasp's frame directly, when that is what was measured.

Written values are per robot, over the fleet default. They stay in the user layer across
updates; removing them goes back to the default.
