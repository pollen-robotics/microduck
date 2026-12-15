# Walking to a place

`robotctl robot goto 0.3 0 0` walks the robot 30 cm ahead and stops, on footsteps it planned. It
is on by default (`policy.footstep_control`) and needs two networks that do not ship in the
release: `updaterd` fetches them from the Hub after an install and keeps them current.

How it works — the planner, the policy, what a touchdown is, what ends a walk — is
[`robotd-design.md`](../design/robotd-design.md) §4.4.1. This page is how to install it and use it.

## What it needs

Two ONNX files:

| | | |
|---|---|---|
| the **footstep policy** | `footsteps.onnx` | 65 observations in, 15 actions out, layout `mouth-v1` — the walking policy's family, trained on the final-CAD robot. It reads where the swing foot should land where the walking policy reads a velocity. |
| the **planner** | `footstepnet.onnx` | FootstepNet: where the next foot goes, given where the goal is. Its metadata carries the step limits and the foot geometry both sides agree on. |

A footstep policy of the older family (61 in, 14 out — what October's test builds ran) is refused
when it loads, with a line in the journal, and the robot walks as if footsteps were off. A robot
never ends up running a footstep policy trained for another body.

So is a file whose export names another training task (`task_id` in its ONNX metadata, which
must be a `Footsteps` task): the walking policy has the same shape, and would read a foot
placement as a speed. A file with no `task_id` at all — any export older than the tag — is taken
on its shape, with a warning in the journal.

## Installing them

### Nothing to do

`updaterd` keeps `footsteps.onnx` and `footstepnet.onnx` from the private
`pollen-robotics/microduck-footsteps-v2` in the policy library
(`/var/lib/robot/policies/pollen-robotics/microduck-footsteps-v2/main/`), the two files
`policy.footstep_control` runs from when `policy.footsteps` and `policy.footstep_planner` are
unset. It checks the repo's `main` a minute after every start — after each install of a release
and each boot — downloads both files of a new commit together, and has `robotd` reload onto them.
So a model pushed to that repo reaches the robot at its next update or boot. The repo holds the
65 → 15 policy of run `fs1_final_cad` and October's planner.

The repo is private: the robot must be signed in (`sudo robotctl account login`) with an account
that is a member of `pollen-robotics`. Without it the journal says `model not refreshed` with a
401, and the robot walks as before.

A robot that had them from `apirrone/microduck-footsteps-v2` moves to the org's copy on its own:
the default paths name the org's, and the old copy is removed once `robotd` runs the new one.

### Now, not in a minute

```
sudo robotctl policy footsteps
```

fetches both files of the repo's `main` into the same place and has the robot reload onto them.

### From files of your own

Copy both to the robot, anywhere `robotd` can read:

```
scp footsteps.onnx footstepnet.onnx microduck@DUCK.local:/home/microduck/
```

Then, on the robot:

```
sudo robotctl configure
```

Set the two path keys under `policy` and save, taking the reload it offers:

| key | value |
|---|---|
| `policy.footsteps` | `/home/microduck/footsteps.onnx` |
| `policy.footstep_planner` | `/home/microduck/footstepnet.onnx` |

`policy.footstep_control` is already `true`; set it to `false` for a robot that should not load
the footstep networks at all.

### Did it load?

```
robotctl logs robotd | grep -i footstep
```

A `policy network loaded` line naming your file with `family=obs[1,65] -> actions[1,15]
layout="mouth-v1"`, or `footstep networks not loaded` and the reason. `robotctl robot goto` on a
robot without them is refused and points here — unless they have arrived since `robotd` built its
controller: then it reloads onto them and says to try again in a few seconds.

## Walking

The robot has to be standing and driving (Start on the pad), in walk mode.

```
robotctl robot goto 0.3 0 0      # 30 cm ahead
robotctl robot goto 0 0.15 0     # 15 cm to its left
robotctl robot goto 0 0 90       # a quarter turn to the left, on the spot
robotctl robot goto 0.25 0.1 45  # all three
```

`X Y THETA`: metres forward, metres to the left, degrees to the left — in the robot's own frame
at the moment you ask, the origin midway between its feet. Up to 1 m away, which is as far as
the planner was trained to plan; walk farther in legs.

It waits for the walk and prints how it ended:

```
reached in 11 steps — 7 mm and 0.7° off, by the robot's own odometry
```

That is the robot's estimate of its own miss, not a measurement: the odometry is contact-based
and its heading is the IMU's. Measure on the floor to know what it did.

`--foot left` (or `right`) puts that sole's centre on the goal, instead of the middle of the
stance. `--no-wait` returns at once. `robotctl robot footsteps pattern.json` walks a scripted list
of landings, for checking placement against marks on the floor. A mark more than one step from
the one before it is refused, and the refusal names it.

A second `goto` while the robot is walking replaces the first at the next touchdown, not
mid-swing.

**One obstacle.** FootstepNet was trained to keep its landings out of one disc on the floor, and
the planner takes one (`Obstacle {x, y, radius}`, capped at the planner's `obstacle_max_radius`).
A `goto` sends none. The fetch sends the object it is fetching, so that the feet stay off it
([`fetch.md`](fetch.md), *Feet off the object*); it is cleared when the fetch is not walking to
an object.

## Stopping it

Any of these ends the walk:

- **the stick** — any deflection takes over at once, and the robot is back on its walking gait;
- `robotctl robot goto stop`, or **Ctrl-C** on a `goto` that is waiting;
- **stop the walk** in the web console;
- a skill, a sit, body-pose mode, soccer or follow starting to drive;
- **Start** on the pad, which stops the policy driving, as always.

All of them act at once, whatever the feet are doing, and the walking gait takes the robot as it
is.

A fall or being picked up ends it too — a fall even with `safety.limp_fall` off — and a robot
that is down refuses a `goto`. A walk also ends by itself, saying why:

- **timed out** when no foot has come down for a second — a foot is blocked, or the robot is
  standing on both — or when it is still walking after 30 s;
- **gave up** after 70 touchdowns without reaching the goal.

Loading another policy ends it as well.

## Watching it

The web console — the page the robot serves on `:8080` — shows a **footsteps** panel
while a walk runs and for a few seconds after: the floor from above, in the odometry frame, one
grid square 10 cm.

- both soles to scale, the support foot filled;
- dashed, where the swing foot is being sent; outlined, the steps planned after it; in green, the
  goal;
- behind the robot, each landing as a dot where it came down, an outline where it was sent, and a
  line between the two — the miss. Over 2 cm it turns red. The panel gives their mean and worst.

Faint landings are changes of support too short to be a step. The first one of a walk from rest
usually is: the robot starts on whichever foot carries less weight, and the weight shifts before
any foot has left the floor.

The same data is `footsteps` in `robot.state`, present only while a walk runs and for three
seconds after.

### In the picture

The same footsteps are drawn on the floor of the **video**, while a walk or a fetch runs: the
soles in white, the planned steps in blue with the next one filled, the goal in green; during a
fetch also where it will stand (dashed green), the box a grasp is triggered in, the path the
walking policy is steered along and the point its twist aims at (amber). Untick **footsteps on
the video**, under the picture, to hide them. What is outside the picture or behind the camera
is not drawn, and an outline that leaves the picture is cut there.

**The page does the projecting.** `robot.state` carries `camera_view` while there is something
to draw: where the camera is in the odometry frame, which way it faces, and its lens model —
the same camera model as the object's place
([`object-position.md`](../design/object-position.md)), with its measured mount correction. The
footsteps themselves are already in the state and do not move; only the camera does. So the
robot sends two dozen numbers whatever the plan's length (about 400 bytes a message, ten a
second while it is drawn), and the page can use the pose that goes with the frame it is showing.

**That pose is an old one.** A frame is on screen 100 to 250 ms after the camera took it, and
footsteps drawn through the newest pose slide over the floor whenever the head moves. The page
keeps the last few seconds of poses with the robot's own timestamps, and draws every frame
through the pose — interpolated between the two nearest, 100 ms apart — of when that frame
reached the page, less **camera to network**: the time the robot takes from exposing a frame to
sending it. The network's delay is in both streams and cancels. *Camera to network* is not
measured anywhere; it is the number beside the tick box, 60 ms unless changed, kept by the
browser. If the footsteps trail the floor when the head turns, raise it; if they lead, lower it.
What stays when it is right is the interpolation: a few pixels during a fast head move, nothing
when the head is still.

## In the simulator

```
DUCK_SIM_KEYFRAME=STAND DUCK_SIM_FOOTSTEPS=/path/to/footsteps.onnx scripts/duck-sim
scripts/duck-sim ctl robot goto 0.3 0 0
```

`DUCK_SIM_FOOTSTEP_PLANNER` names another planner than the one in this repository's test
fixtures. See [`simulation.md`](simulation.md).

## Tuning

Two keys exist for comparing on a robot, and both are right as they are:
`policy.footsteps_action_scale` (unset is 1.0 — the policy is trained to be applied whole, and
scaled down it lands every step short) and `policy.footsteps_legs_lowpass` (unset is none — it
is trained on unfiltered actions). Neither follows the walking policy's `action_scale` or
`legs_lowpass`.

`policy.footsteps_level_feet` (on by default) is the switch for how a footstep walk tells which
foot carries it: against the floor the robot last stood still on, or with `false` against the IMU's
vertical, as before. A robot whose IMU is mounted a few degrees off starts late or stalls without
it. The walking policies are not concerned. Why and how:
[`robotd-design.md`](../design/robotd-design.md) §4.4.
