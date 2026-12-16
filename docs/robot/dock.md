# The charging dock

`robotctl robot dock` has the robot find its wireless charging dock, back up onto it and sit down
on the pedestal. One command, and it ends by itself. Nothing starts it on its own yet: the duck on
its own ([`autonomous.md`](../design/autonomous.md)) does not go and charge.

This page owns the docking: the tags, the order of things, how it ends, the `[dock]` keys.

**It has never run on a robot.** Everything here was worked out in MuJoCo, on the dock's STEP file
(*What the simulator says*, below).

## Setting up

**The tags.** Two AprilTags lie flat on the deck, between the ramps and the pedestal. Print them
on one A4 page, at 100 %, on matt paper:

```
uv run --with opencv-contrib-python-headless --with matplotlib scripts/dock_tag_sheet.py
```

Measure the 100 mm bar on the print. Cut the piece out and lay it on the deck, its bottom edge
against the pedestal, centred, **the arrows towards the ramps**. The wrong way round, the robot
takes the back of the dock for its front and walks onto it from behind.

| | number (36h11) | black square | its middle, ahead of the docked trunk | what it is for |
|---|---|---|---|---|
| big | 42 | 56 mm | 122 mm | finding the dock, measuring it from in front, checking from the seat |
| small | 43 | 20 mm | 68 mm | seen between the robot's own feet as it backs up and stands on the deck |

Another print, or another place, is `[dock] tag_size_m`, `tag_ahead_m` and the `near_` ones.

**The robot.** `robotd`, `mediad` and `robotctl` from this build (API 85: `mediad` finds the tags,
so updating `robotd` alone is not enough), and the footstep walk with its two networks
([`footsteps.md`](footsteps.md)). The camera's correction is the robot's own, in `[object]`
([`object-position.md`](../design/object-position.md) §6): 1° off is 5 mm at the distance the dock
is measured from.

**The room.** The dock on a flat floor, 40 cm free in front of its ramps and 30 cm beside it. The
robot walks round the dock to its front, and knows of no other obstacle. Start it within 80 cm: the
big tag is not readable from farther.

## Running it

```
robotctl robot dock
```

prints a line per phase and how it ended. `robotctl robot dock stop`, Ctrl-C and a push on a stick
end it at once, standing where it is. `robot.state.dock` has the same for a program.

## What it does

| phase | |
|---|---|
| `finding` | looks round with the head, then turns on the spot, until a tag is seen twice |
| `approaching` | walks on footsteps to 32 cm in front, going round the dock when it is in the way |
| `measuring` | stands still and takes the middle of 5 looks |
| `turning` | turns round at 23 cm, and peeks back between its legs |
| `backing` | backs up the ramps and stops just onto the deck, 12.5 cm out |
| `checking` | looks down, measures again |
| `correcting` | moves its feet to 66 mm ahead of the seat and 10 mm to the right, until `checking` agrees |
| `sitting` | sits, then looks for a tag from the seat |
| `docked` | a tag, seen from the seat, says the trunk is within 25 mm along and 15 mm across |

**It backs up on the ordinary walking gait** (`back_speed`), which lifts its feet more than the
footstep walk; when that gets nowhere in 1.5 s, footsteps take over. `back_speed = 0` goes straight
to footsteps.

**It does not trust its own step count on the dock.** A foot that rides over a ramp's edge slips,
which the odometry cannot see: up to 6 cm in the simulator. So backing stops early, and from there
each move is measured by the tags. Going up crooked, more than 3 cm to the side, or no nearer after
3 s, it stops, steps forwards and lines up again; the second time running with no tag seen, it
walks out and measures from the front again.

**`docked` means a tag was seen from the seat.** Sitting down leans to one side and can slide off
the pedestal, with the odometry believing the feet never moved. From there neither tag is in the
picture. The robot then stands up and tries again.

**It does not mean charging.** Nothing on the board reports the wireless charger: look at the dock.

## How it ends

Refused at once: anything that refuses `robotctl robot goto`, no sit↔stand policy, a fetch or
autonomous soccer running.

| `failed` | |
|---|---|
| `no tag 42 in sight — camera: …` | nothing readable in 45 s. `camera:` is the detector's side: `looking at …` means it works and sees no tag — nearer, more light, less glare; `this mediad has no media.tag` is an old `mediad` |
| `could not line up with the ramps`, `could not get to the front of the dock` | the footstep walk kept ending off its goal |
| `could not back up onto the dock` | it kept stopping on the ramps |
| `no tag in sight from the seat…`, `sat … mm along and … mm across` | it sat beside the seat each time: `stand_m`, `stand_left_m` |
| `could not get its feet in the right place` | six corrections did not do it |

`aborted` is a stick, `stop`, a fall, another game, or 400 s.

```
robotctl logs robotd | grep "dock:"
```

has each measurement in millimetres, and why each try failed.

## Tuning

`[dock]` in `robotd.toml`, read each time a docking starts; `deploy/robotd.toml` lists every key.
On a first robot, in this order:

1. `accept_y_m`, `stand_left_m`, `stand_m` — where the feet go before it sits. Stand the robot on
   the deck by hand, sit it down, and see where it has to start from to land on the seat. The
   −10 mm of `stand_left_m` is the simulator's.
2. `back_speed` — whether the walking gait climbs the ramps backwards. The simulator cannot say.
3. `land_m` — how far up it stops to look.

## What the simulator says

**Where the tags can be read**, from pictures rendered with the robot's own body in the way, read
by OpenCV, for stances up to 2 cm to the side and 10° turned:

- the big one from 80 cm, and from the deck only with the feet 85 mm out or nearer — its own feet
  cover it before that;
- the small one from the whole deck with the robot centred, and from about 15 cm out in every one
  of those stances. With the feet 80 to 110 mm out it is seen in two thirds of them: that is what
  the creep backwards is for;
- from the seat, one of the two in every case where the robot was in it, and neither in 7 of 8
  where it had slid off.

**Whole dockings**, with the camera rendered and the tags read by OpenCV, from 45 to 75 cm away:

| the edge of the ramps and deck | docked | gave up, standing | fell |
|---|---|---|---|
| lowered from 6.2 mm to 2 mm | 7 of 8 | 1 | 0 |
| as built, 6.2 mm | 4 of 16 | 1 | 11 |

Every `docked` had the trunk within 10 mm of the middle. The lowered dock tests the order of
things; the real height tests a climb the simulator's gaits are bad at: heels catch on the ramps, a
foot ends up over the side of the deck, and the robot trips on the way off. The walking gait does
not walk backwards in the simulator, so footsteps did the climbing in every run. **Keep a hand by
the robot the first times.**

**What it cannot say**: whether the walking gait backs up the ramps, how a foot grips the real
deck, glare and blur on real paper, and whether the coil charges where the robot sits.
