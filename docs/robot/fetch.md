# Fetching an object

`robotctl robot fetch` has the robot look for a small object on the floor, walk to it, place its
feet, pick it up with its beak and check that it holds it. One command, and it ends by itself.

It strings together three things that each have their own page, and owns none of them:

| | | |
|---|---|---|
| where the object is | `robot.state.object`, the estimator | [`object-position.md`](../design/object-position.md) |
| walking to a place | the walking policy most of the way, a footstep goal for the last of it | [`footsteps.md`](footsteps.md) |
| picking it up | a skill that takes `[x, y, 0]` | [cheat sheet](cheatsheet.md), *Skills* |

The duck on its own starts fetches too: [`autonomous.md`](../design/autonomous.md) §4 says when, and
what it does with the object.

This page is how to set those up for a fetch, how to run one, what each ending means, and what
to tune.

**Measured on a robot once, on 11 December 2026, walking on footsteps all the way: about one
fetch in ten.** The footstep walk is much less steady on the robot than the walking policy, so
the long walk is now the walking policy's (*The walk*, below); that has run in the simulator only.
The beak closing on a real object, and the check that it holds it, are still unmeasured.

## What it needs

**This build, and a robot signed in to a Hugging Face account in `pollen-robotics`.** Fetch is
API 80; the approach on the walking policy, and what `robot.state.fetch` says about it, API 81. On a dev board:

```
sudo robotctl update apply --ref autonomous-object-grasping daemon
```

That is the whole setup. About a minute after `updaterd` starts — after this install, and after
every boot — it brings in, from private repos in the `pollen-robotics` org on the Hub:

| | repo | where it lands | follows |
|---|---|---|---|
| the footstep walk (policy + FootstepNet planner) | `pollen-robotics/microduck-footsteps-v2` | `/var/lib/robot/policies/pollen-robotics/microduck-footsteps-v2/main/` | the repo's `main` |
| the gait, which walks and stands | `pollen-robotics/velstand_prod` | `/var/lib/robot/policies/pollen-robotics/velstand_prod/main/` | the repo's `main` |
| the sit↔stand | `pollen-robotics/sitstand_prod` | `/var/lib/robot/policies/pollen-robotics/sitstand_prod/main/` | the repo's `main` |
| the grasp skill `object-grasp-v3` | `pollen-robotics/microduck-object-grasp-v3` | `/var/lib/robot/policies/pollen-robotics/microduck-object-grasp-v3/main/` | the repo's `main` |
| `object-grasp-v2`, the one a fetch uses by default | `pollen-robotics/microduck-object-grasp-v2` | `/var/lib/robot/policies/pollen-robotics/microduck-object-grasp-v2/main/` | the repo's `main` |
| the `object` detector | `pollen-robotics/microduck-object-detector` | `/opt/robot/detector/object/current/` | the newest version tag (`v1`, …) |

and has `robotd` reload onto the walk and the grasps once it is idle — never in the middle of a fetch, a
walk to a place, a skill or a sit/stand; standing or sitting still is idle — and `mediad` restart
onto the detector once nobody is watching the camera. A grasp network that will not load is left
out rather than costing the robot its controller: `robotctl health` says so (degraded), and the
robot walks without the skill. Each start re-checks: one small request per model when nothing changed, a
download when the repo moved. So **pushing a new model to one of those repos reaches the robot at
its next update or boot** — a tag for the detector, a commit on `main` for the others. A model
that cannot be fetched is said in the journal and retried (5 min, 30 min, 2 h, then the next
start); the rest of the update is not affected.

**The production gait and sit↔stand are for this branch only, not for `main` yet.**

The gait and the sit↔stand take the place of the policy set's own (`velstand.onnx`,
`alpha_sitstand.onnx`) once they are in the library. The set's run until then, on a robot that
cannot read the private repos, and if one of the two will not load. A slot you set yourself
(`robotctl policy load walk …`) stays yours: `sudo robotctl policy reset walk` goes back to these.

Nothing to `configure`: `policy.footstep_control` is on by default, and the grasp skill is a
built-in of this build that appears as soon as its file is in the library, with the command range
it was trained on — `--command 0.10,0,0`, x 0.07 to 0.13, y −0.06 to 0.04 (the repo's
`manifest.json` overrides those if it gives `command.default`, `command.min` and `command.max`).
The detector does not have to be enabled in `[object_detector]`: the estimator asks for it while
something is looking, and a fetch is.

**The account.** The repos are private, so the robot reads them as the account it is signed in
to — `sudo robotctl account login` once, with an account that is a member of `pollen-robotics`
([cheat sheet](cheatsheet.md), *The Hugging Face account updaterd*). A robot that is not signed
in, or signed in to an account outside the org, gets a 401 for each and walks as before.

**A robot set up by hand before this** (`policy footsteps`, `detector update object`,
`policy add object-grasp-v2 apirrone/…`) needs nothing either: the detector installed from
`apirrone/microduck-object-detector` is replaced by the org's, the default footstep paths now
point at the org's copy, a skill entry whose file is in an `apirrone/microduck-object-grasp*`
library directory gives way to the built-in, and the old library copies are removed once
`robotd` no longer runs them. A grasp you added from a file of your own stays yours: `sudo robotctl
policy remove object-grasp-v2` goes back to the followed one.

### Is it all there?

```
robotctl logs updaterd | grep -iE "model|detector"
```

`model is the newest` / `model moved to the newest on the Hub` for `footsteps`, `walk`, `sitstand`,
`object-grasp-v3` and `object-grasp-v2`, `detector is the newest` / `moved` for `object`; `model not refreshed` with the
reason otherwise (a 401 is the account).

```
robotctl policy list
```

lists `object-grasp-v2` among the skills, with its range.

```
robotctl detector check object
```

says what is installed and what the repo has.

```
robotctl logs robotd | grep -i footstep
```

has `policy network loaded` for both footstep files.

### Not waiting for the next start

Each piece can be brought in at once:

```
sudo robotctl policy footsteps
```

```
sudo robotctl detector update object
```

or everything, the way a boot does it (a minute later):

```
sudo systemctl restart updaterd
```

A `robotctl robot goto` refused because the footstep networks were missing when `robotd` built its
controller now reloads onto them as soon as they are on disk, and says so; try again a few
seconds later.

Then check each on its own before the first fetch, standing and driving:

```
robotctl robot goto 0.2 0 0
```

```
robotctl robot object --watch --head track
```

```
robotctl robot do object-grasp-v2 --command 0.10,0,0
```

The middle one, with an object 10 cm ahead of the toes, should print about `x 0.10` and
`in range`. `in range` now follows the range the fetch's skill declares (it was two constants
before API 80), and falls back to the old rectangle when the skill has none. A camera that reads
consistently off is corrected in [`object-position.md`](../design/object-position.md) §6 —
do that first: the fetch grasps where the estimate says.

## Running it

The robot standing and driving (Start on the pad), in walk mode, the object on the floor within
a couple of metres, on a floor it stands out from.

```
robotctl robot fetch
```

It prints each phase as it changes and ends with one line:

```
finding — looking ahead
approaching — on the plan · on velstand
settling
looking — where to place the feet
placing · on footsteps
settling
looking — head tracking
grasping
checking — is it in the beak?
holding it — grasped at x +0.102 y -0.013 m on try 1, beak open by 11.4°, 14 s
```

```
robotctl robot fetch stop
```

stops one, from anywhere; **Ctrl-C** on a `fetch` that is waiting does too. `--no-wait` returns
at once, and `--json` prints the state blocks as they come.

The web console has a **fetch** section with the same two buttons and the phase, the try, which
network has the legs and the twist it is being sent, where the grasp was sent and the last
reason. While a fetch runs the **footsteps** panel stays up between walks and draws the box the
grasp is triggered in — dashed with the stance goal while the robot is walking there, solid once
it stands, green when the object is inside it — and the object as a small diamond. During the
approach it also draws the footsteps the walking policy is being steered along, as a line of
dots from the robot, and the point on them the twist aims at, as a ring. All of it is drawn on
the floor of the video too ([`footsteps.md`](footsteps.md), *In the picture*).

The same is `fetch` in `robot.state`, present while a fetch runs and for ten seconds after:
`gait` is `velstand` or `footsteps` while one of them is walking for the fetch, `twist` the
command the walking policy is being sent, `path` and `lookahead` the plan and the point aimed
at, `soles` where the feet are, and `drive_s` / `drive_m` how long and how far this try has
walked on the walking policy.

## What it does

| phase | what happens | what ends it |
|---|---|---|
| `finding` | Head on the floor ahead, then far ahead, left, right, and at its feet; then a turn in place of `turn_deg`, and the sweep again. An object half out of the picture gets the head turned to it, and no walk until it is seen whole. | An object seen whole, twice since the search began. Nothing after `find_timeout_ms`: the try fails. |
| `approaching` | The walking policy (velstand), on a twist read off planned footsteps, the head on the object. Only when the standing place is farther than `handover_m`. | The standing place within `handover_m`: the hand-over. |
| `settling`, `looking` | After the hand-over: stands for `settle_ms`, then a look at the object from standing still. | One fresh sighting of the whole object. |
| `placing` | One footstep goal that puts the object at the aim, `aim_x_m` ahead and `aim_y_m` to the left of the trunk — facing along the line it walked, or, for a long object, across it (*Where it stands*). Re-aimed while walking when the estimate moves by more than `reaim_m`. | The walk ending. |
| `settling` | Stands for `settle_ms`. | Time. |
| `looking` | The last look: head tracking the object for half of `look_ms`, then head down. | `looks_min` fresh sightings of the whole object, or `look_ms`. |
| `readying` | Brings the head inside the poses the grasp was trained to start from. | The head there, or `ready_ms`. |
| `grasping` | The skill, with the object's place as its command — and, for a skill that takes one, which way the object lies (*Telling the grasp which way it lies*). | The skill ending. |
| `checking` | Stands again, the beak commanded shut, and measures how open it stays, while looking at the floor where the object was. | `check_ms`. |

### The walk: the walking policy far, footsteps near

Two networks can walk the robot, and they are good at different things. The walking policy
(velstand) is the steady one on a robot, and takes a velocity: it cannot put a foot on a mark. The
footstep network puts each foot where the planner says, to a centimetre, and is much less steady
on a robot. So the fetch uses each for what only it can do: **velstand for the distance,
footsteps for the last `handover_m`.**

**The approach.** While the place the robot must stand is farther than `handover_m` (0.28 m),
velstand walks, on a twist that still comes from planned footsteps. Five times a second, while
the object is in sight, FootstepNet plans from where the feet are to the standing place — a plan
nobody walks. The twist is what following it would be: where the middle of the feet would be
after `lookahead_steps` of those steps, over the time they would take at `step_period_s` a step —
forward, sideways and turning. That is clipped to `drive_vx_max`, `drive_vy_max` and
`drive_wz_max`, which cannot be set outside what velstand was trained on (0.4 m/s, 0.3 m/s,
1.0 rad/s), changed no faster than `drive_accel`, and slowed to 60 % over the last 15 cm. A
standing place more than 0.9 m away is planned to the point 0.9 m along the way — the planner
was trained on goals within a metre. With no plan younger than a second, the twist is straight
at the standing place.

An object more than `turn_first_deg` off to a side is turned to on the spot first, so that the
camera keeps it and the plan is a walk ahead. The head tracks the object the whole way. An object
not seen for 3 s ends the approach and the search starts again.

**The hand-over.** At `handover_m` the twist stops. The robot stands for `settle_ms`, takes one
fresh look at the object standing still — the walk's estimate is not the one the feet are placed
from — and only then is the footstep goal sent. So the footstep network always starts from a
robot standing still on velstand, exactly as `robot goto` starts it: the switch is the same one,
made on a tick (`footsteps.md`), and `robotd` logs each one with how fast the legs were moving —
`policy network switched from=Walk to=Footsteps … leg_speed_dps=2`. After the footstep walk the
last look and the decision are as below.

**Which network does the rest.**

| walk | network | why |
|---|---|---|
| a correction after the last look | footsteps | it is a few centimetres to a place in the odometry's frame, which is the one thing velstand cannot do — and it is short, so the footstep network has little time to go wrong |
| the object moved, and the standing place is now beyond `handover_m` + 8 cm | velstand, then the hand-over again | it is an approach |
| the step back when the last look sees nothing, and before a try that follows a miss | velstand, straight back at 0.12 m/s | where exactly it ends does not matter — a look follows — and it is the steadier walk |
| the turns of the search | velstand, on the spot | the same: the heading it ends on is looked from, not relied on |

**A walk velstand does not make.** If the robot has not moved 3 cm — or, turning on the spot,
8° — in 1.5 s of being sent a twist, the walking policy is not doing that walk on this floor.
That piece goes to the footstep network, and so does every later one of its kind in the same
fetch: `fetch: the walking policy is not moving the robot; footsteps do this what=Turn` (or
`Approach`, `Back`). It is what makes the fetch run in the simulator, where velstand does not
turn on the spot (*In the simulator*).

`handover_m = 0` is the fetch as it was: footsteps all the way, in goals of `leg_m`.

### Where it stands

**A compact object is walked straight at**: the robot ends on the line from where it was to the
object, facing it, the object `aim_x_m` ahead and `aim_y_m` to the left of the trunk.

**A long object is stood at so that it lies across the beak.** The beak is wide from side to side
and closes from above: a pen lying across it is under the whole beak, a pen pointing at it is
under one corner, and the grasp misses it or holds it by an end. So when the object is at least
`[object] long_min` (2) times longer than wide on the floor — the estimator measures its shape
from the pixels inside the detector's box ([`object-position.md`](../design/object-position.md),
§4) — the robot faces square to the object's long axis, its middle at the aim. There are two such
places, one on each side of it; it takes the nearer, counting the turn the other would cost (5 cm
a radian), and keeps the side it chose while the other is not 10 cm better. A side where a sole
would be on the object is not taken. `across = false` walks every object straight at.

**The standing place holds still.** A first test on a robot had the goal turning a quarter turn
and back every second while the robot walked — the estimate of a pen 9.5 cm by 4 cm, on the edge
of `long_min`, saying long, then compact, then long, each time turning the place by 90°. So:

- **what the object is, and which way it lies, is held** over a try: classified at the first
  look that measures its shape, and changed only when three looks in a row say otherwise —
  compact for a long one, or a direction more than 30° from the one held. The estimator itself
  keeps a long thing long until it is half a unit under `long_min`
  ([`object-position.md`](../design/object-position.md), §4);
- **the place, once chosen, is kept** while the object stays within 3 cm of where it was
  chosen for and its held direction does not change;
- **the side is chosen once a try**, at the first walk: neither the approach nor the hand-over
  nor a correction switches it, unless a sole would be on the object there;
- **a re-aim moves the goal by at most 4 cm and 15°**; the next re-aim moves it on.

Each try's line says how many footstep goals it sent, re-aims included (`goals`).

**At the last look**, a long object that still lies more than `across_max_deg` (35°) from across
the beak — the estimate got better close in, or the walk ended turned — is a reason for a
corrective walk, as an object outside the box is, while corrections are left; after that it is
grasped as it lies. These walks are `turned` in the try's line.

### Feet off the object

Four of 72 tries on a robot ended with the robot slipping on a screwdriver it had stepped on.
The object, grown by `clear_m` (1.5 cm) on every side, is kept clear of the soles:

- **where it stands** — a side whose soles would be on it is not chosen;
- **the footsteps** — the footstep planner takes one disc to keep the feet out of, and FootstepNet
  was trained with one. It gets the object **only when it is in the way**: when the straight walk
  to the standing place would cross its footprint, or when a landing on it was planned. Walked
  straight at, the object is in front of the feet where they stop, and FootstepNet keeps a margin
  round its disc — with it, the walk ended 2 cm short and every grasp reached 2 cm too far
  (x 0.12 against an aim of 0.10, on the robot and in the simulator). When given, the disc is as
  wide as half the object's length plus `clear_m`, but never so wide that it covers the soles of
  where the robot will stand or of where it stands;
- **the way there** — when walking straight to the standing place would put a sole on the
  object's footprint (5 mm round it, not `clear_m`: it is between the robot and its place), the
  walk goes first to a place 16 cm behind the
  standing place, facing it, and from there straight in; and when the way to *that* crosses the
  object too, first past whichever end of it makes the shorter way round. A look follows, and the
  walk on to the place — not the grasp decision. The console draws that waypoint;
- **while walking** — the running footstep walk's next three landings are checked against the
  object's footprint (and 5 mm), from half a second after the walk began. A planned one on it:
  the planner is given the disc for the rest of the try, and moves it at the next touchdown. The
  swing foot's, which nothing can move: the walk stops, a look, and the next walk — counted as a
  correction; with no correction left the try fails (`the next footstep would have landed on the
  object`). A walk to a place with no clear soles at all is not stopped: there is nothing better
  to do, and the try's line says what happened.

### Telling the grasp which way it lies

A grasp skill whose manifest declares a range for its command's **third slot** is sent the
object's angle there, clamped to that range. The convention, the one the v3 grasp is trained on:

> The object's long-axis angle in the robot's heading frame, measured **counter-clockwise from
> the robot's +y (left) axis**, seen from above (z up), wrapped to **[−π/2, π/2)** radians
> ([−90°, 90°)). **0 = lying across the beak** (left–right); a long axis pointing straight
> ahead is at the wrap point, **−π/2**. A compact object: 0.

| the pen, in the robot's frame | third slot |
|---|---|
| along +y (across the beak) | 0 |
| along +x (pointing ahead) | −π/2 |
| ahead-left, 45° from +x | −π/4 |
| ahead-right, −45° from +x | +π/4 |

`robotd/src/object.rs`, `the_angle_convention_is_the_v3_grasps_through_the_camera`, checks these
four through the camera model and the floor projection; `grasp_angle` is the one function that
computes it, and `robot.state.object.angle` is the same number, live.

A skill that declares 0 to 0 there — `object-grasp-v2` (og7) does — is sent 0, as before. The
skill is `[fetch] skill`, `object-grasp-v2` by default. To try the grasp that takes the angle, set
`fetch.skill` to `object-grasp-v3` in `sudo robotctl configure`: better on long objects in
simulation, it held fewer on the robot (15 December 2026: 8 of 26, against 20 of 34).

### The decision after the last look

A grasp starts in one place only. The object's position in the grasp frame must be

- **inside the box**: within `accept_x_m` and `accept_y_m` of the aim, cut to the range the skill
  declares, and
- **sure**: `sigma_m` at most `sigma_max_m`, from a sighting of the whole object now — or, when it
  is hidden (under the beak), from a remembered place no older than `remembered_max_ms`.

Inside and sure: grasp, with the position as it is on the tick the grasp is sent, checked again
against the skill's range as it is on that tick. A position outside the range is never sent —
not moved to the edge, not sent.

Outside the box: a short corrective walk and another look, up to `max_corrections` times in a
try.

Not seen and not sure: a 6 cm step back (on the walking policy) and another look; and when that shows nothing either,
the object is not where it was remembered and the search starts again. Both count as corrections.

### Did it get it?

After the grasp the walking policy takes the robot back up and commands the beak shut. Something
between the pads keeps it open: an opening of `held_mouth_deg` or more, averaged over
`check_ms`, counts as holding. The floor is looked at too: an object seen where the grasped one
was is a miss whatever the beak says.

A miss is another try, up to `max_tries`. The grasp leaves the robot standing over where the
object was, which the camera cannot see, so a try after a grasp begins with a step back of
`retry_back_m` and the last look from there; and it grasps again only on an object it sees — a
place remembered from before the beak was at it is not trusted.

**This check is a guess until it has been measured.** Nobody has yet read the beak's opening on a
robot holding an object against one holding nothing. Every try's opening is in its journal line
(`mouth_deg`) so that `held_mouth_deg` can be set from a few fetches. Two known ways it can be
wrong: a thin object that lets the beak close under the threshold reads as a miss, and an object
held in the beak can be seen by the camera and placed on the floor near where it was, which
reads as "still on the floor".

## How it ends

`holding it` (exit 0), or one of two kinds of failure, each with its reason. A **failed** fetch
ran out of tries; the reason is the last try's. An **aborted** one was stopped by something, at
once, whatever the phase: its walk is stopped and the robot is left standing on its walking
gait. The object estimate stops a second or two after either.

### Refused at the start

| it says | what to do |
|---|---|
| the footstep walk's own refusal — networks not loaded, `footstep_control` off, not standing, not driving, a move running | [`footsteps.md`](footsteps.md); `robotctl robot goto 0.1 0 0` gives the same answer |
| `the grasp skill "object-grasp-v2" is not on this robot yet` | `updaterd` has not fetched it: *Is it all there?* above (usually the account) |
| `this robot has no skill named "…" ([fetch] skill)` | `[fetch] skill` names a skill of your own that is not added: `sudo robotctl policy add`, or put it back to `object-grasp-v2` |
| `…: it declares no command range` | add it again with `--command-min` and `--command-max` |
| `…: its command range's third slot … does not take the 0 a grasp is sent` | the range's third slot must include 0 |
| `… takes x … and y …, and [fetch] aims at (…): move the aim inside the range` | `aim_x_m` / `aim_y_m` are outside what the skill takes |
| `the object detector is not installed` | wait for `updaterd` (a minute after it starts), or `sudo robotctl detector update object`; *What it needs* |
| `autonomous soccer is on — switch it off first` | `robotctl soccer off` |
| `the configuration will not load` | `robotctl configure` names the key |

### Failed

| reason | what it means |
|---|---|
| `no object found in 30 s` | Nothing seen through the sweeps and turns. Watch `robotctl robot object --watch` and the console's boxes: is the detector seeing it at all? |
| `the object is at (x, y), outside the box, after 3 corrections` | The walk keeps ending off. Read the `fetch: outside the box` lines for by how much; a constant offset is the aim or the camera calibration, a scatter is the walk. |
| `cannot see the object well enough to grasp it: ±N cm, last seen N s ago` | Standing over it, it is out of the picture or only half in it, and the memory is too old or too vague. |
| `the beak closed to N°: nothing in it` | The grasp ran and missed; the object is not where it was (pushed away). |
| `the beak closed to N° and the object is still on the floor` | The grasp ran and missed; the object is still there. |
| `the beak is open by N° but an object is still on the floor where it was` | The two checks disagree. See *Did it get it?* |

### Aborted

| reason | what took it |
|---|---|
| `stopped` | `robot fetch stop`, the console's button, or Ctrl-C |
| `a stick took over` | a stick on the pad, or anything else sending a twist |
| `the robot fell` | a fall — except during the grasp and the first moments after, when the trunk is meant to be pitched over |
| `the policy stopped driving` | Start on the pad, a pick-up, a relax |
| `soccer took over`, `following took over`, `laser tracking took over`, `body-pose mode took over`, `the seat took over`, `an emotion took over` | another behaviour started |
| `another move started` | a skill that is not the fetch's own grasp |
| `the walk was cancelled: …` | `robot goto stop`, the console's *stop the walk* |
| `the footstep goal was refused: …`, `the footstep goal was not taken` | the walk said no mid-fetch; the reason is the walk's |
| `the grasp was refused 6 times: …`, `the grasp was not taken` | the skill would not start; the reason is `robot do`'s |
| `the grasp did not end`, `a walk did not end` | a phase ran past its limit (`grasp_timeout_ms`; 40 s for a walk, on either network) |
| `14 walks in one try` | it kept walking without getting to a grasp |
| `the camera is not looking: …`, `the object detector is not running: …` | the estimator's own line for why it has no pictures |
| `object-grasp-v2: …` | the skill lost its range mid-fetch (re-added, or policies reloaded) |
| `not done after 120 s, while …` | the whole fetch's limit, `timeout_ms` |

## In the journal

One line a try, for a table of many fetches:

```
robotctl logs robotd | grep "fetch: try"
```

```
fetch: try n=1 of=3 outcome="held" reason="" start_cm=91.2 walks=1 steps=9 corrections=1 turned=1 drives=1 drive_s=4.6 drive_m=0.52 first_x=0.104 first_y=0.012 target_x=0.102 target_y=0.003 sigma_cm=0.6 seen=true cmd_x=0.102 cmd_y=0.003 cmd_angle_deg=0 kind="long" length_cm=13.8 width_cm=1.2 angle_deg=12.5 mouth_deg=11.4 floor=false secs=13.8
```

| field | |
|---|---|
| `outcome`, `reason` | `held`, `failed` or `aborted`, and why |
| `start_cm` | how far the object was from the trunk when it was found |
| `walks`, `steps`, `corrections`, `turned` | footstep goals started, touchdowns, corrective walks after a last look, and how many of those were for a long object's angle alone |
| `drives`, `drive_s`, `drive_m` | walks on the walking policy (approaches, turns, steps back), and the time and the distance spent on them |
| `first_x`, `first_y` | the place at the try's first last-look: where the walk put the object, before any correction |
| `target_x`, `target_y`, `sigma_cm`, `seen` | the last look: the place, its uncertainty, and whether it was seen or remembered |
| `kind`, `length_cm`, `width_cm`, `angle_deg` | the object as last seen: `long`, `compact`, or `unknown` with no shape seen; its size on the floor; for a long one, how it lay to the beak (0 across) |
| `cmd_x`, `cmd_y`, `cmd_angle_deg` | what the grasp was sent — absent when none was |
| `mouth_deg`, `floor` | the check: the beak's mean opening, and whether an object was seen where the grasped one was |
| `truth_x`, `truth_y` | the true place when the grasp was sent — the simulator only |
| `secs` | the try's length |

`fetch: started`, `fetch: found it`, `fetch: at the hand-over; footsteps from here`,
`fetch: outside the box, or lying wrong, at the last look; correcting` and `fetch: the grasp was
refused` are there too, at each event, and `policy network switched` at each change of network.

### The record

The journal keeps a few hundred lines, which one test session outlives. So every try is also a
line of JSON in **`/var/lib/robot/fetch.jsonl`** — the same fields, with the time, the skill, the
aim and the detector's score — kept across restarts and updates and readable without `sudo`
(started over past 8 MB, the old one kept as `fetch.jsonl.1`). Counted:

```
robotctl robot fetch --stats              # everything recorded
robotctl robot fetch --stats --hours 3    # this session
robotctl robot fetch --stats --json       # one line a try, to take away
```

```
tries    34/72 (47 %)
by kind
  compact    20/30 (67 %)
  long       14/42 (33 %)
by length on the floor
  < 3 cm     8/10 (80 %)
  …
long objects, how they lay to the beak at the last look
  0–20°      9/14 (64 %)
  …
why the others did not hold
   17  missed (beak empty)
   13  fell
  …
a try    1.4 corrections (0.3 for the angle alone), 11 footsteps, 21 s
placed   the object at x +10.2 y +0.4 cm on average from the trunk, after the walk (72 tries)
```

The last line is the walk's placing error before any correction, and the first number to look at
when grasps land to one side. In `duck-sim` the record is `$DUCK_SIM_STATE/fetch.jsonl`
(`--record` reads another file).

## Tuning

`[fetch]` in `robotctl configure`. It is read each time a fetch starts: an edit applies to the
next one, with no restart.

| key | default | |
|---|---|---|
| `skill` | `object-grasp-v2` | the grasp |
| `aim_x_m`, `aim_y_m` | 0.10, 0.0 | where the feet are placed to put the object, in the grasp frame |
| `accept_x_m`, `accept_y_m` | 0.015, 0.03 | half the box round the aim a grasp is triggered in; it is cut to the skill's range. Ahead and back it is tight: on the robot, grasps sent at x 0.117 and farther all came up empty, and a long object's walk ends 1.5 cm short of the aim (the simulator too), so it gets a short correction rather than a grasp at the edge of what og7 knows |
| `max_tries` | 3 | tries a fetch |
| `max_corrections` | 3 | corrective walks a try, after a last look outside the box or blind |
| `handover_m` | 0.28 | how far from its standing place the robot stops the walking policy and places its feet on footsteps; 0.15 to 0.6, or 0 for footsteps all the way |
| `lookahead_steps` | 4 | how many planned steps ahead the approach's twist aims |
| `step_period_s` | 0.25 | the time a planned step is taken to last, when it is turned into a speed — the footstep policy's own; shorter walks faster |
| `drive_vx_max`, `drive_vy_max`, `drive_wz_max` | 0.25, 0.10, 0.8 | the most the approach asks of the walking policy, m/s, m/s and rad/s; at most 0.4, 0.3, 1.0 |
| `drive_accel` | 0.5 | how fast the twist may change, m/s² (and four times that in rad/s²) |
| `turn_first_deg` | 35 | an object farther off to a side than this is turned to before it is walked at |
| `across` | true | a long object is stood at so that it lies across the beak (*Where it stands*) |
| `across_max_deg` | 35 | a long object lying farther than this from across at the last look gets a corrective walk |
| `clear_m` | 0.015 | how far the soles stay from the object (*Feet off the object*) |
| `leg_m` | 0.6 | the longest one footstep goal, with `handover_m = 0` (the walk refuses over 1 m) |
| `find_timeout_ms` | 30000 | how long a try searches |
| `turn_deg` | 60 | the turn between sweeps; negative turns right, 0 never turns |
| `settle_ms` | 700 | standing before the last look |
| `look_ms` | 2500 | the last look |
| `looks_min` | 3 | fresh sightings the last look wants |
| `sigma_max_m` | 0.015 | the most uncertainty a grasp is triggered on |
| `remembered_max_ms` | 6000 | the oldest remembered place a grasp is triggered on |
| `reaim_m` | 0.03 | how far the goal must move for a walk to be re-aimed |
| `ready_ms` | 600 | the most spent bringing the head to a start pose |
| `grasp_timeout_ms` | 10000 | the most a grasp may run |
| `check_ms` | 1500 | how long the beak is measured |
| `held_mouth_deg` | 6 | the opening that counts as holding |
| `retry_back_m` | 0.10 | the step back before a try that follows a missed grasp; 0 for none |
| `timeout_ms` | 120000 | the whole fetch |

What to reach for:

- **The approach is unsteady, or overshoots the hand-over** — lower `drive_vx_max`, or raise
  `step_period_s`; the hand-over line in the journal says how long and how far it walked.
- **The footstep walk at the end is where it goes wrong** — lower `handover_m`: the less the
  footstep network walks, the better, down to what the approach can stop within (0.15).
- **It weaves on the way** — raise `lookahead_steps`, lower `drive_wz_max`.

- **Grasps land consistently short, long or to a side** — move `aim_x_m` / `aim_y_m`, if the
  estimate itself checks out against a ruler (`robotctl robot object --truth`); otherwise the
  camera calibration. The `placed` line of `--stats` is where the walk put the object. Until
  v83 the aim was 1 cm to the robot's right (`aim_y_m = -0.01`), carried over from an older
  grasp range; the grasp is trained centred, so it is 0 now.
- **Too many corrective walks** — the box is tighter than the walk can place. Widen
  `accept_*_m` (never past the skill's range: it is cut to it).
- **Grasps triggered on a poor estimate** — lower `sigma_max_m`, raise `looks_min`.
- **It says held and holds nothing, or the reverse** — `held_mouth_deg`, from the `mouth_deg` of
  a few tries of each kind.

## In the simulator

```
DUCK_SIM_KEYFRAME=STAND DUCK_SIM_FOOTSTEPS=/path/to/footsteps.onnx DUCK_SIM_GRASP=/path/to/object_grasp.onnx scripts/duck-sim
```

```
scripts/fetch-sim 20
```

`DUCK_SIM_GRASP` adds the grasp skill, with a range, and switches on a **simulated object**: a
file (`DUCK_SIM_OBJECT`, by default `object` in the simulator's state directory) holding
`X Y` in MuJoCo's world, optionally followed by a camera mount error `YAW_DEG PITCH_DEG` and a
shape (`cap`, `cube`, `pen`, `pen45`, `pen90`). `robotd` computes the box a detector would give
from where the robot really is — with pixel noise, a loose box, and the camera's delay — and
feeds it to the estimator in the detector's place. `fetch-sim` puts the object somewhere, runs a
fetch, and tabulates the journal lines: how many reached a grasp, with the object truly inside
the skill's range, and how far the position sent was from the true one.

It also counts the falls, the time a fetch takes, and how long and how far each try walked on
the walking policy.

What that covers: the search, the walk and its misses, the odometry's drift, the estimator, the
decision, the grasp network running. What it does not:

- **velstand as a robot walks it.** In the simulator it does not turn on the spot, does not walk
  backwards at 0.12 m/s, stands still when asked for 0.15 m/s forward and walks at about half of
  what it is asked above that (`scripts/duck-sim drive 0.15`, `drive 0 0.8`). So in the simulator
  the turns and the steps back go to the footstep network after 1.5 s (*A walk velstand does not
  make*), and the approach only walks when it is asked for more than a robot would be: put
  `step_period_s = 0.15` and `drive_vx_max = 0.4` under `[fetch]` in the simulator's
  `robotd-duck-a.toml` to see an approach and a hand-over there. What the simulator shows is that
  the hand-over, the look and the placing work; how steady velstand is on the way is a robot's to
  show;

- **the object is not in the scene.** The beak closes on nothing, so every try ends
  `the beak closed … still on the floor`, and `held` never happens;
- **the detector.** The boxes are geometry, not a network looking at pixels: no missed
  detections, no false ones, no other objects;
- the camera's real calibration, the floor's friction, the servos' real backlash.
