# Cheat sheet

`robotctl`, which runs on the robot. Every command here was taken from `--help` on the branch that
ships it, not from memory.

Read-only commands need no privilege. Anything that **changes** the robot needs `sudo` (or a user in
`--allow-user`/`--allow-group` for `configd`, `allow_uids`/`allow_gids` in `updater.toml` for
`updaterd`).

Branch builds, release candidates and the restart traps after an update are in
[`cheatsheet-dev.md`](cheatsheet-dev.md) — they need a dev board. The same robot over Bluetooth from
a laptop, with no network and no ssh, is [`duckctl.md`](duckctl.md).

## On the robot — `robotctl`

### The first thing to run

```
robotctl version
```

What every daemon is *running* against what is *installed*, plus warnings when they disagree. Run
this before believing any other diagnosis — a daemon serving old code after an update looks exactly
like a bug in the fix you just shipped. See "After an update" below.

```
robotctl health
```

Hardware and software in one report. Exits non-zero when the robot is unhealthy or unreachable, so
it can gate a script — a hot motor or a pinned component is reported, not judged, and does not
affect the exit code. `--json` for a support bundle; `--check` checks the update source first, so
the line about it says whether it answers now.

### Watching the loop

```
robotctl monitor
```

What a client asked for beside what was actually applied, with the reason named when they differ —
safety clamps things constantly, and "the stick is forward and the robot is still" is unreadable
without that. A limit is spelled out rather than named: `deadman — no intent arrived recently,
velocity zeroed`.

Also on the frame: every joint measured against what it was commanded, the IMU's projected gravity
and the fall verdict drawn from it, and the achieved loop rate as a trace so a stutter that has
already recovered is still visible. Projected gravity is the only IMU quantity on this stream —
upright is about `[0, 0, -1]`, and it is what `fallen` is decided from. The stale-read counters and
the ratios they mean anything against live in `robotctl health`.

The last row of the header is the robot's condition rather than its behaviour: the pack's charge in
volts and as a fraction, the hottest servo and the board's own temperature. It comes from
`robot.health`, polled every two seconds, because none of it is on the state stream — and it is
where anything wrong gets named, whether that is `unhealthy: control loop at 43.9 Hz`, `degraded:
no robot on the motor bus after 3 attempts` or `orientation frozen — 25 stale reads`. That last one
is on this row and nowhere else on the frame: a board that has stopped fusing keeps answering the
bus, so nothing errors and the gravity vector above holds a plausible attitude indefinitely.

0% is `BATTERY_EMPTY_V`, which is where `robotd` sits the robot down and cuts power, so the figure
is a countdown rather than a gauge — yellow at 30%, red at 15%. A reading that has not been taken
says `batt not read yet` instead of `0.00 V`, which is what the first second of an uptime and a bus
that cannot answer both look like. The row is drawn even when there is no state at all, and that is
the case it matters most in: a board whose servo power is off never completes a control tick, so
nothing arrives on the stream and the reason is only on the health answer.

The bottom border names the policy that is loaded — the `.onnx` files, and whether a standing
network is configured at all — because `walk` is a mode two releases with different gaits both
report. A robot with no policy says so, and one whose policy would not load says that instead,
which the stream's `held` cannot distinguish.

Down the right-hand side, **the robot drawn as it is standing** — the same visual model the
policies were trained against, posed by the measured joint angles and tilted by the IMU's gravity
vector. A leg folded the wrong way, a head pitched into the floor and a duck lying on its side are
all just numbers in the joints table; every one of them is obvious here. It is on by default and
appears whenever the terminal is wide enough (about 110 columns — the tables come first, and the
robot takes what is spare). **`d`** turns it off; **`[`** and **`]`**, or `←`/`→`, orbit it.

Whenever the ToF is delivering frames, what it sees is drawn into the same scene — yellow for a hit,
green for floor, red where a beam went over an edge — depth-tested against the robot's own body, so
a point behind the beak is hidden by it. That is what makes "is it seeing my hand, or is it seeing
itself" answerable. It needs no key: the points appear when frames arrive and go when they stop.

Under it, when the column is tall enough, **a map of where the robot has been**: odometry's track
from the foot contacts and the IMU, in braille. The panel never grows — the world zooms out as the
track does, so the whole path stays in frame. `+` is where it started, `●` is the robot with a
short ray for its heading, screen-up is the heading it booted with. There is no magnetometer, so
this is relative motion and it drifts; it answers "did it walk in a circle" and not "where is it".

`q` quits; `↑`/`↓` scroll the joint list on a window too short for all of it; `u` switches the
angles between degrees and radians; `t` opens the [ToF matrix](#the-tof-sensor-tofd); `c` opens
[the camera](#the-camera-mediad); `d` toggles
the robot view and `[` / `]` orbit it; `p` opens the pad's raw input stream — every evdev report
from the gamepad, with the gaps between them, which is the only place a stalled radio is visible
([pair a gamepad](pair-a-gamepad.md#when-it-drops-while-you-are-driving)). A pad with an inertial
unit — the Pro Controller clones have one, the Xbox does not — grows that block by a panel: a
wireframe pad that tilts and turns with the one in your hands, its pitch, roll and drifting yaw,
the raw acceleration and rates, and whether the gyro's rest bias has been learned yet (hold it
still half a second). The yellow bar is the pad's front edge. Angles are degrees on screen — joints, head and the yaw rate.
Redirected or piped it prints one line per tick instead, so `> run.log` and `| grep FALLEN`
behave, and those numbers stay radians whatever the screen is set to. The joint vectors are in
`--json`, which carries the whole state, one object per line:

```
robotctl monitor --json --hz 50 > run.jsonl
```

On a robot whose servos run ROBOTIS's impact guard firmware (V3 or V4), each line also carries
`impact_guard`: per joint, 0 armed, 1 braking after an impact, 2 holding softly until the goal
comes back past the position, `null` for a servo on another firmware. Reading it costs the bus a
millisecond per tick, after the goal positions go out and only while something is subscribed,
and `loop.hz` and `loop.missed` on the same line say whether the loop kept its rate. `robotd`
names any servo on neither in the journal once a start, and sets every servo's Current Limit to
1000 mA, at the next start with torque off if the robot was standing. V4 hides the guard behind
Impact Guard Enable (register 67), which every power-up turns off: `robotd` sets it to
`bus.impact_guard` with every torque on, so with the guard on a V4 servo is guarded from the
first Start.

`bus.impact_guard` in `sudo robotctl configure` switches every guard servo between the guard (on)
and settings that never fire (off, the default): the factory firmware with only Current Limit, to
compare the two on the same robot. It is off until it is understood why the stress test robot on
it, cream-dvt-antoine, fell on its own far more often than any other (2026-11-09): about half its
falls, against 8-14 % elsewhere. On writes the six `bus.impact_guard_*` rows beside it, which
default to setting R below: V Min (rad/s), Brake Time (ms), Deceleration (rad/s²), i Hold (mA),
V Fast (rad/s) and PWM Fast (%). Changing them is how to look for another guard; a start on
anything but the defaults names them in the journal. They are written when `robotd` starts
with torque off, so relax and restart it: the servos run them from the next Start, no reboot
needed. On V4 the on/off switch needs none of this: it follows `bus.impact_guard` at the
first Start after a restart, relaxed or not, and off leaves the six settings as they are.
`impact_guard` staying at 0 in the recording is what off looks like.

The levels a robot test steps through, gentlest first (V Min rad/s, Brake Time ms, Deceleration
rad/s², i Hold mA, V Fast rad/s, PWM Fast %):

| level | v_min | brake_ms | decel | i_hold_ma | v_fast | pwm_fast | what it is |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 off | | | | | | | `impact_guard = false`: Current Limit only |
| 1 taper only | 1 | 50 | 32767 | 32767 | 9 | 80 | no brake, no hold, a gentle speed taper |
| 2 light | 3 | 20 | 1500 | 1000 | 9 | 80 | hard impacts only, a short brake, a near-normal hold |
| 3 medium | 2 | 30 | 1000 | 800 | 9 | 70 | |
| 4 strong | 1 | 40 | 600 | 650 | 9 | 60 | close to the factory |
| 5 factory | 1 | 50 | 400 | 500 | 9 | 50 | ROBOTIS's factory values, the gear bench's |
| 5a factory, no taper | 1 | 50 | 400 | 500 | 9 | 100 | isolates the taper |
| 5b factory, no hold | 1 | 50 | 400 | 32767 | 9 | 50 | the brake and the taper, no soft hold |
| 6 factory taper only | 1 | 50 | 32767 | 32767 | 9 | 50 | never brakes |
| 7 late short brake | 6 | 20 | 400 | 32767 | 9 | 50 | brakes on arrivals above 6 rad/s only |
| 8 late brake | 6 | 50 | 400 | 32767 | 9 | 50 | 7 with the factory brake length |
| 9 earlier short brake | 4 | 20 | 400 | 32767 | 9 | 50 | 7 from 4 rad/s |
| R default | 6 | 20 | 400 | 32767 | 7 | 40 | 7 with a stronger taper: arrivals capped near 7 rad/s |

With the same ONNX, 0 walks and 5, 5a and 5b keep falling. The taper is not the cause: in a
guard-off walk the gait never needed more PWM than the factory taper leaves (one sample in 3,455).
The brake is: at 5 it fired about 6 times a second across the legs while walking, on nearly every
step of each knee, mostly from under 3 rad/s, and 50 ms of shorted bridge is close to limp for a
knee in stance. The hold made it worse, since it lasts until the goal comes back past the position,
which in stance it does not.

On lavandiere (2026-11-05, same ONNX, a minute of walking and about ten pushes per setting), 6 and
7 walked and recovered like 0: no fall in 20 pushes. Every hold (800, 650 or 500 mA, on 7 or 8)
and the 50 ms brake weakened push recovery: 6 falls in 31 pushes. A recovery step trips the brake,
and the hold then softens the stance leg; a hold reads about half its setting in Present Current.
So the hold stays off until the firmware can end it on its own (after 100-150 ms, or once the servo
is still). The taper costs nothing up to 40 % from 7 rad/s, which keeps arrivals near 7 rad/s
(8.5 guard off). 30 % from 7 felt slightly less steady, so R is one notch inside that edge. R held
over 13 minutes of walking and 32 pushes, its battery going from 7.7 to 7.5 V. R is what
`impact_guard = true` writes; a robot that should run ROBOTIS's factory values instead takes, in
`/var/lib/robot/robotd.toml`:

```toml
[bus]
impact_guard = true
impact_guard_v_min = 1
impact_guard_brake_ms = 50
impact_guard_i_hold_ma = 500
impact_guard_v_fast = 9
impact_guard_pwm_fast = 50
```

Record every run: `impact_guard` says which joints braked or held.

### Configuring the robot

```
sudo robotctl configure
```

What has been changed on this robot, and nothing else:

```
robotctl configure --list
```

A robot nobody has touched prints nothing — that is the answer. Add `--json` for a support
bundle. It needs no root and no terminal, which is the point: it is the first question to ask
about a robot behaving oddly, and until now answering it meant a full-screen editor over ssh.

An interactive editor over this robot's own settings, `/var/lib/robot/robotd.toml`, layered over the image's `/etc/robot/robotd.toml` ([architecture.md](../design/architecture.md), "Where the state lives"): every key the daemons know, the feature
switches first (policy on/off, walk/roller, limp-fall, audio, pet detection, battery
shutdown, camera and video quality…), current value against default, one line of doc. SPACE toggles, ENTER types a
value, `u` reverts a key to its default, `ctrl+f` opens a fuzzy search over everything on
screen (the selection follows as you type; ENTER or ESC keeps it there). Values in yellow (marked `•`) are the keys where
this robot diverges from the defaults; everything else is the default, and `unset`
optionals show what they resolve to `(auto)`. A key's default is the image's value where the
image sets one and the built-in default otherwise, so reverting a key goes back to what the image
says — and keeps following it through the next OS update.

Three properties worth trusting:

- **It cannot disagree with the daemon.** The schema, the defaults and the validation come
  from the same crate `robotd` parses the file with, and the key list is pinned complete by a
  test — a new `[section]` in the daemon shows up here or the build fails.
- **It cannot eat your file.** Comments, ordering and keys from other releases survive
  untouched; only the keys you change are written. Reverting a key removes it (and the
  comment attached to it) rather than pinning the default, so the file stays a list of
  *decisions*, not a copy of the defaults.
- **It cannot write a file robotd refuses to start on.** Every save is validated through the
  daemon's own loader first, atomically (temp file + rename), and rejected with the reason.

Saving offers what the change actually needs, from the daemon that actually reads it: a restart
for most keys (`[media]`, `[duck_detector]`, `[person_detector]` and `[object_detector]` are `mediad`'s, `[head_imu]` is `tofd`'s on a zero3 and `robotd`'s on a beta), a `robotd`
*reload* for `[policy]` — the motors stay powered — and nothing at all for `[pad]`,
`[pad_imu_head_control]` and the other `pad_` sections, which the pad daemon picks up within a second. `[autonomous] enabled` is read at the next boot. `sudo`, because the file
is root-owned — without it the editor opens read-only and says so on the first write.
`--file` points it elsewhere for a bench copy. The shipped `deploy/robotd.toml` stays the
reference for *why* each knob exists; this is for flipping them.

#### Video quality

```
sudo robotctl configure
```

Set `media.quality` — `1080p30`, `720p30`, `720p15` or `360p30` — and take the restart it
offers. `media.source` set to `test` streams a test pattern instead, which is what a board with
no camera
wants: the WebRTC *control* channel rides on the video track, so a pipeline that cannot start
costs both. The pattern ignores `media.quality` and runs at 256x144@5 — it is there to make the
session exist, and drawing a 720p one costs five times the CPU a real camera does.
`media.bitrate` follows the quality unless you set it; the unit is bits per second.

`media.congestion_control` is the other knob in that section, and it is the one that moves CPU:
`disabled` drops the bandwidth estimator, which is the largest single consumer in `mediad` (7.6% of
a core against capture's 0.3%), and makes `media.bitrate` the rate rather than a starting point. It
costs adaptivity — on a link that degrades, the picture stalls instead of the rate falling.

720p30 is the rung the pipeline was measured at; a rung that does not hold runs slower rather
than failing. `robotctl monitor` reports the achieved rate on the bottom border, in yellow with
`of <target>` beside it when it is under 90% of what was asked for. What was applied:

```
journalctl -u mediad -b | grep streaming
```

### Policies and skills

A **slot** is what the robot runs by default — the walking gait, the standing network. A
**skill** is what it runs when asked: a kick, the roulade, a bow. Both are files on the Hub, both
change without a daemon release, and nothing below needs a restart.

What this robot is running right now:

```
robotctl policy list
```

Two tables: the seven slots, then the skills — what runs by default, and what runs when asked.

```text
   SKILL        RUNS FOR  POLICY
   kick_left       0.5 s  ball_kick_left.onnx
   roulade           1 s  roulade.onnx
 * polite-bow        4 s  fffiloni/microduck-polite-bow-b1d864/main/policy.onnx
   ground_pick         —  driven by the robot itself
   sit_toggle          —  driven by the robot itself
```

A `*` marks every row config has an opinion about, with a count at the bottom. A slot you switched
off says `switched off` rather than looking like one the robot never had. The directory comes off
the path because the `ORIGIN` column already says which one it was.

`ground_pick` and `sit_toggle` have no length because the robot drives them itself — they answer
to `robot do` like the rest, but they are not entries you can change.

#### A newer official set

The set the robot walks with lives on the Hub and versions on its own line:

```
robotctl policy check
```

```
sudo robotctl policy update
```

`check` prints what is installed, what is newest, and what else the repo offers; it changes
nothing and says so plainly when the Hub cannot be reached. `update` takes the newest unless you
name one — `--version v1` is how to go back. The robot returns to its home pose, re-reads every
slot and drives again, and **a slot you loaded yourself is left alone**, because it points
somewhere else entirely.

#### The detectors (ducks, people, objects, hands)

The models `mediad` finds ducks, people and objects with live on the Hub the same way, one repo
each (`pollen-robotics/microduck-duck-detector`, `pollen-robotics/microduck-person-detector`,
`pollen-robotics/microduck-object-detector`, `pollen-robotics/microduck-hand-detector`), and
version on their own lines:

```
robotctl detector check [duck|person|object|hand]
```

```
sudo robotctl detector update [duck|person|object|hand]
```

**Hands** arrive like the others and run only for the duck on its own with
`[autonomous] hands = true` — a palm detector and hand landmarks beside a person, the hand
that reaches out watched, open hands calling the duck over, a finger circle fooling it, a finger gun killing it
(`docs/design/autonomous.md`, §4 "Hands"). The console draws each hand's skeleton and pose while `autod` watches.

**The circle game** takes the duck days to learn. To show a trained duck now, or a gullible one
(`0`):

```bash
echo 30 | sudo tee /var/lib/robot/autod/circle.json && sudo systemctl restart autod
```

**The finger gun** wants two fingers for the barrel (index and middle), the thumb up, aimed down at the
duck from under 2.5 m; drop the thumb or jerk the hand up to fire. The death alone, on the floor with half a
metre free behind it, **never on a table**:

```bash
robotctl robot do play_dead
```

Same shape as the policy pair — `--version <tag>` names one, and `check` changes nothing; no name
is the duck. **You rarely need `update`: `updaterd` moves every detector to the newest version on
the Hub a minute after it starts** — after each install of a release and each boot — and fetches the
person and object detectors the first time. It then restarts `mediad`, waiting until nobody is watching the
camera. A detector from another repo, or a model loaded by hand, is left alone; a version chosen
with `--version` is moved up at the next start. On the read-only shipping OS detectors come with
the OS instead. `update` prints how far the download has got and restarts `mediad` at once, which drops the console's video for a moment. Interrupting it does not stop the install: `updaterd` finishes it, and until then any other update command is refused with what is running, since when and how far it is ("busy: installing the object detector, started 40 s ago (downloading …)"). Whether a detector then runs all the time, for the
console's boxes, is `[duck_detector] enabled` / `[person_detector] enabled` in `robotctl configure`;
[following](#follow-a-duck-or-a-person) runs the ones it needs whatever those say.
`robotctl duck-detector` still works, as the old name of `robotctl detector`.

**The object detector** finds small things on the floor the duck could pick up — a bottle cap, a
pen, a lighter — as one class, `object`. `robot object` and `robot fetch` are what act on its boxes
([`fetch.md`](fetch.md)); enabled, it is also drawn in the console. `updaterd` fetches it like the
other two, from `pollen-robotics/microduck-object-detector`. That repo is private, so the robot
must be [signed in](#the-hugging-face-account-updaterd) to a Hugging Face account in the
`pollen-robotics` org; a robot that is not gets a 401 in the journal (`detector not refreshed`),
and nothing else changes for it. A copy installed from the earlier
`apirrone/microduck-object-detector` is replaced by the org's at the next start. To see its boxes:

```
sudo robotctl configure
```

In `configure`, set `[object_detector] enabled` to true and save; it offers to restart `mediad`.
Open the console: objects are boxed in blue over the video (ducks are green, people amber), each
box labelled with its score, and the `seen` line under the video counts them. To ask for more or
less confidence, set `[object_detector] threshold` (unset is the model's own, 0.6) and restart
`mediad` again. To stop, set `enabled` back to false. `sudo robotctl detector update object`
fetches it at once rather than a minute after `updaterd` starts.

#### Trying your own file

No release, no file to edit, no restart:

```
sudo robotctl policy load walk /home/microduck/my_walking.onnx
```

If the robot is walking, it goes to its home pose, loads it, and drives again. If it is doing
something else — sitting, standing still — nothing moves: the network being replaced is not the
one running, and the swap happens underneath. `sudo robotctl policy reset walk` puts that slot
back; with no slot, it puts all seven back.

#### Trying somebody else's

Other people publish policies for this robot:

```
robotctl policy search microduck
```

A robot only fetches policies from `pollen-robotics` until you allow others. Run this, set
`policy.allow_community` to `true`, and save:

```
sudo robotctl configure
```

Then:

```
sudo robotctl policy load walk RemiFabre/microduck-flamingo-cycle
```

The repo name is enough — it is fetched and loaded in one step. Add `@v2` for a revision and
`:policy.onnx` for a repo carrying more than one. `policy list` marks it `community`.

**Nothing a stranger publishes is verified by anybody.** What makes it safe to try is the joint
clamps, the fall reflex and the shape gate — not the description. Have the robot on its stand the
first time.

A policy whose manifest says it will not run here — wrong observation width, a newer daemon, a
different robot — is refused before it downloads. One with no manifest is accepted and checked
the usual way, at load.

#### Adding a skill

A policy in the walk slot replaces the gait. A policy added as a *skill* sits alongside it and
runs when asked, which is what most published one-shots want:

```
sudo robotctl policy add polite-bow fffiloni/microduck-polite-bow-b1d864
```

```
robotctl robot do polite-bow
```

The length comes from the repo's manifest. A policy that holds until told otherwise — a
one-footed stand, say — has no length of its own, so give it one, and the twist it reads:

```
sudo robotctl policy add flamingo RemiFabre/microduck-flamingo-cycle --hold 5 --command 1,1,0
```

`--command` is what the network is fed while it runs. Most skills need none: they are trained on
an all-zero command and being selected *is* the trigger. A policy that reads its twist as
something else — flamingo's is `[flag, side, 0]` — needs it spelled out, and its README says
what the slots mean.

The same flag on `robot do` gives the twist for that one run instead, leaving the stored one
alone. It is for a policy whose twist says *where* — the object grasp reads `[x, y, 0]`, the
object's place on the floor in metres from the trunk, x ahead and y left.

A twist the policy was never trained on can put the robot on the floor — the object grasp falls
over reaching for something a metre away — so a skill takes one only inside a range it was given
when it was added:

```
sudo robotctl policy add my-grasp FILE_OR_REPO --command 0.10,0,0 --command-min 0.07,-0.06,0 --command-max 0.13,0.04,0
```

The object grasp itself, `object-grasp-v2`, needs no `add`: `updaterd` keeps it current from
`pollen-robotics/microduck-object-grasp-v2` and it comes with that range ([`fetch.md`](fetch.md),
*What it needs*):

```
robotctl robot do object-grasp-v2 --command 0.11,-0.02,0
```

Where the object is, in those same two numbers, as the robot sees it:

```
robotctl robot object --watch --head track
```

It prints `x y`, how sure it is, whether that is inside the grasp's range, and the same place
from the toes. It only looks and prints: nothing walks and no grasp starts. It needs the `object`
detector (`sudo robotctl detector update object`). Checking it against a ruler, and correcting a
camera that points a few degrees off, is
[object-position.md](../design/object-position.md) §6.

Without `--command` the skill runs on what `policy add --command` stored, as a pad button always
does. `ground_pick`, `sit_toggle` and the emotions take no `--command` and say so. It needs a
robot on this release or later; an older one refuses the request naming `command`.

`--command-min` and `--command-max` go together, lowest and highest per slot; the same number in
both pins a slot, as the third is here. A `robot do --command` outside the range is refused,
saying which slot and what it may be — never moved to the nearest allowed value, because a
position that far off is wrong, not nearly right:

```
$ robotctl robot do object-grasp-v2 --command 1.0,0,0
error: object-grasp-v2: command x is 1, outside the allowed 0.07 to 0.13
```

**A skill added without a range takes no `--command` at all** — the kicks and the roulade were
trained on one constant, and are refused any other:

```
$ robotctl robot do roulade --command 0.1,0,0
error: roulade: it declares no command range, so it takes no command: give it one with `robotctl policy add ... --command-min X,Y,Z --command-max X,Y,Z`
```

Adding a skill again — to point it at a newer file, say — keeps the range it already has, and
says so; the new `--command` has to be inside it. `--command-min` and `--command-max` replace
it, and `--no-command-range` takes it off.

A request the robot accepted either runs on the twist it gave or does not run. If the skill's
range changed before the move started, or the skill is a chaining one already running on another
twist, the start is dropped and `journalctl -u robotd` says `aimed skill refused` with why.

`sudo robotctl policy remove <name>` takes one out. A skill this robot's release ships comes back
when you do, since removing the entry only removes the override.

The robot must be driving for a skill to run — press **Start** on the pad first, or the request
is refused saying so.

Each skill starts from one pose — standing, or the seat — and is refused in the other: a kick
from the seat throws the robot over, and a policy trained from the seat is lost standing. The
manifest's `entry_pose` says which; standing when it does not, and `policy add` says so when it had
to assume. A seated skill ends seated, and standing up is still A. To set it yourself:

```
sudo robotctl policy add scoot HannesVonEssen/microduck-backwards-scoot --entry-pose seated --hold 2.5 --command=-0.05,0,0
```

#### Putting a skill on a button

```
robotctl pad bindings
```
```text
a           sit_toggle
b           ground_pick
x             (nothing)
y           excited
lb          yes
rb          no

`robotctl pad bind <button> <skill>` changes one; padd picks it up within a second.
```

```
sudo robotctl pad bind x polite-bow
```
```text
a           sit_toggle
b           ground_pick
x           polite-bow
y           excited
lb          yes
rb          no
```

That writes one line, and only the button you named:

```toml
[pad]
x = "polite-bow"
```

Put it back:

```
sudo robotctl pad reset
```

**Nothing restarts** — `padd` notices within a second.

A binding naming a skill this robot does not have is marked in the listing rather than
silently doing nothing when you press it.

Six buttons are bindable: `a`, `b`, `x`, `y`, `lb`, `rb`. **`lb`/`rb` are the bumpers**, not
the analog triggers, which are the mouth and the quack. An empty name switches a button off, and
`pad reset <button>` puts one back. Three ship with emotions (see *Emotions*): LB yes, RB no, Y
excited. X ships empty, so it is the place for a new skill; it re-sends while held, which is what a
chaining skill like the roulade wants.

The rest of the pad is not bindable: Start stands the robot up and toggles the policy, the D-pad
picks what the sticks mean, and held Select cuts torque and powers the robot off — the button that stops a robot is the one worth not
being able to lose to a config edit. A name is checked against what the robot actually has, so a
typo is refused with the list rather than becoming a dead button.

#### Emotions

An emotion is a head, body and beak animation with its sound: a nod, a sigh, a laugh. Each is two
files, `<name>.json` (keyframes) and `<name>.wav`, and its name is a skill like any other. **The
set made for Microduck ships with every release** — `angry`, `curious`, `defiant`, `devastated`,
`excited`, `impatient`, `laugh`, `mmh`, `mock`, `no`, `sad`, `yes`, `yes_fast`, from
[microduck_emotions](https://github.com/pollen-robotics/microduck_emotions) — so there is nothing
to install. Your own go in `/var/lib/robot/emotions/`, and one there with a shipped name replaces
it:

```
sudo mkdir -p /var/lib/robot/emotions && sudo cp mine.json mine.wav /var/lib/robot/emotions/
sudo systemctl restart robotd
```

```
robotctl robot do sad
sudo robotctl pad bind y sad
```

While one plays it has the head, the body pose and the beak, the sticks wait, and another request
is dropped until it ends; on X, which re-sends while held, it plays again for as long as X is held.
A keyframe with `"skill": "sit"` sits the robot down (devastated); it stays seated, and the sit
toggle stands it up. The directory is read once at startup, so new files need the restart;
`[emotions] dir` moves it, and in the simulator it is the checkout's `robotd/emotions/`.

Each duck sings them in its own voice. The shipped sounds were made in one duck's voice, and their
files say so (`"voice_seed": 4145077059` in the json); at startup robotd sings every such sound
again in this duck's voice (`/run/robotd/emotion-voice/`), same timing and melody, its own pitch
and timbre. A file of yours without `voice_seed` plays exactly as it is; with one, it is re-voiced
the same way. To hear one in another voice on a laptop:
`sounds revoice sad.wav out.wav --from 4145077059 --seed 21`.

#### Putting it all back

```
sudo robotctl policy reset
```
```
sudo robotctl pad reset
```
```
robotctl configure --list
```

The last one prints what this robot changes from the defaults and nothing else — a robot nobody
has touched prints one line saying so. It is the first thing to run when a robot is behaving
oddly and you are not sure what was left set.

#### The slots, and four things worth knowing

The slots are `walk`, `stand`, `sitstand`, `ground_pick`, `kick_left`, `kick_right` and
`roulade`. `load` writes the choice into `/var/lib/robot/robotd.toml`, so it survives a reboot and
survives updates — a release replaces the binaries and the policies it ships, not the line that
points elsewhere.

- **Resetting something already reset does nothing, and says so.** No homing, no reload, and no
  `sudo` needed when there is also nothing to write.
- **A policy that is neither `obs[1,61] -> actions[1,14]` nor `obs[1,65] -> actions[1,15]` (the
  mouth family) is refused before anything changes.** The
  file is opened and checked while the robot is still running the old one.
- **A load that fails anyway keeps the policy that was running.** Trying a gait cannot cost you
  the one you had.
- **A file that has gone missing by the next boot costs its slot, not the robot.** The slot falls
  back to this robot's own policy, `robotctl health` reports *degraded* and names the file, and
  `policy reset <slot>` clears it. An official policy that will not load is still **unhealthy** —
  that is a broken release, and the update reports it stuck (or rolls it back, with
  `auto_rollback` on). A skill you added works the same way: it costs that skill, `policy list`
  says why, and `policy remove <skill>` clears it.

`none` switches a slot off — every slot except `walk`, which is what the others fall back to and
cannot be empty. Some policies need that: one that does its own standing wants the standing
network out of the way, or the robot hands itself to that whenever the command is zero.

#### Publishing a policy for every robot

A policy in the official set reaches every robot, and adding one is four steps with no daemon
release:

1. Upload the `.onnx` to `pollen-robotics/microduck-policies`.
2. Add an entry to its `manifest.json`:
   ```json
   { "file": "polite-bow.onnx", "kind": "episodic", "duration_s": 4.0 }
   ```
   The set's manifest is `schema_version: 2`; a plain one-shot needs no more than those three.
3. Tag it — `hf repos tag create pollen-robotics/microduck-policies v4`.
4. On a robot: `sudo robotctl policy update`.

That entry is what a one-shot needs and nothing more: **`episodic` with a `duration_s`, on the
all-zero command it was trained against, becomes a skill the robot answers to by name** — ready
for `robot do` and a button, with nothing else edited. A **`perpetual`** one is a gait and needs
a slot pointed at it instead.

A policy the daemon has to *drive* — writing a phase over time, or flipping a posture flag —
declares that under `command.encoding`, and its numbers become that arm's timing rather than a
new skill. The ground pick and the sit↔stand are the two, and getting one of those entries wrong
is the one mistake here worth being careful about.

The manifest in full, every field, and what each one changes on the robot:
[`../policy-manifest.md`](../policy-manifest.md).

The shape a policy has to have and what else is checked at load are in
[`../design/robotd-design.md`](../design/robotd-design.md) §2.3; where policies come from, what
`official` means, and how a skill declares itself are in
[`../design/policy-channel-design.md`](../design/policy-channel-design.md).

### Power to the joints (`robotd`)

```
sudo robotctl robot init
```

```
sudo robotctl robot relax --yes
sudo robotctl robot reboot-motors           # every servo; or `reboot-motors 3 11` for just those. Torque off, then init / Start
```

`init` powers the joints and ramps to the home pose over about two seconds — **it moves every joint**,
so have the robot on its stand. It needs no policy, and it is what the gamepad's Start does on its way
to driving, so by hand it is a bench thing.

`relax` cuts power and **the robot collapses** if nothing holds it, which is why it wants `--yes`. It
is the only way back to limp short of pulling the plug: pressing Start again stops the policy and
keeps the robot standing, and `robot.stop` zeroes the velocity while still standing.

Both go through `robotd`, which owns the motor bus. `robotd init` — the subcommand — still exists for
a robot whose daemon is not running, and it needs the daemon stopped, because two writers on one UART
corrupt each other's replies:

```
sudo systemctl stop robotd && sudo /opt/robot/daemon/current/bin/robotd init && sudo systemctl start robotd
```

`reboot-motors` is also reachable over Bluetooth, as `duckctl reboot-motors`
([`duckctl.md`](duckctl.md)) — `relax` is not.

**Replacing a motor** needs no configuration tool. Fit the new servo straight from the box (ID 1,
57 600 baud), power the servos, and `robotd` — or `robotd init` — finds the one joint that no longer
answers, flashes the new servo as that joint, sets its registers and reboots it. The journal says
`factory-fresh servo on the bus; flashing it as the missing joint` and then `replacement servo
adopted`. One at a time: with two joints missing it cannot tell which the new servo is for, waits,
and says so.

`init` works whether or not the robot has fallen — by default a fall is a *report* (visible in
`robotctl monitor`), not a gate, matching the prototype. A board that sets `[safety] fall_limp`
or `fall_recover` in `robotd.toml` arms the gate: there a fallen robot goes limp and refuses
`init`/`enable`/skills until it is stood up.

### Picking the robot up

A robot picked up mid-walk notices: about 0.2 s after it is lifted the legs settle into a standing
stance and stay there, however you hold it — by the body or the head, upside down, spun round — and
about 0.2 s after it is set down on its feet the policy takes it back. `[pickup] enabled = false`
(`sudo robotctl configure`, then let it restart `robotd`) turns it off, and the legs keep walking in
your hand until you press Start, as they used to. Roller mode is watched too — a trial,
since the model was trained on walking alone; `[pickup] roller = false` turns just that off.

```
journalctl -u robotd -f | grep -E 'picked up|put down|pickup'
```

`picked up — pausing the policy` and `put down — handing the robot back to the policy` are the two
edges, each with the probability that crossed. While paused, `robotctl monitor` shows `PICKED UP`
where it otherwise says `upright` (the policy reads `held`), and `robot.state` carries
`safety.picked_up`. Only walking and standing are watched — a skill, a sit or a fall is never paused.

**On by default.** The classifier was trained in simulation only; what would mean it is wrong is a
pause while the robot is walking normally (the walk freezes for a moment, then resumes), or a robot
that stays paused after being put down. `pause_threshold` and `resume_threshold` in the
same section move the two edges; the design is [`robotd-design.md` §2.4.2](../design/robotd-design.md).

### The vet book

The duck's whole life, in numbers — kept by `robotd` from its first start, through every update,
until the board is reflashed:

```
robotctl vetbook           # the live page: life, motors, diary — q quits, ←/→ tabs
robotctl vetbook | less    # the same as plain text
robotctl vetbook --json    # the book as robot.vetbook answers it
```

**★ Records** holds a personal best from every sensor: fastest spin and steepest tilt survived
(body IMU), top speed and longest walk without a fall (odometry), peak current and fastest joint
(servos), sounds, beak flaps and flashlight time, photos and video streamed (`mediad`), the laser's
new surface seen and the nearest and farthest things (`tofd`), and the longest stretch on one
charge. `mediad` and `tofd` report theirs to `robotd` once a minute (`robot.vetbookTally`).

`n` on the page writes a dated line in the diary — "reglued the beak", "new feet" — and Enter
saves it on the robot.

**`s` shares it.** It first asks whether to list the duck in the **gallery**, the Space's front page
(<https://pollen-robotics-microduck-vetbook.hf.space>), where anybody can search ducks by name, sort
and filter them by their stats, and follow one to its owner's Hugging Face profile: `y` lists it,
`n` shares without listing, Esc cancels. Each share asks again, and an unlisted share takes a listed
duck back out. On a robot signed in to Hugging Face (`robotctl account login`), `updaterd`
publishes the book to a **public** dataset on that account, `<user>/<robot name>-vetbook`, and the
page shows a link to its card on the `microduck-vetbook` Space, with a QR code to open it on a
phone. The card is one of eight designs, drawn at random each share, in a palette the duck's name
picks, on the duck's own shell colour and stickers when its owner chose them in the app, with a seasonal skin around Halloween, in December and for Valentine's; it carries the
duck's mood (from "Feeling great!" to "Vet time!"), its rarest badges and its most remarkable fun
facts. A 1080 × 1920 story for Instagram and TikTok sits beside it; the Space's page has the buttons to
post it, and a pasted link unfurls as the card. Diary notes stay on the robot. Renaming the duck
shares to a new dataset; the old one stays. The Space's source is `spaces/vetbook/`.

**Life**: hours awake, with torque, walking, standing, sitting, held in hands and on the floor —
walking is the gait being asked to move, so velstand standing still counts as standing; metres
walked (contact odometry, only while walking); falls (from standing, with torque on and out of
hands, and one per tumble: it has to stand for a second before the next one counts), soft landings, pickups,
pets, ground picks, sit-downs, stand-ups, songs and every skill by name; boots, updates and
guessed charges; the hottest servo and board and the battery's range. **Motors**: per joint, the
torque hours, shaft travel, current carried and heat of the servo in it now; every
overload/overheat/shock/encoder trip it has latched (not input voltage — every servo latches that
on a charged pack, which is above its own rating); and how long the servos before it lasted. **Diary**: updates, servo swaps, charges and notes, dated.

**A servo swap writes itself down.** When `robotd` adopts a factory-fresh servo (id 1, 57600 baud)
into a missing joint, it retires the old servo's record with what it did and starts the new one
at zero. A servo that went in already set to the joint's id is invisible — Dynamixels carry no
serial number — and carries on the old one's record.

The book is `/var/lib/robot/vetbook.json`, saved once a minute and when `robotd` stops, so
switching off at the battery loses at most a minute. `--fake` and `--sim` keep it in memory
unless `robotd --vetbook <file>` names one.

### Changing joystick mappings

Run `sudo robotctl configure`, then search for `pad_axes` to select axes, directions and gains.
Head, body and roller limits are under `pad_head`, `pad_body` and `pad_roller`; walking speed
limits remain under `pad_drive`. These share `robotd.toml` with the `[pad]` button
bindings, and apply within a second without restarting — to the Bluetooth pad and the pad over
UDP alike.

For example, forward/back on the right stick and steering on the left, with gentler steering:

```toml
[pad_axes.drive.vx]
source = "right_y"

[pad_axes.drive.vyaw]
source = "left_x"
gain = 0.7

[pad_drive]
vx_min = -0.2
vx_max = 0.3
```

The steering binding keeps its default inversion; set `invert = false` to reverse it. Use
`source = "none"` to disable a command. Remove an override to restore that mode's default.
An invalid edit is logged and the previous mapping stays active.
The full evaluation order and IMU behavior are in
[controller configuration](../design/robotd-design.md#42-params).

### Battery and heat test

```
sudo robotctl endurance
robotctl endurance status
sudo robotctl endurance stop
```

Walks, stands and sits at random, for random lengths, within half a metre of where it started, until
the battery is empty — and logs the charge, every thermal zone, the CPU clock and throttle, servo
temperature and current, and odometry every 10 s. It starts in the background as the
`robotctl-endurance` unit and returns, so you can close the ssh session; `journalctl -u
robotctl-endurance -f` is the live view. Put the robot on clear floor first, with no pad connected:
an idle pad sends zero velocities that cancel these.

At 0% `robotd` sits the robot down and powers off by itself; from 2% on the test stops driving so as
not to fight that, and only logs. Every row is on disk as it is written, so after the reboot the run
is in `/var/lib/robot/endurance/<hostname>-<time>/` — `samples.csv`, `events.csv`, `meta.json`. Copy it
off and draw it on your machine:

```
scp -r microduck@<duck>:/var/lib/robot/endurance/ . && uv run scripts/endurance-plot.py endurance/<run>
```

`stop` leaves the robot standing. `--dry-run` logs without moving — the idle-drain baseline — and
`--out` on an existing run directory appends to it, so a restarted test stays one battery curve.
Walk speed, turn rate, the radius and the activity mix are options; `--help` lists them.

### Gamepad (`configd`)

What each button *does* — and how to change it — is under **Policies and skills** above
(`robotctl pad bindings`). This section is about getting a pad connected at all.

```
robotctl pad status
```

```
sudo robotctl pad pair
```

```
sudo robotctl pad pair 78:86:2E:BB:13:28
```

```
sudo robotctl pad forget 78:86:2E:BB:13:28
```

Pairing is once per pad and has a page of its own —
[`pair-a-gamepad.md`](pair-a-gamepad.md): which button puts a pad in pairing mode, adding a second
pad without forgetting the first, and what to do when it will not bond (the `Privacy` setting in
`/etc/bluetooth/main.conf` is the answer more often than anything else).

On a robot with an NFC reader, a tag does the pairing with nothing typed, and other tags switch the
mode — [`nfc-tags.md`](nfc-tags.md), which also has `robotctl nfc-flash` for writing one and `robotctl nfc-read` for reading one.

`padd.service` runs from boot and drives whatever pad connects, so pairing is the only step. Each
part of the pad has one job — face buttons and bumpers run skills, the D-pad picks what the sticks
mean, and the two small middle buttons are holds, so nothing that cuts torque fires on a brush of
the thumb:

| control | does |
| --- | --- |
| **A** / cross | sit ↔ stand |
| **B** / circle | ground pick |
| **LB / RB** | the yes / no emotions — the kicks in [soccer mode](#play-soccer) |
| **Y** | the excited emotion |
| **X** | nothing — free for a skill of your own (`robotctl pad bind`, e.g. `x kick_left`) |
| **RT / LT** | mouth (either trigger) — RT also quacks; LT rides the "wheee" while held |
| **D-pad left** | move mode: left stick forward/back and strafe, right stick turns. The mode a pad starts in |
| **D-pad up** | head mode: left stick head yaw and pitch, right stick neck pitch and head roll. The body holds still |
| **D-pad right** | head + move: left stick forward/back and turn, right stick looks around (head yaw and pitch). With `[pad_imu_head_control] enabled` and a pad that has an IMU, the pad's tilt poses the head instead and the sticks keep the move mapping — see below |
| **D-pad down** | body + head: left stick up/down rises and crouches, left/right leans the body sideways; right stick looks around (head yaw and pitch). The body does not walk. In [soccer mode](#play-soccer), the robot plays by itself instead |
| **Start**, press | first press: torque on and a 2 s ramp — to the seat if the robot is sitting (or nearly), to the home pose otherwise. Second press: the robot is measured again — seated, the sitstand policy settles it into its seat for ~2 s, rises, and then walks; anything else, the policy walks straight away. The journal says what it saw each time. After that a press toggles the policy: stopping it returns the robot to its home pose, stiff (a seated robot stays seated) |
| **Start**, held 1.5 s | home pose, motors stiff, policy off — the "put everything back" button, from anywhere. Sitting, it stays seated, stiff: A stands it up after the next Start |
| **Select**, held 2 s | rest (`robot.rest`), at once, without waiting for the release — the robot sitting down says the two seconds are up: a driving robot sits, eases into the rest pose, then torque goes off and every servo reboots — also the way back from a tripped overload without pulling the battery. A robot not driving is rebooted where it is. Start stands it up again |
| **Select**, held 4 s | power off (`robot.shutdown`): kept by the robot until the rest it started at 2 s has ended, then the board switches off. The release afterwards does nothing more |

**Picking things up.** The duck has no arm or hand: it grasps with its beak. **B** / circle, the
ground pick, sends the beak to the floor and closes it on what it reaches — the answer to "can it
grab, grasp or pick up an object?". The triggers open the beak again.

**One move at a time.** A kick, a pick or a sit is refused while another is running, and a
seated robot only accepts A (stand up) — and a seated skill, which a standing robot refuses. Stopping the policy while it sits keeps it seated; cutting
torque or rebooting the servos forgets the seat entirely.

The D-pad selects rather than toggles: a press lands in the mode its arrow names, whatever mode
you were in. Leaving a mode puts back what it moved — the body returns to nominal after body +
head, and the head re-centres when you go back to plain move mode. A short press of Select does nothing to the
robot; the journal says how long to hold it.

**Drive the head with the pad itself.** A Pro Controller carries an IMU, and with

```bash
sudo robotctl configure      # Controller-IMU head control → enabled
```

head + move (D-pad right) hands the head to the pad — tilt it and the head tilts, turn it and the
head turns — while the sticks go on driving the body exactly as in move mode. Press D-pad right
again and the pad drives the head **from wherever the pad is now**: its yaw is a gyro's word alone
and drifts, and re-centring on every press is how you beat the drift without a magnetometer.
`gain` in the same section is head radians per pad radian, 1 by default. On an Xbox pad, or with
the switch off, the right stick poses the head in that mode. `padd` picks the change up within a
second; no restart.

There is no stop button: release the sticks and the robot stands, and `robotd`'s deadman stops it
if `padd` dies. **If the pad drops out while driving**, after a second the robot asks where it
went (a rising quack) and sits down if it was standing — kicks and picks are let finish first. A
shorter drop-out is silent.
When the pad comes back it greets you with a quack; A stands the robot up.

**Left alone, the robot looks around.** After 2 s with the policy running, no motion asked for and
nobody steering the head, it glances about every second or few — mostly left and right, a little up
and down, the neck leaning and the beak opening a touch with each look, now and then with a curious tilt — and while it
holds a look its gaze keeps shifting a little around it. It drifts slightly and breathes (a
millimetre of height, standing only). The longer nothing happens the calmer it gets, and after a
while it yawns now and then — beak open, head back, silently. It looks around the straight head:
a head you left turned eases back to the middle as it starts. It fades in and out, and any stick or
head command takes the head back. In the D-pad's head modes the pad keeps the head, so this only
happens in move mode. `journalctl -fu robotd` logs each spell starting and stopping. Every number is
in `[idle]` — `sudo robotctl configure`, then restart `robotd`.

On a roller robot (`mode = "roller"` in `robotd.toml`) the sticks take the roller
shaping automatically — asymmetric push/brake, no strafe — and B triggers the crouch. A and X
run nothing on wheels, whatever `[pad]` binds to them. Forward and
back ramp at 1 m/s² (`[policy] accel_vx`), so a full reversal takes about a second rather than
throwing it over; turning keeps its usual response. It does not
look around when idle: the head command is a policy input, and the roller network collapses under
one it was not trained with (`[idle] enabled = true` turns it back on). The
other skills ride along: sit and the kicks work on wheels too, as the prototype has it.

**`robot.setMode` switches between the two**, for when you have just put wheels on the duck or
taken them off:

```
duckctl call robot.setMode '{"mode":"roller"}'
```

The app sends the same call over Bluetooth, and the `roller_skating_mode` / `walk_mode` tags make
the same switch.

Laser tracking, soccer and the duck on its own go off first (not when it is already in that mode).
The robot quacks once for walking or twice for roller, returns to its home pose, loads that mode's
policies there and drives again — a few seconds, torque on throughout, no restart, and the pad's
stick shaping follows within a second. `robotd.toml` is not touched, so a reboot comes back in the
configured mode; make it stick with `robotctl configure` (or `[policy] mode`).

`pad status` answers two questions separately, because a connected pad and a dead driver look
identical from the outside:

```
pad     Xbox Wireless Controller 78:86:2E:BB:13:28  connected
padd    active — driving whatever pad connects
```

To drive with non-default speeds, set them in `[pad_drive]` — `vx_max`/`vx_min` forward and back,
`vy_max`/`vy_min` strafe, `vyaw_max`/`vyaw_min` turning, each `_min` negative — with
`sudo robotctl configure`. `padd` picks the change up within a second, no restart.

When the link itself is the suspect, watch it live — `robotctl monitor`, then `p`. That works with
no robot too: on a board whose servos are unpowered or whose `robotd` is stopped, the monitor opens
on the pad block instead of refusing. For a verdict over a window instead, copy the measurement
over from a clone of this repo:

```
scp scripts/pad-link-test.sh microduck@<board>:/tmp/
```

Drops already in `padd`'s journal — no pad needed, and it answers immediately:

```
sudo sh /tmp/pad-link-test.sh --history
```

Or measure it now, keeping the sticks moving for the whole two minutes:

```
sudo sh /tmp/pad-link-test.sh
```

It counts drops against the kernel's own reason for each, and times the gaps between the pad's
input reports — the failure `padd` cannot see, where the link stays up and the robot walks on a
stale command. [`pair-a-gamepad.md`](pair-a-gamepad.md#when-it-drops-while-you-are-driving) reads
the numbers.

When two boards behave differently with the same pad, the difference is in the stack under it:

```
scp scripts/pad-stack-report.sh microduck@<board>:/tmp/
```

```
sudo sh /tmp/pad-stack-report.sh
```

Kernel, BlueZ, controller firmware, LE or BR/EDR, and the pad's own firmware revision — printed and
saved to `/tmp/pad-stack-<host>-<when>.log`. `--fingerprint` prints only the values that must match
between two boards, for `diff`.
[`pair-a-gamepad.md`](pair-a-gamepad.md#is-this-board-running-the-same-stack-as-that-one) has the
comparison.

### The voice

```
robotctl quack
robotctl quack --muffled   # with something in the beak
```

The loudest way to tell ducks apart: every robot's voice bank is generated from its SoC
serial (`sounds ensure-bank`, run by every release install), so the robot that answers — in
a voice that is only its own — is the one you're SSH'd into. A robot with no voice — audio
off, or no bank — says so instead of printing 🦆, so silence always means the wrong duck.
The robot also greets when `robotd` comes up, pecks goodbye before powering off, and — if you
ask it to — coos when the mic hears its head being scratched. That one is off by default
(`audio.pet_detect = true` turns it on, and with it the mic's voices and noises reaching the
autonomous brain; the classifier ships in the release): the model still hears petting that is not
there too often, and the always-on version cooed at every incidental brush and wore thin. The startup greet has its own switch, for anyone restarting the daemon all day:

```
sudo robotctl configure
```

Set `audio.greet = false` and take the restart it offers on save. That silences the one
quack and leaves the triggers and the mic alone, which `audio.enabled = false` does not.
Audio hardware bring-up — codec driver, overlays, mixer — is `setup-board.sh`'s audio
section, once per board.

To audition a voice or regenerate the bank by hand, the release carries the generator:

```
/opt/robot/daemon/current/bin/sounds show
sudo /opt/robot/daemon/current/bin/sounds ensure-bank --force
```

`sounds theremin` auditions the *live* synth — the voice the theremin plays in, driven by a
scripted hand sweep at the ToF's own frame rate. `--out sweep.wav` writes it instead of
playing it, which is how you hear a voice change without a robot in front of you.

### The duck chorale

```
robotctl chorale
```

Two ducks in a room sing a four-part piece together; more join what they find already going. Runs
until Ctrl-C. `--off` stops one.

**Off by default** — `[chorale] accept` in `robotd.toml`, and it has to be set on every duck that
should take part. A chorale moves the mouth and the head, so a duck that started animating because
another duck walked in would be doing motion nobody asked for. Off also means *invisible*: a duck
that has not opted in puts nothing on the air, rather than politely declining.

**Present without singing** is a separate thing: `[social] presence`. A duck on its own puts an idle
beacon on the air marked "here, not singing", and listens, so it knows which ducks are around and how
near — `robot.state`'s `ducks` (API v91). Unset, it follows autonomous mode; `presence = false` keeps the
duck off the air whatever it does. A chorale never counts a present-only duck as a singer, and singing
still needs `accept`. On the air, the robot's other advertisement goes out half as often, so a phone
finds it a little slower, and the scan takes some airtime from the gamepad.

**Singing on its own** is `[social] sing`: unset, a duck in autonomous mode may start or join a chorale
with ducks close by now and then (`docs/design/autonomous.md`, *Singing together*), and `robot.chorale` is
accepted from anyone while it is on its own. `sing = false` never; switching autonomy off silences one it
started. `accept` is still what a chorale asked for by hand needs outside autonomous mode.

How it works, in the order the questions come up:

- **Nobody is in charge.** Ducks that hear only idle ducks let the lowest id conduct — and if that
  duck never starts (it may have heard nobody yet), the next one up takes over after a moment.
- **Every singer says what it is singing.** Not just the conductor: each duck in a performance
  advertises whose it is, the piece, the roster and the beat. So a duck arriving joins the moment it
  hears *anyone* singing, and two halves of a room that started separately end on one song as soon
  as any two of their ducks hear each other — the lower conductor id's.
- **There is no shared clock.** The conductor's beat counter *is* the timebase: it bumps a byte in a
  BLE advertisement once per beat, and the arrival of a new value is the downbeat. Followers average
  the phase over about 25 beats; a duck that cannot hear the conductor takes the beat from a duck
  that can.
- **Every piece starts with a silent count-in** of a few beats, so everyone comes in on the first
  note together. Pieces follow each other with a breath between them, on the same beat.
- **Parts are worked out, not assigned.** The lowest duck sings bass. The conductor broadcasts the
  roster and everyone replays the same seating over it. A duck the conductor cannot hear is proposed
  for a seat by the ducks that can; failing that, it takes the part it would be given rather than
  sitting the piece out.
- **Joining changes nobody's part** mid-piece, and a duck that leaves keeps its seat — its line simply
  goes unsung. Its seat is given up between pieces.
- **All ducks need the same release.** The beacon's layout changed in v70 (`0xC1`); a duck on an older
  one does not hear a newer one at all.

The readout names the part as soon as it is settled, so what a duck ended up singing survives in the
scrollback:

```
listening for other ducks — Ctrl-C to stop
  singing tenor    with 3 voices
  tenor    bar   12  beat  45.2  3 voices
```

The conductor picks the piece per performance, and after the last note and a breath it goes
straight on to the next one with the same ensemble. Alone, it goes back to listening.
`robotctl chorale --piece 2` pins what this robot picks **if it conducts** (a follower sings
what the beacon names, so set it on every duck to guarantee the song); unknown ids are
refused with the robot's catalogue, and `robotctl chorale list` prints it. Built-in ids:
1 wistful, 2 duck-strut, 3 outer-wilds (test asset, not for release). `DUCK_CHORALE_PIECE=<id>`
in `robotd`'s environment is the standing fallback — note it must be on **robotd**, not on the
`robotctl` command line.

#### Pieces from the Hub

```
robotctl chorale list                              # every piece, with the id --piece takes
robotctl chorale download <org>/<name>             # the dataset's one .mid
robotctl chorale download <org>/<name>@v2:song.mid # a revision, and a file when there are several
robotctl chorale remove <id>
```

A piece is a MIDI file — what MuseScore exports — in a Hugging Face **dataset**. `updaterd` fetches
it (so a private dataset works once the robot is signed in, `robotctl account login`), checks that
it parses and runs at most ten minutes, and stores it in `/var/lib/robot/chorale/<org>--<name>.mid`.
A part that leaves the range a duck sings well in (bass A2–A3, tenor E3–E4, alto A3–A4, soprano
D4–D5) is printed as a note and sung anyway — a low bass or a squeal above the soprano can be the
point of an arrangement.

```
piece 162 — ducks--strut from ducks/strut@main (strut.mid)
  bass · tenor · alto · soprano, 126 bpm, 57 s
  every duck that should sing it needs it too; then `robotctl chorale --piece 162`
```

**The id is the file.** A downloaded piece's id is 128 or more, from a hash of the file's bytes, so
every duck that downloaded the same file has the same id with nothing to coordinate. `robotctl
chorale list` shows it whenever you need it again:

```
  1  wistful       built in     58 bpm   59 s  SATB
  2  duck-strut    built in    126 bpm   57 s  SATB
162  ducks--strut  downloaded  126 bpm   57 s  SATB
```

Download it on each duck, then pin it on the one that should conduct (or on all of them):

```
robotctl chorale --piece 162
```

A downloaded piece is only sung when pinned; the conductor's own pick stays among the built-in
pieces, which every duck has. A duck without the piece keeps listening, as it does for any piece it
does not know. A running chorale notices a download within two seconds, no restart. Downloading the
dataset again after it changed gives a **new** id (the download says which it replaced) — download it
again on every duck. Two different files landing on the same id on **one** duck is refused at
download, naming the piece already holding it; `robotctl chorale remove <id>` makes room.

Across ducks, the beacon carries sixteen more bits of the file's hash beside the id, so a duck
holding a *different* file that happens to share the id does not join — it keeps listening rather
than singing its own song in time with yours. Every duck singing a downloaded piece needs a build
from v76 with this; an older one simply never joins it.

To hear the arrangement without any ducks, one machine can render the whole ensemble:

```
sounds chorale --voices 4                 # or --seeds 100,7,42 for particular ducks
sounds chorale --score my-piece.mid       # anything a notation editor exported
sounds chorale --rolloff 0                # for a full-range speaker, not a duck's
```

Scores come from either `sounds/scores/*.duckscore` — a line-oriented text format, documented in
`wistful.duckscore`, which is also the shipped piece — or a MIDI file, which is the path worth using:
**MuseScore is the score editor.** One instrument per voice rather than one piano staff, name the
parts, and export MIDI. Parts are matched by mean pitch, so a score written top-staff-first still
puts the bass on the bass; a track *named* "Soprano" is believed over its pitches.

### Play the duck (the ToF theremin)

```
robotctl theremin
```

The head's depth sensor becomes an instrument: a hand in front of the beak is the pitch —
closer is higher — and the mouth opens with the note, wide at the top of the range. Runs
until Ctrl-C and puts the instrument down on the way out. `--off` puts down one a client left
up.

**Off by default** — `[theremin] enabled` in `robotd.toml`, per duck, like the chorale above.
`robotctl configure` is the way to set it, and it offers the `robotd` restart that picks it up;
until then `robotctl theremin` refuses and names the key. Nothing else turns off with it: `tofd`
runs regardless, so the depth grid below works on a duck that has never played a note.

An explicit mode with nothing clever inside it: while it is up, the nearest return inside the
playable band is the hand. Point the duck at open space and it is silent; point it at a wall
40 cm away and it plays a steady note. It plays sitting, standing or walking — under a policy
that drives the mouth, the note is that policy's mouth command
([`robotd-design.md`](../design/robotd-design.md) §2.2).

The readout's last column is **what the sensor said about that frame**, and it is the answer
to every "why did it stop playing":

```
  0.34 m    438.1 Hz   60% ██████    14 usable · 255:38 4*:9 5*:5 1:12
```

How many zones carry a status the robot believes, then the count per ST status code with a
`*` on the believed ones. A `~` before the note means it is a *held* note bridging a sensor
dropout rather than something measured right now.

That column exists because of the bug it would have found in a minute: ST documents 5 and 9
as "range valid", and a build believing only those **stops seeing a hand at about 30 cm** —
past that a moving hand comes back as 4 or 13 (*consistency failed*, sigma too high) carrying
a distance that is perfectly good for a pitch. If the reach is short, add codes to
`[theremin] statuses` in `robotd.toml`; if it plays phantom notes at empty air, remove some.
`hold_ms` is the anti-chop: it rides over a flickering zone.

Note that `robotctl monitor`'s ToF grid is stricter than the theremin — it marks anything
outside 5/9 as `x`, *could not measure*. A grid full of `x` does not mean the sensor is
broken; it means it is being pessimistic about numbers it does have.

### Watch for motion (bench test)

```
robotctl autonomous off
robotctl motion-watch            # --standing to watch without sitting down
```

The duck sits and turns its head to whatever moves, using only `media.motion` — the motion
detector `autod` uses ([autonomous.md §4](../design/autonomous.md)), without the rest of `autod`.
It keeps a look only if the head was still across it, aims the biggest moving region `--dist-m`
(1.5) out along its ray, and goes back to straight ahead after 3 s with nothing moving. It steers
the head the whole run, so the idle look-around stays out of it. The live
line shows each look (regions, cells, where it aims, how much of the picture changed, rate and
scan time) and counts of looks, looks that saw motion, looks aimed, and looks skipped because the
head was moving. `--hz`, `--min-change` and `--min-cells` tune the detector. The console draws the
same regions over the picture as cyan boxes, for anyone watching the stream. Ctrl-C stands the
duck back up if the command sat it.

### Give the duck something (prototype)

```
robotctl object-offer
```

Hold a small object out in front of the beak. The duck opens its beak, takes the object and
closes on it. Runs until Ctrl-C, and lets go of anything it holds on the way out. The robot must
be standing: robotd only moves the mouth while a policy is driving. The command is a client of
`tofd` and `robotd`, so nothing in the daemons changes for it. The duck on its own takes objects the
same way ([`autonomous.md`](../design/autonomous.md) §4): use one or the other, not both at once.

1. **Offer.** Something arrives within `--offer-cm` (15) of the beak and stays `--dwell-ms` (500).
   The beak opens with a rising quack. The space in front must have been clear first, so a wall the
   duck is already facing never triggers it.
2. **Give.** Put the object in the beak and keep hold of it until the beak closes. Something within
   `--insert-cm` (9) of the sensor is in the beak; from 0.8 s after it opened, the beak closes when
   that has stayed still (its range moving less than `--still-cm`, 2) for `--still-ms` (300), when
   it has been gone for `--gone-ms` (300), and `--near-ms` (1500) after it came that close in any
   case. A hand that backs off past `--leave-cm` (40), or stays out of reach for a second and a
   half, without having come near closes the beak without a grab. With `--push-ma N` set, a push on
   the open jaw (its current rising N mA above baseline) also closes it.
3. **Check.** A jaw that stops more than `--hold-margin-deg` (1) short of where it closes on
   nothing is holding something (chirp). Otherwise it missed and reopens `--retries` (1) times. The
   empty angle is measured at start and corrected whenever the jaw closes further.
4. **Give back.** Take your hand away, then hold it in front of the beak for a second. The beak
   opens ("bwep") and closes once you have gone. If the object is pulled out or falls, the jaw
   notices and the duck re-arms.

The live line shows the phase, the nearest return in front of the beak (range and zone count), the
jaw angle relative to closed, and its current. That line is how the thresholds get tuned. From the
first sight of an offer until it lets go, the head stays where it was: the idle look-around would
turn the beak off your hand, and its yawn would drop the object; `--free-head` turns that off.
While it waits for an offer it sends nothing, so other features that move the head or the beak (the
photo tag) are not fought — an offer arriving during one of them still takes the beak.

To measure it, record a session:

```
robotctl object-offer --record offers.jsonl
```

Press Enter the moment the object is in the beak, and after each offer type how it went and what
the object was (`ok lego`, `dropped pen`), then Enter. The file holds every depth frame, jaw
reading and decision. The live line is off, so it does not write over what you type, and an
existing file is refused rather than overwritten. On a laptop,
`robotctl object-offer --replay offers.jsonl` decides the same offers again with whatever
thresholds it is given, and prints that beside what the robot did and what you typed. It shows
when the beak would open and close, not whether a close at another moment would have held.

### Follow a laser dot

```
robotctl laser-track on      # and watch; Ctrl-C stops watching, tracking stays on
robotctl laser-track         # just watch
robotctl laser-track off
```

A red laser dot on the floor is looked at and walked to. It shares the robot rather than taking
it: a pushed stick wins over the dot, and with no dot in sight the robot does what the pad says —
so it can be left on while driving. An NFC tag reading `laser_mode` switches it on, and the walk,
roller and soccer tags off — [`nfc-tags.md`](nfc-tags.md). The video stream is untouched; `mediad` scans the frames it
already has, once a second while searching and ~15 times once it sees a dot. Measured on a
face-board-v1: searching costs about 1% of one core, tracking about 15%.

`on`/`off` do not write the config. `[laser] enabled` in `robotctl configure` is whether it starts
on at boot — and, like every `[laser]` key, an edit to it applies within a second, no restart.

The readout is how the thresholds are tuned:

```
  DOT ( 412, 903) n=14     halo Y131 U116 V178 red=0.48 +18   15Hz  → 0.84 m  -12°   walk 0.25 m/s -0.31 rad/s
  red on 2 sides (n=9)     halo Y160 U125 V171 red=0.15  -4    1Hz
```

The web console shows the same thing over the video while tracking is on: a red ring on a dot
that passed, a dashed amber ring on the best near miss with the reason, and the `laser` entry in
the stats row.

A dot is a white core — the laser clips the sensor — with a red halo around it, and that is what
is tested: a core of `core_min`–`core_max` sampled pixels, whose halo is red on **all four sides**,
at least `min_red` red, and at least `min_contrast` redder than the ring beyond it. The readout is
for the dot, or for the best near miss: its core size `n`, the halo's median colour, its red share
and its contrast. Chasing something red: raise `min_contrast`, then `min_red`. Missing a far dot:
lower `min_red`, or `core_min`. `v_min`/`u_max` decide which halo pixels count as red — set them
against the halo colour of a dot that passed. Distances consistently off against a tape measure: `floor_offset_m`. Then
`k_yaw`, `k_dist`, `vx_max`, `vyaw_max` and `stop_m` for how it walks; `head` and `walk` switch either
half off.

It uses the camera geometry `mediad` already publishes — the family calibration for the board's
sensor (IMX219 on the Zero 3W, GC2093 on `beta` and `face-board-v1`), or this robot's own
`[media.intrinsics]` — and the board's mount (a quarter turn on the Zero 3W, upright on the
others). If neither is known, the readout says so instead of guessing.

### Follow a duck or a person

```
robotctl detector check person           # installed by updaterd a minute after it starts
sudo robotctl configure                  # [follow] enabled = true; target any | duck | person
robotctl monitor --json --hz 2 | jq -c .follow   # what it sees and does
```

The head stays on the duck or person, and while the robot walks it walks after them, stopping
20 cm from a duck and 30 cm from a person (`duck_stop_m`, `person_stop_m`). Not walking — standing,
seated — it is the head alone. **It locks on**: with several people in view it keeps the one it has,
and takes another only after that one has been out of sight for `memory_ms` (1.5 s). Ducks following
ducks each take the nearest one ahead, so several in a room form a line. It shares the robot like
the laser: a pushed stick wins, and the laser or soccer, when on, come first.

`[follow]` applies live, `enabled` included — no restart. While it is on, `mediad` runs the
detectors the target needs at `search_hz` (2), and at `track_hz` (8) while something is in sight;
a person target runs the duck detector too, because the person model calls a distant duck a person
and the duck's boxes are how those are dropped (`duck_veto`). Two models at 8 Hz is about half the
NPU and ~20% of one core.

The `follow` block of `robotctl monitor --json` is the readout: `camera` says what is running — and which
detector is not, e.g. a person model never installed — `target` and `target_m` what it is locked on
and where (+x ahead, +y left), `seen` how many of each the last look found. The web console draws the
boxes it is acting on, dashed — ducks green, people amber. `clipped` means the target's feet are
below the picture: its distance is then only an upper bound, so the robot turns to it but does not
walk closer. Distances consistently off against a tape measure: `floor_offset_m`; how it walks:
`k_dist`, `k_yaw`, `vx_max`, `vyaw_max`; `head` and `walk` switch either half off.

### Walk to a place

Off until its two networks are installed — [`footsteps.md`](footsteps.md) says how, and what
ends a walk.

```
robotctl robot goto 0.3 0 0      # 30 cm ahead
robotctl robot goto 0 0.15 0     # 15 cm to the left
robotctl robot goto 0 0 90       # a quarter turn to the left
robotctl robot goto stop
```

`X Y THETA` — metres forward, metres left, degrees left, from where the robot stands. It plans
footsteps, replans at every touchdown, and prints how far off it ended by its own odometry.
Ctrl-C stops the walk as well as the wait, and so does the stick. The web console draws the plan
from above while it runs.

```
sudo robotctl policy footsteps   # fetch the two networks from the Hub
```

### Fetch an object

```
robotctl robot fetch
robotctl robot fetch stop
```

Looks for a small object on the floor, walks to it, picks it up with the beak and checks that
it holds it; prints each phase and how it ended. It needs the footstep walk, the `object`
detector and a grasp skill added with a command range, and says which is missing.
[`fetch.md`](fetch.md) has the setup, every ending and the `[fetch]` keys. The stick, Ctrl-C or
`fetch stop` end it at once.

### Play soccer

```
robotctl soccer on      # soccer mode by hand, and watch; Ctrl-C stops watching, the mode stays
robotctl soccer auto    # play by itself
robotctl soccer         # just watch
robotctl soccer off
```

Touching an NFC tag that says `soccer_mode` does what `on` does (and puts the robot in `walk`); the
walk, roller and laser tags end it — [`nfc-tags.md`](nfc-tags.md).

**Soccer mode** changes two things on the pad: **LB / RB kick** with the left and right foot,
whatever they are bound to, and **D-pad down** sets the robot **playing by itself** — it turns in
place until it sees the purple ball, walks to it, steps sideways until the ball is in front of the
foot on its side, kicks, and looks for it again. **Any button** takes it back to soccer by hand;
that press does nothing else (A does not also sit it down). **The robot quacks once as it starts
playing by itself and twice as it stops**, whoever switched it: the pad, `robotctl soccer` or the
duck on its own. The quacks are always the same ones, and the two of the pair differ. A pushed stick wins over autonomous play while it is pushed, as it does over
the laser. Soccer and laser tracking switch each other off.

The pad learns of a switch made elsewhere — a tag, `robotctl` — within a second.

The readout, while playing:

```
  BALL ( 402, 611) r=22    peak Y 86 U169 V145  15Hz  → 0.62 m  -14° (size 0.60 m)  approaching +0.20 +0.00 m/s -0.37 rad/s  kicks 2
  not round (n=40)         peak Y 90 U160 V140   5Hz                                searching +0.00 +0.00 m/s +0.50 rad/s  kicks 2
```

The web console draws the same over the video while the robot plays: a purple ring at the size the
ball was seen, a dashed amber one on a purple blob that was rejected, and `ball` in the stats row.

Tuning, all in `[soccer]` (`robotctl configure`, every key applies live; `walk = false` tunes on a
robot that stays put):

- **Colour.** Purple is the hue with both chromas above grey (128): `peak` is the most purple
  thing in the picture, passed or not. Hold the ball up, read it, and set `u_min` and `v_min` a
  little below; take it away and check the room's `peak` sits clearly short of them.
- **Shape.** `min_cells` (4×4-pixel cells), `min_fill` and `max_aspect`; `too small`, `not filled`
  and `not round` say which rejected a blob. A ball cut by the picture's edge skips the roundness
  test — it is under the beak for the last steps.
- **Distance.** The `→` distance is from the floor; `size` is from the ball's apparent width. Two
  that disagree want `floor_offset_m` (or a camera calibration).
- **The kick.** The ball is kicked once it sits at `kick_x_m` ahead and `kick_y_m` to the side of the
  trunk, within `tol_x_m`/`tol_y_m`, for `settle_ms`. +`kick_y_m` is the left foot (`kick_left`); a
  robot whose kicks come out mirrored wants it negative. `cooldown_ms` covers the kick and the ball
  rolling away.
- **Searching.** With no ball known it stands and glances about, turns 50 to 90° at about `search_vyaw`
  (0 stands still), and looks again.
- **Walking.** It turns in place until it faces the ball within `align_rad`, then walks straight
  at it; within `approach_m` it does the same aiming the kicking foot. `k_x`, `k_y`, `k_yaw`, `vx_max`, `vy_max`, `vyaw_max`.
- **No kick?** `spot +x +y` in the readout is how far the ball is from the kick spot, metres. The
  robot kicks once that is inside `tol_x_m`/`tol_y_m` for `settle_ms`, or inside twice them for
  `stall_ms` (it has stalled short) — then it stands still with its head neutral for `ready_ms`
  (`getting ready`) and kicks, because the kick starts from where it was trained to. A refused kick says `soccer: kick refused; trying again` in
  the journal with robotd's reason, and the robot keeps the ball and asks again. Within `approach_m` the ball is remembered for
  `close_memory_ms`, since the camera may not see it under the beak.

The kicks are the `kick_left` / `kick_right` skills, which ship in the policy set; a robot without
them says so in the journal when it tries.

### The duck on its own (`autod`)

Off by default. Switch it on now — or touch an `autonomous_mode` NFC tag to the head:

```bash
robotctl autonomous on         # until the next boot; `off` stops it, no argument says
sudo robotctl configure        # features → autonomous.enabled: on at every boot
```

The robot stands itself up with no pad, and wanders, looks around, grooms, naps, answers when
spoken to, and turns away from what the head ToF sees ahead. It chases a laser dot whenever one
shows up, until it is tired and naps. Now and then it goes looking for the purple ball and plays
with it for a while, until it has had enough; if there is no ball around, it stops looking for a
while. It maps the room as it goes (`robotctl map`).

At boot it stands up **once**: if you stop it (Start, Select), it stays stopped until you press
Start again, switch it off and on, or reboot, even if `autod` restarts. Any other mode tag (walk,
roller, laser, soccer) switches it off, and it then stands still where it is.

A connected pad stays silent until you touch it. Touching it takes over at once, and
`autonomous.pad_idle_s` (30 s) after your last touch the duck takes back over. What it thinks it is
doing, one line per change of mind:

```bash
journalctl -u autod -f
```

With no depth frames it still looks around and grooms, but it never walks: it only advances along a
path it has seen. [`autonomous.md`](../design/autonomous.md) is the design.

### The ToF sensor (`tofd`)

An 8×8 depth matrix from the head sensor. `robotctl monitor`, then **`t`**:

```
┌ tof VL53L8CX · 15 Hz · 8×8 · 48/64 ranged · 0.12–3.54 m ─────────────┐
│ 0.12 0.15    x 1.44 1.86    · 2.70 3.12                              │
└ · nothing in range · x could not measure · near→far ── seq 412 · 6 ms ┘
```

Distances in metres, coloured near-warm to far-cool. The two marks matter: `·` is
*measured, nothing in range* — free space, which is information — and `x` is
*could not measure*, which says nothing at all about what is out there. A grid
that showed both as blank would hide the difference.

This is the sensor's own frame, not the robot's: there is no reprojection until
the kinematics exist, which is also what makes the block the right place to check
a mounting angle.

`tofd` owns the sensor and nothing else reads the bus. It is an ordinary service —
`sudo systemctl stop tofd` is safe, nothing depends on it, and `monitor` says
"no depth stream" and carries on. Three things it distinguishes, because they need
different fixes:

| the block says | what it means |
| --- | --- |
| `connecting to tofd…` / `no depth stream` | the daemon is not running |
| `no sensor: …` | `tofd` is up; nothing answered on the bus (most ducks) |
| `waiting for the first frame…` | a sensor is ranging; its first scan is ~66 ms away |

To see what is on the bus by hand, or to watch frames without a terminal UI:

```
sudo i2cdetect -y -r 3
journalctl -u tofd -b
```

The sensor shares the codec's I²C bus, so `setup-board.sh`'s audio section already
provisions the bus itself; the ToF step only adds the stable `/dev/i2c-pihat`
name. Both sensor generations are supported — a VL53L5CX and a VL53L8CX are
interchangeable on the board, and the daemon picks the driver from an ID read.

#### The head IMU (`head_imu.stream`)

Gyro, acceleration and an orientation from the IMU in the head. Which chip, and
which daemon serves the stream, depends on the board:

- **zero3**: `tofd` reads the HAT's BMI088 with a Madgwick fusion, **off by
  default**. It costs ~4% of a core at 100 Hz. `tofd --imu` reads it for one
  session without touching the file, and `--imu-hz` trades rate for cost.
- **beta**: `robotd` reads the face board's LSM6DSV16X at 60 Hz, **on by
  default**. The chip fuses the orientation itself and batches samples, so it
  costs a burst read 15 times a second and no fusion on the CPU.

`[head_imu] enabled` in `robotd.toml` overrides either default; `robotctl
configure` offers the restart of whichever daemon reads it. Ask the other
daemon and the answer names the right one; while it is off, the answer names
the key, not the silence an unfitted sensor gives.

None of this touches depth: the ToF ranges either way, so the grid above works on
a duck whose IMU has never been switched on.

### The face LEDs

```
robotctl led list
robotctl led set rgb:red on
robotctl led set all off
robotctl led blink cam:red
robotctl led trigger green1:green heartbeat
robotctl flashlight on --color cyan
robotctl flashlight toggle
robotctl flashlight on --brightness 0.1   # a tenth of full; PWM boards only, a beta is on/off
```

The beta board's face has twelve LEDs (`face:<place>:<colour>`, on a GPIO expander), and `led`
switches them through the kernel's LED class — names with or without the `face:` prefix, or `all`.
A board without a face board says so. Each LED has an owning daemon, and what it shows is
[`architecture.md` §3.2](../design/architecture.md#32-the-face-leds); `led set` overrides it only
until that daemon next has a change to show, so this is the bench tool. `flashlight` asks `robotd`,
which owns that LED, and is what the pad's Home button does. A blink rate other than the default
500/500 ms (`--on-ms`, `--off-ms`) needs `sudo`.

### The camera (`mediad`)

A frame from the head camera, in the terminal. `robotctl monitor`, then **`c`**:

```
camera 1280×720 · mount 90° · answered in 41 ms                    0.5 s ago
```

The picture is drawn two pixels per character cell, the right way up whatever the mount angle is.
It is small — on the Zero 3W, after its camera's quarter turn, the picture is portrait, about 16
pixels across; on the beta boards it is landscape —
and that is enough for what a number cannot say: where the head is really pointing, whether the
room is lit well enough to detect anything in, whether the lens is smeared or a thumb is over it.

**Nothing is fetched while the block is shut.** A frame is 1.84 MiB that `mediad` copies off the
capture branch only because somebody asked for it, so a monitor left running with the block closed
costs the camera nothing. Open, it asks twice a second, and `answered in 41 ms` is the camera's own
liveness: the request waits for the *next* capture, so a healthy 30 fps camera answers in about a
frame period and a stopped one takes the timeout and fails. Closing the block forgets the picture,
so reopening shows a fresh frame rather than the room as it was ten minutes ago.

| the block says | what it means |
| --- | --- |
| `asking mediad for a frame…` | the first request is still in flight |
| `no picture: connection refused` | `mediad` is not running |
| `no picture: no frame arrived within the capture timeout` | `mediad` is up; the camera is not producing |

For a full-size picture rather than a thumbnail:

```
robotctl frame --output /tmp/frame.uyvy
```

One raw UYVY frame, with the geometry and the mount angle printed to stderr. The console `mediad`
serves on `:8080` has the same frame as a PNG at `GET /frame`, already turned upright.

### Wifi (`configd`)

```
robotctl net status
```

```
robotctl net scan
```

```
sudo robotctl net connect <ssid> --psk <passphrase>
```

```
sudo robotctl net connect <ssid> --psk-stdin
```

```
sudo robotctl net forget <ssid>
```

`--psk-stdin` keeps the passphrase out of `ps`, which shows a `--psk` argument to every user on the
box for the lifetime of the command. Prefer it on anything shared.

Joining a network **disconnects the robot from the one it is on**, so an ssh session over wifi will
drop. That is the operation working. A scan takes a few seconds — it waits for the radio to sweep
rather than returning the previous scan's results.

### The Hugging Face account (`updaterd`)

Signing the robot in is what will let you reach it from outside its own network, and what lets
`updaterd` read private model repos: the fetch models (the footstep walk, the object grasp, the
object detector — [`fetch.md`](fetch.md)) live in private `pollen-robotics` repos, so sign in with
an account that is a member of the org. Everything `updaterd` fetches from `huggingface.co` carries
the account's token; a public repo is fetched without it if the Hub refuses it.

```
sudo robotctl account login
```

That prints a code. Open <https://hf.co/oauth/device> on any device, type the code, and the
command finishes:

```
Open https://hf.co/oauth/device and enter this code:

    A6MY-0314

Waiting for approval…
Signed in as PierreRouanet.
```

```
robotctl account status
```

```
sudo robotctl account logout
```

Ctrl-C while it is waiting costs nothing — the robot keeps polling, and `account status` says
whether it was approved. The code is good for five minutes; after that, run `login` again.

A robot that is already signed in refuses, and names the account:

```
sudo robotctl account login --force
```

The same flag abandons a code that is still waiting for approval — the case where somebody started
a login and walked away. The old code stops working; approving it after that does nothing.

The token lasts thirty days and the robot renews it on its own. A robot switched off for longer
than that comes back needing `login` again, which `account status` says in as many words.

### Identity and power (`configd`)

```
robotctl system info
```

```
robotctl system pin
```

```
sudo robotctl system set-name <name>
```

```
sudo robotctl system set-pin <six-digits>
```

```
sudo robotctl system reboot
```

Out of the box a robot calls itself `duck-` plus four characters derived from its own serial, so two
boards flashed from the same image still look different in a phone's Bluetooth list. Renaming takes
effect over Bluetooth within a few seconds — no restart — but a phone has to scan again to see it.

The PIN is what a phone authenticates with over Bluetooth. The factory default is `000000`, which
authenticates anyone who has read this repository.

### Updates (`updaterd`)

```
robotctl update status
```

```
robotctl update check daemon
```

```
sudo robotctl update apply daemon
```

```
sudo robotctl update rollback daemon
```

```
robotctl update log
```

```
robotctl update show
```

```
robotctl update watch
```

`log` lists attempts, one line each, newest first; the first column is the run number. `show`
takes one of those numbers — or nothing, for the most recent — and prints everything that run
did, then the journal for the same window:

```
run 42 · daemon · 2025-08-27 13:06:40 UTC
  applied 0.1.3 → 0.1.4
  asked for latest, from github.com/pollen-robotics/microduck, onto 0.1.3
  requested by uid=1000 gid=1000 pid=2317

  13:06:41      +1s  manifest     0.1.4 · 184.2 MB · sha256 3f9a1c2b… · signed by release.pub · rev 88efc03
  13:06:41           downloading
  13:07:58   +1m17s  note         downloaded 184.2 MB to /opt/robot/daemon/staging/0.1.4/dl/…
  13:08:02      +4s  note         hash matches; signature verifies against release.pub
  13:08:20     +18s  pre-hook
  13:10:12   +1m52s  hook         hooks/preinstall
                                 │ onnxruntime 1.20.1 already present
                                 │ gstreamer: h264 encode ok
  13:10:12           swapping     0.1.3 → 0.1.4
  13:10:14      +1s  unit         robotd: restart
  13:10:23      +8s  health       the robot reported healthy
  13:10:24           ended        applied 0.1.3 → 0.1.4

  ── journal · 2025-08-27 13:06:40 to 2025-08-27 13:11:24 UTC ──
```

Times are UTC, and so is the journal underneath. The `+` column is the gap since the line above,
which is how you find the two minutes.

Reading the journal needs privileges the `robot` group does not carry, so the second half comes
back empty unless you are root. It prints the `journalctl` line when that happens; `sudo` in front
of it is the fix. `--no-journal` prints that line without trying, and `--json` gives the transcript
alone.

The component is `daemon` — one component covering every binary. `apply daemon` installs what the
stable channel offers; branch builds and release candidates need
[`cheatsheet-dev.md`](cheatsheet-dev.md).

### Switching without a download

To something the board already has unpacked. No network involved:

```
sudo robotctl update select daemon 0.1.4
```

```
sudo robotctl update rollback daemon
```

```
sudo robotctl update reset-to-golden daemon
```

`select` activates an installed release, `rollback` goes to the previously installed one, and
`reset-to-golden` goes to the never-pruned known-good one.

A release that fails its health gate stays live and is reported stuck; `rollback` is how you go
back. To have the robot revert on its own instead:

```
sudo robotctl configure      # update_gate → auto_rollback
```

And refusing to move at all:

```
sudo robotctl update pin daemon 0.1.4
```

```
sudo robotctl update pin daemon
```

The second form unpins.

### When `updaterd` itself will not start

Everything above goes through `updaterd`, so none of it works when `updaterd` is the daemon that is
down. Check which one it is:

```
systemctl status updaterd robotd btd configd
```

Then go back to golden without it:

```
sudo robot-rescue --dry-run
```

```
sudo robot-rescue --reboot
```

`--dry-run` says what it would do and changes nothing. Without `--reboot` it swaps the release and
prints the reboot command rather than running it: every daemon execs through `current`, so nothing
picks up the swap until it restarts, and a robot that is standing should be caught first.

It declines, and says why, when no golden is configured or when `current` is already golden — if the
daemons are failing on golden itself, a rollback is not the answer and the journal is:

```
journalctl -b -u robotd -u updaterd -u btd -u configd
```

### The robot may have done this already

Every boot, a check watches whether the release brought its daemons up, and falls back
to golden if it did not. So a robot that rebooted on its own and is running an older release than you
installed has probably rescued itself. What it did:

```
robotctl update log
```

The entry reads as a rollback, with the daemon that failed named in its reason. To see the decision
being made rather than its result:

```
journalctl -b -u robot-boot-check
```

```
sudo robot-boot-check --dry-run
```

It acts once. A second rescue is refused while the first is still on record — `updaterd` clears that
when it next starts, so being refused means the daemons did not come up on golden either, and the
answer is the journal rather than another reboot. Past it, if you have read the journal and decided:

```
sudo robot-rescue --force --reboot
```

### Three things that are easy to get wrong

**`rollback` needs a predecessor, but an update creates one.** A freshly provisioned board has
exactly one release, so `rollback` right then has nothing older to go to and says so. Auto-rollback
(when `auto_rollback` is on) is *not* affected: applying a release unpacks it alongside the current one and only then moves
`current`, so by the time the health gate runs there are two, and the release you came from is the
target. `rollback_target` picks the highest installed version below `current` that the journal has
not already recorded as bad — so a board with one release is fully protected from the moment it
takes its first update.

The one genuinely unprotected install is the bootstrap itself, which has nothing before it by
definition. `golden` would cover that, and it is deliberately unset until 1.0.0 exists — so
`reset-to-golden` reports honestly that none is configured rather than doing something surprising.

**`version` shows the live release per component, not the release store.** It will never list two
versions, however many are unpacked. Ask the store directly:

```
ls -l /opt/robot/daemon/releases/ /opt/robot/daemon/current
```

**`apply --version` needs the release to still exist upstream; `select` does not.** Releases
carrying known-bad builds get deleted from GitHub, so `apply --version 0.1.3` fails on purpose,
while `select 0.1.3` still works on a board that already unpacked it. The asymmetry is deliberate:
no new board can acquire a broken release, and a board that has one keeps its escape hatch.

### Installing with no network

Sideloading, factory install, or rescuing a board whose `updaterd` is too old to accept the release
that fixes being too old. See [`install-dev.md`](install-dev.md) — it is `updaterd install --from`,
and the `--force` variant has conditions worth reading before you use it.

### Logs

```
robotctl logs robotd
```

```
robotctl logs robotd -n 300 -b -1
```

`-b -1` is the boot before this one. No `sudo` needed: `configd` reads the journal. It takes
`robotd`, `btd`, `configd`, `updaterd`, `padd`, `mediad`, `tofd`, `bluetooth` or `NetworkManager`.

To follow or search, use `journalctl`:

```
sudo journalctl -u configd -b --no-pager | tail -40
```

```
journalctl -u btd -f
```

Swap in `robotd` or `updaterd`. `-f` follows; `-b` is this boot only.

The startup line carries version, git revision and the release directory the process was launched
from, at `warn`, so it survives any log level.

The update history is separate from the journal on purpose — `fsync`ed per entry under
`/var/lib/robot/updater/` — so it survives a robot whose logs were volatile:

```
robotctl update log
```

The last twenty runs keep a full transcript there too, under `runs/`, written as they happened:

```
robotctl update show 42
```

Both outlive the swap, the rollback, and a power cut, which the journal on this board does not —
`/var/log` is zram. If `robotctl` itself is what is broken, the files are newline-delimited JSON
and read fine with `cat`:

```
sudo cat /var/lib/robot/updater/runs/000042.jsonl
```

### Tab completion

`install.sh` sets this up in `/usr/share/bash-completion/completions/`, as a loader that asks the
binary for its own completions — so they follow the installed release instead of going stale when
an update adds a command. It sits there rather than in `/etc/bash_completion.d/` so that it is read
the first time you type `robotctl<TAB>` rather than at every login; an update moves the older
copy. For a shell it did not cover, or for a build you are running straight out of `target/`:

```
eval "$(robotctl completions bash)"
```

`zsh`, `fish`, `elvish` and `powershell` work in place of `bash`.

