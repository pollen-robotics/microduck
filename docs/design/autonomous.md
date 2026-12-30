# `autod` — the autonomous brain

Status: draft · Date: 2026-11-12 · Owner: antoine

The runtime's `autonomous.rs`, ported as a daemon of its own. It owns four things: what the duck
does when nobody is driving it, when it chases a laser dot or plays with the ball, how it gets out
of the way of a pad that is driving, and how it avoids walking into things with the head ToF. [`ideas/autonomous_behavior.md`](../ideas/autonomous_behavior.md)
stays the holding pen for what comes after the port (the social and musical behaviours); this
page is what exists.

## 1. Shape

`autod` is an unprivileged socket client, like `padd`. It reads `robot.state` from `robotd`,
`tof.frame` from `tofd` and what the camera sees from `mediad` (`media.detect` and `media.motion`,
§4 "Attention"), and it sends ordinary intents back. It has no access the pad or the app does not
have, and it is safe to kill: the deadman stops the robot within `[safety] deadman_ms`.

```text
  mediad ── media.detected · media.moved ──┐
  tofd ── tof.frame (15 Hz) ──┐            │
                              ▼  ◀─────────┘
  robotd ── robot.state ──▶ autod ──▶ robot.move · robot.head · robot.mouth · robot.sound
     ▲          (50 Hz)       │        robot.do (ground_pick, sit_toggle, emotions) · robot.enable
     │                        │        robot.laserTrack · robot.soccer
     │                        │        robot.object · robot.fetch · robot.flashlight
     └────────────────────────┘
```

**It is off by default and runs only when switched on.** The switch is `robotd`'s:
`robot.autonomous {active}` sets it, and `robot.state.autonomous` and `robot.mode`'s `autonomous`
read it back (v60). It starts every boot from `[autonomous] enabled` in `robotd.toml`
(`robotctl configure`, "features"), and three things change it until the next boot:

- `robotctl autonomous on|off`;
- an NFC `autonomous_mode` tag, which switches it on, after the laser and soccer off and the robot
  into walk. Every other mode tag switches it off (`nfc/src/modes.rs`);
- nothing else. In particular a pad does not: touching one only takes over for a while (§3).

**Not in roller mode, for now.** The duck on its own was built for walking — its get-up watcher
(§2), its moves and its games — and has not been tried on wheels. `robot.autonomous` on a roller is
refused in words, a boot in roller mode leaves it off whatever `[autonomous] enabled` says, and a
switch to roller turns it off. The tag still works: it asks for walk first, and the switch already
asked for is the mode that counts.

The switch lives in `robotd` rather than in the file because nothing that reads an NFC tag may
write `robotd.toml`, and because a switch made with a tag is a decision for now, not for every
boot. The unit ships and is enabled like every other daemon, because no unit in this repository is
started or stopped by a setting ([`tof-on-demand.md`](../project/tof-on-demand.md) §"Why not start
and stop the unit"). **Switched off, the duck costs nothing**: `autod` holds one connection to
`robotd` and asks `robot.mode` once a second — no state stream, no depth, no map, no brain —
and `mapd`, unless `[map] enabled`, asks every two seconds and maps nothing. Laser tracking and
soccer stay off unless somebody switches them on. Switched on, `autod` opens a session: the state
stream, the ToF and the map, and a fresh brain (the novelty grid is kept on disk); switched off,
the session closes all three. Measured against a `--fake` `robotd`: no CPU at all off, and the
streams gone within a second of the switch.

Switching it off from on stops the robot where it stands (one zero twist, beak closed, body pose
released, the wheee stopped). The robot is left standing: switching the duck off is not a reason to
sit it down. **`robotd` switches laser tracking and autonomous soccer off with the switch** — not
`autod`, which may be down or restarting at that moment and would otherwise leave the camera
looking for a dot and the legs following it. Soccer by hand, a pad's, is left alone.

**The map comes with it.** `mapd` maps whenever `[map] enabled` is set, and otherwise exactly while
the duck on its own is switched on, saving the map when it goes off
([`mapping-design.md`](mapping-design.md) owns the map). §6 is what the brain does with it.

The brain itself (`autod/src/brain.rs`) is pure: it reads a snapshot of the world each tick and
returns targets and one-shot events. It never touches a socket, which is what lets the ten-minute
soak test run it in a loop without a robot.

## 2. Standing up without a pad

A robot boots limp with its policy off, and until now only the pad's Start brought it up. With the
duck on its own switched on, `autod` does it: `robot.enable {on: true}`, then waits until the
policy drives. A robot booted sitting rises through `sitstand`, the same way Start does it.

**It does this when the switch goes on, and once per `robotd` for the switch already on.**
Switching it on (a tag, `robotctl autonomous on`) is somebody asking for it now, so the robot
stands up. The switch already on when `autod` starts is different: that is the boot, an update
(which restarts `robotd` and `autod` together), or `autod` alone restarting after a crash. Once the
robot is up, `autod` writes which `robotd` it stood up with to `/var/lib/robot/autod/started`, its
`StateDirectory`: the kernel's `boot_id` and the second that `robotd` started (`robot.state`'s
`t_ns − t`). The first time it sees the switch on, it stands the robot up unless that marker names
the `robotd` running now. (It is not under `/run/autod`: that directory goes away with the unit,
so that a stopped daemon leaves no identity behind.)

- **A new `robotd`** (a boot, an update) came up limp by itself. Nobody stopped the robot, so it
  stands up again. The first version keyed the marker on the boot alone, and a duck updated
  without a reboot stayed limp after the update.
- **The same `robotd`**, with only `autod` restarted: the robot is as somebody left it. If it is
  limp, someone may have stopped it, and standing it up behind their back is the bug this rule
  exists to prevent. To bring it back up, press Start, switch the duck off and on, or reboot.

**After a fall, it sees the get-up through.** `robotd` catches a fall (limp, land, pose back) and
hands the robot to the standing policy, which works it upright. When that fails, a robot left to
it flails on the floor until somebody comes. So `autod` watches the get-up the way `robotctl stress`
does (`autod/src/getup.rs`, ported from the `stress-test` branch): up is `fallen` clear for 1 s.
Still down 5 s after the policy took over, it turns the policy off for 2 s, so the robot settles
into its init pose, and gives it back for a second try. Still down after that, it turns the torque
off and asks for help with the questioning quack: the robot needs a hand, and Start once it is on
its feet. A pad touched mid-get-up, or the policy turned off by somebody else, ends the watch. This
is the one time `autod` re-enables a policy: its own cut, given back.

In the same spirit, `autod` **never re-enables a policy somebody else disabled.** It drives only
while the policy is driving (the `policy` label is `walk` or `stand`). In any other state it holds
its clock and sends nothing:

- a skill is running;
- the robot is seated by someone else;
- the robot is limp, fallen or homing.

## 3. The pad takes over, and gives it back

There is no arbitration inside `robotd`: every intent slot is last-writer-wins. So the handoff is
two cooperating clients and one fact `robotd` reports.

- **`padd` is silent until the pad is touched** while the duck on its own is on, which it learns
  from `robot.mode`, polled once a second (so a tag switching it is heard within a second). A
  button press, or a stick or trigger past the deadzone, *engages* it. From then on it drives
  exactly as it always has, heartbeat included. After `[autonomous] pad_idle_s` (default 30 s) with
  no touch, it sends one zero twist and goes silent again. A pad that disconnects while it is not
  engaged does not sit the robot down: it was not the one driving. With autonomy off, `padd` is
  unchanged. `pad_map::engage` is the rule. `netpadd` does not take part: a UDP pad is a program
  somebody is running on purpose, and it drives as it always has.
- **`robotd` says whose twist it is.** Clients name themselves in `hello {client}`, and
  `robot.state.move.source` carries the name of the client whose `robot.move` filled the twist
  slot (v60).
- **`autod` yields while the pad is driving:** `move.source == "padd"` and the twist is not stale
  (`limited_by` has no `deadman`). While it yields it sends nothing at all, so the pad also gets
  the head, mouth and sounds to itself. Its brain is reset on resume, but its memories (energy,
  the novelty grid, how bored it is of the ball) are kept. It takes back over 1 s after the pad's
  twist goes stale. A pad that disables the policy (Start) leaves it disabled, per §2. A ball
  game the brain had started is switched off when the pad takes over: it would otherwise take
  the legs back the moment the stick is centred.
- **A ball game somebody else started is theirs.** Autonomous soccer switched on by anyone but
  `autod` (the pad's D-pad down in soccer mode) makes `autod` stand aside exactly as for the pad,
  until it is switched off.
- **A photo has the robot to itself.** For the photo tag, an e-ink display or `photo.take`, `nfcd` takes
  `robot.reserve`, a lease it renews every second and gives back at the end (4 s, so a crash frees the
  robot). On the first call `robotd` ends the emotion playing, the fetch, the laser and a ball game the
  robot plays by itself, and `robot.state.reserved` says who has it. `autod` lets go of the legs, the
  beak, the body pose and its light once, then sends nothing. A skill under way finishes first: the
  photo waits up to 8 s for it. Afterwards the brain starts over as after the pad, stands back up if
  the sequence sat it down, and goes on carrying what is still in its beak. The tag's sequence opens
  the beak for the display, so what it held falls there.

A pad that is merely connected therefore costs `autod` nothing, and touching it is all it takes
to drive.

## 4. The brain

A state machine on an energy model, ported from the runtime as it was at its last commit. These
states come over:

| state | what it does |
|---|---|
| Chill | stands, small slow head drifts, breathing mouth |
| LookAround | big glances, head cocks |
| Wander | walks to a goal point 1–3 m away in the odometry frame (below), brief side glances that snap back so the ToF keeps seeing the path |
| TurnInPlace | spins toward the least-visited direction, head leading |
| Zoomies | full speed, jerky turns, the wheee ride; only with fresh, clear ToF ahead and no edge there (§5) |
| Stretch | crane up, yawn, coo, head shake |
| Ruffle | fast feather shiver |
| Dance | body-pose groove, the head grooving along |
| Sneeze | inhale, hitch, CHOO, dazed look |
| Sniff | walks up to an object on the floor, nose down, to smell it (below) |
| GroundPick | the smelling: `robot.do ground_pick`, then a happy quack, or one time in four a sneeze. Never at nothing |
| Nap | `sit_toggle`: either a doze (head droops, snaps up, dream twitches) or a seated relax |
| Petted | melt, excited wiggle, or sleepy melt that can fall asleep into a nap; petted again within 45 s, the wiggle. The longer it lasts, the deeper the lean and the closer the coos. The hand counts as gone 2.5 s after the last stroke heard (the mic hears strokes in bouts). Petted under 6 s and not drowsy, it then asks for more for 4 s, stretched up with the head cocked, out loud after 0.8 s, and chirps if the hand comes back |
| Laser | chasing a dot: `robotd` drives (below), the duck quacks and tires |
| BallPlay | playing with the ball: autonomous soccer on, `robotd` drives (below) |
| Approach | walks over to a person and stops at their feet, looking up — or to another duck, to say hello (company, below) |
| Fetch | picking up a small object it saw on the floor: `robot.fetch`, `robotd` drives (below) |
| Carry | something in the beak: stands and looks for somebody to bring it to |
| Offered | something is held out to the beak: stands still, beak open, takes it (below) |
| RunOff | runs off with what it was given, now and then |
| Emote | plays an emotion, standing (below) |
| LookBack | pushed from behind: looks over its shoulder |
| Fooled | looked at the finger circle: shocked, then devastated on the floor (below) |
| Innocent | saw the finger circle coming: makes a show of looking elsewhere, then laughs (below) |
| Shot | held up with a finger gun: frozen, then shot, staggering, and over backwards to play dead (below) |
| Inspect | shines its flashlight on an object, now and then, on the way to smell it |
| BackOff | goes back the way it came, from an edge that stopped it (§5) |
| PutDown | puts it down, dropped from standing or gently to the floor with a ground pick, at somebody's feet with a look up and a quack, or wherever it got to |

Across all states:

- **Energy, from 0 to 1.** Walking and zoomies burn it; chilling, naps and petting refill it. It
  weights the next state, the walking speed and how chatty the duck is.
- **Company, from 0 to 1.** Somebody around fills it, time alone drains it. A lonely duck calls
  out and goes looking; one short of company walks over to people (below).
- **Novelty grid.** Dwell time is kept per 0.5 m cell of the odometry frame and decays over about
  15 minutes. Wander goals and turn headings lean toward space the duck has not been in.
- **Quack bursts.** One to four `chirp`s, with the mouth and a head toss.
- **Head bob while walking.**
- **Sounds.** A voice gets an attentive perk and a quacked answer after a beat, and turns the duck
  toward whoever it last saw, if that was within a minute (below), or brings it over ("Called", below). A sharp noise
  stirs a dozing duck without waking it. The duck's own sounds never count: anything heard within
  1.5 s of the brain asking for a sound, or while the wheee plays, is dropped.

**Attention: the duck looks at people and at other ducks.** The states move the head on a
schedule. On its own that never points the head *at* anything, and looking at you is most of what
reads as alive. So `autod` subscribes to `mediad`'s `media.detect` for `person` and `duck`, at
2 Hz searching and 4 Hz while something is in view, for as long as `robotd` does not have the
camera for a dot or the ball. Each box is placed in the odometry frame from the head pose it was
seen with, levelled by the trunk's tilt (gravity, as the ToF's floor filter does — seated, the
trunk leans a lot): its foot ray is met with the floor for the distance, and the centre ray out to
that distance for the place. The look carries no capture time, so the pose used is from before its
inference by `took_ms` plus 40 ms. A place in the world stays put while the duck turns, and between
looks. `attention.rs` keeps one track per thing seen and picks one focus each tick:

- **Tracks are matched by direction.** A look's distance is its weak part — the foot of anyone
  close is below the picture — and its direction is good to a few degrees. A sighting continues the
  track of its label within 0.35 rad of it from the duck (widening by 0.3 rad a second unseen, to
  0.9), at a distance within 2.5× either way — or at any distance within 0.1 rad, where a jumping
  distance must not make a second person of one (two people in a line stay two all the same: one
  look's two boxes never continue the same track). Each look pulls the track's distance 40 % of
  the way, so it steadies rather than jumping, and its direction 70 %, so the head keeps up with
  somebody walking past rather than trailing them. A track is forgotten 8 s after it was last seen. The first robot
  run, before this, met the same person anew every few seconds, at 1.1, 3.6, then 0.7 m, and the
  gaze jumped with every one.
- **Two looks make a thing.** A track is not looked at until a second look has found it: one look's
  mistake never takes the gaze.

- **A person is looked at in the face.** Up close the picture holds only their legs, and the middle of
  that box is their legs: looking there never shows the rest. So while it stands, the duck looks up to
  where their face should be, up to about 52°. The height is their own once a look had the whole of them,
  1.4 m above the trunk until then. On a walk it looks at the middle of the box: the walk needs the floor
  in view. Looking up loses their feet, and with them the distance: a look without the foot (`clipped`, or
  a foot ray that misses the floor) never moves anybody further away. Not seen for 1.5 s, they are looked
  for where the last look had them.
- **What it is.** A person is worth more than a duck. Anything new (under 3 s old) is worth half
  again as much, and so is anything that just moved.
- **Habituation.** Interest drains while the duck looks (5 s time constant) and comes back while
  it does not (30 s). Under 0.25 the duck looks away, and it does not look back until the interest
  is above 0.5. So it looks, holds, loses interest, looks elsewhere, and comes back to you later.
  It does not stare. Something that is moving does not bore: while a track moved in the last 2 s,
  its interest comes back (3 s) though it is looked at, so somebody walking past is followed for
  as long as they walk.
- **One at a time.** A focus is held at least 2.5 s, and another target has to beat it by 1.4×.
  Two people get looked at in turn.
- **Something moved.** A person or duck that has moved 0.12 m across the line of sight in half a
  second, and at least 0.08 rad of direction, is moving, and worth more again — across, not along,
  because a look's distance wobbles and a wobble is not a walk. And
  what no detector knows — a cat, a hand, a rolling toy — comes from `media.motion`: `mediad`
  compares a coarse grid of mean brightness (about 80 cells across) with the previous look, after
  sliding out the whole picture's own shift and its change of brightness, and reports the regions
  that still changed, as rays. A cell counts as changed only if no cell near it in the other look,
  at any half-cell offset, is as bright, so an edge or a grille the head nudged by a few pixels is
  not motion. One pass over the frame's luma at 5 Hz, half a millisecond a look on a laptop. `autod` keeps a look only if the robot was still across the two frames compared —
  from 0.15 s before the older to 0.05 s after the newer, every sample of it, not the two ends:
  head joints within 0.015 rad, trunk tilt within 0.012, body within 1 cm and 0.015 rad. The
  slide takes out one cell, an eightieth of the picture, about 0.015 rad of camera; a head allowed
  0.03 rad between the two ends, as it first was, turned the edges of a still room into motion on
  every glance, and so did a trunk still swaying from a head that had just stopped. That is why the duck notices motion
  while it stands about and not while it walks or glances, which is when an animal does too.
  Motion in the direction of a person or duck seen in the last 2 s is that one moving. Anything
  else is a motion track, worth 0.8, forgotten after 1.5 s. The head snaps to it (a faster head
  rate than a calm look), and it is never held: a person found there takes the gaze at once.
  `robotctl motion-watch` runs this detector alone on a seated duck, and the console draws its
  regions ([cheatsheet](../robot/cheatsheet.md)).

The focus pulls the head through `HeadFk::look_at`. It takes all of the head while the duck stands
about (Chill, LookAround), 60 % on a walk but only for something ahead (the walk needs its eyes on
the path), half in a turn, and a little of a dance. It takes none where the head is a gesture
(Stretch, Ruffle, Sneeze, Petted, Nap) or is `robotd`'s. The head turns to it calmly, settling in
about a fifth of a second (`robot.head` alpha 0.1); the place it turns to changes a few times a
second, and a faster head shows each change as a twitch. Somebody moving is followed twice as fast
(alpha 0.2). A walk stops to watch a person or a duck that turns up or walks past (Wander to
LookAround, `stopping to watch`, at most every 20 s). A person seen after two minutes with
nobody is greeted with one chirp — meeting somebody, not finding them again. A person or a duck more than 0.9 rad off the nose, while the duck stands about, gets the whole
duck turned to face them, on the spot. Standing about is held for as long as either holds the
duck's attention, up to 30 s, so it keeps looking instead of wandering off mid-look.

**Hands.** With `[autonomous] hands` (off by default while it is new), `autod` asks `media.detect`
for `hand` beside `person` and `duck`, and the duck watches the hand that reaches out to it rather
than the person it belongs to. The detector is MediaPipe's palm detector and 21-point hand landmark
model — Google's pretrained weights, converted to INT8 for the NPU (`scripts/hands-to-rknn.py`,
`pollen-robotics/microduck-hand-detector`, fetched like the other detectors); nothing of MediaPipe runs on the robot, only the two models, with the anchors, the crop and
the landmarks transcribed in `duck-detect/src/hands.rs`. `mediad` runs it only on a look that found
a person, or after one that found a hand: the palm detector on the whole picture, area-averaged
down to 192 pixels (nearest sampling aliased small hands away: 49 frames of 426 with a hand
against 77), then the landmark model on each palm's crop, turned wrist-down. A hand found once is
looked for in the next look at the crop its own landmarks give, with no palm detector, as long as
the landmark model still says it is there; the palm detector runs only while fewer than two are
followed. That crop is cut round the palm and the finger joints, not the tips, as MediaPipe cuts it:
cut round every point it was too loose, and a hand that did not move grew 1.5× in five looks with its
fingers scrambled, so poses came and went and hands read nearer than they were (fixed 2026-12-30). On a duck, 15 ms for the palm and 9 ms a hand, about 10 ms of CPU a look. From a duck's
viewpoint it finds open hands held out every time and labels thumbs and pointing mostly right, and
misses small far hands — pointing at the floor from 2 m (first measured 2026-12-18 on 426 frames:
hands in 77–85 against the float model's 100, none in the hundred empty ones). Each hand comes
with the pose its fingers make (`open`, `point`, `thumb_up`, `thumb_down`, `fist`, `circle`, `gun`, `bang`, `other`) and its
landmarks as rays; `autod` places it along the palm's ray at the distance its size gives (a palm is
about 9 cm), and `hand_attention.rs` picks one:

- **Intent, not presence.** A hand earns intent from what it does: held out low (under 0.3 m above
  the trunk — a standing person's hanging hands are twice that), coming nearer (full at 0.4 m/s),
  near (full at 0.4 m, none past 1.6 m), open or pointing, moving. Intent follows that with a 0.6 s
  time constant, so one look's pose does not move it. A hand resting on a knee earns little, and
  is not watched.
- **One at a time, and sticky.** The hand watched keeps the duck unless another shows 1.5× its
  intent and 0.15 more, for 0.8 s running, and not before it has been watched 1.2 s. The detector
  misses looks, so a watched hand not seen is waited for 1 s before it is let go: eyes that jump at
  every miss look broken, not alive.
- **Eased.** The aim glides toward the watched hand (0.4 s time constant), and the head eases on top
  of it (alpha 0.12), so a switch between two hands is a turn of the head. It takes the head only
  standing about (Chill, LookAround); on a walk the person is watched as before.
- **Open hands call it over.** An open hand held out low within 2.2 m for 1 s (0.6 s with both
  hands) — the gesture people make to a pet — is a call (`open hands — going over`): a chirp, and it
  walks to the hands themselves, whether or not it sees the person, and whether or not the map knows
  where it is. The beak stops 13 cm short of them (`here — at the hands`), it coos and stays 8 s. What
  the ToF sees ahead is taken for the hands, neither slowed for nor steered round, unless it is over
  25 cm nearer than they were placed, or an edge. Not when seated, busy or with its beak full, which
  the log says (`open hands, but it is not going over`). One call, then none for 8 s. (It first went
  to the person as it does for a voice: that took a person seen that same moment 0.8 m away or more,
  and the hands counted as their legs, so it stopped a metre off.)

**The circle game.** Somebody makes a ring of thumb and index, the duck looks, the duck has lost. A
ring (`circle`: the two tips within 0.35 palms round an open loop, at least two other fingers out) seen
three looks over 0.5 s within 2.5 m fools it (`looked at the circle — fooled!`): the head jumps back
with the beak wide open and one `alarm` honk, 1.1 s of shock, then the `devastated` emotion, which sits
it down, 3 s more with its head hanging, and up again. Once per ring made, however long it is held, and
not within 15 s of getting up. Only standing about, wandering or walking over to somebody; not seated,
not with something in the beak, not with feelings off. Measured on a duck, 45 looks at a ring and 14 at
other hands: about 36 of the rings seen, none of the others taken for one (2026-12-30). A small thing
held out between thumb and index, the other fingers spread, can pass for a ring; that is not measured.

It gets better at it (`circle.rs`). Each game, won or lost, is a lesson, three a day at most, so it
takes days however much it is played with in one. For the first three lessons it falls for it every
time; from there the chance it sees it coming climbs evenly to its best at 30 lessons, ten days of play
or weeks of less. Its best is its own: 0.2 + 0.6 × the `cunning` trait, so 26 to 74 % among ducks and
a coin toss for an ordinary one, never sure either way, or there would be no game. Seeing it coming
(`a circle? what circle? — looking away`, `Innocent`), it hams it up for 6.4 s: frozen at the
sight of it, its head whipped round the other way and up with the body leaning after it, swaying and
humming at the ceiling, a slow peek back that stops short of the ring, away again with a `bwep`; then it
turns round and laughs (`laugh`, or `mock` for a duck that is not sweet). It does not look at the ring for
5 s more; after that a new ring is a new game. The log line has the lessons and the chance, and so does one at start. The lessons are kept in
`/var/lib/robot/autod/circle.json`; deleting it makes a gullible duck again.

**The finger gun.** Aim one at the duck and shoot, and it dies at length. A gun (`gun`) is index and
middle finger out together and pointing down the picture, which is what a barrel aimed at a duck below
it looks like, the ring finger folded, the thumb up; with the thumb dropped it is `bang`. Held close with the barrel
straight into the lens the fingers hide behind their own tips, and it is known by the thumb standing up
over 1.3 palms from the index's root instead, the thumb dropped then not seen. One finger alone reads as
`point`. Three looks over 0.4 s within 2.5 m hold it up (`a finger gun! hands up`,
`Shot`): it freezes on the gun, beak open, trembling, leaning back. It is shot when the thumb drops, or
the hand jumps up 10 cm between two looks (the recoil), and after 2.5 s of aiming its nerves do it. A gun
put away for 1 s — the hand gone, or opened — lets it off with a `coo`.

Shot (`shot.rs`), 5 s on its feet: an `alarm` honk with the head thrown back, a stagger one way, then the
other, the head sinking in jerks, all right after all, and one last look at whoever did it. Then `robot.do
play_dead`, and `robotd` throws it on its back (`robotd-design.md` §2.4.1). Lying there it is still but
for a last twitch, lifts its head after a few seconds to see whether anybody is still watching, looks one
way and the other, and drops dead again. `main.rs` runs that part from the `play_dead` label alone, so
a duck told to from the console or `robotctl` does the same. Up again it laughs, or is excited if it is a sweet one, and
cannot be shot for 12 s. It is held up in the same states the circle game is played in.

It does not see behind it. So it goes over backwards only with the floor in view, no edge seen within
2.5 m in the last 10 minutes, no wall remembered within 35 cm behind, and not in the 20 s after it was put
down somewhere. Otherwise (`dying sitting down instead`, with why) it ends as the circle game does, with
the `devastated` emotion; so it does when `robotd` has not taken it over within 1.5 s, which is what a
refusal looks like.

Not built on it yet: a point at a thing on the floor to have it fetched, a wave back, thumbs as
praise, a hand reaching for the head before the mic hears it. The Notion tracker has them.

**Company, and going over to somebody.** Company is the first drive beside energy, 0 to 1. It fills
over 20 s while a person within 1.5 m has been seen in the last 2 s — looked at or not, since
attention looks away on purpose — and drains over 10 min with nobody in sight. Somebody farther
off does neither: they are not company yet, and are what the approach is for. (It first filled
for anybody in sight, so two seconds of seeing somebody across the room took a half-content duck
past the approach threshold, and it never went over.) Below 0.3 the duck is lonely: every 40–90 s, if
nobody has been seen for 30 s and it is standing about or wandering, it calls out (head up, a burst
of two or three chirps, `lonely — calling out` in the journal), and its standing pool leans toward
Wander, which is going looking. Below 0.7 it goes over to people: a person the focus has stayed on
for 1.5 s, 0.8–3.5 m off, with energy above 0.25 and not past an edge, starts Approach. Approach
walks toward where the focus puts them, with Wander's pivot-then-walk, its obstacle gate and its
edge stops, at 80 % of the walking speed and slowing over the last half metre. The head looks
their way but stays low, because it carries the ToF that has to watch the floor. It arrives 0.5 m
from their feet, or with their legs within the ToF's reaction distance and them within 0.9 m, or on
losing sight of them that close (the camera frames only legs there). It then coos and stands
looking up at them, which is the engaged hold above, and company gains 0.3. It gives up after 3 s
without a person in any look (attention's memory of a track is not a person there), heading for an
edge, 8 s without getting 10 cm closer, or 25 s in all. Either way, the next approach waits a
minute.

**Going to see another duck.** A duck is gone over to out of curiosity, whatever the company: one
the focus has stayed on for 1.5 s and that at least five looks have found (the duck detector sees
ducks that are not there, a look or two at a time), 0.6–3.5 m off. It is the same Approach, ending
0.45 m from the duck with a burst of chirps (`here — saying hello to the duck`), a tenth of
company, and two minutes before the next approach of either kind.

**Following.** A person or a duck that moved in the last 4 s, watched for 1.5 s from standing, is
gone after however content the duck is (`following them`), at most every 30 s. It is the same
Approach again. Company alone kept a duck with somebody near it from ever going to them. No
approach starts to somebody who is not in a look of the last 1.5 s: it would be given up at once,
and the wait before the next one spent.

**The laser and the ball are `robotd`'s to drive, and the brain's to want.** Following a dot and
playing soccer already exist in `robotd` (`laser.rs`, `soccer.rs`), each taking the legs and the
head only while no client asks for them. So the brain's part is the switches (`robot.laserTrack`,
`robot.soccer`, held as levels by `main.rs` and asked again at most every 3 s when refused, 0.5 s
for the laser going off) and standing aside while one drives: it then sends a zero twist and a
centred head, which `robotd` reads as nobody asking, rather than going silent and leaving its last
command winning until it goes stale. `robotd` runs one of the two at a time, and switching soccer
on switches the laser off.

- **The laser is on whenever the duck could chase**: not tired, not being petted (a dot would walk
  it out from under the hand), not playing ball, not braced against a wall. A dot being followed
  interrupts any standing or walking state, a survey among them, with an excited quack, and
  **wakes a napping duck**: it stands up at once, no stretch, and goes after the dot (or looks for
  it, if it went). The nap that follows a chase is the exception: the duck is tired then, the
  laser is off, and no dot is seen. The chase ends 2 s after the dot goes, into a look around for
  it. Chasing burns energy at twice a walk's rate (one unit per 50 s). Below 0.2 the duck has had
  enough: the laser goes off and it naps (or chills, with no sit/stand policy). It comes back on
  only above 0.45, which a nap gets to.
- **The ball is something the duck goes looking for**, picked from the standing pool like any other
  state when its energy is above 0.35 and no cooldown is running, with a weight that falls with
  energy and with boredom. It switches autonomous soccer on and stands aside.
  - **Looking for it** is `robotd`'s: it stands and glances about, turns part of the way round, and
    looks again.
  - **No ball in 26 s** is no ball around: it gives up, and does not look again for 3 minutes,
    doubling with every miss in a row up to 30. A room with no ball stops costing a spin.
  - **A game** ends on a kick goal of 3 to 8, after a play time of 1 to 3 minutes that shrinks with
    boredom, when the ball has not been seen for 15 s, or below 0.2 energy. Then a ruffle, and no
    new game for 4 to 8 minutes, longer the more bored it is. Playing costs one unit of energy per
    70 s.
  - **Boredom**, 0 to 1, fills over 5 minutes of play (half as fast while only searching) and
    wears off over 20 minutes of not playing.

While `robotd` drives the dot or the ball, the brain still stops at an edge the ToF sees. A drop
ahead (§5) ends the chase or the game, and so does coming back near an edge that stopped the duck,
since soccer also steps back and sideways where the ToF does not look; the duck then goes clear
of it (§5). Neither starts within 0.45 m of such an edge, the laser comes back only 0.6 m from it,
and it stays off for 30 s after a dot walked the duck to one. One edge is one stop: `robotd`
says the laser is on for a few frames after the brain switches it off, and those frames do not stop
the duck again for 1.5 s. Walls are left alone. A game started from the pad is not the brain's and
has no edge stop: somebody is watching it.

**Fetching an object.** `robotd`'s fetch does the walking and the grasping, and
[`fetch.md`](../robot/fetch.md) owns how. Here is when the duck wants to, what it does with what it
got, and how `autod` keeps out of the way.

- **Only what it happens to see.** While the duck stands about or wanders, rested and with no fetch
  due later, it keeps a `robot.object` lease with the head left alone: the camera looks, the duck
  does not search. It keeps it too whenever it stands about, for what lands in front of it (below),
  and when it may smell something.
- **Small enough for the beak.** Seen in 6 looks at a score of 0.6, 1 to 20 cm long and at most 6 cm
  across. A pen is worth a try: the grasp got a big one 7 times in 10 on 2026-12-16. Each object is logged
  once as `an object on the floor`, with `not_taken` saying why it was left.
- **A better look first.** Half out of the picture, or with no shape yet, it is not turned down: the duck
  stops, turns its head to it and its body if it is far to the side, for at most 3 s (`having a better
  look at it`), and goes as soon as the object is whole. The same one is looked at so every 20 s at most.
- **30 seconds apart at least**, whether it got it or not. The spot where one failed, and the spot where
  something was put down, are left alone for 3 minutes.
- **What it does with it.** It looks for somebody for 5 s, turning to where it last saw a person. A
  person in view is walked to, or a duck when there is no person, map or no map. There the duck looks
  at their face (up, or level for a duck) and quacks with the beak shut,
  puts the object at their feet, then looks up and quacks again. Stopped on three tries to get there,
  it shows it to them from where it is and puts it down. With nobody around it carries the
  object about a metre and puts it down. It never carries anything for more than about a minute.
- **Two ways to put it down.** A drop from standing: head tipped down, beak open. Or gently, all the
  way to the floor: a ground pick with the beak opening 1.5 s in, at the bottom, and staying open
  as the pick comes back up. Gently 9 times in 10 for an object it loves, 7 in 10 for one it is
  about to smell (the pick down is that smell), half the time at somebody's feet, 1 in 5 otherwise.
  With no ground-pick policy, or one that does not start within 1.5 s, it drops it from standing.
- **The beak stays shut** from the start of the fetch until the object is put down. A quack is then
  a sound only: opening would drop the object, or spoil the fetch's own check. It sounds like it, too:
  while the duck holds something, its quacks and its wheee are the voice bank's muffled takes
  (`robot.sound`'s `muffled`), a strained hum in its own voice. A beak that closes
  further than anything held would let it lost the object, and the duck moves on.
- **Quiet first.** A fetch ends as soon as laser tracking is on, a twist arrives or a body pose is
  held. So the laser goes off and the twist to zero before the fetch is asked for, and stay so.
- **Edges.** The fetch does not look for them. While it turns or walks, a drop ahead ends it, also
  on footsteps, when the brain is otherwise frozen. No object next to a known edge is gone for.
  Walls are not checked.
- **The get-up watch (§2) waits** while a fetch runs. A missed grasp often tips the duck onto its
  beak; `robotd` gets it up and tries again on footsteps, and the watch would cut that second try.
- **A fetch somebody else started is theirs**, as a ball game is (§3). If it ends with something in
  the beak, the duck carries on from there as if the fetch had been its own.

On a robot (2026-12-16) it fetched on its own and held on to what it got. Not yet measured: how
often the detector sees things that are not there, what it costs beside the other detectors, whether
an object stays in the beak over a few metres, and whether it blocks the ToF's view.

**Feelings.** Things that happen stir an emotion: one of those in `robotd/emotions/`, asked for with
`robot.do`. Each trigger has its odds, a time before it can stir again, and a few emotions by weight,
all in one table, `FEELINGS` in `brain.rs`. That table is the duck's temper, and the place to change it.

| what happened | odds | what it may play |
|---|---|---|
| somebody turns up after two minutes alone | 70 % | excited, yes_fast |
| whoever was with it for 20 s has been gone 12 s | 70 % | sad |
| somebody there for 75 s and nothing said or done | always | impatient, mock |
| spoken to by somebody close | 50 % | yes, mmh, curious, laugh |
| turns down an offer | always | no |
| pushed | always | angry, defiant, mock |
| smelled an object | 60 % | curious, mmh, no |
| gave somebody what it carried | 60 % | excited, laugh, yes |
| the petting hand has gone | 30 % | mmh, laugh |
| the hand has gone after 20 s of petting | 80 % | mmh, laugh, yes |
| it asked for more petting and nobody came | 80 % | impatient, sad, mmh |
| a ball game ended, or the ball got away | 80 % | excited, laugh; or impatient, sad, mmh |

- **`robotd` has the head, the body and the beak** while one plays, and says nothing of it in
  `robot.state`. So the brain stands in `Emote` for as long as the emotion lasts; the lengths are in
  `EMOTION_S` and must follow the files.
- **Never seated, nor with something in the beak**, which an emotion may open. At least 10 s apart,
  except after a push or a refusal, which answer somebody.
- **Its own voice is not heard**: what the microphone counts is dropped until 1.5 s after the end.

**Pushed.** Standing still for 1.5 s with no twist sent, a trunk turning faster than 1.5 rad/s was
pushed. On the robot, standing about stays under 0.9. The brain waits 0.6 s before it answers: a duck
being picked up reads `held` by then, and a petting hand has shown. Pushed twice in 40 s, it walks off
after saying so. The way the trunk tips says where the push came from: from behind, two times in three, it looks
over that shoulder first.

**Turning an offer down.** About one offer in seven, at most once in two minutes, gets a no. It then turns
away and takes nothing for 12 s. That is mood; what the hand holds is taste (*Looking at what is held out*,
below), which turns some down every time and takes others every time.

**Called.** A voice after 3 s of quiet is a call, unless somebody is already within 0.8 m and being
looked at. The duck walks over to whoever it sees, whatever its company or the approach cooldown say. Seeing
nobody, it turns to where it last saw a person, then looks round up to three times with a turn between
them, and gives up after 25 s. The microphone gives no direction. A voice from a television is a
call too. The voices and noises are counted by robotd's petting worker, which runs only with
`audio.pet_detect` on, off by default ([cheatsheet](../robot/cheatsheet.md)).

**Breathing, and eyes that move.** Standing about, the duck breathes: the neck rises by 0.08 rad, the head
tips back as much, so that the camera keeps its aim, and the body by 6 mm. It rests 1 to 2.6 s between
breaths, longer when tired; the motion detector needs that stillness. Looking at a person who is not moving, it
looks at their face most of the time, at their feet for a second, or away for a moment, and cocks its head now
and then.

**A closer look.** About one time in three, on its way to smell an object, it stops 40 cm off, lights the
flashlight for 3 s and moves its head round the object. Then it walks up and smells it. The light goes off as soon
as the brain stops asking for it, also when the pad takes over. A board without a flashlight refuses,
and the duck looks without it.

**Who this duck is.** Two ducks do not behave the same: each has seven traits from 0 to 1, drawn once
from its own seed, the one its voice comes from (the SoC serial hashed, `DUCK_IDENTITY` in the
simulator), so a duck keeps its character through updates and reflashes. Traits are drawn between 0.1
and 0.9. At 0.5 a trait changes nothing, so an ordinary duck is the one this page describes; towards
0 or 1 it scales the odds and times below by up to about half or double. `autod` logs them at start
(`who this duck is`), and `[personality]` in the config sets any of them by hand (`autod` restarts to
take it).

| trait | what it shifts |
|---|---|
| sociable | how fast company runs out, how lonely it must be to call out and how often, how much company it still wants before walking over to somebody, how long it stays engaged, how soon it goes over again |
| playful | zoomies, dance and the ball in what it picks next, how long a ball game lasts, how often it fetches (never sooner than 30 s apart), running off with what it was given |
| curious | walking on and turning to explore rather than stopping, looking around, how often it smells objects and inspects them with the light, how soon it visits another duck again |
| energetic | how fast it tires and recovers, walking pace, how often and how long it naps |
| expressive | how often it quacks, how often a feeling turns into an emotion, and how close together |
| sweet | which emotion it picks: excited, laugh, yes and mmh at 1; angry, defiant, mock, impatient and no at 0 |
| cunning | how good it gets at the circle game in the end (§4 "The circle game") |

**What it likes.** From the same seed each duck loves one bright colour and cannot stand another (red,
orange, yellow, green, blue, purple or pink), and likes long things (a pen, at least twice as long as wide),
round ones (no more than 1.4) or does not mind. The colour is the object's own, from the pixels its shape is
read from (`colour` in `robot.state`'s `object` block, [object-position.md](object-position.md)). A thing scores
1 for the loved colour, -1 for the hated one, and half a point for the liked shape or against the other.
At 1 or more it loves it: it goes back to smell it after 20 s where an ordinary thing waits minutes, is
delighted when it has (excited, laugh, yes_fast), and fetches it as soon as the 30 s floor allows however
little it plays. At -1 or less it will not have it: no fetch, no smell, and a "no" when one turns up within
a metre. Held out to it, the same tastes decide (*Looking at what is held out*, below). `[personality]`
`loves`, `hates` and `likes` set them by hand.

**Ducks it has met.** While it is on its own the duck is on the air for other ducks (`[social]
presence`, [cheatsheet](../robot/cheatsheet.md), *The duck chorale*) and hears theirs: each duck by the
id its beacon carries, the same every day, with the signal's strength. It keeps who it met in
`/var/lib/robot/autod/ducks.json`: how many times, and how long together. A **meeting** is a duck heard
after 10 minutes apart, or for the first time; **gone** is 40 s unheard on top of the 20 s `robotd` waits,
since Bluetooth discovery is lossy. A **friend** is a duck met three times, or with 10 minutes together.

| | what it does |
|---|---|
| a duck it has never met | curious, and looks round for it |
| a duck met before | a yes or a contented mmh, and looks round |
| a friend arrives | delighted (excited, laugh, yes_fast) and quacks |
| a friend already around comes closer (signal up 10 dB in 10 s, past -72 dBm) | anticipation: yes_fast or excited |
| a friend that stayed a minute or more leaves | a sigh (sad) |

**Seen with the camera,** a duck is greeted the same way once it is seen clearly: the same duck in view
for 3 s, found by at least 8 of its ~12 looks in that time, and in the latest — the duck detector sees
ducks that are not there a look or two at a time. The camera cannot tell ducks apart, so it is greeted as
the nearest duck on the radio is (a friend warmly), and as a stranger when none is on the air; at most
every 2 minutes, and a radio greeting still waiting for that duck is dropped (`a duck seen clearly`).

When the feeling does not come (its odds, or one too lately) it chirps and looks round instead. A duck
arriving waits up to a minute for the duck to be free to greet it, the rest 10 s; a friend arriving
wakes it from a nap (not at night), and it says hello once standing. The journal names each one as it
is heard, asleep or not. A friend around is company of a kind: it gets lonely at half the
want. The journal says `a duck it has never met duck=138c`, `a friend is here`, `a duck has gone`. Signal
strength is a rough nearness — walls, bodies and antennas move it as much as distance — and the
thresholds are not yet measured with real ducks.

**Singing together.** Now and then ducks close together sit down and sing one piece of the chorale
([cheatsheet](../robot/cheatsheet.md), *The duck chorale*), which `[social] sing` allows while the duck
is on its own (unset: in autonomous mode; `false` never). **Starting** is rare: a duck seen clearly with
the camera in the last 30 s and one close on the radio (-65 dBm or stronger), not in its first 5 minutes,
then at most every 20 minutes (shorter for a sociable duck), on a roll of 0.3 once a minute while that
holds. **Joining** needs no camera: a duck close on the radio that would sing (`ducks[].willing`, API 92)
is joined at once, unless the duck sang in the last 3 minutes. Either way it sits, asks for the chorale
(`robot.chorale`), and `robotd`'s chorale elects a conductor and sings; the duck stands up when the piece
is over (the beat goes back to the next piece's count-in, or stops for 2 s), when nobody has sung after
30 s, or after 5 minutes whatever happens, and turns the chorale off — only its own. A song sung ends with
a laugh or a yes now and then. Not while holding something, sitting, busy or in the dark. The journal
says `singing with the duck close by`, `a duck close by wants to sing — joining`, `the song is over`.
The radio threshold is not yet measured with real ducks.

**Photos of what caught its eye.** Now and then the duck keeps a picture of a moment: another duck it
sees or stops to watch, somebody arriving after it had been alone a while, something landing in front of
it, a thing in its favourite colour it goes to smell. Six of those moments in ten, it waits 1.2 s for
its head to be on the thing, then takes the photo once it is standing still and not busy, letting the
moment go if 4 s pass first. Never in the dark, none in its first 3 minutes, and at most one every 10
minutes for a duck of middling curiosity: twice as often for the most curious, half as often for the
least. `autod` asks `nfcd` with `photo.snap`, which keeps the picture in the gallery marked as the
duck's ([nfc-tags.md](../robot/nfc-tags.md), *The photos*); without an `nfcd` it takes none.
The journal says `a photo of what caught its eye why=…`, and `nfcd`'s `the duck took a photo`.

**A light in the dark.** When it is dark the duck lights its way with the flashlight at a tenth. `mediad`
says how dark it is, in each `media.moved` (`camera_ms`): the camera's shutter time multiplied by its gain,
read every 5 s and only while somebody subscribes to `media.motion`, so on the duck's own only in
autonomous mode. A lit room reads about 10 ms, a dim one 80, a dark one 310 to 390 (measured on one beta,
16 December 2026). Over 290 for 15 s it lights up; under 60 for 15 s it puts the light out. In between it
keeps what it had: at 180 for 6 s it lit up in a home in the evening that was not that dark. Every 5 minutes
the reading goes in the journal (`how dark it is`), to tune this from real rooms. With its own light at a tenth the dark room still read 160 to 330; at a third and more it
read like the dim one, which is why it is kept low. Close to a wall its light can still read as day: dark again
within 20 s of putting it out, it waits four times longer the next time, up to 5 minutes. The light is off in a nap, and goes off with autonomous mode.

**Taking a gift.** A small object held out in front of the beak is taken. The decisions are
`kinematics::offer`'s, the ones `robotctl object-offer` runs (the [cheat sheet](../robot/cheatsheet.md)
has the gesture and its thresholds); here is what the duck does around them.

- **Only standing about, or surveying.** Not seated, not walking: a hand in front of a walking duck is
  an obstacle. The space in front of the beak must have been clear first. Nothing is taken before the
  beak has been measured shut on nothing for 0.6 s, which is what a grab is judged against.
- **Not a wall.** Something in front of the beak within 6 cm of a wall on the map is the wall. Lost in the map,
  or by a wall not on it yet, a wall can still pass for an offer.
- **The head keeps still** from the first sight of the hand, because the beak and the sensor are in it.
  Petting and quacks wait.
- **Three times in ten, it runs off with it.** It turns its back on the giver, for at most 3 s, then runs
  2.5 to 4 m with the wheee. A wall turns it about 70° toward the clearer side and it runs on, up to 8
  times. It puts the object down at the end, or where an edge, no progress in 4 s or 23 s of running
  stopped it, and smells it. It does not bring it to anybody: the giver is the nearest person.
- **Otherwise** it looks around with it for 5 s, then half the time puts it down there and smells it, half
  the time carries it to somebody, as it does what it fetched.
- **A thin object counts.** A gift is called lost when the beak reads shut to within half the offer's own
  margin, not at the fetch's wider `held_mouth_deg`.

**Looking at what is held out.** While a hand is within the head ToF's reach of the beak and an offer could
be taken, `autod` subscribes to `media.detect` with the object detector alone, 8 looks a second, and hangs up
when the hand goes: the detector costs nothing the rest of the time. It reads the colour and the shape from
the picture (`SeenObject::colour`, and the shape's two axes across the picture for how long it is for its
width), not from `robotd`'s object estimate, which places a thing on the floor and drops one held in the air.
What it saw in the last 4 s is judged as the beak would open, with the same score as a thing on the floor:

| held out | what it does |
|---|---|
| the colour it hates (-1 or less) | turned down every time: a no, defiant or mock most times, and it turns away |
| the colour it loves (1 or more) | always taken, a chirp, and always run off with |
| a shape it likes, colour neither | never turned down at random |
| a shape it does not like, colour neither | turned down three times as often as an ordinary offer |
| nothing the camera could name the colour of | an ordinary offer |

Not yet measured on a robot: whether the detector boxes a thing in a hand at all, and how far the hand
pulls its colour. The shape finder's own page says a hand holding the object can spoil the shape.

**Smelling an object.** One it does not fetch, too big or too soon after the last, is walked up to
and smelled: the ground pick, 0.17 m from the trunk, where the beak comes down. It stands still for a second
before it bends: straight out of a walk, a robot tipped over. At most one every 20 s,
the same spot not again for 3 minutes, and nothing the duck put down itself. It needs six looks, as a
fetch does, energy above 0.2, and no known edge next to it. Something in the way stops it on the spot
for up to 2.5 s before it gives up: a hand or a stray return is gone by then.

**Something lands in front of it.** An object that turns up on floor the camera had been on for 1.2 s,
the duck standing still, was put or thrown there (`something just landed there`). 85 times in 100 the
duck goes to it: a fetch if one is due and the object is fit for it, else it smells it, whatever it
smelled or left alone there before. An object the head merely turned onto does
not count, nor one seen in the last minute, nor what the duck itself just put down.

**Left behind on purpose:**

- **Held.** Pickup detection was shelved as unreliable.
- **Startle, and the curiosity glance built on the same per-bin change memory.** Neither worked
  well enough.
- **Preen**, and the seated preening in a nap. It did not read well.

**Body pose** carries Dance, and the body halves of Stretch, Ruffle and Petted. The velstand gait
takes body pose again, so `autod` sends it whenever a state poses, and once with `active: false`
when the state ends.

**Wander walks to goals.** A goal is picked in the brain's frame — the map's when there is one
(§6), odometry's otherwise — and walked to on odometry, which is smooth and good over a few metres.
The runtime's version, holding a random heading for a few seconds at a time, stayed within half a
metre of its start on a robot.

- **Picking a goal.** Each bout tries 16 directions at 1, 2 and 3 m. It takes the point whose
  straight path crosses the least-visited ground of the novelty grid, preferring far over near,
  with a small cost for turning.
- **Avoiding dead ends.** It avoids paths within 0.4 m of where an obstacle stopped the duck in the
  last five minutes, or where the ToF just saw less than 45 cm open, so the next goal is not behind
  the same wall.
- **Walking it.** The duck pivots first when the goal is more than 0.7 rad off its heading, or
  when it faces an edge (§5), steers as it walks, and slows inside 0.4 m.
- **Going round what is in the way.** Something within the stopping distance used to end the bout,
  and in a furnished office on a robot most bouts ended within 40 cm. Now the duck stands for 2.4 s
  and looks left and right. It takes the open way nearest to its goal's: 36 cm wide (it can turn on it), 45 cm deep past
  the beak, not toward an edge, and seen by the ToF during that look. It walks up to 70 cm along it,
  then heads for its goal again, four times a bout at most. With no such way, the next stop turns it
  away (§5) and ends the bout. Approach does the same. Edges are never gone round: they keep the rules
  of §5. With its goal more than 0.7 rad off its nose the duck only turns: what is ahead is not in its
  way, and does not bend the turn. (In the twin the gait often stands still at a pure turn, which
  ends bouts at 0 m after 8 s. Two recordings of a robot turning on the spot do not show it.)
- **Ending a bout.** A bout ends on arrival (0.25 m), after 8 s without getting 10 cm closer, or
  when the way to the goal sets off toward an edge (§5).
  A timer computed from distance and speed was wrong, because the gait does not walk as fast as it
  is asked to.
- **The bout log.** Every bout ends with one `wander bout over` line: distance covered against the
  goal's distance, metres walked and metres asked for, and seconds spent clear, aging, unseen and
  slowed by the obstacle gate. When a duck does not get far, that line says why.

**A forward command the gait will walk at.** The walking policy stands still at small commands,
with its label still saying `walk`. On the twin, a walking duck stops below about 0.12 m/s, and a
standing one does not start below 0.25. Everything that scales speed down (aging ToF data, closing
on an obstacle, arriving at a goal) used to land there. So `autod` never asks for less than
`MIN_WALK_VX` (0.15 m/s), and every start from a standstill gets 0.6 s at full speed.

**Speeds are the pad's.** Linear 0.3 m/s and angular 1.5 rad/s: `robotd_params::drive`, which
`padd`'s stick scaling defaults to as well. There is no separate autonomous speed knob.

**Smoothing.** `robotd` slews the head at `[control] head_alpha` for everyone. The brain's calm
glances are fine at that rate, but a 4.5 Hz feather shiver comes out at a third of its amplitude.
So `robot.head` takes an optional `alpha` for that one intent (v60). The brain sends its own
per-state rate, and every other client keeps the shared feel.

## 5. Obstacles

The runtime's avoidance was built when the ToF arrived at about 1 Hz over a bit-banged bus, and it
was unreliable. `autod/src/obstacle.rs` rebuilds it for the real 15 Hz:

1. **Pair each frame with the state nearest its `t_ns`**, not the latest one. The state carries
   head joints, gravity and odometry. `autod` keeps the last second of states.
2. **Statuses.** 255 means *observed clear*. A trusted status is a range. Anything else is
   *unknown*, never clear. The runtime counted only 5 and 9 as observed at all, so a dark target
   past about 30 cm (status 4 or 13) left bins uncovered, the summary went stale and the duck
   stalled. The trusted set is the theremin's (`[4, 5, 6, 9, 10, 12, 13]`), and step 4 is what
   keeps the extra noise out.
3. **Classify with `kinematics::tof::Reprojector`.** It is levelled by the IMU's gravity, at the
   odometry's trunk height. The runtime's floor rule used a fixed 0.12 m trunk height and no IMU,
   so a pitched trunk read the floor as a wall. The sensor reports the distance along its own axis,
   not along each beam (`Reprojector::measured`). Read along the beams, the floor is nearly 3 cm too
   high. On a DVT's open floor on 2026-12-16 that stopped the duck 11 % of the time and no walk got
   past 30 cm; corrected, 5 %. Hits higher than `MAX_HEIGHT_M` above the floor
   (0.35 m, above the duck) or farther than 1.5 m are dropped: the duck walks under tables.
   **A drop is in the way too.** A steep beam (at least 15° below the horizon) that comes back from
   more than 5 cm below the floor, plus 3 cm per metre it landed out, went over an edge: down a
   step. So did one that saw nothing at all (255) where it should have met the floor within
   `NO_RETURN_DROP_M` (0.6 m): off a table, the floor is too far below for a return, and within
   that reach a floor comes back. Past it, 255 is a far floor and stays clear. A drop zone counts
   only with a neighbouring zone that is one too, in the same frame: an edge crosses several
   zones, and one glinting zone stops nothing. Seen two frames running, it becomes a hit at floor
   height, at the furthest floor seen in front of it: a steeper beam of its column on the floor, or
   floor seen earlier on the same bearing within the last 0.5 m walked. With neither, and no drop
   already known up to its edge, the edge may be under the beak: in the path, the drop is kept at
   the sensor, which stops the duck until it has turned well away.
4. **Confirm before believing.** A hit counts only where there was one within 8 cm in 3 of the last 6
   frames, this one included: 0.13 s at 15 Hz. Two neighbours in one frame used to be enough, and on a
   DVT's clear floor stray returns did that often enough to end most walks. Lower than 6 cm it takes 5 of
   6: that is the floor read short, or an object the duck wants to walk up to. Replayed on two 3-minute
   recordings of 2026-12-16, separate stops went from 7 to 4 and from 19 to 13. A drop is confirmed by its
   neighbour and seen twice instead.
5. **Remember in the world.** Confirmed hits are stored in the odometry frame and re-expressed in
   the *current* body frame every tick, so a remembered chair leg keeps getting closer as the duck
   walks at it. A hit expires after `STALE_S` (1.5 s). It is not dropped just because a later
   frame failed to see it again, which was the runtime's "clear overwrites remembered" bug.
6. **Ask about a corridor, not a cone.** The question is whether the body will hit something:
   the nearest hit with `x > 0` and `|y|` under half the body width plus a margin, measured from
   the beak (`BEAK_M`), not from the trunk origin. Clear space to the left and to the right picks
   which way to steer.
7. **Freshness.** Fresh means the forward corridor was observed within `FRESH_S`, either by a
   trusted range or by a 255 that is not an edge (the head is not glancing away), with at least
   two of those beams steep enough to see a drop (step 3): a head held up past that stops the walk, a bob does not.
   The gate is the runtime's:

   | data ahead | result |
   |---|---|
   | fresh | full speed |
   | aging, under 1.5 s | half speed |
   | stale | stop advancing, keep turning |
   | hit under `REACT_M` (0.45 m) | slow down and steer away |
   | hit under `STOP_M` (0.15 m) | spin away |
   | three hard stops within the heat window | a boxed-in break-out spin |

**A drop stops it, and it goes back the way it came** (`going back the way it came`). It keeps the last
3 m it walked, in odometry's frame. It turns once, to the point of that trail 0.55 m away, and walks
there: the one floor it knows is there. Turning about at the edge instead, ending each wander at once
because the goal lay past the edge, let the drift of each turn carry it over. Only what the ToF sees on
the way stops it.

**With no way back, it goes out between the edges** (`going out between the edges`). With a trail too
short, or one that runs along an edge that stopped it, it goes 0.55 m through the middle of the widest gap
between the edges around it: straight away from a single one. An edge on that way is one more to choose by,
and it chooses again, four times in all. Then it stands where it is for 15 s (`no way out from this edge`).
It also goes clear this way before any walk, turn, zoomies or dance of its own with an edge within 45 cm,
and when a chase or a game comes back near one. Before this, a second drop on the way back emptied the
trail, and a duck left at the edge ended walk after walk there with a turn on the spot: that was every fall
in the twin.

**It does not turn on the spot beside an edge.** A turn slides: on the robot 3 cm/s, 5 cm a turn as a
rule and 24 cm at worst, over 69 turns. On a table (2026-12-16) it stopped for the edge as it should,
then turned about there until a foot went over. So the depth model also keeps the floor around the feet
for 60 s, in odometry's frame, by 4 cm cell: floor, where a steep beam saw it or the duck walked, or
none, where one went past it. The sensor sees no floor nearer than 35 cm with the head level, so an edge
is taken to be at the last floor seen short of a void, or 20 cm short of the void if that is further.
Then, for every turn the brain asks for:

- **Looking first** (`looking at the floor before turning`). Where the floor 32 cm out round the front
  was not seen, it stands and looks down, one side then the other, for 2.4 s. Once per spot.
- **Stepping clear** (`stepping clear first`). With an edge within 32 cm of the trunk it walks straight,
  at most 35 cm, until it is 38 cm off, and only then turns. Straight ahead over floor it sees, or
  **straight back, the one time it walks backwards on purpose**: nothing sees behind, so only over the
  floor it walked on in its last 20 s of walking (standing about does not age it), and not with a wall
  the map knows there. With nothing known behind and the edge in front, as when set down facing the top
  of the stairs, it steps back blind, once per spot, with no edge known behind and no wall there: as far
  as the tight turn below needs, 10 to 20 cm, and then that turn is allowed there. The edge ahead is
  certain, and a ledge behind it never saw is the risk taken.
- **One tight turn.** Where no step helps, as along an edge, a BackOff still turns toward its way out
  with 25 cm to spare.
- **Staying put.** With less, it stands 15 s before trying again, and calls, once a minute at most.
  Set down with edges all round, it waits to be moved.

Standing about, it turns only its head there: facing somebody is not worth a foot over the edge. Such an
edge also counts as one that stopped it, below, so a chase or a game beside it ends.

**It never steps toward an edge that stopped it.** The ToF only sees
ahead, and a turn in place drifts a few centimetres. So a duck that stops for a drop, turns, sees
floor and steps, then stops again, can work its way over the edge sideways. Where a drop stopped
the duck is remembered for 60 s, in odometry's frame. Within 45 cm of such a spot, and less than
75° off the way to it:

- **No step.** Not a wander's, not a turn's creep, not a brace's. Zoomies end, and do not start.
- **No goal.** A path that sets off that way is shut like one past a wall, and a wander whose goal
  lies that way gives it up. One that faces the spot with its goal elsewhere pivots to the goal
  first.

With such spots most of the way round the duck, as in a corner, the 75° narrows to as little as
57° (half the widest gap between them, less 14°), to leave the way straight out open. With less
than 115° between them anywhere there is no way out, and the duck takes no step until they are
forgotten; a new stop for a drop there starts its own 60 s. And any stop there, for a drop or a
wall, turns away from the side the spots are on, whatever the ToF says about the sides, unless
they lie straight ahead or behind, or as much to one side as the other. The 60 s are the brain's
clock, which stands still while the pad drives.

**Not getting anywhere, it backs off and turns away.** The ToF misses some things — a table or chair
leg, a wall met at a slant — and the duck then walks into them and pushes. So while it walks forward on
its own (wandering, sniffing, carrying, running off, zoomies; not a skill, not robotd driving), it
compares what it asks for with what the contact odometry says it walked, over the last 2.5 s, from a
second into the walk (the gait spinning up is slow by nature). Under 30 % of at least 10 cm asked is
stuck (`not getting anywhere — backing off and turning away`, with the ratio): it steps back up to
20 cm — only over ground this walk crossed, since nothing sees behind, and not to within turning room
of an edge — then turns away 90–150°, or 180° if stuck again within 30 s. With nothing crossed or an
edge behind it does not step back; it turns, or near an edge it stops and the edge rules above take
over. Under 45 % but not stuck is logged at most every 5 s (`walking slower than asked`), to tune
against: in the simulator a free walk at full speed covers 50–60 % of what it asks, and contact
odometry is legs and IMU, so feet that slip as they push read as walked.

**A pick-up forgets all of it**: edges, trail, remembered hits and the walk under way. Odometry does not
know where the duck was set down, and on a table it ran from an edge that was not there at the real
one.

**Nothing sees behind, so the duck must not go there.** The brain asks for a backward twist
only to step clear of an edge, above.
The robot backs up anyway: the walking policy drifts backwards when it turns in place (to be fixed
in the policy), autonomous soccer steps back to line up a kick, and the gait may step back to hold
a body pose that leans. Three things keep that off the walls, all needing the map's grid (§6) —
without it nothing knows what is behind, and backing up is only logged:

- **Turns creep forward by a wall.** With a wall the map knows (or a spot where the ToF stopped the
  duck) within 45 cm behind, and fresh clear floor ahead, a turn in place or a wander pivot walks
  forward at the slowest speed the gait walks at instead of pivoting on the spot.
- **No leaning by a wall.** Stretch and Dance are not picked with a wall within 40 cm behind.
- **Backing up is stopped.** Odometry's forward speed, smoothed over 0.4 s, below −4 cm/s is
  walking backwards. It is not measured while seated or while a skill runs, and starts again from
  zero after either: sitting down and standing up shift the trunk, which is not walking. Walking
  backwards is logged once per stretch with what was moving the robot (`walking backwards`, with
  the brain's state, its command, the body pose and the ball). With a wall within 35 cm behind,
  the duck braces: whatever it was doing ends (a chase or a ball game with it), the body pose is
  let go, and it steps forward for a second if the ToF shows clear floor ahead, or stands. Not during a fetch,
  which steps back to line up, nor for a push.

## 6. The map

`mapd`'s map does two things for the brain, and the brain does one for the map. `autod/src/map.rs`
holds the pure part; `main.rs` reads `map.stream` and fetches `map.grid`. With no `mapd`, or one
that is not mapping, none of this happens and the duck walks on odometry as it always has.

**The map is an offset, not a pose.** The brain keeps reading odometry at 50 Hz: it is smooth, and
it is what the obstacle model and the gait live in. `map.stream`'s pose (4 Hz, and jumping when a
stop is matched or a loop closes) is paired with the odometry sample of the same `t_ns` to give
where the odometry frame sits in the map. Everything the brain remembers — the novelty grid, where
the way was shut, the current goal — is kept in the **brain's frame**: the map's from the first fix
of the session, odometry's until then. At the first fix, what was kept in odometry's frame is
carried into the map's. A goal is converted back through the latest offset every tick, so a
correction moves the goal, never the duck's footing. Where drops stopped the duck (§5) stays in
odometry's frame for the same reason: that is footing.

**The duck makes stops worth mapping.** The map grows only where the robot stands still and looks
(`mapping-design.md` §2), and wider views match better. So with a map:

- **A wander bout that reaches its goal ends in a survey**: 4–6 s standing still, the head
  sweeping ±0.9 rad, level. The ToF's 45° wedge covers ~150° of the place.
- **Checked after a sit, one survey.** Standing up from a sit, `mapd` reports `sat` until a stop
  or two confirm the robot is where it sat: a carry while seated looks the same to it
  (`mapping-design.md` §4). `bumped` is the same nearby check. The brain answers both with one
  survey at its next change of state and otherwise carries on — a duck that sat by itself is not
  lost.
- **Lost, it stays put.** When `map.state` says lost for real (carried, fell, booted, or what it
  sees stopped matching), a walking duck stops into a survey, and from then on it alternates surveys with short turns in place — the
  stops the map's search needs, made where it lost itself rather than metres away. It walks again
  as soon as the map finds itself, or after 90 s regardless: a place the map never recognises
  becomes an island the map may join later, and the duck has a life to live. With an object in its
  beak it walks over to somebody it sees, which takes no map, and looks for somebody rather than
  surveying. Nothing else
  changes while lost — the laser, the ball, naps and petting carry on. The novelty grid is not
  written while lost, since where the robot is is exactly what is not known.

**Goals know the room.** Every 20 s while the map knows where the robot is, `autod` fetches the
grid at 10 cm. A goal whose straight path passes within 15 cm of a wall the map knows is shut, like
one behind a spot where the ToF stopped the duck; and a goal with unseen floor within 50 cm of it
scores better, one unit per share of unknown cells against the novelty grid's dwell. So the duck
explores where there is something to discover. The ToF's obstacle gate is unchanged: the map
chooses where to go, never whether the way ahead is clear.

**The novelty grid outlives a reboot.** Once it is in the map's frame, it is written to
`/var/lib/robot/autod/visits.json` every minute, and read back at start, faded by the time since at the
running rate (3 % per 30 s): yesterday's haunts are new again, the last hour's are not. It is merged
at the first fix, when the map's frame is known to be the same one.

## 7. What is not here yet

- **Drops the sensor cannot see.**
  - A very dark floor that gives no return within 0.6 m would read as an edge, and the duck
    would stop in front of it. The floors measured so far come back well inside that reach
    (`mapping-design.md` §1), and an edge the duck fails to see is worse than a stop it did not
    need. Not yet tried on a robot: what the long test runs are for.
  - A polished floor's mirror image of a wall comes back long, and below the floor: on such a floor
    the duck may stop for edges that are not there. Not yet tried on a robot.
- **An edge behind it that it never saw.** Nothing sees behind, so a duck set down with its back to an
  edge can still slide over it in a turn (§5). That needs the policy's drift fixed, or edges on the map.
- **An edge beside a chase or a game.** `robotd` turns the duck there, without the look down.
- **Going somewhere on purpose.** Planning a path on the grid around what the map knows — back to a
  favourite nap spot, to where the ball was last seen. Goals are still straight lines.
- **A wiped map leaves the saved novelty grid behind**, in a frame that no longer exists. It fades
  like any other memory; nothing yet notices the wipe.
- **The social and musical ideas.** See the holding pen; they land as inputs and states of this
  brain, not as modes beside it. Attention and company (§4) are the first of them. The duck
  looks at people and goes over to them; it does not yet remember faces, greet the first person of
  the day, or read where a sound came from.
- **Fetching for a reason.** Looking for objects on purpose, bringing one to another duck, or home
  to a nest once the map can be trusted to lead there.
- **A real arbitration layer in `robotd`.** That would let the app or a remote peer preempt as
  well (`architecture.md` §6). §3 is two cooperating clients, which is all that two local clients
  need.
