# `robotd` — the control loop

Status: draft · Date: 2026-08-20 · Owner: pierre

Implements the `robotd` row of [`architecture.md`](architecture.md) §1 and covers
[`roadmap.md`](../project/roadmap.md) M3. The prototype being absorbed is
[`apirrone/microduck_runtime`](https://github.com/apirrone/microduck_runtime), referred to
throughout as *the runtime*.

**Only the alpha variant, only the Radxa, only the v2 `imu_to_dxl` board.** v1/v1.5/v1.6, the
four other IMUs, the three cameras and the Pi are dropped, and every shipped policy is
`alpha_*`. The wheeled configuration survives as one params switch — `policy.mode = "roller"`
(§4.2) — because what it selects is a policy set and a tuning preset, not a hardware variant.

## 1. The shape of it

One process, one serial bus, one 50 Hz loop. The loop reads all sixteen devices on the bus in
a single transaction, decides fifteen joint targets, and writes them back. Everything else —
clients, health, telemetry — hangs off that loop without ever being able to block it.

### 1.1 The bus, and who owns the port

Fifteen servos and the `imu_to_dxl` board share one UART. There is no second bus and no
second port:

```text
                     robotd — control thread
                              │
                              │  duck_control::bus::DynamixelIo
                              │  serialport · TIOCEXCL
                              ▼
         /dev/ttyS2 · 1 Mbps · Dynamixel protocol v2
                              │
    ┌────────────┬────────────┴───────┬──────────────────┐
    │            │                    │                  │
  id 200       20–24                30–34             10–14
 imu_to_dxl   left leg        neck · head · mouth     right leg
  v2 board    5 servos             5 servos           5 servos
```

The IMU is `id 200` and is read in the *same* `sync_read` as the servos, because that is what
the hardware does: the v2 board sits on the Dynamixel bus and serves an on-chip SFLP
quaternion out of the same register block the servos answer at. One board, one code path, no
IMU abstraction. It is listed first in the id vector so it answers before the servo burst.

**One owner at a time; tty exclusivity alone does not enforce it.** `serialport` sets `TIOCEXCL`, which
turns a second *unprivileged* open into `EBUSY` — but `robotd.service` runs as root, because
motor control needs the character devices, and root is not stopped by that flag. The daemon
and standalone `init` therefore share an advisory lock, and other claimants are kept off the
port separately:

- **The control loop** owns it for as long as the daemon runs.
- **`robotd init`** opens the port itself, but must first take the daemon's endpoint lock.
  It holds that lock through the entire ramp: a running daemon refuses `init`, and an `init`
  already moving the robot refuses a daemon startup or another `init`. `robot.init` and
  `robot.relax` remain the IPC methods (§3.3) for a running daemon; standalone `init` is the
  escape hatch for a robot whose daemon is not running.
- **`serial-getty@ttyS2`** — Armbian runs a login console on UART2 by default, and an `agetty`
  holding the port makes every servo invisible to everything else. `scripts/setup-board.sh`
  masks the unit; `fuser -v /dev/ttyS2` naming `agetty` is how that was found, and it is still
  the command that answers "who has the bus".
- **The runtime**, at a coarser grain: it drives the same bus, so a board runs the runtime or
  `robotd` and never both, and the units say so with `Conflicts=` (§5.2).

**Socket ownership.** Both entry points acquire `<socket>.lock` (normally
`/run/robotd.sock.lock`) before publishing `/run/robotd/identity.json` or opening the bus.
The daemon also binds its listener before starting the control thread, and keeps the lock
through control-thread shutdown and socket cleanup. A refused duplicate must not overwrite
the owner's PID and build: `robotctl health` and updater startup checks read that identity.
For a listener left by an older daemon without a lock, the daemon's bind path removes only
an actual socket that refuses a bounded connection probe; live listeners and ambiguous paths
are preserved. Standalone `init` only locks and never binds or cleans up the socket.

**Never unlink the lock file, even at shutdown.** The kernel releases the advisory lock when
its file is closed or the process exits, including `SIGKILL`; the file itself stays in place.
Deleting and recreating it could leave contenders locking two different inodes under the same
name. File existence does not mean the lock is held. The lock is per `--socket`, so callers
using the same physical bus must use the same socket setting; separate endpoints remain useful
for independent fake daemons. Older binaries and other tools do not participate in this lock
and must still be stopped before standalone `init` takes over the bus.

### 1.2 Who talks to `robotd`

```text
   ┌──────────┐   robot.move / robot.head      ┌─────────────────────┐
   │  padd    │──(notifications, ≤50 Hz)──────►│                     │
   │ gamepad  │   robot.stop / robot.enable    │                     │
   └──────────┘───(requests, answered)────────►│                     │
                                               │   /run/robotd.sock  │
   ┌──────────┐   robot.subscribe              │   JSON-RPC 2.0      │
   │ robotctl │──────────────────────────────► │   NDJSON            │
   │ monitor  │◄──robot.state (decimated)──────│                     │
   └──────────┘                                │                     │
                                               │                     │
   ┌──────────┐   robot.health                 │                     │
   │ updaterd │──robot.safeToRestart──────────►│                     │
   │          │  robot.modelApi                └──────────┬──────────┘
   └──────────┘                                           │
        │                                                 │
        │ on_apply: systemctl restart robotd              │
        └─────────────────────────────────────────────────┘

   ┌ the two transports ────────────────────────┐
   │  mediad — WebRTC + JSON-RPC relay          │  phone, browser and LLM
   │  btd    — BLE, a subset of the same API    │  clients arrive through here
   └────────────────────────────────────────────┘
```

Every one of those speaks the same two vocabularies — intents in, state out — so `mediad`
**relays** frames rather than translating them (§3.1, §3.2). `updaterd` only ever asks
questions: nothing in the update path can command a motor.

### 1.3 The crate boundary

```text
duck-ipc-proto/  wire contract — serde only; no tokio, no http, no crypto
duck-control/    robot model · bus · IMU · RobotIo · obs · policy · safety
                 everything between reading the bus and writing it
                 no tokio, no sockets, no systemd
robotd/          the process: socket, JSON-RPC, systemd, health reporting
robotd-params/   the startup parameters: schema, defaults, validation (§4.2)
kinematics/      the MJCF model, forward kinematics, head and hand chains
odometry/        where the robot is, from foot contacts and the IMU
sounds/          the voice: synthesis, per-robot personality, the chorale's score
pet-detect/      the camera-side detector robotd polls, off the loop
robotctl/        CLI
padd/            gamepad → intents
updater/         engine + updaterd
```

Everything below `robotd/` in that list is a **library it drives**, not a service: no tokio
runtime of its own, no socket, nothing systemd starts. They are separate crates for the same
reason `duck-control` is — the compiler is what keeps daemon concerns out of them, and
`kinematics` in particular has two consumers (`odometry` and `robotd`'s head FK) that would
otherwise each grow a copy of the model.

`duck-control` holds everything between reading the bus and writing it; `robotd` is the
process around it. The compiler enforces that boundary, which is what stops daemon concerns
leaking into control code — and it means the crate can be lifted into its own repo later if
the runtime needs to consume it during the transition, without that being a rewrite.

`safety` holds the `RobotIo`, so the policy, the controller and every client can *propose*
targets and none of them can send one. That is the borrow checker, not a convention (§2.4).

### 1.4 The tick

50 Hz, one `tokio` task on its own runtime so IPC work cannot sit in front of it. Two bus
transactions per tick, plus a third once a second:

```text
read()          one fast sync_read · IMU board + 15 servos · regs 124–136   (§2.1)
decide          observation → policy → targets → clamp                 (§2.2–§2.4)
write()         one sync_write     · goal positions
publish         atomics always; a state frame only if someone subscribed     (§4.1)

every 1 s       slow_sensors()     · registers 144–146 · voltage + temperature (§2.1)

while subscribed, after write()   impact_guard() · register 66 · servos on the guard firmware (§2.1)
```

Where the data goes, once per period:

```text
  Dynamixel bus
       │  one fast sync_read: IMU board + 15 servos, one transaction
       ▼
   Sensors ──────────┬──────────────────────► safety.observe ──► fallen? (debounced)
   joints, IMU       │
                     ▼
              Observation::build  ◄──── Command ◄── gate(deadman) ◄── intent snapshot
                     │              (twist, head, body = nominal, mouth)
                     │  [f32; 61], or 65 for a mouth-family network
                     ▼
              Policy::infer ──── roulade > kick > ground pick > sit/rise >
                     │           stand (by |twist|, or forced) > walk
                     │  [f32; 14]   — mouth excluded; 15 with it for the mouth family
                     ▼
              home pose + scale × action ──► low-pass on head and legs
                     │
                     │  [f64; 15] proposed targets
                     ▼
        ╔═════════════════════════════════════════════╗
        ║  safety.apply   ← owns the only RobotIo      ║
        ║  · refuse non-finite                         ║
        ║  · clamp to actuator range                   ║
        ║  · no fall gate — the verdict only reports   ║
        ╚═════════════════════════════════════════════╝
                     │  sync_write goal positions
                     ▼
              Dynamixel bus
```

And the decisions around it, which the dataflow above does not show:

```text
  startup
    ├─ open the bus, waiting              an unpowered board is fixed with a switch,
    │                                     not by abandoning the loop
    ├─ Safety::new(io)                    safety takes the RobotIo; nothing else can write
    ├─ read() → hold = the pose the robot is already in    ── never move on start
    └─ policy
         disabled ─────────────► controller = None                    healthy
         loaded   ─────────────► controller = Some
         failed   ─────────────► controller = None + policy_error   unhealthy

  each tick
    read ─┬─ ok  ─► clear the consecutive-error count
          └─ err ─► count++, sensors = None   (the tick still runs)

    observe → fallen?     published; gates nothing

    driving = enabled ∧ policy loaded ∧ sensors this tick ∧ ¬limp-fall

    edges ─┬─ started driving ──► controller.reset()
           │                      else a stale last action, or a filter anchored to
           │                      where the robot was a minute ago, shows up as a lurch
           └─ stopped driving ──► hold = current pose, captured once
                                  re-reading each tick would sag under gravity

    driving ─┬─ limp-fall ─► the sequence's own targets and gain    (§2.4.1)
             ├─ yes ──────► step() → targets, gain, the active net's name
             └─ no  ──────► targets = hold, default gain, "held"

    safety.apply(targets, hold, gain)

    publish ─┬─ atomics            always      → robot.health, safeToRestart
             └─ state frame        only if subscribed   → robot.state
```

The four conditions on `driving` are each load-bearing. `sensors this tick` is the non-obvious
one: a read that failed leaves nothing to build an observation from, and inventing one would
feed the policy a robot that does not exist. `¬limp-fall` is the one that is not a refusal —
while the limp-fall sequence owns the robot (§2.4.1) the policy is deliberately not driving,
and the targets come from the sequence instead.

The loop stays a `tokio` task with `interval`. It is not being made real-time (§5.4). One
change from the runtime is worth naming: **`MissedTickBehavior::Skip`**. `Burst` fires the
backlog back to back and stacks motor commands on top of each other. `Delay` is wrong in a
less obvious way — it schedules the next tick at *now + period* after each one, so every
wakeup latency is added to the period instead of being absorbed, and the loop drifts slower
than its own configured rate. `Skip` keeps the original schedule and drops missed ticks, which
is what a control loop wants. Moving perception out to `mediad` removed most of what competed
with the loop for free.

### 1.5 The invariants

Five properties everything else is arranged around. Each is enforced somewhere, not merely
intended:

1. **Nothing above `safety` can write to a motor.** It owns the only `RobotIo`; the borrow
   checker is the enforcement (§2.4).
2. **`robotd` never moves the robot because a process started.** An update restart leaves a
   standing robot standing (§3.3).
3. **The control loop never waits on a client.** Intents are atomic loads, telemetry is
   drop-on-lag (§4.1).
4. **Health is published, never asked for.** A wedged loop reports itself unhealthy rather
   than hanging the caller (§3.4).
5. **Only what a release can be blamed for may reach the health verdict.** Battery and
   temperature are description, never a rollback input (§3.4).

## 2. The control path

### 2.1 The bus layer and `RobotIo`

A thin layer over `rustypot`: open, one combined fast `sync_read`, `sync_write` goal positions,
torque enable, gains, the slow sensor read, and the startup register check. Written fresh
rather than lifted, but **the numbers are borrowed from the runtime**, each with a comment
saying so:

- `RAD_PER_SEC_PER_COUNT = 0.229 × 2π/60`, and the position count↔radian conversion.
- The EEPROM registers from `check_and_fix_config`, asserted *and corrected* at startup:
  `return_delay_time=0`, `baud_rate=3`, `pwm_slope=255`, `shutdown=52`. The first is
  load-bearing — at the XL330 default of 250 that is 500 µs of turnaround per device, so
  sixteen devices cost ~8 ms per tick, 40% of the budget. A servo that was factory-reset or
  swapped in arrives at 250, so the check is what removes a whole class of "why is it slow on
  this robot". `shutdown = 52` is `0b110100` — overload, electrical shock, overheating — with
  the input-voltage bit **clear**, where the factory's 53 sets it. That bit is what clears
  torque once the supply passes the servo's `Max Voltage Limit`, which nothing here writes and
  which therefore stays at its default 7.0 V. A charged 2S pack sits above that, so the clear
  bit is what lets this bus run the pack's range across a servo rated to 6.0 V. Read as
  "latches on input-voltage faults" it says the opposite of what it does. Alongside them,
  `homing_offset` is −512 on the knees (13, 23) and 0 everywhere else, the values from the
  runtime's `setup_motor_rpi.py` flashing rig. Every pose and policy assumes the knees carry that
  offset, and a servo straight from the box does not. And `current_limit = 1000` mA, against the
  factory's 1750, with Goal Current written alongside because position control caps at Goal
  Current, which takes Current Limit only at boot. A servo refuses an EEPROM write with torque on,
  which is how a standing robot is when an update restarts `robotd`, so then the check says so
  and leaves the write to the next start rather than cutting torque or holding the loop off.
- **A swapped-in servo is adopted, not configured by hand.** A new XL330 answers as ID 1 at
  57 600 baud, and neither is used on this bus. So before the register check, `open_bus` pings
  the fifteen expected IDs; if *exactly one* is silent, it looks for ID 1 — first at 1 Mbps,
  then by reopening the port at 57 600 — writes it the missing ID and then the bus's baud rate,
  reopens at 1 Mbps, runs the same register check on it, and reboots it. The reboot is what
  clears the hardware-error alert the flash leaves set, which would otherwise hold torque off
  until someone pulled the battery. A complete bus pays fifteen pings for this and nothing
  else — the 57 600 probe never runs unless a servo is missing. Two missing servos are left
  alone: there is no telling which one a fresh servo replaces, and the journal says so.
- The position P gain is written with I and D at **zero**, the runtime's `--ki`/`--kd`
  defaults. These are RAM registers, so a power cycle restores the servo's factory values, and
  the factory D is not zero: left in place it damps the servo's internal PID and the robot runs
  measurably softer at the *same* kP. Not a tuning choice anyone made, so it is pinned rather
  than exposed.

**Two bus transactions per tick, and a third once a second.** The tick reads a contiguous
block at 124–136 (pwm, current, velocity, position). Voltage and temperature sit at 144–146,
eight bytes past its end, with twelve bytes of trajectory registers nothing wants in between —
so they are sampled together once a second in their own transaction (~1 ms) rather than
widening the tick's read to 22 bytes per servo at 50 Hz. The sampling interval is the same
window the achieved rate is measured over, so one clock drives both.

**The impact guard's state is a fourth read, and only while someone records.** ROBOTIS's impact
guard firmwares (`firmware_version` 3, 4) brake a servo that hits something and hold it softly,
which is what keeps gear teeth whole; their register 66 says which of armed, braking or holding each
servo is in. That is a transaction of its own (~1 ms), so it is read only on ticks with a
`robot.state` subscriber, after the goal positions are written — the read→decide→write path is the
same with or without it — and only from a robot where at least one servo runs that firmware. The
firmware is read once a start with the vet book's identity read, and every servo on another one is
named in the journal and published as `null`. The guard's own settings are EEPROM on that firmware
(40–43 and 56–59), asserted by the same startup check as the registers above. `bus.impact_guard`
is off by default, until it is understood why the stress test robot on it fell on its own far more
often than any other (2026-11-09); on, it writes the six `bus.impact_guard_*` settings, by default
what a microduck walks with (a short brake on fast
arrivals, no hold, a stronger speed taper: ROBOTIS's factory values made a walking robot fall), or
with `bus.impact_guard = false` a deceleration no impact reaches, a hold current the motor never
draws and no speed taper — the factory firmware with only Current Limit. V4 adds Impact Guard
Enable (67, RAM), off after every power-up and with it the whole guard, and off there writes no
settings: the switch does it, so the toggle cannot leave stale settings behind. The torque-on write
sets it to what `bus.impact_guard` asks first; that one moment follows every way a servo can lose
RAM (power-up, reboot, a latched error), each of which leaves it limp, and a servo still stiff after
a `robotd` restart takes the write too. New settings are written with torque off and run from the
next torque on, without a reboot: on V3, each restart's hold current and taper showed in the very
next walk on lavandiere (2026-11-05); on V4, the gear bench's first shot after the write ran them.

**Goal PWM can follow the battery.** With `bus.battery_voltage_based_pwm_limit` on (off by
default), every 10 s the loop writes Goal PWM (100, RAM) on every servo at `6 V / battery EMA`
out of 885, the factory PWM Limit: 648 (73 %) on a full 8.2 V pack, 856 at 6.2 V, 885 below
6 V. The motor then sees ~6 V whatever the charge (`duck_control::model::goal_pwm_for`). It is
Goal PWM and not PWM Limit (36, EEPROM) because PWM Limit reaches Goal PWM only at boot. It is
rewritten even when unchanged, and the first apply after a servo reboot writes it again. Off
writes 885 once at startup: Goal PWM survives a `robotd` restart, so without that a cap from an
earlier run would stay in place. While on, `robot.health` carries the last value as `goal_pwm`, and `robotctl
monitor` shows it beside the battery.

Voltage is averaged across the servos: all fifteen sit on one pack, so a single reading is the
same measurement with more noise, and a device answering zero is filtered out rather than
averaged in as if the pack were half flat. Temperature is *not* averaged — the caller gets
every joint and reports the hottest one **by name**, because a knee holding a squat runs far
above the mouth and a mean over fifteen servos hides the one approaching its overheat
shutdown.

A silent servo does not produce a short answer: `rustypot`'s `sync_read` waits for every id and
fails the whole transaction if one does not reply. So both reads are all-or-nothing, and the
caller keeps its previous sample rather than treating one miss as news.

**Every sync read is a fast sync read** (protocol 2.0 instruction 0x8A), enabled once on the
controller so the tick's combined read, the slow read and the startup position read all use it
without naming it. The instruction packet is a plain sync read's; what changes is the answer.
Instead of sixteen status packets, each with its ten-byte protocol 2.0 header and each preceded
by that device's turnaround, the devices append their blocks to **one** status packet from the
broadcast id. The bus turns around once per tick rather than sixteen times, which is the same
cost `return_delay_time = 0` above exists to hold down — the register check still matters,
because every other transaction on this bus is an ordinary one that pays it per device.

It is the same all-or-nothing shape, for a new reason: the blocks arrive in one packet, so a
device whose firmware does not implement 0x8A simply does not answer and the read times out
rather than coming back short. **XL330 firmware must be v46 or newer**, and the `imu_to_dxl`
board — `id 200`, the first block in the tick's read — has to implement it too.

That is firmware, not software, and it is the one thing on this bus the daemon cannot talk its
way out of — so it is `bus.fast_sync_read`, **on by default**, rather than a constant. Off, every
sync read is a plain one and the robot behaves exactly as it did before the instruction was used
at all; `open_bus` says so once in the journal, because otherwise a robot running the slow path
is indistinguishable from a slow robot.

The default is the brave one because getting it wrong is unambiguous rather than subtle. A device
that does not implement 0x8A does not answer at all, so *every* read times out — not some of them
returning something plausible. The loop reports bus drops from its first tick, `min_achieved_hz`
(§3.4) sees an unhealthy robot, and a release that turned this on against firmware that cannot do
it rolls itself back. A robot that predates the firmware needs one key set, once, by whoever
notices; there is no version negotiation here and no probe at startup, because a device that does
not answer looks exactly like one that is unpowered and a probe would have to tell those apart
before it could say anything useful.

**Board temperature is a third source, and not on the bus at all.** The hottest of the SoC's
thermal zones, read from `sysfs` in the same once-a-second sample (`robotd/src/soc.rs`). It
lives in `robotd` rather than `duck-control` because it is a property of the Linux board, not
of the robot — which is also why it keeps answering when the motor bus does not, and that is
precisely when it earns its place: a board cooking behind a blocked vent and a robot with dead
servos are the same symptom until you can see both numbers. The maximum across zones rather
than one zone by name, so a board that wires its sensors differently cannot silently omit the
one that was climbing.

**And what the heat is costing, which the temperature does not say.** The same sample reads the
clock ceiling — `scaling_max_freq` against `cpuinfo_max_freq` — and the cpufreq cooling device's
state. A Radxa Zero 3 at 95 °C is not merely warm: the thermal governor has already pinned it to
408 MHz of 1800, under a quarter of the CPU the gaits were tuned on, and a duck walking badly on
a hot board is walking badly *because of that*. The temperature alone reads as a robot somebody
should keep an eye on; the pair says the robot is already impaired.

Both readings, because either alone is half an answer. The cooling state names heat as the cause
but is an index into a frequency table, so "6 of 6" says nothing about what was lost; the ceiling
is what was lost but can also be a userspace policy. The worst cluster and the deepest cpufreq
cooler win, for the same reason the hottest zone does — a big.LITTLE board throttles its big
cores first, and reporting `policy0` there would show a board running freely while the cores the
loop is on are halved.

**IMU staleness is tracked, permanently.** "The read succeeded but the board handed back the
same sample" feeds dead orientation to the policy, is invisible unless someone counts it, and
is known to happen. The bus layer remembers the last block, counts identical successors, and
says so in the journal once a run is long enough to mean something — half a second, the same
span the SFLP decoder waits before it will call the chip's output a measurement. Warning on the
first repeated block is what teaches everyone to ignore the message; past the threshold it is
rate-limited, because a board that has stopped refreshing produces one per tick and 50 Hz of
identical warnings evicts the journal.

The seam:

```rust
trait RobotIo {
    fn read(&mut self) -> Result<Sensors>;                 // joints + IMU, one transaction
    fn write(&mut self, targets: &JointTargets) -> Result<()>;
    fn set_gain(&mut self, kp: u16) -> Result<()>;         // one write per joint, not per tick
    fn set_torque(&mut self, on: bool) -> Result<()>;      // idem
    fn slow_sensors(&mut self) -> Result<SlowSensors>;     // voltage + per-joint temperature
    fn imu_stale(&self) -> ImuStale;                       // defaulted
    fn imu_ready(&self) -> bool;                           // defaulted
}
```

`set_gain` and `set_torque` are one transaction *per joint*, which is why neither is a
per-tick call and why bring-up is a state machine rather than a flag the loop keeps applying
(§3.3). Two inherent methods sit outside the trait because only `init` uses them:
`present_positions` (a lighter read, used once at startup to adopt the pose the robot is
already in) and `interpolate_to` (a blocking linear ramp — deliberately blocking, since
nothing else should be talking to the bus while it runs).

Two implementations: `DynamixelIo` and `FakeIo` (scripted samples, optionally frozen or
failing on demand). `FakeIo` is what the test suite runs against, and it is why `cargo test`
needs no hardware, no network and no Docker.

**Neither is `cfg`-gated off macOS.** The gate was meant to keep `serialport` out of a
laptop's dependency tree, but `rustypot` and `serialport` both build cleanly there, so it
bought nothing and cost the ability to type-check the bus layer without a board — which is
exactly the code most likely to be edited by someone who does not have one. Only the entry
points that open a real port are gated, so a Mac build still refuses to pretend it has a
robot: `robotd --fake` is the laptop path, and it must be asked for explicitly rather than
fallen back to.

### 2.2 One observation builder, two families

Every policy on robots before 2026-12 is `obs[1,61] → actions[1,14]` — verified across walking,
standing, ground pick, ball kick and sit. That is the **legacy** family:

```
[ gyro(3) | projected_gravity(3) | joint_pos(14) | joint_vel(14) | last_action(14) | command(13) ]
                                                                    command = vel(3) + head(4) + body(6)
```

Joints exclude the mouth throughout; actions map back into 15 motor slots with index 9 left at
home, and the loop drives the mouth servo itself. The 51/54D legacy, 49D wheeled and 85D tracking
layouts go away with the variants.

The **mouth** family (2026-12, `microduck_rl`'s `layout.py`) is `obs[1,65] → actions[1,15]`: no
joint skipped, joint order = `JOINT_NAMES` (mouth at 9), and one slot after the command.

```
index   width
0..3      3   gyro                                   — as legacy
3..6      3   projected gravity                      — as legacy
6..21    15   joint_pos − home, all 15 (mouth at 15)
21..36   15   joint_vel, all 15 (mouth at 30)
36..51   15   last_action, all 15 (mouth at 45)
51..64   13   command — the legacy 48..61 block, moved
64        1   mouth command: target, rad from home (home = 0), clamped to −5°..+30°; closed by default
```

Its action 9 is home + scale × action like any other joint — but whether it reaches the servo is
a separate claim, below.

**The family is read off the network's own shape** at load — `(61, 14)` or `(65, 15)`, anything
else refused, a mix like `(65, 14)` included — and kept per network, so a legacy walk and a
mouth-family skill can be loaded side by side and every tick builds the layout of the network
about to run (`duck_control::obs::Family`). No config says which is which.

**Who writes the mouth servo is declared, not read off the shape.** The shape says the network
observes the mouth and has an output for it; whether the robot uses that output is the export's
claim, the ONNX metadata key `mouth` (`duck_control::obs::MouthOwner`):

| `mouth` | the servo gets | the network |
| --- | --- | --- |
| absent, or `robot` | the loop's mouth target, exactly as under a legacy network | observes the target as its mouth command; its action 9 is discarded |
| `policy` | the network's action 9 | is commanded through `obs[64]` and tracks it itself |

Absent is every export to date, `velstand_prod` included. Letting the network track the command
itself put its own lag and overshoot between a quack and the beak, and moved the beak on
its own while walking; a network has to be trained for that job, and say so, before it gets it.
`policy` on a network with no mouth output, or any other value, is refused at load.

**A mouth the network does not own is still observed honestly.** The command it sees is the target
the loop writes, and the last action fed back for the mouth is that target over the action scale,
not the network's discarded action 9 — the observation a network tracking its command perfectly
would get, which is inside what it trained on. Pinning the command closed while the loop opened
the beak would not be: command, joint and last action would disagree, which no training episode
shows it.

**The mouth has one source either way.** Whatever moves the mouth — a chorale that is up, a
theremin that is up, `robot.mouth` (the pad's triggers, `autod`'s quack, an emotion's keyframes), the
idle yawn, in that precedence — makes one target each tick. Unless the network owns the mouth, the
loop writes it to the servo, exactly as before. It is also the next tick's mouth command (20 ms
stale, like the chorale's head sway); under a network that owns the mouth that command is the
only way it reaches the servo, through the network's action 9, and the loop does not touch the
mouth. A swap between networks changes who applies the target, never the target. Nobody asking — every opening at 0, which is what a pad sends with its
triggers let go — is **closed**, −5°, under both families: past shut on purpose, so the beak
squeezes what it holds. One-shot skills and the ground pick get the live mouth command too —
every mouth-family env trains on a random one, and a pick has to close on what it reaches for —
while their head and body stay zero-padded. When the policy is not driving (held, homing, picked
up), the loop drives the mouth directly whatever the family.

The command block, which was the only part in doubt, is settled — read out of the prototype's
`control_step` rather than guessed:

```text
48..51   vx, vy, vyaw
51..55   neck_pitch, head_pitch, head_yaw, head_roll
55..57   body x, y      — hardcoded zero, unbound in training
57..60   body z, roll, pitch
60       body yaw       — hardcoded zero, unbound in training
```

Three things about it are individually plausible and wrong:

1. **All-zero body is the nominal encoding**, not a placeholder — x, y and yaw are literally
   hardcoded zero as "unbound", and z/roll/pitch are zero unless body-pose mode is active.
2. **Head targets ride in the command and are not added on top of the policy output.** The
   prototype does both in different modes and gates the post-hoc addition behind
   `if !new_cmd_obs`, commented "head\_offsets are a COMMAND fed via the obs vector instead —
   don't double-add it here". Doing both bends the head twice.
3. **The body block is ordered `z, roll, pitch`** — not `z, pitch, roll`. Swapping the last
   two tilts the robot sideways when asked to lean forward.

### 2.3 The policy

Shaped like the runtime's, deliberately. `robotd/src/control.rs` holds the priority chain and
every numeric default from `control_step`, which it replaces:

```text
skill windows ← advance / expire (roulade window, kick timer, ground-pick phase, sit↔stand rise)
command       ← the caller's smoothed command, re-encoded for the active skill
net           ← roulade > kick > ground pick > sit/rise > stand-by-magnitude (or forced) > walk
action        ← ONNX
targets       ← home pose + action_scale × action
filters       ← first-order low-pass on head and legs
```

Two subtleties of the prototype are worth naming because they are easy to "fix" by accident.
**A kick window runs at standing tuning** — the kick's observation carries an all-zero command
and the standing transition fires on exactly that, so a kick runs at `standing_action_scale`
and the softened standing gain. Kept, because the kicks were tuned against it. **The sitstand
*rise* also runs at the standing gain** (its command is all-zero) while the *sit* does not (its
posture flag makes the twist magnitude 1). Same mechanism, same reason. One deliberate
divergence: the prototype tracks the standing action scale by saving and restoring
`action_scale` across transitions, which can leave a stale value behind after a sit→stand cycle
until the next walk; here scale and gain are recomputed from the active state every tick.

**One move at a time, and none from the seat.** A ground pick, a skill, a sit or a rise is
refused while any other is in flight — including the glide down into the seat — and only
standing up — and a seated skill, below — is accepted from a seated robot. The one request a running skill takes is one for
itself when it chains, which is the button being held. This is a second divergence: the
prototype let a pick preempt a kick's tail and a roulade roll out of a kick or the seat, each a
network handed a pose it was not trained from.

**Each skill starts only from the pose it was trained from: its `entry_pose`.** Standing — the
default, and every skill before there was a choice — is refused from the seat, which is the rule
above. Seated is the mirror: a policy trained *from* the seat, like the MicroDock's scoot that
shuffles on its seat from the pose `alpha_sitstand` sits in, is refused standing, rising and on
the glide down, and starts only from a settled seat. Nothing about the seat changes while it runs
— the skill outranks the sitstand network, and when its window ends the seat is still the seat, so
the sitstand network holds it again and standing up is still the sit toggle's. It runs at the
seat's tuning — scale 1.0 and full gain, what the sitstand network holds the seat at — unless it
sets its own: the standing-tuning heuristic (`|twist| ≤ 0.05` means standing gain) is about a
robot on its feet, and in the seat it made the scoot's stiffness depend on the speed typed and
jump at both hand-overs. The pose comes from
the manifest ([`policy-manifest.md`](../policy-manifest.md) owns the field), or `robotctl policy
add --entry-pose`, and is written to the skill's `[[policy.skill]]` entry. A value this build does
not know reads as standing rather than refusing the file.

`robot.do` refuses a move in the wrong pose at the door, with the loop's reason, rather than
answering "queued" for a loop that drops it into the debug log. **Both ask one rule**,
`control::pose_blocks`, of one state: the loop publishes where it is in the sit↔stand cycle —
standing, gliding down, seated, rising — as a byte each tick, and the door reads it. The glide
down and the rise were exactly where a bool used to say "queued" for a request the loop then
dropped. What is left is one queue hop: a `sit_toggle` and a move sent back to back, before the
loop has ticked in between — 20 ms, not two seconds.

**A roller does not sit when asked.** The seat is the sitstand network's, trained on feet, and on
wheels the robot cannot take it. `robot.do sit_toggle` on a standing roller is refused at the door
in those words, and the controller refuses it too, for what does not come through `robot.do` — an
emotion that sits. A roller that is somehow seated may still stand up. The shutdown and rest sits
are not asked through `sit_toggle` and are unchanged.

The seat survives a deliberate stop and nothing else. Disabling the policy ends the move in
flight and, on a seated robot, holds the seat where it is rather than sending the standing home
pose, which a sitting robot can only reach by going over backwards; `robot.init` on a seated
robot holds it too. A relax or a servo reboot forgets the seat and every move with it, so the
next bring-up starts from a standing robot's state, as after a boot.

**The robot is looked at twice** (`robotd/src/posture.rs`). When torque comes on, a robot that
reads seated ramps to the seat — the sitstand policy's own trained SIT keyframe — instead of
straight-legged to the standing home pose, which pulls it out of the seat and over backwards.
And once per enable, before the policy takes over, because the ramp is open-loop: a robot that
started folded can end it standing, sat back on its seat or on its back. That second look is
taken even over a seat the controller already believes in. A seated verdict then runs the same
sequence as a rise while the robot drives — the sitstand network holds the seat for its settle
time, then rises — with its previous action and low-pass seeded from the held seat rather than
zeroed: rising on the first tick, cold, from a seat the network had not chosen, went visibly
worse than the same rise mid-session. The verdict comes from the trunk's height above the feet — the
feet sites through the kinematic model, turned into the world by the IMU — and the trunk's tilt.
Seated, the sitstand network rises first; standing, lying down (tilt past 45°) or in between,
the gait takes over as it always has. The check picks how the policy starts, never whether: a
Start is the person deciding the robot should drive. The
height is the signal because the joint angles are not: three recorded seats with little in common
joint by joint all read 15–39 % of standing height.

Policy files come from paths in the params file, defaulting into the release directory — so a
normal update carries the policy trained against the binary, and a dev points a path at their
own `.onnx` and iterates without cutting a release.

*Which* file fills a slot — the release's copy, a component from the Hub, or something a dev
dropped on the board — is [`policy-channel-design.md`](policy-channel-design.md)'s, along with
the commands that change it and what happens when a load fails. This section owns what a policy
is and how it is validated and run, and stops there.

Everything is validated at **load**, not at inference: observation width, action count, and
whether ONNX Runtime is present at all. Every net must be 61-input, 14-output or 65-input,
15-output (§2.2), checked at load rather than discovered mid-stride. The runtime also ships a 51-D
family using the legacy 3-value command; those load only under its `--new-cmd-obs=false` path,
and `robotd` refuses them naming the widths it accepts. A warm-up inference runs before the loop
starts, which both pays the first-call cost off the hot path — where it would look identical to
a missed deadline — and proves the dylib resolved.

**`ort` panics when ONNX Runtime is missing.** It `expect`s inside `setup_api`, on a lazy path
reachable from any API call, so it cannot be caught as an error. Left alone that killed the
control thread: no tick ever landed and health reported "the loop has not completed a cycle"
forever, so the daemon looked wedged rather than naming the cause — worse than the crashloop
this design rejected. `policy::ensure_runtime` therefore probes for the dylib with the same
loader and search rule `ort` uses, before `ort` is touched, so a missing library becomes an
ordinary error.

**`policy.enabled` separates "no policy wanted" from "policy broken".** The first is healthy
and is the right configuration for bench updater testing; the second is unhealthy, so the
updater rolls the release back. Collapsing them would either make a bench robot look broken or
let an unusable bundle pass the gate. `robotd --no-policy` sets it, and the gate tests use it,
since neither CI nor a laptop has ONNX Runtime installed.

ONNX Runtime is a **board prerequisite**, installed by `scripts/install.sh`, not shipped in the
release. It changes far less often than the daemon, and ~20 MB in every artifact would enlarge
every update for nothing. The trade is that a board missing it installs and starts fine and
then cannot walk — which is why health reports the searched path.

`robotd` and `mediad` load it as `libonnxruntime.so.1` (`ORT_DYLIB_PATH` in their units), not as
`ort`'s default bare `libonnxruntime.so`, which is a development symlink an OS image does not
ship. On an OS image the runtime is a package, and `/usr/lib/libonnxruntime.version` names its
version, as `librknnrt.version` does for the NPU runtime; `hooks/preinstall` reads that first and
falls back to resolving `/usr/local/lib/libonnxruntime.so` on a board set up by script. An image
whose stamp is below the floor is refused with a message naming the OS update, since the hook can
neither replace the image's package nor download on an image without `curl`.

Not done, and deliberately: pre-binding the ONNX input/output tensors. The current path
allocates a 61- or 65-float vector per inference, ~244 bytes at 50 Hz. Worth measuring on the board
before optimising.

**Carried over from the runtime because it works** — head and leg low-pass filters, action
scale, voltage-adaptive scaling, the standing-transition gain change. These are tunables
(§4.2), not decisions to revisit. The low-pass alphas in particular are the values the alpha
policies are *trained* with, so they must match training or transfer degrades. The rule is not
to regress what already runs.

### 2.4 Safety

`safety` owns the only `RobotIo` write handle. No policy and no client has one, so nothing
above it *can* command a motor — the invariant is structural rather than remembered. Same
argument the updater makes about its recovery path: code that only runs once something has
already gone wrong is the code most likely to be quietly broken, so make the broken state
unrepresentable instead.

Two rules, unconditional:

- **Non-finite refusal.** A `NaN` target is not clamped, it is refused outright.
- **Range clamp.** Targets are held inside the actuator's travel, every tick, whatever the
  policy asked. This is the *actuator's* range, not a per-joint anatomical limit — it catches
  `NaN`, an absurd action scale and a garbage tensor; it will not stop a joint being driven
  somewhere mechanically unwise (§9.3).

Plus a deadman on the command: if intents stop arriving, the velocity goes to zero. **Stop is
not limp**, and the distinction matters — losing comms makes the robot *stand still*, because
standing is the safe state for a biped; losing balance is a different event, and this layer
does not answer it.

**The fall verdict is a report, not a rule.** It is computed every tick — projected gravity in
the trunk frame, debounced 0.2 s so a firm footfall is not a fall — and published, and it
**gates nothing**: a fallen robot is enabled, init'd, driven and sent skills exactly like an
upright one. That is deliberate. Being on the floor is precisely when someone needs those
calls to work, and a robot that yields the moment gravity misreads a lean is a robot that
keeps sitting down while someone handles it. It is also what lets the answer to a fall live
above this layer with no exemption to special-case: earlier revisions had a `fall_limp` gate
and a `fall_recover` auto-stand-up here, and both were removed, because a safety rule that
recovery has to bypass in order to work is not one.

#### 2.4.1 Falling is a third event

The fall verdict above answers "is the robot down". That is the right question for reporting
a robot lying on its side, and the wrong one for softening a landing: gravity past
`fall_gravity_z` held for 200 ms *is* the robot on the floor, and the window worth acting in
has closed by then.

So `limp_fall` (on by default; with the default velstand gait and no standing network, the
hand-back is to velstand at zero command) runs a second, separate detector — `duck_control::fall` — on the rate rather than the position. Projected gravity
rotates with the trunk, so `ġ = −ω × g` is exact and comes straight from the gyro in the same
12-byte IMU block; extrapolating it over ~0.3 s says where gravity is heading. It fires when
the robot is already tilted (≈26°), still tipping over rather than recovering, and predicted
past the fall threshold — debounced three ticks. Differentiating the SFLP quaternion instead
would add the filter's lag to the one number whose whole value is being early.

It is armed only from standing: the robot must have been inside the tilt gate for
`limp_fall_arm_ms` (200 ms), and firing disarms it until the robot has stood again. A fall
happens to a robot that was up. Without the arm, the limp pose after a fall forwards leaves the
robot on its front at ~58° — a hair short of `fall_gravity_z`, so not `fallen` — and the slow
sag as the policy takes over is tilted, tipping and predicted past the threshold: limp, pose,
hand back, limp again, until the fall verdict happened to latch.

What it buys is not the landing itself but the stand-up after it. The standing policy gets a
still robot in a known posture up cleanly and a thrashing one up only after several attempts
at walking gain against the floor, which is where the load on the motors comes from. So the
sequence takes the fall away from the policy: limp at `gain_limp` following the joints down,
wait for the gyro to go quiet, ramp back to the standing pose over ~1 s, hand over. The
hand-back is nothing more than that — the twist has been held at zero throughout, so command
magnitude selects the standing network, and that is the stand-up.

A stand-up can still stall: from the back the policy sometimes gets half-way and holds a pose
it never gets out of, and the human cure is Start twice — policy off, home pose, policy on. The
daemon does that itself. Whenever the policy takes the robot (this hand-back, or an enable on the
floor) it has `limp_fall_standup_ms` (3 s) to have it up — inside the tilt gate for
`limp_fall_arm_ms`, the predictor's own arming test. If not, the sequence's pose ramp puts it
back into the standing pose and hands over again, up to `limp_fall_standup_retries` (3) times in
a row. A disable, a skill or a sit drops the watch. Out of retries, the robot is parked: stiff at
the home pose with the policy off — `driving` false (§1.4), as for a pick-up — until it has been
upright and still for `limp_fall_standup_resume_ms` (1 s), which is somebody standing it on its
feet and letting go, and then the policy takes it back. Start twice also ends the park.

Roller mode gets up with the walking gait. The roller network was never trained to stand up, and
handing it a robot on the floor is a risk to the robot; velstand gets a robot on wheels up as it
gets one on feet. So with `[policy] roller_getup` (on by default) the roller's standing slot holds
`roller_stand_up.onnx` — a frozen copy of `velstand.onnx`, so a walking retrain does not change
how a roller gets up — reserved: command magnitude never selects it and body pose never reaches it. The
hand-back after the landing — or an enable on a robot lying down — runs it at a zero command, the
client's twist, head and body withheld, at the walking mode's action scale and full gain, under the
same stand-up watch, retries and park as walking. "Up" is held for a second rather than
`limp_fall_arm_ms`, because on a roller it switches networks: the roller network takes the robot
back, with the client's command, only once the stand-up has finished. With `roller_getup` off the
sequence parks straight after the landing, and the watch does not run.

**Playing dead** (`robot.do play_dead`, `play_dead.rs`) is a fall the robot makes itself, and uses the
end of the same sequence. A quick crouch (0.10 s) and a throw of the hips and ankles (0.15 s) tip it over
backwards; past the balance point the legs go soft for the landing, then it lies feet up for 7 s, legs
still but for one kick, while the client keeps the head and the beak. Then the pose ramp, the hand-back
and the stand-up watch above, as after any fall. The throw was searched in simulation from the
stances the walking policy really holds, for the lightest knock on the head: under 10 N against about
55 N for an ordinary backwards fall. If it has not tipped within 1.5 s, or did not land on its back, it
goes straight to the ramp. It needs `limp_fall`, and is refused on rollers, on the floor, picked up,
parked, or busy with something else. The robot cannot see behind it: whoever asks looks for the edge of
the table first, as `autod` does. The vet book counts it as a skill, not a fall.

It runs off the policy's path by construction: `driving` is false for the whole sequence
(§1.4), so the targets come from the sequence rather than the controller, and they reach the
motors through `apply` like anything else — no exemption, no back door. Nothing in `safety`
needs telling, precisely because the verdict gates nothing: the pose ramp moves a robot lying
on the floor like any other tick.

The tuning is the feature, and it is asymmetric: a false positive is a fall the robot
*caused*, which is worse than the stiff landing it was trying to avoid. The defaults sit
deliberately on the late side.

#### 2.4.2 Being held is a fourth

A policy has no idea its feet have left the floor. Picked up mid-walk, it keeps stepping, and the
legs thrash in the hand until somebody presses Start — which is also the only way to get a robot
that will hold still to be carried. `[pickup]` (on by default) notices instead: a small classifier,
`duck_control::pickup`, reads the last second of what the loop already reads — gyro, projected
gravity, joint positions and velocities, the target it commanded the tick before — and scores how
likely it is that a hand is carrying the robot. Over 0.8 for 100 ms pauses the policy; under 0.35
for 80 ms, once the pause is 300 ms old, hands it back.

Paused is `driving` false (§1.4), like the limp-fall: the controller is not stepped, the targets
come from the pause, and they reach the motors through `apply` with no exemption. The pause ramps
from the policy's last target to a **pause pose** over 300 ms at the policy gain, and resuming is
the ordinary rising edge of `driving`, so the controller is reset on the way back in. The pose is not
home: home at walking gain is a balanced pose only for a policy that keeps balancing it, and in
simulation a robot holding it on the floor tips past 40° within a second or two. The pause pose is
the walking policy's own mean standing stance, which tips far more slowly and is the stance the
policy expects to wake up in. That is also why resuming is the fast side of the band: a robot set
down while paused is holding a fixed pose on the floor, and the sooner the policy has it back the
less often it tips (in simulation, 3 % of set-downs at a 0.18 s median resume, 12 % at 0.30 s).

It watches only the walking and standing networks in walk mode. A skill, a sit, the limp-fall, a
disable or the shutdown sit owns the robot outright; any of them ends a pause and empties the
window, and the next verdict waits for a full second of fresh history — the model was only shown
complete windows, and one padded at startup paused a simulated robot a tenth of a second after
boot. Roller mode is watched while `[pickup] roller` is on (the default): the model has never
seen wheels, so on a roller it is a trial — it may pause a robot rolling normally or miss
one lifted. A roller pause holds home, the roller's own stance, rather than the walking pause
pose.

The model is trained entirely in simulation, in `microduck_rl` (`pickup/`, `scripts/pickup_*.py`):
the deployed velstand walks, stands and falls under the training randomisation while a simulated
hand — a mocap body welded softly to the trunk or the head — lifts, carries, holds it at any
orientation including upside down, spins it, shakes it, sets it down and drops it. (The first
model's hand only gripped the trunk and only passed through large tilts; on the robot it missed a
duck lifted by the head and resumed when the duck was turned 180°.) The feature layout, the pause pose and the hysteresis timings
are fixed there, which is why they are constants in `duck_control::pickup` and only the two
thresholds are params: changing the rest here without retraining is the silent kind of wrong. The
row carries servo current, but the shipped model drops it before its first layer — in simulation
it separated held from standing far better than it does on a real robot. On the board the classifier
costs a few tenths of a millisecond a tick (`cargo run --release -p duck-control --example
pickup-bench` measures it there, next to a policy inference). The file ships in the release
(`models/pickup_detector.onnx`), because its input is this loop's own layout and a model from
another release is the wrong shape in a way no load check sees.

Off means off: no model is opened and nothing is scored or recorded. A model that will not load is
a warning rather than unhealthy, and a detector that errors mid-run lets go of any pause and starts
over — it must never be what strands a robot paused.

A spent pack is the other thing that moves the robot without being asked: with
`safety.battery_empty_shutdown` (on by default), reaching the empty floor on the smoothed
voltage sits the robot down and powers the board off. The EMA moves over ~10 s, so a load sag
cannot trip it — reaching 6.6 V requires a genuinely empty pack.

### 2.5 The robot model

Rust consts for alpha only: 15 joints, Dynamixel IDs `20–24 / 30–34 / 10–14`, names,
`DEFAULT_POSITION`, and the actuator range. Same tables as the runtime's `motor.rs`, minus the
three dead variants. There is exactly one robot; a second revision can be a second table.

Two of those tables are load-bearing beyond their own crate. `JOINT_NAMES` comes *from*
`duck-ipc-proto`, because the wire indexes `joints` and `targets` positionally and the two
orders cannot be allowed to drift — a `const` assertion makes "cannot" true. And
`DEFAULT_POSITION` must match `HOME_FRAME` in the training env: a policy observes joint
positions *relative* to the home pose, so a discrepancy here is a constant offset on 14
observation slots.

## 3. The API

### 3.1 Intents in

Two vocabularies — intents in, state out — and JSON-RPC's two message families map onto them
exactly:

```jsonc
// continuous: notifications, no id, no reply, last-writer-wins
{"jsonrpc":"2.0","method":"robot.move","params":{"vx":0.2,"vy":0.0,"vyaw":0.4}}
{"jsonrpc":"2.0","method":"robot.head","params":{"neck_pitch":0.35,"head_pitch":0.35,
                                                 "head_yaw":0.0,"head_roll":0.0}}

// discrete: requests, answered
{"jsonrpc":"2.0","id":7,"method":"robot.stop"}
{"jsonrpc":"2.0","id":8,"method":"robot.enable","params":{"on":true}}
```

Everything is radians, trunk frame, right-handed, signs fixed in the protocol definition. The
runtime carries `--laser-track-yaw-sign`, `--laser-track-pitch-sign`, `--laser-fk-pitch-sign`,
`--laser-fk-neck-sign` and `--imu-z-rotation-deg` because that convention was never written
down and each consumer rediscovered it empirically. Writing it into the protocol deletes the
category.

At 50 Hz, continuous intents as notifications means no response traffic. When they later
travel over WebRTC, notifications route to the unreliable `teleop` channel and requests to the
reliable `control` one — which is what `architecture.md` §5.2 asks for, falling out of the
message family rather than a rule anyone has to remember.

**Twist and head are separate slots on purpose.** A single combined slot would need
read-modify-write to update one field, and two clients — a gamepad driving the body and
something else driving the head — would silently lose each other's updates. Separate slots
make each one single-writer in practice, so last-writer-wins means what it says. Every slot is
stamped, because the loop's real question is never "what is the value" but "how old is it";
that is what the deadman reads.

`look` (gaze direction) is deferred; both gaze forms will be exposed, and arbitration between
them is last-writer-wins with no blending.

### 3.2 State out

One stream, subscribable, decimated per subscriber. It must report what was **refused**, not
just what happened — a teleop UI showing the stick forward and the robot still, with no
explanation, is unusable, and safety clamps things constantly:

```jsonc
{"method":"robot.state","params":{
  "t":1234.567,
  "move":{"requested":[0.4,0,0],"applied":[0.15,0,0],"limited_by":["max_velocity"]},
  "policy":"walk", "safety":{"fallen":false,"limp":false},
  "loop":{"hz":49.8,"missed":0},
  "battery":{"volts":7.62,"percent":64}
}}
```

**Battery carries both volts and percent**, here and in `robot.health`. The mapping — 6.6 V
empty, 8.2 V full under load, an NP-F550 — lives in `duck_control::model::battery_percent` and
travels already applied. The prototype sent volts only and the app re-derived the percentage
from constants of its own, which is how the same pack shows two different numbers on two
screens. A client drawing a battery pill should not have to know which pack this robot ships
with. There is no fuel gauge: the measurement is the servos' own supply voltage (§2.1), so it
sags under load and recovers at rest.

**The span is a statement about the rail, and it holds because the rail *is* the pack** — the
servos are fed the 2S battery, not a regulated 5 V, which is why the span runs from 6.6 to
8.2 V across a servo whose own rating is 3.7–6.0 V. That does not make the two disagree: the
servo's `Max Voltage Limit` is not written by anything here (§2.1), and the `shutdown` mask
clears the input-voltage bit that would otherwise latch torque off above it, so a charged pack
runs. A servo on a bench supply is answering the same question about a different rail — 5 V
lands under 6.6 V and maps to 0%, which is the mapping working as defined rather than a fault
to chase. Regulation would be a different robot, and these constants move with it.

Same payload for `robotctl monitor` and, later, the app. This is what replaces the runtime's
180-byte frame on 9870, the JPEG stream on 9871, the UDP command socket on 9872, the maploc
ports on 9874/9875 and the web hub's `/state.json`. Adding a field today means editing four
places that can silently disagree; here it means one struct, and older clients ignore what they
do not know.

`robot.subscribe` turns a connection into a stream; the loop publishes into a bounded broadcast
and never waits on a subscriber, so a slow client gets a gap rather than applying backpressure
— the rule the updater already uses for progress. Decimation is server-side and per-subscriber,
so a 10 Hz dashboard genuinely costs the robot less than a 50 Hz digital twin.

**The acknowledgement names the policy.** `robot.subscribe` answers with `SubscribeResult`:
which networks this process was configured with, by file name, plus a sentence when nothing is
driving — disabled in params, or wanted and unloadable. That belongs in the handshake rather
than the frame because it cannot change while the process lives, and `policy` on the frame
answers a different question: which net drove *this tick*. Two releases with different gaits
both report `walk`, and "which network is this?" is the first thing anyone comparing them asks.
Putting it on the frame instead would allocate two strings per tick on the control thread for
an answer that never differs.

Two details that are easy to get wrong. **Nothing is assembled when nobody is subscribed** —
which is the normal state of a robot — because building a frame allocates on the thread that
should not be visiting the allocator without reason. And the limit names are **spelled out for
the wire** rather than derived from the Rust enum, so renaming a variant cannot silently break
a client branching on `limited_by`.

### 3.3 Bring-up: `enable`, `init`, `relax`

**`robotd` never moves the robot on its own.** On start it reads current positions, adopts them
as targets, and does not touch torque. Dynamixels hold their last commanded goal while the
process is dead, so a restart leaves the pose unchanged and there is no gap — the robot stands
through an update without noticing. Interpolating to the default pose on start would make every
update restart move a standing robot: a fall risk, and a confounder when the thing under test
is the updater.

`robot.enable` used to flip a flag and nothing else. Torque came from `robotd init`, a separate
subcommand that opens the motor bus itself — so it needed the daemon stopped, it appeared in no
documentation, and pressing Start on a fresh robot did nothing visible: the policy ran, the loop
wrote positions, and the servos ignored them. So the loop has a bring-up state, and an explicit
`robot.enable` is what advances it:

```
Limp ──enable (policy loaded, a fresh sample)──▶ Homing (torque on, 2 s ramp) ──▶ Ready ──▶ policy drives
```

**The invariant the old rule protected is unchanged: nothing here happens because a process
started.** A `robotd` restarted by an update finds `Limp`, asks for no torque, and leaves a
standing robot standing — `a_restart_asks_for_no_torque` asserts exactly that, on the absence of
any write rather than on a write of `false`. What changed is that "never touch torque" was a
broader rule than the property it was defending, and it put a manual step in front of every
drive.

Two conditions gate the bring-up, each for its own reason:

- **A loaded policy.** `enable` means "enable the policy"; powering the joints to run one that
  is disabled or would not load would stand a robot up on a broken release and then hold it.
- **A fresh sample.** The ramp starts from where the joints are. Starting from a position nobody
  read is the lurch the ramp exists to avoid.

**Being down is not one of them.** An earlier revision refused there, back when `apply` held a
fallen robot at limp gain and a ramp would have been writing a stand-up that could not happen;
it went when the verdict stopped gating anything (§2.4). Start on a robot lying on the floor is
exactly how someone asks it to stand back up — the ramp runs like any other, and the standing
policy takes it from there.

Torque is *not* dropped when the policy is disabled again: the robot holds its pose, which is
what "a standing robot stays standing" means on this side too.

`robot.init` and `robot.relax` are the same two transitions, asked for directly — because "stand
up" and "let go" are decisions of their own, and until now the first was a subcommand that opens
the motor bus itself (§1.1) and the second did not exist at all. Both are served by `robotd`, so
neither needs the daemon stopped and neither can write to the bus while the control loop is doing
the same. `init` deliberately needs no policy: standing up is reasonable to ask of a robot with no
walking network, and it is what makes the bring-up testable at all, since CI has no ONNX Runtime.

They arrive as a *request* the loop takes once per tick rather than a flag it keeps applying: one
`set_torque` is a bus transaction per joint, so a level would put sixteen writes into every tick.
The later request replaces an unread earlier one — asked to stand up and then to let go within
20 ms, the second is what was meant. And `relax` clears `enabled`, or the next tick would see a
robot that was asked to drive and stand it straight back up.

Neither is reachable over BLE. A phone button that drops the robot on the floor is not one to
offer, and standing up moves every joint at once, which wants whoever asked to be looking at the
robot.

### 3.4 Health, and what may reach the verdict

| method | answer |
|---|---|
| `robot.health` | **the loop is meeting its deadline** — from achieved rate and missed-deadline count — plus a description of the robot the verdict never consults: loop, bus, IMU, battery, servo and board temperature, and the board's clock ceiling |
| `robot.safeToRestart` | false while the robot is moving, or a fetch, walk to a place, skill or scripted move runs |
| `robot.modelApi` | constant |

Health is computed by the IPC side from atomics the loop publishes — a last-tick timestamp plus
counters — never by asking the loop. That is what lets a *wedged* loop report itself unhealthy
instead of hanging the caller.

A loop running at 60% of target is alive, answers every request, and is badly broken. Making that
distinction real is why the control loop was built before anything that walks (§5.1).

**What may and may not reach the verdict.** `healthy` and `degraded` are the update system's
inputs, so only conditions a *release* can be blamed for may set them — that is what `degraded`
already exists to enforce for an unpowered bench board. Everything else on the answer is a
**description**, and no automatic decision may read it: battery, motor and board temperature, the
clock ceiling, and the loop/bus/IMU counters. Gating on the battery would mean a robot updated on
a low pack rolls the release back, then judges its replacement on the same low pack, and cannot be
updated at all until someone works out why. Motor temperature would do the same on a hot
afternoon, and a throttled clock on a robot that had got warm once — which is the strongest case
of the three, since the release that would fix the heat is the one the gate would refuse to
keep.

**A run of failed reads could be either, so the loop asks the bus which.** A servo unplugged
mid-run fails every sync read exactly as a release with a broken read path does, and only the
second is something a rollback fixes. So once the run reaches `max_consecutive_errors`, and every
few seconds while it lasts, the loop pings each servo and the IMU board. If any of them is silent,
the verdict is degraded and names them, which is what the same robot gets on its next boot. If
every one answers, or the ping itself fails, it stays unhealthy. Without the ping round, the
verdict for the same hardware depended on whether it was unplugged before or after `robotd`
started.

**Why they travel together anyway.** One method, because the question arrives once: a robot
behaving oddly gets asked "what is going on", and a verdict without the numbers behind it just
starts a second round of questions. The loop section carries the very figures the verdict was
computed from, so `unhealthy: control loop at 43.9 Hz` can be read next to `missed = 0` — which
distinguishes a loop being woken late from a loop doing too much, and those have different fixes.
`robotctl health` adds the software half from `updaterd` and prints both.

`safeToRestart` is false while the policy is enabled and the robot is moving: restarting motor
control mid-stride is how a robot falls over (`updater-design.md` §7.2). It is also false, naming
it, while a fetch, a walk to a place, a skill or a scripted move (sit, stand, ground pick) runs —
published by the loop every tick (`Busy`). `updaterd` asks it before restarting this daemon and
before asking it to reload onto models it refreshed in the background, so neither sends a robot
home mid-task. Standing or sitting still is safe.

### 3.5 Maintenance is a separate namespace

`init`, emergency torque-off, calibration and raw joint writes are not intents. They live in their
own namespace so the relay's per-transport allow-list can keep them off remote transports.
Signaling gating decides *who connects*; it does not say a teleoperator is also a mechanic — and
`update.*` reaching a DataChannel would mean a remote peer can trigger a rollback.

## 4. Around the loop

### 4.1 The loop reads snapshots, never waits

Intents and params are published by IPC threads and read by the loop as a single atomic load.
Nothing can apply backpressure to the loop and no request enters it synchronously. Telemetry goes
out through a bounded broadcast where a slow subscriber gets a gap — the pattern the updater's IPC
layer already uses and documents.

```text
   IPC tasks (tokio, multi-thread)        control thread (own runtime, 50 Hz)
   ═══════════════════════════════        ═══════════════════════════════════

     robot.move  ──► ┌────────────┐
     robot.head  ──► │intent slots│ ──atomic load, once per tick──►  read
                     │ twist│head │
                     └────────────┘
                     ArcSwap, stamped

     robot.init  ──► ┌────────────┐
     robot.relax ──► │power req.  │ ──taken once per tick──────────►  bring-up
     skills      ──► │skill flags │
                     └────────────┘
                     last request wins

     robot.health ◄── ┌──────────┐ ◄────────── publish ───────────  atomics
     safeToRestart    │ atomics  │              ticks, hz, missed,
                      └──────────┘              fallen, moving

     robot.state  ◄── ┌──────────┐ ◄─── send, only if subscribed ──  frame
                      │broadcast │
                      └──────────┘
                      bounded, drop-on-lag
```

**No channel runs the other way.** Health is *published*, never asked for, which is what lets a
wedged loop report itself unhealthy instead of hanging the caller.

The skill flags are booleans rather than a queue: within one 20 ms tick a second press of the same
button means nothing extra, while two *different* requests both deserve to be seen — which a
single last-writer slot would lose.

### 4.2 Params

A TOML file read at startup and, for the most part, **not watched**. It lives outside
`releases/<ver>/` so it survives update *and* rollback, next to the updater's own config at
`/etc/robot/robotd.toml`.

Two parts of it are watched, and both are exceptions earned by what a restart would cost rather
than steps towards watching the whole file. Whichever pad daemon runs — `padd`, or `netpadd`
for the pad over UDP — stats the file once a second and re-reads the controller sections
(`[pad]`, `[pad_imu_head_control]`, `[pad_drive]`, `[pad_axes]`, `[pad_head]`, `[pad_body]` and
`[pad_roller]`) when the mtime moves: a binding is changed from a phone, and restarting the
daemon to apply it would drop the pad session and let `robotd`'s deadman zero a walking robot.
Both read them through `pad-map`'s `Config::reload`, so the two cannot map a pad differently.
The sections are replaced together after validation; a failed live read keeps the mapping in
use. At startup, a missing or invalid file uses the built-in defaults.

`[pad_axes]` selects logical gilrs axes (`left_x`, `left_y`, `right_x`, `right_y`, `none`) for
robot commands, separately for `drive`, `head`, `head_drive` and `body_pose`. Each binding has
`source`, `invert` and a nonnegative `gain`; omitted fields inherit the mode's shipped binding,
including its sign. Values below `deadzone` are zeroed without rescaling the remaining travel,
then inverted, multiplied by gain, clamped to ±1, and scaled to physical command limits.
`none` or gain zero disables a binding. Limits live in `[pad_drive]` (walking m/s and rad/s),
`[pad_roller]` (the same on wheels), `[pad_head]` (per-joint radians) and `[pad_body]` (height metres
and tilt radians). Defaults reproduce the previous commands, including asymmetric crouch and
roller push/brake. These are requested commands, not actuator limits or guarantees that a policy
can reach the requested pose.

D-pad mode selection and Start/Select holds remain fixed. With IMU head control active,
`head_drive` uses the `drive` stick bindings while tilt drives the head through `[pad_head]` limits.
Smoothing remains in `robotd`'s `[control]` settings, with one pad-only addition: the head
sticks go through `[pad_head] expo`, a response curve that spends the stick's centre on fine
movements, and `max_speed`, a cap in rad/s on how fast they move the head target — a full snap
glides at that speed rather than jumping and then crawling in on `head_alpha`. Neither applies to
the IMU head. `--deadzone` and `--max-head`, on either
daemon, override the corresponding file settings for bench use.

`robotd` re-reads `[policy]` — all of it but `mode` and `enabled` — when asked to, which is how
`robotctl policy add` lands a skill without taking motor control away from a standing robot.
Re-reading `[safety]` or `[control]` under a running loop is a different and much larger promise,
and it is still not made. `robotctl configure` knows which of the three answers a key wants, and
a key that says nothing fails a test in `robotctl`.

Belonging to the board rather than the release is what makes a hand-edited policy path stick: the
defaults point inside `releases/<ver>/`, so an ordinary update keeps a policy alongside the
binaries trained against it, and deleting the override goes back to that. The file may be absent
entirely — an unprovisioned board comes up on the built-in defaults rather than refusing to start,
which is far easier to diagnose remotely than a daemon that will not run. The corollary, learned
the hard way: an *uncommented* value is frozen on that board forever while releases move on, which
is how a fleet ended up standing at kP 120 while the release default said 160.

Roughly ten values, not 142: control rate, gains, action scale, low-pass alphas, max velocities,
deadman timeout, policy paths and the update-gate thresholds. The flag explosion in the runtime was
mostly variants, dead skills and dead sensors, all of which are gone.

One switch is coarser than the rest. `policy.mode` — `walk` or `roller` — selects which policies
load *and* the tuning defaults, so every unset field resolves per mode and moving a robot onto
wheels is one line plus a restart. It is a preset, not a variant: the roller line is the
prototype's, rebased on the alpha defaults.

### 4.3 The gamepad is a client

`padd` reads `gilrs` and sends intents over `robotd`'s socket. Its own crate, so a gamepad stack
stays out of `robotctl` — the tool that has to work on a broken robot.

One socket hop, tens of microseconds. What it buys: the input path used by the app, the SDK and any
remote client is the one a developer exercises every day, so it cannot quietly rot. For dev,
`ssh -L /tmp/robotd.sock:/run/robotd.sock` gives pad-on-laptop, robot-on-board with no code.

On the robot it is `padd.service`, running from boot and driving whatever pad connects — safe with
no pad, because it sends nothing and the deadman holds the robot. It stays **unprivileged**, which
is the load-bearing part of "the gamepad is a client": its `input` and `robot` group membership is
all it has. Pairing a pad therefore belongs to `configd` (`architecture.md` §1), not here — bonding
a device needs root and BlueZ, and a `padd` holding either would no longer be exercising the API
the app will use.

### 4.4 Odometry, on the sample the loop already took

`odometry::Odometry::alpha()` is stepped once per tick from the joint positions and the IMU
quaternion the loop has just read, and its estimate goes out on the state stream as
`odom: { position, yaw }`. `robotctl monitor` draws it as a path map under the 3D view.

**Contact-based**, ported from the prototype runtime: one sole corner is the ground anchor, the
trunk's world pose follows from it by forward kinematics through the `kinematics` crate's model,
and the anchor moves when another corner drops below it — so a step never makes the estimate jump.
Heading is the IMU's integrated yaw, so the world frame is wherever the robot was looking at boot.
There is no magnetometer and nothing corrects drift; this is relative motion, and every consumer
has to treat it that way.

It costs the loop two chain evaluations per tick and no extra bus traffic, which is why it runs at
the loop's own rate rather than the prototype's separate 100 Hz. That cost is the reason the
"no odometry" decision in §7 was reversed rather than re-argued: the objection was never the
arithmetic, it was that nothing read the answer.

The anchor points are the sides of the final-CAD sole, the same sixteen-point set the footstep
policy's training uses (`odometry/src/anchors.rs`, generated from microduck_rl's
`odom_anchor_sets.json`; a test pins the copy to that file). They are not a tuning: training and
runtime have to agree on which point of a rolling foot is "the ground", or a touchdown here is not
a touchdown there.

**While a footstep walk drives, "lowest" is judged against the floor**, which is not where the IMU
says it is. A production robot standing with both soles flat can read several degrees of roll, from
the IMU's mounting or a sloped floor, and 3° over the width of the stance is about 5 mm between two
feet at one height. The foot reading low then keeps the anchor through any step that lifts it less,
and the walk starts late or stalls. So the odometry learns the tilt that puts both soles at one
height, and turns the vertical by it for that comparison only (`odometry/src/level.rs`). It learns
while the walking or standing policy has the robot with nothing asking it to move, over half a
second in which the legs and the attitude hold still, and is frozen the rest of the time. A tilt
over 8° teaches nothing, and neither does one the soles' own lean does not share to within 3°: that
is a lifted foot. Two feet levelled this way tie, so the other one takes the support only once it
is 0.3 mm lower (`FOOT_MARGIN`). A slope is learnt in the trunk's axes, so a robot that turns on one
is wrong until it next stands still.

**Under every other policy the rule is the plain one, bit for bit** (`odometry::Driver`, and a test
holds it to that), and so is the attitude `odom` is computed with and the gravity the policies
observe, always. `[policy] footsteps_level_feet = false` is the plain rule for footsteps too.

#### 4.4.1 Footsteps: walking to a place

Walk mode only: `[policy] footstep_control`, on by default. On, `robotd` loads a
**footstep policy** and the **FootstepNet planner** beside the walking set — from
`policy.footsteps` / `policy.footstep_planner`, or with those unset from the Hub repo
`pollen-robotics/microduck-footsteps-v2` in the policy library, which `updaterd` keeps at the
repo's newest commit (`robotd_params::FOLLOWED_MODELS`, `Engine::refresh_library_models`). A pair
that is missing or does not load is a robot that walks as before and says so in the journal: the
networks arrive after an install, and must not cost a robot its gait meanwhile. When they arrive
`updaterd` asks for a reload, and a footstep goal refused for want of them asks for one too
(`footsteps_arrived` in `main.rs`). Installing them is [`footsteps.md`](../robot/footsteps.md).

**The policy is the walking policy's family, with one slot re-read.** 65 observations in, 15
actions out, layout `mouth-v1`; head, body and mouth slots are the live commands, as for walking.
Where the walking policy reads a velocity, this one reads the swing foot's **target pose**
`(dx, dy, dyaw)` in the support sole's frame — exactly what microduck_rl's `infer_policy.py
--footsteps` writes there. A footstep policy of the older 61 → 14 family is refused at load.
Its actions are applied whole and unfiltered: `action_scale` and `legs_lowpass` are the walking
policy's and do not apply (`footsteps_action_scale`, `footsteps_legs_lowpass` exist for an A/B
and default to 1.0 and none). October's builds ran it at the walk's 0.9 and 0.7; the low-pass
was a patch for an older policy's tremor and this one is trained without it.

**The odometry is what makes it work**, which is why it lives here. The support foot is the
odometry's anchor foot, from the first tick of a walk on, and a change of anchor is a touchdown —
the rule the policy was trained against (`SWITCH_CONFIRM_TICKS`, `SWITCH_MARGIN`). At every
touchdown the planner replans from the support sole where it actually landed, and the swing
foot's target is then fixed for the whole swing. A sole's pose is its *centre*, 7 mm ahead of the
foot site (`odometry::SOLE_CENTRE_IN_SITE`), as in training; the feet stand 95 mm apart
(`feet_spacing`, from the planner's metadata, which also carries the step limits: 5 cm, 2 cm,
30°).

**A walk starts on whichever foot the odometry is anchored on**, with no weight shift first. That
is the training's start and the reference follower's, so it is kept — and it has a visible
consequence: standing still, the anchor is whichever sole is a fraction of a millimetre lower, and
it usually changes within the first 0.1 to 0.2 s as the weight moves. That counts as a touchdown,
the "swing" foot having barely left the floor, so the first landing of a walk is some centimetres
short of its target. The next step is planned from where the feet really are and absorbs it.
`Footfall::swing_s` is there so a reader can tell such a change of support from a step.

**Goals** (`robot.footstepGoal`, `robotctl robot goto X Y THETA`) are a pose for the stance
centre, or with `foot` for one sole's centre, given in the robot's frame at the moment of asking
and anchored in the odometry's world (`odom: true` gives it in that world directly). When the
goal foot stands on the goal within the planner's tolerance (2 cm, 5°) the other foot squares up
beside it and the gait takes the robot back. That counts from the walk's second change of support
on (`FIRST_ARRIVAL`): the first is the weight shift above, not a step, and a goal foot that was
within tolerance from the start would otherwise have the walk end on it, mid-sway, for the gait to
catch a robot that then turns. So the shortest walk is the shift and a step of each foot. A goal
more than 1 m from where the robot stands
is refused, in either frame — FootstepNet was trained on ±1 m, and an odometry-world goal's own
coordinates say nothing about how far it is. A goal that arrives during a walk replaces it at the
next touchdown, never mid-swing: the swing foot's target is fixed for the swing, as in training.

**Every target is clipped to the policy's trained envelope**, in one place
(`Follower::advance`, with `StepEnvelope`), whoever chose it — the planner or a pattern. In the
training's neutral convention: ±60 mm forward, −15 to +30 mm outward, ±0.52 rad toe-out
(`POLICY_STEP_RANGE`, from `FOOTSTEP_RANGE_END` in microduck_rl's footsteps env config). The
planner's own limits are symmetric (20 mm either way), so its inward steps are the ones this
shortens; a sidestep still converges, in a few more steps.

**Scripted patterns** (`robot.footsteps`, `robotctl robot footsteps pattern.json`) are for
checking placement against marks on the floor: a list of landings in the start stance frame, one
per touchdown, ending squared up, each landing's miss in the journal (`footstep mark`). A
pattern with a mark outside that envelope from the mark before it is refused at the door, by
number, and not clipped into another pattern. A change of support under 0.125 s — the
training's shortest step, and what the first weight shift of a walk from rest is — is not a
landing: the mark it was sent to is sent again.

**What ends a walk**, always at once and never only at a touchdown — a touchdown is exactly
what a robot with a foot held, or standing on both, does not produce: `robot.footstepStop`; any
twist above the deadband, whoever sent it (the stick, soccer, follow, autod); a skill, a ground
pick, a sit, body-pose mode; the policy no longer driving; the fall verdict, with `limp_fall` on
or off; being picked up; a policy load (the new controller reports the ending); a planner error;
the odometry going away. And on the clock: no change of support for 1 s, or 30 s of walking
(`timed_out`); 70 touchdowns without arriving (`gave_up`). `FootstepsDone.reason` says which.
Whatever takes over takes the robot as it is, like a skill started mid-stride. The ending stays
in `robot.state` for 3 s counted by the loop, whoever drives. A fallen robot is refused a walk;
the pick-up classifier does not watch one (it learned the gait), the limp-fall predictor does. Nothing is refused *because* a walk is running: footsteps are
the lowest-ranked thing that moves the legs.

**The miss a goal reports is the stance centre's distance and the trunk's heading**, the heading
read 0.6 s after the last touchdown. Not a foot's heading, and not at the touchdown, for two
measured reasons. A foot lands on its target's heading within a couple of degrees and then pivots
toe-out under the robot while it is the support — in duck-sim 3° to 10° within one 0.17 s stance,
its centre not moving 2 mm — so the goal foot's heading read one stance later, when the walk
ends, is 4° to 9° off whatever the robot did. That reading is what October's builds printed, and
is the likeliest source of the 12° to 23° they showed on a robot. And the trunk itself yaws a
few degrees with every step, so at the last touchdown it is mid-sway: 2° to 5° off where it comes
to rest. Read after it settles, the reported heading agrees with MuJoCo's to a degree or two.
The journal's `footstep goal reached` line keeps all the foot readings, for telling the pivot
from a real miss on hardware.

**State out.** `robot.state` carries a `footsteps` block while a walk runs and for 3 s after,
and not otherwise: the support foot, both soles, the swing target, the planner's rollout to the
goal (32 steps at most), the goal, the last 16 landings as target and landed pose, and how it
ended. A few hundred bytes, in the odometry frame, rounded to a tenth of a millimetre. `object`
is a place for whatever comes to locate something on the floor to say where it is; nothing sets
it yet and the console already draws it.

Not carried over from October: placing feet with the stick (`stick_step` is still in
`duck-footstep-control`, unwired), and `robotctl robot goto tag` — an AprilTag on the floor as
the goal. The second wants the camera's mounting yaw calibrated first: a degree of it is 17 mm of
goal at a metre.

### 4.5 What else the loop drives, and why none of it has a design page

`robotd` grew five subsystems after slice 2 that are not control and not safety. They share a
shape: each hangs off the tick, none may block it, and none can reach the bus except through the
intents the loop already arbitrates.

| in the process | what it is | where the reasoning lives |
|---|---|---|
| `sound.rs` | the voice at play time — one `aplay` child, and a new sound kills the old one, because the codec's PCM is exclusive | the module header |
| `theremin.rs` | depth from `tofd` at 15 Hz → a note, a mouth opening, and a line of state, sampled by the 50 Hz loop and never waited on | the module header |
| `laser.rs` | a laser dot from `mediad`'s `media.laser` (a ray, not a pixel) → a place on the floor through head FK, IMU and odometry → a head pose and a twist, each taken only while no client wants that half | the module header; the detector is `mediad/src/laser.rs` |
| `soccer.rs` | soccer mode's two switches (`robot.soccer`, read back in `robot.mode` for the pads); autonomous play: the purple ball from `media.ball`, projected as the laser's dot but a radius above the floor → walk to it, line a foot up, queue the kick | the module header; the detector is `mediad/src/ball.rs`, the pad's half `pad-map/src/mapper.rs` |
| `follow.rs` | following a duck or a person: boxes from `mediad`'s `media.detect` with the rays of their centre and foot → the foot projected onto the floor as the laser's dot → locked on one target (nearest to where it was, until it is gone) → a head pose on its centre and a twist to `stop_m` from it | the module header; the detectors are `mediad/src/detect.rs`, which ones exist `robotd_params::DETECTORS` |
| `chorale.rs` | several ducks singing one piece: every singer advertises its performance, the lowest conductor id wins, the conductor owns the seating, `btd` carries the beacons and does no thinking; `chorale/sim.rs` is a room on a bad radio. Pieces downloaded from the Hub (`chorale.download`, served by `updaterd`) are read from `/var/lib/robot/chorale` under ids 128 and up, hashed from the file, and joined only when the beacon's 16-bit `piece_check` (more of the same hash) matches too — `sounds::chorale::library` | the module header |
| `emotion.rs` | an emotion = keyframes and a wav, shipped in the release with `[emotions] dir` on top, played by `robot.do <name>` through the same head, pose and mouth commands a client sends; a wav that names the voice it was made in is sung again in this duck's voice at startup (`sounds::revoice`) | the module header |
| `pet-detect/` | a ~20 KB CNN over a 40-band log-mel window from the onboard mic, in its own worker | the crate header |
| `vetbook.rs` | the robot's lifetime record: a tally the tick adds to without a lock, handed to the shared book once a second with `try_lock`, saved atomically once a minute; plus a 1-byte read of each servo's latched alerts every 10 s | the module header, and `duck_ipc_proto::vetbook` for the record |

Plus `soc.rs`, which reads the board's own thermal zones and clock ceiling out of `sysfs` — not
behind `RobotIo`, because it has to keep answering when the motor bus does not.

**None of them has a design page, and that is the rule working rather than a gap.** A service earns
one when a second reader would otherwise have to derive its contract from the code
(`../README.md`). These have exactly one implementation and one consumer each, and their decisions
are local enough to live in the module header next to what they constrain. What they need instead
is to be *operable*, and that is the cheat sheet's job: [the voice], [the chorale], [the theremin],
[laser tracking], [soccer], [following].

[the voice]: ../robot/cheatsheet.md#the-voice
[the chorale]: ../robot/cheatsheet.md#the-duck-chorale
[the theremin]: ../robot/cheatsheet.md#play-the-duck-the-tof-theremin
[laser tracking]: ../robot/cheatsheet.md#follow-a-laser-dot
[soccer]: ../robot/cheatsheet.md#play-soccer
[following]: ../robot/cheatsheet.md#follow-a-duck-or-a-person

## 5. Why it exists, and where it came from

### 5.1 The goal, which is not "a good `robotd`"

Two things were wanted, and the second is the one that reordered the work:

1. **Iterate fast on the control core.**
2. **Actually test the updater.**

The update engine was finished and had never run on hardware. Its most important paths were
therefore unproven: `systemctl restart` in `on_apply` had never met real systemd, the 30 s
health-gate timeout was an admitted guess, and — worst — **auto-rollback is only meaningful if
`robot.health` means something.** It used to mean "the control loop ticked once", so every rollback
tested so far had been tested against a placeholder.

That is why the first increment did not walk. It existed to be a truthful health signal on a real
board (§3.4).

### 5.2 What `robotd` replaces

`robotd` replaces the runtime, but not in one step — the runtime does five separable jobs and only
one of them is `robotd`'s:

| runtime job | destination | when |
|---|---|---|
| control loop, policies, motors, IMU | `robotd` | done |
| gamepad | an intent client (`padd`) | done |
| camera, ball/laser/pet detection, JPEG | `mediad` | M5 |
| web hub, PWA, brain command socket | `mediad` / the app | M5+ |
| maploc — mapping, MCL, planning | unowned | — |

So the two run side by side for a while. They cannot run *simultaneously* — one serial bus, one
owner (§1.1) — so a board is running one or the other, and the systemd units say so with
`Conflicts=`.

The remote/app layer is not designed here. It is the `reachy_mini` architecture — WebRTC for media,
JSON-RPC 2.0 over the DataChannel for control — ported to Rust, and out of scope for this document.
Its one requirement on `robotd` is in §3.5.

### 5.3 The two slices, and what "done" meant

**Slice 1 — hold the pose.** The tick, the bus, the model, `RobotIo`, and honest health. Nothing
computed anything: `held_pose` was a constant adopted at startup. That was the point — it put the
real load on the bus at the real rate, so loop timing and health were honest, and nothing fell over
when a deliberately broken release landed. You could hammer install / rollback / power-cut cycles at
a bench all day. Done when: `robotd` held the pose for an hour with no bus errors; `robotctl update
apply` installed a release, restarted it, passed the gate, and the robot did not move; a release
built to come up unhealthy was automatically rolled back; and a power cut mid-update recovered via
the boot counter.

**Slice 2 — walk and stand.** Observations, the ONNX policy, the safety layer, intents, and the
gamepad client. Done when: it walks on a board, driven through the intent API; an update applied
with `robotctl` restarts it cleanly with the gate passing; and `--unhealthy` still rolls back.

Everything since — the skill chain, the bring-up state machine, the roller preset, limp-fall —
arrived on top of that shape rather than changing it.

### 5.4 Not regressing is the acceptance criterion

The measurement already exists: `bench_dynamixel_bus` reports achieved rate, jitter, read time, bus
time, utilisation, errors and IMU sample freshness at 50 and 100 Hz. Record today's numbers as the
baseline; `robotd` must match them. This is deliberately not an RT engineering project — no
`SCHED_FIFO`, no pinning, no `mlockall`. The loop is reliable today and the job is to keep it that
way while the code around it gets simpler.

## 6. Testing

`FakeIo` with scripted samples, no hardware:

- health goes false when deadlines are missed;
- startup adopts the current pose and never commands motion;
- safety refuses a non-finite target and clamps one past the actuator's range, and a fall
  preempts neither the policy nor the caller's gain;
- the limp-fall predictor fires on a fall and not on a footfall or a static tilt, and its pose
  ramp ends at the standing pose;
- deadman zeroes velocity when intents stop;
- **golden observation vectors** — `(inputs, expected 61-float array)` pairs exported from mjlab and
  committed. A wrong index in the observation does not fail loudly; it produces a plausible robot
  that falls over. Depends on an export from `microduck_brain` (§9.2).

Each test's comment says which failure it exists to prevent, per the repo convention.

## 7. Decisions recorded

| | |
|---|---|
| `duck-control` as a workspace crate | boundary enforced by the compiler, no second repo |
| bus layer written fresh, constants borrowed | thin code, but the tuned numbers are not re-derived |
| the IMU in the motors' `sync_read` | it is a device on the same bus; no IMU abstraction |
| Rust consts for the model | one robot exists |
| params file, not watched | establishes the file and its location; the watcher is later |
| policy path in params, default = release dir | updates carry the policy; devs override it |
| adopt current pose on start | an update must not move a standing robot |
| bring-up as a state machine, not a flag | `set_torque` is a transaction per joint |
| the fall verdict reports, it does not gate | what to do about a fall is a control decision (§2.4) |
| ~~no odometry~~ — reversed | `monitor`'s path map reads it, and it is one `kinematics` pass on a sample the loop already took (§4.4) |
| the priority chain keeps the runtime's shape | the skills were tuned against its quirks |
| gamepad as its own crate | keeps `gilrs` out of the recovery CLI |
| sim after slice 2 | hardware is the validation path; `FakeIo` covers laptop development |

## 8. Deferred, deliberately

MuJoCo backend and the `RemoteIo` protocol · the skill abstraction · policy bundle manifests and
`model_api` gating · `look`/`pose`/`do` intents · gaze IK · live params reload and the config store ·
thermal limits · rate limits · per-device IMU calibration.

**Odometry has left this list.** It was deferred because nothing read it; `robotctl monitor`'s
path map now does. §4.4.

## 9. Open

1. **Control rate on the Radxa.** 50 Hz is inherited from a Pi Zero 2W. Measurable now that boards
   exist — `bench_dynamixel_bus` and the loop's own five-minute summary report the same figures.
2. **Golden vectors** would be worth having from `microduck_brain` — as a regression check against
   the training env rather than as the source of truth they were going to be. Not a prerequisite for
   anything shipped.
3. **Per-joint limits do not exist.** Safety clamps to the *actuator's* travel, which catches `NaN`,
   a bad action scale and a garbage tensor — it will not stop a joint being driven somewhere
   mechanically unwise. The real limits are in the alpha MJCF (31 KB), not vendored here. A limit
   that looked anatomical but was not would imply protection nobody has.
4. **Where the alpha MJCF lives** if a sim/real agreement test is ever wanted — 31 KB of XML, 19 MB
   of meshes, currently in the runtime's `scripts/alpha_assets/`.
5. **The standing cost of a C dependency.** `gilrs` pulls `libudev-sys` unconditionally on Linux, so
   CI and the board cross-build install it. The same expense recurs for the next C dependency that
   has to reach the board, so prefer pure-Rust crates on that path. *Unverified on macOS:* the
   cross-build needs an aarch64 sysroot, which a Mac cannot provide, so `cargo board --bins` fails
   locally there — build the shipped set with `-p updater -p robotd -p robotctl`, or build on Linux.

## Mapping telemetry (API v24)

A mapper on the far end of the video — a laptop today, a server later — needs three things from
the robot that `robot.state` did not carry: a clock shared with `tof.frame`, the IMU beyond its
projected gravity, and where the camera and the ToF sensor are. All three are additive.

- **`t_ns`** on `robot.state` and `tof.frame` is `CLOCK_MONOTONIC` in nanoseconds (`proto::clock`).
  `t` and `at_us` stay: they are each daemon's own elapsed time, and a reader that only has one
  stream still wants a number that starts at zero. `mediad`'s `media.video` answer reads
  `mono_ns` and `real_ns` at one instant, so RTP timestamps — which RTCP sender reports state in
  wall-clock — can be put on the same axis.
- **`imu: {gyro, quat}`** is `ImuData` as the loop read it: the trunk IMU, 50 Hz, nothing above
  it (`docs/design/robotd-design.md` §IMU). The head IMU on the prototype HAT is not read by
  anything yet; when it is, it streams beside `tof.frame`, not here.
- **`frames: {camera, tof}`** are trunk-frame poses at this tick's *measured* head joints from
  `kinematics::head::HeadFk` — the same FK `robot.look` solves against — and **`robot.model`**
  answers the static geometry (trunk height, joint order, ToF beam directions, the poses at head
  zero). The kinematics stay in one crate; a client asks rather than transcribes.

Cost: three small structs per published tick, only while someone is subscribed; the FK is ~50 ns.
