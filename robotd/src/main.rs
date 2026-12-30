//! `robotd` — the robot control daemon.
//!
//! The 50 Hz control loop, the `robot.*` socket, and the health the updater gates on
//! (`docs/design/robotd-design.md` §1.4, §3.4).
//!
//! **Health is why the daemon has the shape it does.** The updater's auto-rollback is only
//! meaningful if `robot.health` means something, and it used to mean "the loop ticked once" —
//! so every rollback was tested against a placeholder. It now means **the loop is meeting its
//! deadline**: a loop running at 60% of target is alive, answers every request, and is badly
//! broken.
//!
//! Holding the pose with no policy (`policy.enabled = false`) stays the right thing to be doing
//! while someone deliberately breaks releases at a bench: the bus sees the real load at the
//! real rate, and nothing falls over when a bad build lands.
//!
//! Every method must be answerable *while the robot is in a bad state*,
//! since that is exactly when it is asked. So the IPC side reads atomics the control loop
//! publishes and never calls into the loop — a wedged loop reports itself unhealthy rather
//! than hanging the caller.

mod chorale;
mod control;
mod emotion;
mod fetch;
mod follow;
mod footsteps;
mod head_imu;
mod idle_head;
mod intents;
mod laser;
mod leds;
mod object;
mod params;
mod pickup;
mod play_dead;
mod posture;
mod soc;
mod soccer;
mod sound;
mod theremin;
mod vetbook;

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use clap::{Parser, Subcommand};
use duck_control::fall::{FallPredictor, FallPredictorConfig};
use duck_control::io::RobotIo;
use duck_control::obs::{BodyPose, Command as PolicyCommand};
use duck_control::policy::{DEFAULT_STANDING_THRESHOLD, Policy, PolicyError, PolicyPaths};
use duck_control::safety::{Safety, SafetyConfig};
use duck_control::{DEFAULT_POSITION, FakeIo, NUM_JOINTS};
use duck_ipc_proto as proto;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{UnixListener, UnixStream};

use control::{Controller, Driving, SkillTuning, Tuning};
use intents::Intents;
use params::{Mode, Params, Slot};
use play_dead::PlayDead;

/// What to do when the shutdown sequence completes. Injected so the tests can observe the
/// call instead of powering off the machine running them.
type PowerOff = Arc<dyn Fn() + Send + Sync>;

/// Model API version this build implements (`updater-design.md` §5.5). Bump when the
/// sensor-input / actuator-output contract a model sees changes.
// API 2 adds explicit recurrent state; API 3 the mouth family (obs[1,65] -> actions[1,15], the
// mouth a policy joint). API 1 and 2 models remain supported.
const MODEL_API: u32 = 3;

/// Socket mode. Same reasoning as `updaterd`'s: the group decides who may ask.
const SOCKET_MODE: u32 = 0o660;

const MAX_LINE: usize = 64 * 1024;

/// How often the loop logs a summary at `info`.
///
/// Per-tick logging would be ~4.3M lines a day at 50 Hz. That is not merely noise: under a
/// journal size cap it is what *evicts* the logs support needs.
const LOOP_SUMMARY_INTERVAL: Duration = Duration::from_secs(300);

/// How often an *isolated* dropped bus transaction is worth a line.
///
/// One drop is ordinary on a serial bus and a run of them is a fault, so the loop logs the first
/// of a run and every tenth after it. That rule reads `consecutive_errors`, which resets on the
/// next good read — so it never fired on the case a board actually produces: one drop, one good
/// read, one drop, at about a hertz, forever `consecutive=1`. Every one of them was logged.
///
/// Which is the failure [`LOOP_SUMMARY_INTERVAL`] exists to prevent, arriving by another door: a
/// journal under a size cap, filled with the most ordinary event the robot has, evicting the
/// history somebody will need — and, since `duckctl logs` reads that journal over a radio, forty
/// lines of it saying nothing else.
///
/// So an isolated drop gets one line a minute, carrying how many it stands for. A *run* is not
/// rate-limited: that is the spasm, and it stays as loud as it was.
const BUS_DROP_QUIET: Duration = Duration::from_secs(60);

/// How often a running loop whose reads keep failing pings the bus to find out what went quiet.
///
/// A run of failed reads is a fault either way, but whose: a servo unplugged mid-run fails every
/// read exactly as a release with a broken read path does, and only the second one is something
/// a rollback fixes. Fifteen servo pings and one IMU ping tell them apart, at up to half a second
/// when nothing answers — so once when the run reaches `max_consecutive_errors`, then at this
/// interval for as long as it lasts, which is what keeps the answer current while somebody
/// replugs servos one at a time.
const CENSUS_INTERVAL: Duration = Duration::from_secs(5);

/// How fast the beak follows the vowel being sung, as a time constant.
///
/// A vowel is a step — `ah` opens the mouth to 0.90 and `mm` to 0.02 — and a servo asked to jump
/// between them on a 20 ms tick twitches rather than sings. This is roughly how fast a jaw moves.
const CHORALE_MOUTH_TAU_S: f64 = 0.09;

/// How recently a client must have sent a non-zero head pose for it to win over laser tracking.
///
/// The head slot is not a stream: `robot.look` sets it once and it stays. A client that set one a
/// minute ago is not steering the head now, and the dot should have it; one whose stick is pushed
/// re-sends every tick, well inside this.
const LASER_CLIENT_HEAD: Duration = Duration::from_secs(1);

/// How long each tick of a fetch keeps the object estimate asked for: long enough that a late
/// tick does not drop it, short enough that it is gone a second after the fetch.
const FETCH_OBJECT_HOLD: Duration = Duration::from_millis(1500);

/// How far a subscriber may fall behind before it starts losing frames.
///
/// Five seconds at 50 Hz. State is advisory: a client that cannot keep up gets a gap, never
/// backpressure onto the control loop. Same rule the updater applies to progress.
const STATE_BUFFER: usize = 256;

/// Window over which the achieved rate is measured, and therefore how quickly a degraded
/// loop becomes visible to the health gate. Doubles as the slow-sensor sampling interval
/// ([`publish_slow_sensors`]).
const RATE_WINDOW: Duration = Duration::from_secs(1);

/// How long the ramp to the home pose takes when the policy is first enabled.
///
/// The same two seconds `robotd init` uses, and for the same reason: fast enough that nobody wonders
/// whether the button did anything, slow enough that a robot going from limp to standing does not
/// snap. Not a parameter yet — one number with no evidence that anyone wants a different one.
const HOME_RAMP: Duration = Duration::from_secs(2);

/// Smoothing on the reported battery voltage. At one sample per [`RATE_WINDOW`] this is a
/// ~10 s time constant, which is what makes the number readable: the raw voltage sags
/// several tenths of a volt on every step and recovers between them, so an unsmoothed
/// reading swings while the pack is doing nothing unusual. Borrowed, with the figure, from
/// `microduck_runtime`.
const BATTERY_EMA_ALPHA: f64 = 0.1;

/// How often Goal PWM follows the battery ([`duck_control::goal_pwm_for`]). The EMA it reads
/// already moves over ~10 s, and a pack drains over an hour: anything faster rewrites fifteen
/// servos to learn nothing, anything much slower leaves a fresh pack's first minutes uncapped.
const GOAL_PWM_INTERVAL: Duration = Duration::from_secs(10);

/// How long the policy holds the shutdown sit before the rest ramp, when no controller is there
/// to say. The sitstand descent is a deliberate ~2 s glide and the robot then sits still for a
/// second; a running controller derives the same from the set's `ramp_s`
/// (`Controller::shutdown_sit_secs`).
const SHUTDOWN_SIT: Duration = Duration::from_secs(3);

/// The shutdown's last leg, after the sit: a linear ramp from the seat to
/// [`duck_control::REST_POSITION`], then a hold there, then torque off. Cutting torque straight
/// from the policy's seat let the robot sag forward; from the rest pose there is nowhere left to
/// sag to. Slow on purpose — the robot is on the floor and nothing is in a hurry.
const REST_RAMP: Duration = Duration::from_secs(1);
const REST_HOLD: Duration = Duration::from_secs(1);

/// How many consecutive failed bus reads the policy may drive through on the last good
/// sample before it stops.
///
/// **One dropped Dynamixel transaction is ordinary** — `robotd` says so itself when it logs
/// one — and it must therefore be *invisible*. It was not: a failed read used to stop the
/// policy for that tick, which commanded the hold pose and reset the controller, so every
/// ordinary dropped read produced a visible twitch. Measured on a bench robot at ~8 drops a
/// minute with a monitor attached, which is exactly the reported "random tiny spasms".
///
/// Coasting is safe because the observation is *already* a tick old by construction: at
/// 50 Hz the policy is trained on data of exactly this age, and a second tick of it is
/// inside that. Three ticks (60 ms) covers a drop, a retry and a slow tick; past that the
/// robot genuinely cannot see, and holding still is the honest answer.
const COAST_TICKS: u32 = 3;

/// How long driving must have been interrupted before the controller is reset.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor,
/// which is right after a real pause and is itself a discontinuity after a 20 ms hiccup —
/// the very jolt it exists to prevent.
const RESET_AFTER_PAUSE: Duration = Duration::from_millis(200);

/// How long a roller getting up with the walking gait must be upright before the roller network
/// takes it back. Longer than walking mode's [`StandUp`] test, which only stops the watch: here
/// "up" switches networks, and a switch mid-rise would hand the roller a robot still rising.
const ROLLER_GETUP_UPRIGHT: Duration = Duration::from_secs(1);

/// Why a duck on wheels does not play dead: its network was never trained to get up.
const ROLLER_NOT_DEAD: &str = "a duck on wheels does not play dead — switch to walk first";

/// Why the duck on its own is refused in roller mode — `robot.autonomous`.
const ROLLER_NOT_AUTONOMOUS: &str =
    "the duck on its own does not run in roller mode yet — switch to walk first";

/// Where the limp-fall sequence is (`[safety] limp_fall`).
///
/// The daemon's only answer to a fall, and it runs *during* one rather than after it: the
/// trigger is [`duck_control::fall::FallPredictor`], not the `fallen` verdict, because a
/// verdict that waits for the robot to be down cannot make it soft before it lands.
///
/// The verdict is still tracked and published throughout — it just does not gate anything.
#[derive(Debug, Clone, Copy, PartialEq)]
enum LimpFall {
    Idle,
    /// Gains at `gain_limp`, joints commanded to wherever they already are — the softest
    /// thing the servos can do short of cutting torque, which would drop the head on the
    /// floor and lose the pose the next phase ramps from.
    Limp {
        since: Instant,
        landing: Landing,
    },
    /// Over backwards on purpose, and lying there: [`play_dead`]. The one fall somebody asked
    /// for, in here because it needs what a fall needs — the policy off it, and the way back up.
    PlayDead(PlayDead),
    /// Ramping from where the robot landed back to the standing pose, so the standing
    /// policy starts from the still, known posture it stands up from cleanly.
    Posing {
        from: [f64; NUM_JOINTS],
        since: Instant,
    },
}

/// Watching a limping robot for the moment it stops moving.
///
/// The end of the limp is read from the gyro rather than timed, because the falls are not
/// all the same length: a stumble is over in a few hundred milliseconds and a topple off a
/// table takes most of a second, and ending the limp early is landing stiff after all.
/// Debounced, because a tumbling robot passes through instants of near-zero rate on its
/// way over — one quiet sample is not a landing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Landing {
    still_for: Duration,
}

impl Landing {
    /// One tick. `rate` is the gyro magnitude in rad/s, or `None` for a tick with no fresh
    /// sample — which resets rather than accumulates: a robot nobody can read is not a
    /// robot anybody has seen go still.
    fn observe(&mut self, rate: Option<f64>, period: Duration, below: f64, held: Duration) -> bool {
        self.still_for = match rate {
            Some(rate) if rate < below => self.still_for.saturating_add(period),
            _ => Duration::ZERO,
        };
        self.still_for >= held
    }
}

/// Watching the policy stand a robot up, for a stand-up that stalls.
///
/// From the back, the stand-up sometimes gets half-way and stays there: the policy holds a
/// pose it never gets out of, and nothing else moves it. A human cures that with Start twice —
/// policy off, which returns to the home pose, and on again. This is the same cure without
/// the human: if the robot is not up `limp_fall_standup_ms` after the policy took it, the
/// limp-fall sequence's pose ramp puts it back into the standing pose and hands it over again.
///
/// "Up" is the predictor's arming test — inside `limp_fall_tilt_z` for `limp_fall_arm_ms` —
/// so a robot rocking through vertical on its way up is not called standing. The clock only
/// runs while the policy is actually driving: a retry's pose ramp, a pick-up pause or a blind
/// bus restart it rather than eat into it.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StandUp {
    since: Instant,
    upright_for: Duration,
    /// Retries already spent on this stand-up.
    retries: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum StandUpVerdict {
    Waiting,
    Up,
    Stuck,
}

impl StandUp {
    fn new(now: Instant) -> Self {
        Self {
            since: now,
            upright_for: Duration::ZERO,
            retries: 0,
        }
    }

    /// The policy is not driving this tick: hold the clock at zero.
    fn restart(&mut self, now: Instant) {
        self.since = now;
        self.upright_for = Duration::ZERO;
    }

    /// One driving tick. `gravity_z` is `None` on a tick with no fresh sample, which neither
    /// counts as upright nor stops the timeout: a robot nobody can read is not standing.
    fn observe(
        &mut self,
        gravity_z: Option<f64>,
        now: Instant,
        period: Duration,
        upright_z: f64,
        held: Duration,
        timeout: Duration,
    ) -> StandUpVerdict {
        self.upright_for = match gravity_z {
            Some(z) if z <= upright_z => self.upright_for.saturating_add(period),
            _ => Duration::ZERO,
        };
        if self.upright_for >= held {
            StandUpVerdict::Up
        } else if now.duration_since(self.since) >= timeout {
            StandUpVerdict::Stuck
        } else {
            StandUpVerdict::Waiting
        }
    }
}

/// A robot whose stand-up retries ran out, parked at the home pose with the policy off.
///
/// Not limp and not driving: stiff at home, as Start-off leaves it, so nothing grinds against
/// whatever it is stuck on. It goes back to the policy by itself once somebody has stood it on
/// its feet — upright inside `limp_fall_tilt_z` *and* still (gyro under `limp_fall_still_rate`)
/// for `limp_fall_standup_resume_ms`. Still as well as upright, so a robot being carried the
/// right way up is not handed over mid-air; and if it is, `[pickup]` is what catches that, as
/// it would any other time.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Parked {
    on_feet_for: Duration,
}

impl Parked {
    /// One tick: `imu` is this tick's (gravity z, gyro magnitude), or `None` when blind —
    /// which restarts the count, as for [`Landing`]. `true` once it has been on its feet long
    /// enough to hand back.
    fn observe(
        &mut self,
        imu: Option<(f64, f64)>,
        period: Duration,
        upright_z: f64,
        still_rate: f64,
        held: Duration,
    ) -> bool {
        self.on_feet_for = match imu {
            Some((z, rate)) if z <= upright_z && rate < still_rate => {
                self.on_feet_for.saturating_add(period)
            }
            _ => Duration::ZERO,
        };
        self.on_feet_for >= held
    }
}

impl LimpFall {
    /// The interpolated pose target for this tick, or `None` once the ramp is done.
    ///
    /// The same linear shape as [`Bringup::homing_target`], and separate from it on
    /// purpose: that ramp is bring-up from limp at the policy gain over a fixed two
    /// seconds, this one is a landed robot being put back into shape, and both its
    /// duration and its gain are tunable because both depend on how the robot lands.
    fn pose_target(&self, now: Instant, over: Duration) -> Option<[f64; NUM_JOINTS]> {
        let LimpFall::Posing { from, since } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / over.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (DEFAULT_POSITION[i] - from[i]) * t;
        }
        Some(target)
    }
}

#[derive(Parser, Debug)]
#[command(name = "robotd", about = "Robot control daemon", version)]
struct Args {
    /// Socket to serve the `robot.*` API on. `updaterd --robot-socket` must match.
    #[arg(long, default_value = "/run/robotd.sock")]
    socket: PathBuf,

    /// Params file. Defaults to `/etc/robot/robotd.toml`, which may be absent — an
    /// unprovisioned board comes up on defaults. A path given here must exist.
    #[arg(long)]
    params: Option<PathBuf>,

    /// Serial port override, for a board wired differently from the shipped default.
    #[arg(long)]
    port: Option<String>,

    /// Run against a robot made of nothing. For laptop development and tests, and for the cases
    /// `--sim` does not cover: no physics, no falling over, positions that echo back perfectly.
    #[arg(long)]
    fake: bool,

    /// Run against a robot in MuJoCo, at `host:port`.
    ///
    /// **The same daemon, a simulated body.** Everything above `duck_control::io::RobotIo` — the
    /// loop, the policy, safety, fall detection, odometry, kinematics, every IPC call — is the code
    /// that runs on a robot, unchanged and unable to tell. `duck_control::sim` has the protocol and
    /// the reasons for its shape; `docs/design/simulation.md` has what it is and is not a twin of.
    ///
    /// Nothing is connected until the first tick, and a simulator that goes away is retried on
    /// every tick after — restarting MuJoCo must not mean restarting the duck.
    #[arg(long, conflicts_with = "fake")]
    sim: Option<String>,

    /// Do not load a policy: run the loop and hold the startup pose.
    ///
    /// Distinct from a policy that failed to load, which is unhealthy. This is the
    /// configuration to use when the thing under test is the updater rather than the gait —
    /// nothing falls over when a deliberately broken release lands.
    #[arg(long)]
    no_policy: bool,

    /// Report unhealthy. For exercising the updater's rollback path on a bench robot
    /// without having to break a real build.
    #[arg(long)]
    unhealthy: bool,

    /// Report that it is not safe to restart, as if the robot were moving.
    #[arg(long)]
    busy: bool,

    /// Where the vet book lives — the robot's lifetime record (`vetbook.rs`). Defaults to
    /// `/var/lib/robot/vetbook.json` on a robot; under `--fake` and `--sim` the book is kept in
    /// memory unless this names a file, so a laptop running the twin writes nothing to `/var/lib`.
    #[arg(long)]
    vetbook: Option<PathBuf>,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Enable torque and move to the home pose, then exit.
    ///
    /// Explicit, and separate from running the daemon, because the control loop must never
    /// move the robot on its own: `robotd` restarting during an update would otherwise make
    /// a standing robot lurch, which is both a fall risk and a confounder when the thing
    /// under test is the updater.
    Init {
        #[arg(long, default_value = "2s", value_parser = parse_duration)]
        duration: Duration,
    },
}

fn parse_duration(raw: &str) -> Result<Duration, String> {
    let (value, scale) = match raw.strip_suffix("ms") {
        Some(v) => (v, 1u64),
        None => match raw.strip_suffix('s') {
            Some(v) => (v, 1000),
            None => (raw, 1000),
        },
    };
    value
        .parse::<u64>()
        .map(|n| Duration::from_millis(n * scale))
        .map_err(|_| format!("expected e.g. 500ms or 2s, got {raw:?}"))
}

/// What the control loop publishes about itself.
///
/// Atomics rather than a mutex on purpose: the IPC side must never be able to block on the
/// control loop. A robot whose loop is wedged still has to be able to say "I am not
/// healthy" — if answering required the loop's lock, the one situation where `updaterd`
/// needs an answer is the situation it would hang in.
/// [`Mode`] as the byte [`RobotState::mode`] holds, and back.
///
/// Two tiny functions rather than a numeric cast, so the mapping is written down once: a mode
/// added later gets a code here and nowhere else, and an unknown byte reads as walking rather
/// than panicking on the IPC thread.
fn mode_code(mode: Mode) -> u8 {
    match mode {
        Mode::Walk => 0,
        Mode::Roller => 1,
    }
}

fn mode_of(code: u8) -> Mode {
    match code {
        1 => Mode::Roller,
        _ => Mode::Walk,
    }
}

/// Laser tracking, soccer and the duck on its own, all off: what a drive-mode switch does first.
/// The laser is asked off whether or not it was on, as `robot.soccer` asks it; it is a request
/// the loop takes, and off when off changes nothing.
fn games_off(intents: &Intents) {
    let soccer = intents.soccer().active;
    let autonomous = intents.autonomous();
    if soccer || autonomous {
        tracing::warn!(soccer, autonomous, "mode switch: the games go off first");
    }
    intents.request_laser(false);
    intents.set_soccer(false, false);
    intents.set_autonomous(false);
}

/// The policy file names for one mode, as a set.
///
/// `None` in a skill slot doubles as "this robot cannot do that", which is what lets `dispatch`
/// refuse a `robot.do` for a skill this mode has no network for instead of queueing a request the
/// loop will drop — and roller mode is exactly that case: no standing network, a crouch where the
/// ground pick was.
#[derive(Debug, Clone, Default)]
struct PolicyNames {
    walk: Option<String>,
    stand: Option<String>,
    sitstand: Option<String>,
    ground_pick: Option<String>,
    /// The configurable one-shots this robot has, in priority order — the names a client may
    /// ask for, and the answer to "what can this robot do".
    skills: Vec<String>,
    /// The ones of those that start seated — the only skills a seated robot will start, and the
    /// ones a standing robot will not. See [`params::EntryPose`].
    seated: Vec<String>,
    /// The range each of `skills` allows a `robot.do` `command` to be in, in the same order:
    /// `Ok(None)` for none, and `Err` with why for an entry whose range is malformed, which
    /// refuses every command for that skill. See [`params::SkillDef::command_range`].
    command_ranges: Vec<Result<Option<params::CommandRange>, String>>,
}

impl PolicyNames {
    /// The names for `policy`, or all-`None` when no policy is wanted.
    fn of(policy: &params::ResolvedPolicy) -> Self {
        if !policy.enabled {
            return Self::default();
        }
        let name = |path: &Option<std::path::PathBuf>| path.as_deref().and_then(file_name);
        Self {
            walk: file_name(&policy.walk),
            stand: name(&policy.stand),
            sitstand: name(&policy.sitstand),
            ground_pick: name(&policy.ground_pick),
            skills: policy.skills.iter().map(|s| s.name.clone()).collect(),
            seated: policy
                .skills
                .iter()
                .filter(|s| s.entry_pose == params::EntryPose::Seated)
                .map(|s| s.name.clone())
                .collect(),
            command_ranges: policy
                .skills
                .iter()
                .map(|skill| {
                    // Said here because this is where a config becomes what the robot answers
                    // to: at startup, and again on each reload that could have changed it.
                    if let Some(problem) = skill.command_range_problem() {
                        tracing::warn!(skill = %skill.name, "{problem}");
                    }
                    skill.command_range()
                })
                .collect(),
        }
    }
}

/// Why a slot, or a configured skill, is not running what was asked of it, for as long as that
/// stays true.
///
/// A `Vec` rather than seven fields or a map: it is empty on nearly every robot, at most seven
/// long, and the linear scan is over a list shorter than the branch predictor's memory.
#[derive(Debug, Default, Clone)]
struct OverrideErrors {
    slots: Vec<(Slot, String)>,
    /// `[[policy.skill]]` entries left out because their file would not load, by name.
    skills: Vec<(String, String)>,
}

impl OverrideErrors {
    fn get(&self, slot: Slot) -> Option<&str> {
        self.slots
            .iter()
            .find(|(s, _)| *s == slot)
            .map(|(_, reason)| reason.as_str())
    }

    fn set(&mut self, slot: Slot, reason: String) {
        self.clear(slot);
        self.slots.push((slot, reason));
    }

    fn clear(&mut self, slot: Slot) {
        self.slots.retain(|(s, _)| *s != slot);
    }

    /// What is still wrong once `change` has loaded.
    ///
    /// A slot that loaded, or went back to its default, has nothing against it any more. The
    /// skills dropped earlier are untouched by either: the config still names them and the robot
    /// still runs without them. A reload starts clean, because it re-reads and re-checks every
    /// entry.
    fn after(&self, change: &intents::PolicyChange) -> Self {
        let mut errors = self.clone();
        match change {
            intents::PolicyChange::Slot { slot, .. } => errors.clear(*slot),
            intents::PolicyChange::ResetAll => errors.slots.clear(),
            intents::PolicyChange::Reload => errors = Self::default(),
        }
        errors
    }
}

/// Where a policy file came from, for `robot.policies`.
///
/// Three origins, and the path is enough to tell them apart because the path is *made* of the
/// answer: the official set lives in its own directory, and a fetched policy lands under
/// `<library>/<org>/<name>/<revision>/`, so the org that published it is a path component. A
/// file anywhere else is one somebody put there by hand.
///
/// **Not a security boundary**, and nothing here pretends otherwise. Someone who can edit
/// `robotd.toml` can point a slot at a directory named to look official, and someone who can do
/// that can run whatever they like anyway. What stands between a bad policy and a broken robot
/// is the safety layer and the shape gate, not this label
/// (`docs/design/policy-channel-design.md` §2). This is here so a person can see what they are
/// running.
fn origin_of(path: &std::path::Path) -> &'static str {
    if path.starts_with(params::POLICY_DIR) {
        return "official";
    }
    if let Ok(rest) = path.strip_prefix(params::POLICY_LIBRARY)
        && let Some(org) = rest.components().next()
    {
        return if org.as_os_str() == OFFICIAL_ORG {
            "official"
        } else {
            "community"
        };
    }
    "local"
}

/// The org whose policies are official. One constant, matching `updater::policy::OFFICIAL_ORG`:
/// a robot that can be *told* which org to trust has a badge that means nothing.
const OFFICIAL_ORG: &str = "pollen-robotics";

/// The vet book's `policy` events for a change the loop has just made live: one per slot or skill
/// that starts or stops running a community policy, oldest-first in slot then skill order.
///
/// Only community, because that is the question the book answers — "did this duck run somebody
/// else's network, and which" — and the events list is capped: logging every official reset
/// would push out the updates and notes it exists to keep. Stopping is logged too, so the book
/// says how long one ran and not only that it started.
fn community_policy_events(
    old: &params::ResolvedPolicy,
    new: &params::ResolvedPolicy,
) -> Vec<String> {
    let mut events = Vec::new();
    let mut compare = |what: String, before: Option<PathBuf>, after: Option<PathBuf>| {
        if before == after {
            return;
        }
        let community =
            |p: &Option<PathBuf>| p.as_deref().is_some_and(|p| origin_of(p) == "community");
        if community(&after) {
            let source = library_source(after.as_deref().expect("community is a path"));
            events.push(format!("{what} now runs {source} (community)"));
        } else if community(&before) {
            let source = library_source(before.as_deref().expect("community is a path"));
            events.push(format!("{what} no longer runs {source} (community)"));
        }
    };
    for slot in Slot::ALL {
        compare(
            slot.as_str().to_owned(),
            old.slot(slot).map(PathBuf::from),
            new.slot(slot).map(PathBuf::from),
        );
    }
    let path_of = |cfg: &params::ResolvedPolicy, name: &str| {
        cfg.skills
            .iter()
            .find(|s| s.name == name)
            .and_then(params::SkillDef::resolved_path)
    };
    let mut names: Vec<&str> = old.skills.iter().map(|s| s.name.as_str()).collect();
    for skill in &new.skills {
        if !names.contains(&skill.name.as_str()) {
            names.push(&skill.name);
        }
    }
    for name in names {
        compare(
            format!("skill {name}"),
            path_of(old, name),
            path_of(new, name),
        );
    }
    events
}

/// `org/name@revision` for a file in the library, which is where every community policy lives
/// (`<library>/<org>/<name>/<revision>/<file>`); the path itself for anything else.
fn library_source(path: &std::path::Path) -> String {
    let parts: Option<Vec<String>> = path.strip_prefix(params::POLICY_LIBRARY).ok().map(|rest| {
        rest.components()
            .map(|c| c.as_os_str().to_string_lossy().into_owned())
            .collect()
    });
    match parts.as_deref() {
        Some([org, name, revision, ..]) => format!("{org}/{name}@{revision}"),
        _ => path.display().to_string(),
    }
}

/// The per-slot answer to `robot.policies`: what is loaded, from where, and why not.
///
/// Derived rather than stored, from the three things that between them decide it — what config
/// says, what that resolved to, and what failed. Storing it instead would be a fourth place for
/// the same fact, updated from three.
fn slot_report(
    policy_params: &params::PolicyParams,
    cfg: &params::ResolvedPolicy,
    errors: &OverrideErrors,
) -> Vec<proto::PolicySlot> {
    Slot::ALL
        .into_iter()
        .map(|slot| {
            let path = cfg.slot(slot);
            proto::PolicySlot {
                slot: slot.as_str().to_owned(),
                path: path.map(|p| p.display().to_string()),
                origin: path.map(|p| origin_of(p).to_owned()),
                overridden: policy_params.slot(slot).is_some(),
                error: errors.get(slot).map(str::to_owned),
            }
        })
        .collect()
}

/// Drop any *overridden* slot, and any configured skill, whose file will not load — before the
/// controller is built.
///
/// The sharp edge of `robotctl policy load` writing config: a file that loaded when it was tried
/// can be gone by the next boot — deleted, on a wiped library, on a reflashed board whose config
/// was restored. Without this the daemon reports unhealthy on every start, and `updaterd`'s
/// health gate then rolls back daemon releases for a reason no release caused: an update loop
/// over a missing file no update could have supplied.
///
/// So an override that will not load costs its slot and nothing else. The slot falls back to the
/// mode's default, the reason is recorded, and health reports **degraded** — the state for a
/// fault that belongs to the board rather than to the release being gated, where reverting the
/// daemon cannot help and only churns the boot counter.
///
/// A `[[policy.skill]]` entry is the same case: one whose file is gone costs that skill, and every
/// other policy on the robot loads. When it replaced a skill the release ships, the shipped one
/// runs instead.
///
/// **Only overrides.** An official path that will not load is a broken bundle and must reach the
/// health gate as unhealthy, which is exactly what rolls it back. That includes a skill entry that
/// only retunes a shipped skill and so runs the release's own file
/// ([`params::is_release_policy`]).
///
/// The config file is not touched, so the entry works again at the next start or reload once its
/// file is back.
///
/// **And only faults that name a file.** A missing ONNX Runtime fails every path equally; taking
/// it as evidence against each override in turn would silently strip a board's whole
/// configuration because a dylib was not installed. `docs/design/policy-channel-design.md` §5.
fn drop_unloadable_overrides(
    policy_params: &mut params::PolicyParams,
    errors: &mut OverrideErrors,
) {
    drop_unloadable_overrides_with(policy_params, errors, duck_control::policy::validate)
}

/// Where the mouth is wanted, as a servo angle — the one answer a mouth-family policy's command
/// is made from (`duck_control::model::mouth_command`), and the angle a legacy policy's mouth
/// servo is sent.
///
/// The same precedence the loop drives a legacy policy's mouth by — the chorale writes the servo
/// after the theremin does — so a chorale that is up owns it, a theremin that is up next, then a
/// client's opening or the idle yawn, whichever is wider. Each is an opening, 0 closed to 1 open,
/// and 0 is closed for both families: −5°, past shut, so the beak grips what it holds.
fn mouth_wanted(theremin: Option<f64>, chorale: Option<f64>, open: f64) -> f64 {
    duck_control::model::mouth_target(chorale.or(theremin).unwrap_or(open))
}

/// [`drop_unloadable_overrides`] with the check injected, so its two rules can be tested on a
/// machine that has no ONNX Runtime — which is every machine this repository's tests run on, and
/// is itself one of the cases the rules are about.
fn drop_unloadable_overrides_with(
    policy_params: &mut params::PolicyParams,
    errors: &mut OverrideErrors,
    validate: impl Fn(&std::path::Path) -> Result<(), PolicyError>,
) {
    if !policy_params.enabled {
        return;
    }
    // A `walk = "none"` already in the file, from a `policy load walk none` this daemon used to
    // accept. `resolved` now falls back rather than panicking, so the robot walks — but it walks
    // with something the config does not name, which is exactly what this reports.
    if policy_params
        .slot(Slot::Walk)
        .as_deref()
        .is_some_and(params::is_none_sentinel)
    {
        tracing::error!("[policy] walk = \"none\" cannot be honoured; using this robot's own");
        errors.set(
            Slot::Walk,
            "the walking policy cannot be switched off; using this robot's own".to_owned(),
        );
        policy_params.set_slot(Slot::Walk, None);
    }

    for slot in Slot::ALL {
        if policy_params.slot(slot).is_none() {
            continue;
        }
        let cfg = policy_params.resolved();
        // A slot set to the literal "none" resolves to nothing, and disabling a capability on
        // purpose is not a fault to fall back from.
        let Some(path) = cfg.slot(slot) else {
            continue;
        };
        let Err(e) = validate(path) else {
            continue;
        };
        if e.path().is_none() {
            tracing::error!(error = %e, "cannot validate policies at all; leaving config alone");
            return;
        }
        tracing::error!(
            slot = slot.as_str(),
            path = %path.display(),
            error = %e,
            "override will not load; falling back to this slot's default"
        );
        errors.set(slot, e.to_string());
        policy_params.set_slot(slot, None);
    }

    // After the slots, because a skill slot that was just dropped may fall back to an entry here.
    let manifest = params::set_manifest();
    for skill in policy_params.skills.clone() {
        // `[policy] roulade = ...` decides what the `roulade` skill runs, so the entry's own file is
        // not one this robot opens.
        let slot = Slot::SKILLS.into_iter().find(|s| s.as_str() == skill.name);
        if slot.is_some_and(|slot| policy_params.slot(slot).is_some()) {
            continue;
        }
        let Some(path) = skill.resolved_path() else {
            continue;
        };
        if params::is_release_policy(&path, manifest.as_ref()) {
            continue;
        }
        let Err(e) = validate(&path) else {
            continue;
        };
        if e.path().is_none() {
            tracing::error!(error = %e, "cannot validate policies at all; leaving config alone");
            return;
        }
        policy_params.skills.retain(|s| *s != skill);
        let replaced = policy_params
            .resolved_skills_with(manifest.as_ref())
            .iter()
            .any(|s| s.name == skill.name);
        tracing::error!(
            skill = %skill.name,
            path = %path.display(),
            error = %e,
            replaced,
            "configured skill will not load; leaving it out"
        );
        let reason = if replaced {
            format!("{e}; running this robot's own {} instead", skill.name)
        } else {
            e.to_string()
        };
        errors.skills.push((skill.name, reason));
    }
}

/// Why a skill this robot's config names is not one it has, or `None` when that is not the case.
///
/// For the answers that would otherwise say "no such skill" about a name the caller can see in the
/// config. A skill that fell back to the shipped one is still there to ask for, so it is not this.
fn dropped_skill(state: &RobotState, skill: &str) -> Option<String> {
    if do_names(&state.policies.load(), &state.emotions)
        .iter()
        .any(|s| s == skill)
    {
        return None;
    }
    let errors = state.skill_errors.load();
    let (_, reason) = errors.iter().find(|(name, _)| name == skill)?;
    Some(format!(
        "{skill:?} is configured but its policy would not load: {reason}"
    ))
}

struct RobotState {
    /// Epoch for every timestamp below. `Instant` so the clock cannot go backwards.
    started: Instant,
    /// The control loop's period, ns: the spacing of `state_tx`'s samples, which a decimated
    /// subscription needs to tell a late tick from an early one ([`Decimator`]).
    tick_ns: u64,
    ticks: AtomicU64,
    /// Ticks whose work overran the period. Cumulative, for diagnosis; the rate check is
    /// what catches a sustained problem.
    missed: AtomicU64,
    /// Microseconds since `started` at the last completed tick.
    last_tick_us: AtomicU64,
    /// Achieved rate over the last window, as `f64::to_bits`. Zero until the first window
    /// closes, which is why the stall check carries the first second.
    achieved_hz: AtomicU64,
    /// Consecutive failed bus reads. Reset by any success.
    consecutive_errors: AtomicU32,
    /// Failed attempts to bring the bus up — opening it, verifying its registers, or
    /// reading the startup pose. Non-zero means the loop is still waiting for a robot to
    /// answer and has never commanded anything.
    startup_bus_failures: AtomicU32,
    /// The servo IDs the last ping round found silent: while waiting for the bus, and on a
    /// running loop during a run of failed reads ([`CENSUS_INTERVAL`]). Empty on a working bus,
    /// and when the port would not open or the ping itself failed — then nothing was learned.
    bus_missing: ArcSwap<Vec<u8>>,
    /// The same rounds: every servo answered and the IMU board did not.
    imu_missing: AtomicBool,
    /// Motor-bus voltage, EMA-smoothed, as `f64::to_bits`. Zero means *not read yet* — a
    /// distinction that has to survive to the wire, since zero volts and unknown volts look
    /// nothing alike to whoever is deciding whether to charge the robot.
    battery_v: AtomicU64,
    /// Hottest servo of the last thermal sample: temperature as `f64::to_bits`, and which
    /// joint it was. Zero means *not read yet*, same as the battery.
    motor_max_c: AtomicU64,
    motor_mean_c: AtomicU64,
    /// Index into [`duck_control::JOINT_NAMES`] of the hottest joint.
    motor_hottest: AtomicU32,
    /// The Goal PWM last written while `bus.battery_voltage_based_pwm_limit` is on, for
    /// `robot.health`. Zero means *not written* — off, or before the first write — since a
    /// written Goal PWM is never 0.
    goal_pwm: AtomicU32,
    /// Hottest board thermal zone, as `f64::to_bits`. Zero means no reading — off Linux, or a
    /// kernel with no thermal sysfs ([`soc`]).
    cpu_temp_c: AtomicU64,
    /// What the board's clock is capped at, and how far the thermal governor wound it down.
    ///
    /// A swap rather than four atomics, because the four numbers are one reading: a level
    /// paired with the ceiling from a different sample would describe a board that never
    /// existed. `None` until the first sample, and forever on a board with no `cpufreq` sysfs.
    cpu_throttle: ArcSwapOption<proto::CpuThrottle>,
    /// Mirrors of the bus's own IMU diagnostics, refreshed with the thermal sample. Held here
    /// so the IPC side can report them without touching the loop's IO.
    imu_stale_blocks: AtomicU64,
    /// Stale reads in a row as of the last sample. Sampled rather than watched, which is fine
    /// for the fault it describes: a board that has stopped refreshing keeps repeating, so its
    /// run is still growing whenever the next sample lands.
    imu_stale_run: AtomicU64,
    imu_ready: AtomicBool,
    shutdown: AtomicBool,
    /// What `robot.flashlight` last asked for, as [`leds::Flashlight`] stores it.
    flashlight: AtomicU8,
    /// How bright, in thousandths of full: [`leds::flashlight_level`] of the last call that lit it.
    flashlight_level: std::sync::atomic::AtomicU16,
    /// Whether this board has a flashlight, so `robot.flashlight` refuses on one that does not
    /// rather than accepting into the dark. Read once: an LED does not appear on a running board.
    has_flashlight: bool,
    /// Wakes the LED task now, rather than at its next second — a flashlight press, the shutdown.
    leds_changed: tokio::sync::Notify,
    /// Fan-out for `robot.state`. Bounded and lossy by design — see [`STATE_BUFFER`].
    state_tx: tokio::sync::broadcast::Sender<proto::RobotState>,
    /// What `btd` should be advertising, published when it changes.
    ///
    /// A broadcast channel like the state stream, and for the same reason: `btd` subscribes, and a
    /// `robotd` with nobody subscribed must not be blocked by that. Small buffer — a subscriber
    /// that has fallen behind on beacons wants the newest one, not a backlog of beats that have
    /// already passed.
    chorale_tx: tokio::sync::broadcast::Sender<proto::ChoraleAdvertise>,
    /// Fan-out for `head_imu.stream` on a `beta` (see [`head_imu`]). Lossy like the state stream:
    /// a subscriber that falls behind loses samples, the reader never waits.
    head_imu_tx: tokio::sync::broadcast::Sender<proto::HeadImuFrame>,
    /// What a `head_imu.stream` subscriber is told before the frames: the chip, or why none.
    head_imu: head_imu::HeadImuStatus,
    /// Which board this robot is (`[board] version`). Decides the body IMU's mount.
    board: robotd_params::board::Board,
    /// Why the policy is not loaded, if it is not. Set once at startup; the loop keeps
    /// running and holds the pose, so a broken bundle is a rollback rather than a crash.
    policy_error: ArcSwapOption<String>,
    /// Why the last policy change failed, when it named no slot to blame it on.
    ///
    /// **Not [`RobotState::policy_error`]**, and the difference is the health verdict.
    /// That one is the release's own policy failing to load, which is unhealthy and rolls the
    /// release back. This is somebody's *change* failing — a reload after a skill was added, a
    /// whole-robot reset — where the robot is still running the policy it had, so it is degraded
    /// and a rollback would fix nothing.
    ///
    /// A change to one slot is reported on that slot instead, which says more.
    policy_change_error: ArcSwapOption<String>,
    /// Why the user config layer was set aside at startup, if it was
    /// ([`Params::user_layer_rejected`]). Degraded, never unhealthy: it is a file on this board,
    /// so no release the update gate could revert to would read it any differently.
    config_error: Option<String>,
    /// Which policy files this process is running, as file names. `None` when the policy is
    /// disabled.
    ///
    /// From the params rather than from the loaded network, and therefore known before the
    /// control thread has finished loading anything — a client that subscribes during startup
    /// gets the answer rather than a race. What *failed* to load is `policy_error`; this is
    /// what was asked for, and the pair is what distinguishes "no policy wanted" from "the
    /// policy this release ships would not load".
    ///
    /// **One swap for the whole set rather than seven fields**, because a mode switch replaces
    /// all of them at once: a reader that caught `walk` from roller beside `stand` from walking
    /// would be told about a robot that does not exist. Swapped by the control loop, which is
    /// the only thing that loads a policy.
    policies: ArcSwap<PolicyNames>,
    /// The per-slot report `robot.policies` serves — paths, origins, and any slot whose override
    /// could not be loaded.
    ///
    /// Beside [`Self::policies`] rather than replacing it: that one is read every time a client
    /// asks which skills exist, on a hot path, and answers with file names alone. This is the
    /// whole picture and is read when somebody asks a question about policies, which is rare.
    /// Swapped together and by the same thread, so the two cannot disagree.
    policy_slots: ArcSwap<Vec<proto::PolicySlot>>,
    /// The configured skills that were left out because their file would not load, with why.
    /// Swapped with the two above; see [`drop_unloadable_overrides`].
    skill_errors: ArcSwap<Vec<(String, String)>>,
    /// `[policy] enabled`. A startup constant — nothing switches it at runtime — and it is here
    /// because `robot.policies` has to distinguish a robot that is deliberately holding its pose
    /// from one whose slots merely look empty.
    policy_enabled: bool,
    /// The config file this robot was started with, for the two calls that write it.
    ///
    /// Everything else here reads config once at startup and keeps what it parsed. `pad.bind` has
    /// to write, because `padd` re-reads `[pad]` from the file every second — a binding held only
    /// in memory would be reverted before anybody let go of the phone.
    config_path: PathBuf,
    /// Whether this robot can make a sound at all: audio enabled, and a bank with wavs in
    /// it. Same job as the `policy_*` fields above — false is "this robot cannot do that",
    /// which is what lets `dispatch` refuse a `robot.sound` with a reason instead of
    /// accepting it into silence. Read once at startup, like the policies: the postinstall
    /// renders the bank and restarts robotd, so a bank cannot appear under a running one.
    has_voice: bool,
    /// The emotions `robot.do` plays, from `[emotions] dir`. Read once at startup, like the voice
    /// bank: adding one is copying its files and restarting this daemon.
    emotions: emotion::Library,
    /// Whether a theremin can be picked up: the params allow one, and the depth stream is
    /// actually delivering frames. Published by the loop rather than read once at startup,
    /// because unlike a voice bank the sensor comes and goes — `tofd` restarts, the ToF
    /// drops off the I²C bus — and an accepted theremin on a duck with no depth is a
    /// feature that silently does nothing.
    theremin_ready: AtomicBool,
    /// Whether laser tracking is switched on, and whether a theremin is up — the loop's own
    /// knowledge, republished every tick for `robot.mode`, which is what a phone on Bluetooth
    /// reads to know which game the duck is playing (it has no `robot.state` stream).
    laser_on: AtomicBool,
    theremin_on: AtomicBool,
    /// Whether `[theremin] enabled` allows an instrument at all, and there is a voice to play
    /// it in. Read once at startup, like the policies — and kept separate from
    /// [`State::theremin_ready`] so that the refusal can name the switch. Off is the default,
    /// so "the feature is not turned on" is the answer most of these refusals want, and
    /// sending that person to look at `tofd` wastes their evening.
    theremin_allowed: bool,
    /// Whether [`play_dead`] can run: `[safety] limp_fall`, whose sequence gets it up again.
    plays_dead: bool,
    /// Whether this robot's config allows it to sing with others. Read once at startup, like the
    /// policies: `[chorale] accept`, false by default.
    chorale_accepted: bool,
    /// `[social] sing`: a chorale the duck's own brain asks for, accepted while it is on its own.
    chorale_sing: Option<bool>,
    /// `walk` or `roller`, as `robot.mode` reports it.
    ///
    /// Not constant any more: `robot.setMode` switches it while the robot runs, so this is stored
    /// rather than read from the params it started as. An `AtomicU8` over [`Mode`] because it is
    /// read on the IPC side and written by the control loop, and there is nothing to allocate.
    mode: AtomicU8,
    /// Published by the loop so the IPC side can answer without consulting it.
    fallen: AtomicBool,
    /// The policy is driving and has been asked for a non-zero velocity.
    moving: AtomicBool,
    /// Torque is on and the joints are at the home pose, so the policy can drive.
    ///
    /// False covers two different states on purpose — never brought up, and ramping — because a
    /// client can act on neither: the answer to both is "wait, or press Start". The journal
    /// distinguishes them.
    homed: AtomicBool,
    /// The footstep policy and its planner are loaded in the running controller. Published by
    /// the loop every tick, so `robot.footstepGoal` refuses exactly what the loop would drop.
    footsteps_ready: AtomicBool,
    /// What the robot is in the middle of that a restart or a reload must not cut short, as a
    /// [`Busy`] byte. Published by the loop every tick; read by `robot.safeToRestart`, which is
    /// what `updaterd` waits on before an update restarts this daemon or a model refresh asks it
    /// to reload.
    busy: AtomicU8,
    /// The footstep files a reload was last asked for because they arrived after the controller
    /// was built, by modification time, and when — [`footsteps_arrived`].
    footsteps_reload_asked: std::sync::Mutex<Option<FootstepsAsked>>,
    /// Where the odometry puts the trunk, x and y in metres, as `f64` bits. Published by the
    /// loop every tick, for `robot.footstepGoal` to measure a goal given in that world from.
    odom_xy: [AtomicU64; 2],

    /// Where the duck is in the sit↔stand cycle, as a [`control::Seat`] byte.
    ///
    /// **Published because "stand up" means two different calls**, and because what a robot may
    /// start depends on it. On the wire it is `sitting` — the seat or the way into it. A duck on its feet stands with
    /// `robot.init`; a duck in the seat is *held* there by a latch this daemon drives, and `init`
    /// argues with it rather than winning. What ends a sit is `robot.do sit_toggle`, and a client
    /// cannot know which of the two to send without this — the playground sent `init` at a seated
    /// duck and watched the two fight.
    ///
    /// Not `busy`: a seated duck is parked, not travelling, which is the distinction
    /// [`control::Controller::busy`] already draws.
    ///
    /// A byte rather than the bool it was, so `robot.do` can refuse what the loop would drop:
    /// the glide down and the rise each refuse moves the bool could not tell apart from the
    /// states either side of them. [`control::pose_blocks`] is the rule both ask.
    seat: AtomicU8,

    /// The vet book: the robot's lifetime record. The loop hands it what it counted once a second
    /// and never waits for it — see [`vetbook`].
    vetbook: vetbook::Book,

    period_us: u64,
    min_achieved_hz: f64,
    stall_periods: u32,
    max_consecutive_errors: u32,
    force_unhealthy: bool,
    force_busy: bool,
}

impl RobotState {
    fn new(
        params: &Params,
        config_path: &std::path::Path,
        force_unhealthy: bool,
        force_busy: bool,
    ) -> Self {
        Self {
            started: Instant::now(),
            tick_ns: u64::try_from(params.period().as_nanos()).unwrap_or(u64::MAX),
            ticks: AtomicU64::new(0),
            missed: AtomicU64::new(0),
            last_tick_us: AtomicU64::new(0),
            achieved_hz: AtomicU64::new(0),
            consecutive_errors: AtomicU32::new(0),
            startup_bus_failures: AtomicU32::new(0),
            bus_missing: ArcSwap::from_pointee(Vec::new()),
            imu_missing: AtomicBool::new(false),
            battery_v: AtomicU64::new(0),
            motor_max_c: AtomicU64::new(0),
            motor_mean_c: AtomicU64::new(0),
            motor_hottest: AtomicU32::new(0),
            goal_pwm: AtomicU32::new(0),
            cpu_temp_c: AtomicU64::new(0),
            cpu_throttle: ArcSwapOption::empty(),
            imu_stale_blocks: AtomicU64::new(0),
            imu_stale_run: AtomicU64::new(0),
            imu_ready: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
            flashlight: AtomicU8::new(0),
            flashlight_level: std::sync::atomic::AtomicU16::new(leds::FULL),
            has_flashlight: leds::flashlight_fitted(),
            leds_changed: tokio::sync::Notify::new(),
            state_tx: tokio::sync::broadcast::Sender::new(STATE_BUFFER),
            chorale_tx: tokio::sync::broadcast::Sender::new(8),
            head_imu_tx: tokio::sync::broadcast::Sender::new(head_imu::FRAME_BUFFER),
            head_imu: head_imu::HeadImuStatus::new(),
            board: params.board.version,
            policy_error: ArcSwapOption::empty(),
            policy_change_error: ArcSwapOption::empty(),
            config_error: params.user_layer_rejected.clone(),
            policies: ArcSwap::from_pointee(PolicyNames::of(&params.policy.resolved())),
            policy_slots: ArcSwap::from_pointee(slot_report(
                &params.policy,
                &params.policy.resolved(),
                &OverrideErrors::default(),
            )),
            skill_errors: ArcSwap::from_pointee(Vec::new()),
            policy_enabled: params.policy.enabled,
            config_path: config_path.to_owned(),
            has_voice: params.audio.enabled && has_any_wav(&params.audio.bank),
            emotions: emotion::Library::load_release(&params.emotions.dir),
            theremin_ready: AtomicBool::new(false),
            laser_on: AtomicBool::new(false),
            theremin_on: AtomicBool::new(false),
            plays_dead: params.safety.limp_fall,
            theremin_allowed: params.theremin.enabled && params.audio.enabled,
            chorale_accepted: params.chorale.accept,
            chorale_sing: params.social.sing,
            mode: AtomicU8::new(mode_code(params.policy.mode)),
            fallen: AtomicBool::new(false),
            moving: AtomicBool::new(false),
            homed: AtomicBool::new(false),
            footsteps_ready: AtomicBool::new(false),
            busy: AtomicU8::new(Busy::Idle as u8),
            footsteps_reload_asked: std::sync::Mutex::new(None),
            odom_xy: [AtomicU64::new(0), AtomicU64::new(0)],
            seat: AtomicU8::new(control::Seat::Up.as_u8()),
            // In memory until `main` opens the robot's own; tests keep it that way.
            vetbook: vetbook::Book::open(None, env!("CARGO_PKG_VERSION")),
            period_us: params.period().as_micros() as u64,
            min_achieved_hz: params.update_gate.min_achieved_hz,
            stall_periods: params.update_gate.stall_periods,
            max_consecutive_errors: params.update_gate.max_consecutive_errors,
            force_unhealthy,
            force_busy,
        }
    }

    fn health(&self) -> proto::HealthResult {
        // Everything the robot can say about itself, attached to every answer whatever the
        // verdict — and consulted by none of the checks below.
        //
        // Two separate jobs in one method, deliberately. `healthy`/`degraded` are the update
        // system's inputs and may only reflect what a *release* can be blamed for. The rest
        // is a description of the robot for whoever is looking at it, and it travels on the
        // same answer because a robot behaving oddly is asked exactly one question, once.
        let describe =
            |healthy: bool, degraded: bool, reason: Option<String>| proto::HealthResult {
                healthy,
                degraded,
                reason,
                battery: self.battery(),
                goal_pwm: match self.goal_pwm.load(Ordering::Relaxed) {
                    0 => None,
                    pwm => Some(pwm as u16),
                },
                motors: self.motor_thermal(),
                cpu_temp_c: {
                    // Zero is "never read", the same sentinel the battery uses: a board at
                    // 0 °C is a sensor that is not there, not a cold robot.
                    let c = f64::from_bits(self.cpu_temp_c.load(Ordering::Relaxed));
                    (c > 0.0).then_some(c)
                },
                cpu_throttle: self.cpu_throttle.load_full().map(|t| *t),
                control_loop: Some(self.loop_health()),
                bus: proto::BusHealth {
                    consecutive_errors: self.consecutive_errors.load(Ordering::Relaxed),
                    startup_failures: self.startup_bus_failures.load(Ordering::Relaxed),
                    missing: self.bus_missing.load().as_ref().clone(),
                },
                imu: Some(proto::ImuHealth {
                    ready: self.imu_ready.load(Ordering::Relaxed),
                    stale_blocks: self.imu_stale_blocks.load(Ordering::Relaxed),
                    consecutive_stale_blocks: self.imu_stale_run.load(Ordering::Relaxed),
                    missing: self.imu_missing.load(Ordering::Relaxed),
                }),
            };

        let unhealthy = |reason: String| describe(false, false, Some(reason));
        // Not healthy, but not the release's fault either — see `HealthResult::degraded`.
        let degraded = |reason: String| describe(false, true, Some(reason));

        if self.force_unhealthy {
            return unhealthy("forced unhealthy by --unhealthy".into());
        }

        // "Starting" is not "started". The gate polls, so it will see the transition.
        if self.ticks.load(Ordering::Relaxed) == 0 {
            // Distinguish "starting" from "cannot see a robot". Both mean no ticks, but only
            // one of them is going to resolve on its own, and the update system quotes this
            // string as the reason it rolled a release back — so it has to name the cause.
            let waiting = self.startup_bus_failures.load(Ordering::Relaxed);
            if waiting > 0 {
                // Degraded, not unhealthy: an unpowered bench board must not roll back every
                // release shipped to it. The bus not answering is the same before and after.
                let after = format!("after {waiting} attempts");
                return degraded(
                    self.silent_hardware(&after)
                        .unwrap_or_else(|| no_robot_on_the_bus(&after)),
                );
            }
            return unhealthy("control loop has not completed a cycle yet".into());
        }

        // A daemon that came up but cannot run its policy is not healthy, however well the
        // loop is ticking. This is what makes the updater roll back a release whose bundle
        // is wrong, instead of leaving a robot that holds a pose and never walks again.
        if let Some(reason) = self.policy_error.load_full() {
            return unhealthy(format!("policy unavailable: {reason}"));
        }

        // A slot running its default because an override would not load. Degraded rather than
        // unhealthy, and the distinction is load-bearing: this is a property of the *board* —
        // somebody's file is missing — so reverting the daemon cannot fix it, and gating on it
        // would make every subsequent release fail its health check over a stale config line.
        // The robot walks; it walks with the policy it shipped with, and says so.
        let fell_back = self.policy_slots.load();
        let fell_back: Vec<String> = fell_back
            .iter()
            .filter_map(|slot| slot.error.as_ref().map(|e| format!("{}: {e}", slot.slot)))
            .collect();
        // A configured skill whose file would not load: the same property of the board, and the
        // same verdict. The robot walks and does everything else it is asked.
        let skills: Vec<String> = self
            .skill_errors
            .load()
            .iter()
            .map(|(name, e)| format!("{name}: {e}"))
            .collect();
        let mut reasons = Vec::new();
        if !fell_back.is_empty() {
            reasons.push(format!(
                "using the default policy where an override would not load — {}",
                fell_back.join("; ")
            ));
        }
        if !skills.is_empty() {
            reasons.push(format!(
                "configured skills that would not load — {}",
                skills.join("; ")
            ));
        }
        if !reasons.is_empty() {
            return degraded(reasons.join("; "));
        }

        // A reload or a reset that would not build. Same verdict and the same reasoning as the
        // slots above: the robot kept the policy it had, so it walks, and no release the update
        // gate could revert to would change the outcome.
        if let Some(reason) = self.policy_change_error.load_full() {
            return degraded(format!("the last policy change did not take — {reason}"));
        }

        let errors = self.consecutive_errors.load(Ordering::Relaxed);
        if errors >= self.max_consecutive_errors {
            // The same hardware as the waiting branch above, and the same verdict: a servo
            // unplugged while the loop runs is the servo unplugged at boot, and reverting the
            // daemon finds neither. Only a run where the ping round heard every device — or had
            // nothing to say — is left unhealthy, because then it is the reading that fails.
            if let Some(reason) =
                self.silent_hardware(&format!("after {errors} consecutive failed reads"))
            {
                return degraded(reason);
            }
            return unhealthy(format!("{errors} consecutive bus read failures"));
        }

        // A wedged loop stops stamping. This is what turns a hung control thread into an
        // honest answer instead of a socket that keeps saying "healthy" forever.
        let now_us = self.started.elapsed().as_micros() as u64;
        let stale_us = now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed));
        let stall_limit_us = self.period_us.saturating_mul(self.stall_periods as u64);
        if stale_us > stall_limit_us {
            return unhealthy(format!("control loop stalled for {} ms", stale_us / 1000));
        }

        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        if hz > 0.0 && hz < self.min_achieved_hz {
            return unhealthy(format!(
                "control loop at {hz:.1} Hz, below the {:.1} Hz floor",
                self.min_achieved_hz
            ));
        }

        // Last, so it never hides an unhealthy verdict above: the robot is running, on the
        // image's settings instead of its owner's, and the owner needs to know which file to fix.
        if let Some(reason) = &self.config_error {
            return degraded(format!(
                "running without this robot's own settings, which are invalid — {reason}"
            ));
        }

        describe(true, false, None)
    }

    /// What the last ping round found silent, in the words someone goes and looks with — or
    /// `None` when it found nothing, or there has been no round to go on.
    ///
    /// `after` is what was failing while it was asked: attempts at bringing the bus up, or a run
    /// of failed reads on a running loop.
    fn silent_hardware(&self, after: &str) -> Option<String> {
        let bus = proto::BusHealth {
            missing: self.bus_missing.load().as_ref().clone(),
            ..Default::default()
        };
        // Some servos answering is not "no robot": the robot is there with parts of it
        // unplugged, and the fix is finding those, not the power switch.
        if bus.partly_missing() {
            let one = bus.missing.len() == 1;
            return Some(format!(
                "servo{} {} not answering on the motor bus {after}; {} plugged in?",
                if one { "" } else { "s" },
                bus.describe_missing(),
                if one { "is it" } else { "are they" },
            ));
        }
        if !bus.missing.is_empty() {
            return Some(no_robot_on_the_bus(after));
        }
        // Every servo answering is a robot, whatever the read went on to do.
        if self.imu_missing.load(Ordering::Relaxed) {
            return Some(format!(
                "the IMU board (id {}) is not answering on the motor bus {after}; \
                 is it plugged in?",
                duck_control::model::IMU_DXL_ID,
            ));
        }
        None
    }

    /// The loop's own numbers, as the readout reports them.
    fn loop_health(&self) -> proto::LoopHealth {
        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        let now_us = self.started.elapsed().as_micros() as u64;
        proto::LoopHealth {
            target_hz: 1_000_000.0 / self.period_us as f64,
            // Zero is the "no window has closed yet" sentinel, not a measured rate.
            achieved_hz: (hz > 0.0).then_some(hz),
            ticks: self.ticks.load(Ordering::Relaxed),
            missed: self.missed.load(Ordering::Relaxed),
            last_tick_age_ms: now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed))
                / 1000,
        }
    }

    /// The hottest servo of the last thermal sample, or `None` before the first one.
    fn motor_thermal(&self) -> Option<proto::MotorThermal> {
        let max_c = f64::from_bits(self.motor_max_c.load(Ordering::Relaxed));
        if max_c <= 0.0 {
            return None;
        }
        let hottest = self.motor_hottest.load(Ordering::Relaxed) as usize;
        Some(proto::MotorThermal {
            hottest: duck_control::JOINT_NAMES
                .get(hottest)
                .unwrap_or(&"unknown")
                .to_string(),
            max_c,
            mean_c: f64::from_bits(self.motor_mean_c.load(Ordering::Relaxed)),
        })
    }

    /// The last battery reading, mapped to a percentage — or `None` if there has not been
    /// one.
    ///
    /// Zero is the "never read" sentinel rather than a measurement: the atomic starts there,
    /// and a robot whose bus cannot answer never leaves it. Reporting that as `0.00 V, 0%`
    /// would put a flat-battery warning in front of anyone whose robot has been up for less
    /// than a second.
    fn battery(&self) -> Option<proto::Battery> {
        let volts = f64::from_bits(self.battery_v.load(Ordering::Relaxed));
        (volts > 0.0).then(|| proto::Battery {
            volts,
            percent: duck_control::battery_percent(volts),
        })
    }

    fn safe_to_restart(&self) -> proto::SafeToRestartResult {
        if self.force_busy {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("forced busy by --busy".into()),
            };
        }
        // Restarting motor control mid-stride is how a robot falls over
        // (`updater-design.md` §7.2). A robot that is merely standing, or already down, is
        // safe to interrupt — it is going nowhere either way.
        if self.moving.load(Ordering::Relaxed) && !self.fallen.load(Ordering::Relaxed) {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("the robot is walking".into()),
            };
        }
        // A fetch, a walk to a place, a skill or a scripted move: each runs on a network whose
        // swap sends the robot home first, and a robot sent home mid-grasp has dropped the thing.
        if let Some(reason) = Busy::from_u8(self.busy.load(Ordering::Relaxed)).reason() {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some(reason.into()),
            };
        }
        proto::SafeToRestartResult {
            safe: true,
            reason: None,
        }
    }
}

#[tokio::main]
async fn main() -> ExitCode {
    // Rust ignores SIGPIPE, which turns `robotd ... | head` into a panic.
    unsafe { libc::signal(libc::SIGPIPE, libc::SIG_DFL) };

    let args = Args::parse();

    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    let explicit = args.params.is_some();
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));
    // At startup as well as on the first edit, so the old edits move to the layer an OS update
    // keeps even on a robot nobody edits. Only where there is a `/var/lib/robot` — on a laptop
    // running the default path there is nothing to adopt into.
    if let Some(user) = params::user_layer_for(&params_path)
        && user.parent().is_some_and(std::path::Path::is_dir)
    {
        match params::edit::adopt_base_edits(&params_path, &user) {
            Ok(keys) if keys.is_empty() => {}
            Ok(keys) => tracing::warn!(
                ?keys,
                to = %user.display(),
                "moved this robot's own settings out of the base config, once"
            ),
            Err(e) => tracing::error!(
                error = %e,
                "could not move this robot's settings into its user config; they still apply \
                 from the base, and the next start tries again"
            ),
        }
    }
    let mut params = match Params::load(&params_path, explicit) {
        Ok(params) => params,
        Err(e) => {
            tracing::error!(error = %e, "bad params");
            return ExitCode::FAILURE;
        }
    };
    if let Some(port) = args.port.clone() {
        params.bus.port = port;
    }
    if args.no_policy {
        params.policy.enabled = false;
    }

    if let Some(Command::Init { duration }) = args.command {
        // init opens the motor bus itself. Keep ownership until the whole ramp returns,
        // so neither a daemon nor another init can join it partway through.
        let _instance_lock = match claim_lock(&args.socket) {
            Ok(lock) => lock,
            Err(e) => {
                tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
                return ExitCode::FAILURE;
            }
        };
        duck_ipc_proto::log_startup_identity!("robotd");
        return run_init(&params, duration);
    }

    // Own the endpoint before publishing an identity or starting a thread that can touch
    // the motors. Keep the lock through control-thread shutdown and socket cleanup.
    let (_instance_lock, listener) = match claim_socket(&args.socket).await {
        Ok(owned) => owned,
        Err(e) => {
            tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
            return ExitCode::FAILURE;
        }
    };
    duck_ipc_proto::log_startup_identity!("robotd");

    let mut state = RobotState::new(&params, &params_path, args.unhealthy, args.busy);
    let vetbook_path = args.vetbook.clone().or_else(|| {
        (!args.fake && args.sim.is_none()).then(|| PathBuf::from(vetbook::DEFAULT_PATH))
    });
    state.vetbook = vetbook::Book::open(vetbook_path, env!("CARGO_PKG_VERSION"));
    let state = Arc::new(state);

    if args.unhealthy {
        tracing::warn!("--unhealthy: will report unhealthy, so updates will roll back");
    }
    if args.busy {
        tracing::warn!("--busy: will refuse restarts, so updates will be held off");
    }

    let intents = Arc::new(Intents::new());
    // Where the duck on its own starts; `robot.autonomous` (an NFC tag, `robotctl autonomous`)
    // changes it until the next boot. Not on a robot booting on wheels: see
    // `ROLLER_NOT_AUTONOMOUS`.
    let on_wheels = params.policy.mode == Mode::Roller;
    if params.autonomous.enabled && on_wheels {
        tracing::warn!("[autonomous] enabled, but this robot boots in roller mode — left off");
    }
    intents.set_autonomous(params.autonomous.enabled && !on_wheels);

    start_head_imu(&state, &params, args.fake || args.sim.is_some());

    // The real thing. `setsid` detaches the command from this process's cgroup, so the
    // poweroff proceeds while systemd is busy killing robotd itself.
    let poweroff: PowerOff = Arc::new(|| {
        let result = std::process::Command::new("setsid")
            .args(["sh", "-c", "systemctl poweroff"])
            .spawn();
        if let Err(e) = result {
            tracing::error!(error = %e, "cannot power off");
        }
    });

    let control = match spawn_control_thread(
        &args,
        &params,
        Arc::clone(&state),
        Arc::clone(&intents),
        poweroff,
    ) {
        Ok(handle) => handle,
        Err(e) => {
            tracing::error!(error = %e, "cannot start the control loop");
            return ExitCode::FAILURE;
        }
    };

    let leds = tokio::spawn(leds::run(Arc::clone(&state)));
    let vetbook_saver = tokio::spawn({
        let state = Arc::clone(&state);
        async move {
            let mut every = tokio::time::interval(vetbook::SAVE_INTERVAL);
            every.tick().await;
            loop {
                every.tick().await;
                let state = Arc::clone(&state);
                let _ = tokio::task::spawn_blocking(move || state.vetbook.save()).await;
            }
        }
    });

    // Until NTP sets the clock, every few seconds: the vet book re-dates what it wrote with an
    // unset one (`vetbook::Book::settle_clock`). The shorter the gap, the less it has to guess.
    tokio::spawn({
        let state = Arc::clone(&state);
        async move {
            let mut every = tokio::time::interval(std::time::Duration::from_secs(5));
            loop {
                every.tick().await;
                let state = Arc::clone(&state);
                let set = tokio::task::spawn_blocking(move || state.vetbook.settle_clock()).await;
                if set.unwrap_or(true) {
                    break;
                }
            }
        }
    });

    let serving = serve(
        Arc::clone(&state),
        Arc::clone(&intents),
        listener,
        args.socket.clone(),
    );
    let mut code = ExitCode::SUCCESS;
    tokio::select! {
        result = serving => {
            if let Err(e) = result {
                tracing::error!(error = %e, "IPC server stopped");
                code = ExitCode::FAILURE;
            }
        }
        _ = shutdown() => tracing::info!("shutting down"),
    }

    // Ask the loop to stop and let it finish the tick it is in, rather than aborting
    // mid-transaction and leaving a half-written packet on the bus.
    state.shutdown.store(true, Ordering::Relaxed);
    state.leds_changed.notify_one();
    let _ = control.join();
    // After the loop, which hands over its last second of counting as it stops.
    vetbook_saver.abort();
    state.vetbook.save();
    // Bounded: an LED write that hangs on the expander must not hold the daemon up.
    let _ = tokio::time::timeout(Duration::from_secs(1), leds).await;
    let _ = std::fs::remove_file(&args.socket);
    code
}

/// Enable torque and ramp to the home pose.
#[cfg(target_os = "linux")]
fn run_init(params: &Params, duration: Duration) -> ExitCode {
    // The same open as the daemon's, replacement adoption included: `init` is what someone
    // reaches for right after a motor swap, and it must not be the one path that refuses the
    // new servo.
    let mut adopted = None;
    let opened = open_bus(
        &params.bus,
        params.board.version,
        0,
        &mut Vec::new(),
        &mut adopted,
    );
    // The daemon is stopped while `init` runs — it holds the same lock — so the book is this
    // process's to write.
    if let Some(id) = adopted {
        vetbook::Book::load(Some(PathBuf::from(vetbook::DEFAULT_PATH))).adopted(id);
    }
    let Some(mut io) = opened else {
        return ExitCode::FAILURE;
    };
    if let Err(e) = io.set_torque(true) {
        tracing::error!(error = %e, "cannot enable torque");
        return ExitCode::FAILURE;
    }
    // Before the ramp, not after: position_p_gain is a RAM register that survives this
    // process, so whatever was written last is what the robot stands up with. A previous fall
    // leaves `gain_limp` (50) there, and `init` would then take the robot to its home pose at
    // a third of the intended stiffness — soft enough to be a fall risk in the one command
    // whose whole job is establishing a known state.
    //
    // `robotd`'s control loop sets its own gain on the first tick, so this only governs the
    // ramp and the window before the daemon starts — which is exactly the window where the
    // robot is standing up unsupported.
    if let Err(e) = io.set_gain(params.policy.gain) {
        tracing::error!(error = %e, gain = params.policy.gain, "cannot set the position gain");
        return ExitCode::FAILURE;
    }
    if let Err(e) = io.interpolate_to(&DEFAULT_POSITION, duration, Duration::from_millis(20)) {
        tracing::error!(error = %e, "interpolation to the home pose failed");
        return ExitCode::FAILURE;
    }
    tracing::warn!(?duration, "at home pose, torque enabled");
    ExitCode::SUCCESS
}

#[cfg(not(target_os = "linux"))]
fn run_init(_params: &Params, _duration: Duration) -> ExitCode {
    tracing::error!("init needs a real bus; this build is not on the robot");
    ExitCode::FAILURE
}

/// Start the control loop on its own OS thread, with its own current-thread runtime.
///
/// Its own thread because the bus read is *blocking* serial I/O — on a shared runtime it
/// would occupy a worker for the duration of every transaction. Its own runtime so IPC work
/// can never be scheduled in front of a tick. This mirrors the prototype, where the loop
/// likewise had a runtime to itself and everything else lived on threads.
fn spawn_control_thread(
    args: &Args,
    params: &Params,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    poweroff: PowerOff,
) -> std::io::Result<std::thread::JoinHandle<()>> {
    let period = params.period();
    let fake = args.fake;
    let sim = args.sim.clone();
    let bus = params.bus.clone();
    let params = params.clone();
    // So a reload can re-read `[policy]` without a restart. The path rather than the loaded
    // params, because the point is to pick up what has been written since.
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));

    std::thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let runtime = match tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
            {
                Ok(runtime) => runtime,
                Err(e) => {
                    tracing::error!(error = %e, "cannot build the control runtime");
                    return;
                }
            };

            if fake {
                tracing::warn!("--fake: no bus, no robot");
                runtime.block_on(control_loop(
                    FakeIo::at(DEFAULT_POSITION),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // No `open_bus_waiting` equivalent, deliberately: `RemoteIo` connects lazily and
            // reconnects on every tick, so a duck started before its simulator simply reports
            // unhealthy until the simulator answers — which is what a robot with no power on the
            // bus does too, by a different route.
            if let Some(addr) = sim {
                tracing::warn!(%addr, "--sim: the body is in MuJoCo");
                runtime.block_on(control_loop(
                    duck_control::sim::RemoteIo::at(addr),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // Waiting, not one shot. `open_bus` verifies motor registers, which means it
            // talks to the servos — so on an unpowered board it fails and this used to fall
            // straight off the end of the thread. No control loop was ever created, and
            // because nothing had been *attempted* the health reason was the bland "control
            // loop has not completed a cycle yet", forever, whatever happened to the robot
            // afterwards. Retrying the read alone was not enough: execution never got there.
            runtime.block_on(async move {
                // The voice works while the bus does not: a robot waiting on unplugged servos
                // still quacks. Stopped before the loop starts, which then owns the speaker.
                let waiting_voice = WaitingVoice::start(&params, Arc::clone(&intents));
                let io = open_bus_waiting(&bus, &state).await;
                drop(waiting_voice);
                if let Some(io) = io {
                    control_loop(io, state, intents, params, params_path, period, poweroff).await;
                }
            });
        })
}

/// How often the waiting voice looks for a queued sound. The loop takes them every 20 ms tick;
/// this matches it, so a quack sounds the same whether the bus is up or not.
const WAITING_VOICE_POLL: Duration = Duration::from_millis(20);

/// One-shot sounds while the bus is not up yet.
///
/// Sounds are played from the control loop, once a tick — and there are no ticks until the bus
/// answers, so a robot with servos unplugged or unpowered accepted `robotctl quack` and never
/// played it. The speaker needs none of the servos. This plays the queued one-shots from a thread
/// of its own for as long as [`open_bus_waiting`] waits, and is dropped before the loop builds its
/// own voice, so the PCM has one owner at a time.
///
/// One-shots only: the wheee ride, the theremin and the chorale are the loop's, because they
/// follow what the robot is doing, and a robot waiting for its bus is doing nothing.
struct WaitingVoice {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl WaitingVoice {
    /// `None` when audio is off — the IPC refuses sounds then anyway — or the thread will not
    /// start, which only costs the sounds until the bus is up.
    fn start(params: &Params, intents: Arc<Intents>) -> Option<Self> {
        if !params.audio.enabled {
            return None;
        }
        // The same device choice the loop makes, so a board without the configured card plays
        // on ALSA's default here too.
        let audio = params.audio.resolve_devices(&robotd_params::alsa_card_ids(
            &std::fs::read_to_string("/proc/asound/cards").unwrap_or_default(),
        ));
        let mut voice = sound::Sound::new(params.audio.bank.clone(), audio.playback);
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = Arc::clone(&stop);
        let thread = std::thread::Builder::new()
            .name("waiting-voice".into())
            .spawn(move || {
                while !stopped.load(Ordering::Relaxed) {
                    voice.set_muffled(intents.muffled());
                    for tag in intents.take_sounds() {
                        voice.play(tag.as_str(), false);
                    }
                    std::thread::sleep(WAITING_VOICE_POLL);
                }
            })
            .map_err(|e| {
                tracing::warn!(error = %e, "no voice until the bus is up");
            })
            .ok()?;
        Some(Self {
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for WaitingVoice {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// The real bus on the board; a fake elsewhere, so `open_bus_waiting` has one signature.
#[cfg(target_os = "linux")]
type BusIo = duck_control::bus::DynamixelIo;
#[cfg(not(target_os = "linux"))]
type BusIo = FakeIo;

/// Every servo silent, or nothing learned while waiting: the wording for servo power being off.
fn no_robot_on_the_bus(after: &str) -> String {
    format!("no robot on the motor bus {after}; is servo power on and the bus wired?")
}

/// Ping the bus during a run of failed reads and publish what went quiet, for `robot.health`.
///
/// What the round learned replaces the last round's, including learning nothing: a ping that
/// could not be made says nothing about any servo, and leaves health with the read failures alone.
fn take_census<T: RobotIo>(safety: &mut duck_control::safety::Safety<T>, state: &RobotState) {
    let heard_nothing = || duck_control::Census {
        missing: Vec::new(),
        imu_answers: true,
    };
    let census = match safety.census() {
        Ok(census) => census.unwrap_or_else(heard_nothing),
        Err(e) => {
            tracing::warn!(error = %e, "bus reads are failing and the servos cannot be pinged");
            heard_nothing()
        }
    };
    let before = state.bus_missing.load();
    let imu_before = state.imu_missing.load(Ordering::Relaxed);
    // As at startup: the IMU board counts as missing only when every servo answered, since
    // power being off silences it along with them.
    let imu_missing = census.missing.is_empty() && !census.imu_answers;
    if before.as_slice() != census.missing.as_slice() || imu_before != imu_missing {
        if census.anything_missing() {
            tracing::error!(
                missing = ?census.missing,
                imu_answers = census.imu_answers,
                "bus reads are failing and these stopped answering their pings; unplugged?"
            );
        } else if !before.is_empty() || imu_before {
            tracing::warn!("every servo and the IMU board answer again; the reads still fail");
        }
    }
    state.bus_missing.store(Arc::new(census.missing));
    state.imu_missing.store(imu_missing, Ordering::Relaxed);
}

/// Open and verify the bus, waiting for a robot to answer.
///
/// Same reasoning as [`adopt_startup_pose`], one step earlier: an unpowered board cannot
/// pass `check_registers`, and that is a condition someone fixes by flipping a switch, not
/// one to abandon the control loop over.
///
/// Returns `None` only if shutdown is requested while waiting.
async fn open_bus_waiting(bus: &params::Bus, state: &RobotState) -> Option<BusIo> {
    let mut attempt = 0u32;

    while !state.shutdown.load(Ordering::Relaxed) {
        // Logging lives in `open_bus`, which is chatty by design on the first attempt and
        // quiet thereafter — a board waiting overnight must not fill the journal.
        let mut missing = Vec::new();
        let mut imu_missing = false;
        let mut adopted = None;
        let opened = open_bus(bus, state.board, attempt, &mut missing, &mut adopted);
        // Written down whether or not the rest of the bring-up works: the servo is in the joint
        // now, flashed to its ID, and the next attempt will not see it as new.
        if let Some(id) = adopted {
            state.vetbook.adopted(id);
        }
        if let Some(mut io) = opened {
            match imu_answers(&mut io, attempt) {
                Some(true) => {
                    state.startup_bus_failures.store(0, Ordering::Relaxed);
                    state.bus_missing.store(Arc::new(Vec::new()));
                    state.imu_missing.store(false, Ordering::Relaxed);
                    return Some(io);
                }
                Some(false) => imu_missing = true,
                // The ping itself failed: a bus fault, not an answer, so health keeps the
                // generic wording rather than send someone looking for an unplugged board.
                None => {}
            }
        }
        attempt += 1;
        // Published before sleeping, so `robot.health` can name the cause immediately — and
        // which servos, when some answered and these did not, or that it is the IMU board.
        state.bus_missing.store(Arc::new(missing));
        state.imu_missing.store(imu_missing, Ordering::Relaxed);
        state.startup_bus_failures.store(attempt, Ordering::Relaxed);

        // Nothing to retry on a platform that has no bus at all.
        if !cfg!(target_os = "linux") {
            return None;
        }
        tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
    }

    None
}

/// Open and verify the bus, or explain why not.
/// The body IMU's sensor→trunk mount on `board`: the power board stands on edge in a `zero3`
/// and lies flat in a `beta`.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))] // the bus is opened on Linux only
fn body_imu_mount(board: robotd_params::board::Board) -> [f64; 4] {
    use duck_control::imu::SflpDecoder;
    match board {
        robotd_params::board::Board::Zero3 => SflpDecoder::DEFAULT_MOUNT,
        robotd_params::board::Board::Beta | robotd_params::board::Board::FaceBoardV1 => {
            SflpDecoder::BETA_MOUNT
        }
    }
}

/// What `[bus]` asks the servos' impact guard to be: its six settings, or off.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))] // the bus is opened on Linux only
fn impact_guard(bus: &params::Bus) -> duck_control::model::ImpactGuard {
    use duck_control::model::ImpactGuard;
    if !bus.impact_guard {
        return ImpactGuard::OFF;
    }
    ImpactGuard {
        v_min: bus.impact_guard_v_min,
        brake_ms: bus.impact_guard_brake_ms,
        decel: bus.impact_guard_decel,
        i_hold_ma: bus.impact_guard_i_hold_ma,
        v_fast: bus.impact_guard_v_fast,
        pwm_fast: bus.impact_guard_pwm_fast,
    }
}

#[cfg(target_os = "linux")]
fn open_bus(
    bus: &params::Bus,
    board: robotd_params::board::Board,
    attempt: u32,
    missing: &mut Vec<u8>,
    adopted: &mut Option<u8>,
) -> Option<BusIo> {
    // First attempt and every thirtieth — about one line per 30 s while waiting.
    let loud = attempt == 0 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY);
    let port = bus.port.as_str();

    let mut io = match duck_control::bus::DynamixelIo::open(port, bus.fast_sync_read) {
        Ok(io) => io,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, port, attempt, "cannot open the bus; waiting");
            }
            return None;
        }
    };
    io.set_imu_mount(body_imu_mount(board));
    // Under the same `loud` rule as everything else here — a board waiting on servo power
    // retries this forever. Worth saying at all because the whole tick budget hangs off it,
    // and "turned off in robotd.toml" is otherwise indistinguishable from "this board is slow".
    if !bus.fast_sync_read && loud {
        tracing::warn!("bus.fast_sync_read is off; every sync read is a plain one");
    }
    let guard = impact_guard(bus);
    io.set_impact_guard(guard);
    if !bus.impact_guard && loud {
        tracing::info!("bus.impact_guard is off; guard servos run as the factory firmware");
    } else if guard != duck_control::model::ImpactGuard::DEFAULT && loud {
        // Said once a start so a recording can be matched to the settings it ran on.
        tracing::warn!(?guard, "bus.impact_guard_* differ from the defaults");
    }
    if !adopt_missing_servo(&mut io, loud, missing, adopted) {
        return None;
    }
    match io.check_registers() {
        // Gated too: a board waiting on its IMU board gets this far every attempt.
        Ok(0) if loud => tracing::info!("motor registers already correct"),
        Ok(0) => {}
        Ok(n) => tracing::warn!(corrected = n, "motor registers corrected"),
        Err(e) => {
            if loud {
                tracing::error!(
                    error = %e,
                    attempt,
                    "motor register check failed; waiting, is servo power on?"
                );
            }
            return None;
        }
    }
    Some(io)
}

/// Does the IMU board answer, now that every servo has?
///
/// Outside [`open_bus`] because `init` shares that and has no use for orientation: ramping to
/// the home pose must keep working on a robot with its IMU unplugged. The daemon does need it,
/// and without this ping the first combined read is what fails — and health, with nothing more
/// specific to go on, blames the whole bus.
///
/// `None` when the ping could not be made at all, which says nothing about the board.
#[cfg(target_os = "linux")]
fn imu_answers(io: &mut BusIo, attempt: u32) -> Option<bool> {
    let loud = attempt == 0 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY);
    let id = duck_control::model::IMU_DXL_ID;
    match io.imu_answers() {
        Ok(true) => Some(true),
        Ok(false) => {
            if loud {
                tracing::error!(
                    attempt,
                    id,
                    "every servo answered and the IMU board did not; waiting, is it plugged in?"
                );
            }
            Some(false)
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, attempt, id, "cannot ping the IMU board; waiting");
            }
            None
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn imu_answers(_io: &mut BusIo, _attempt: u32) -> Option<bool> {
    Some(true)
}

/// The motor-swap path: if exactly one expected servo is silent and a factory-fresh one
/// answers instead, flash the new one as the missing joint.
///
/// A ping census of the fifteen expected IDs is all a complete bus pays for this. The
/// factory-defaults probe — which reopens the port at 57 600 baud — only runs once a single
/// servo is known to be missing, so an ordinary boot never scans for anything.
///
/// Returns whether the bus is worth checking further. `false` is "keep waiting": every servo
/// unpowered, a servo missing with nothing fresh to replace it, or two missing at once, which
/// cannot be told apart and is left to a human.
#[cfg(target_os = "linux")]
fn adopt_missing_servo(
    io: &mut BusIo,
    loud: bool,
    silent: &mut Vec<u8>,
    adopted: &mut Option<u8>,
) -> bool {
    use duck_control::bus::replacement_target;

    let missing = match io.missing_servos() {
        Ok(missing) => missing,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot ping the servos; waiting, is servo power on?");
            }
            return false;
        }
    };
    // Handed back whatever happens next, so a wait that ends up refused below can still say
    // which servos it was waiting for.
    silent.clone_from(&missing);
    if missing.is_empty() {
        return true;
    }
    if missing.len() == duck_control::NUM_JOINTS {
        // Not a swap, just no power yet; `check_registers` below says so in the words people
        // already know.
        return true;
    }
    let Some(id) = replacement_target(&missing) else {
        if loud {
            tracing::error!(
                ?missing,
                "several servos are missing; a replacement can only be adopted one at a time, waiting"
            );
        }
        return false;
    };
    match io.adopt_replacement(id) {
        Ok(true) => {
            *adopted = Some(id);
            true
        }
        Ok(false) => {
            if loud {
                tracing::error!(
                    id,
                    "servo missing and nothing answers at factory defaults (id 1, 57600 baud); \
                     is it plugged in? waiting"
                );
            }
            false
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, id, "adopting the replacement servo failed; waiting");
            }
            false
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn open_bus(
    _bus: &params::Bus,
    _board: robotd_params::board::Board,
    _attempt: u32,
    _missing: &mut Vec<u8>,
    _adopted: &mut Option<u8>,
) -> Option<BusIo> {
    tracing::error!("no bus on this platform; use --fake");
    None
}

/// How long to wait between attempts to read the startup pose.
///
/// A second, not a control period: the read itself already carries a 30 ms bus timeout, and
/// a board waiting for someone to switch servo power on is not in a hurry. Fast enough that
/// powering the robot brings it up while your hand is still on the switch.
const STARTUP_RETRY_INTERVAL: Duration = Duration::from_secs(1);

/// Log one waiting line, then one every this many attempts — about one per 30 s.
const STARTUP_READ_LOG_EVERY: u32 = 30;

/// Adopt the pose the robot is already in, waiting for the bus to answer.
///
/// Never move on start: the servos hold their last commanded goal while this process is
/// dead, so a restart mid-update leaves a standing robot standing, with no gap. That
/// requires a successful read, so there is nothing to command until one lands.
///
/// This used to be a single read that logged and returned on failure — which killed the
/// control thread for the life of the process. `robotd` stayed up and kept answering the
/// socket, so a board booted before its servos were powered was permanently inert: powering
/// them changed nothing and only `systemctl restart robotd` helped, with no hint anywhere
/// that a restart was what was needed. Retrying makes the ordinary order of operations —
/// power the board, then power the servos — just work.
///
/// Read through `Safety` rather than the bus directly: safety owns the only `RobotIo`, so
/// this is the only way to reach it, and going through it keeps that invariant intact even
/// for the one read that happens before the loop starts.
///
/// Returns `None` only if shutdown is requested while waiting.
/// How far the robot has got towards being drivable.
///
/// This is what made pressing Start on a fresh robot do nothing visible: the policy ran, the loop
/// wrote positions, and the servos ignored them because they had no torque. Torque came from
/// `robotd init` — a separate subcommand that opens the motor bus itself, so it needs the daemon
/// stopped, and which appeared in no documentation.
///
/// The invariant the old design protected is narrower than "never touch torque", and it survives
/// intact: **nothing here runs because a process started.** A `robotd` restarted by an update finds
/// `Limp`, writes nothing new, and leaves a standing robot standing. Only an explicit
/// `robot.enable` moves it on, which is a human pressing Start.
#[derive(Debug, Clone, Copy, PartialEq)]
// One of these exists, on the loop's stack: boxing the ramp's two poses would buy nothing and
// cost an allocation per bring-up.
#[allow(clippy::large_enum_variant)]
enum Bringup {
    /// No torque asked for yet. The loop still reads, publishes and holds — it just cannot make the
    /// robot do anything, which is the correct state for a robot nobody has asked to move.
    Limp,
    /// Torque is on and the joints are ramping to `to`: the home pose, or [`SEAT_POSITION`] for a
    /// robot that was sitting when torque came on. The policy does not drive yet: it would be
    /// stepping from wherever the robot was slumped, which is exactly the lurch the ramp exists to
    /// avoid.
    Homing {
        from: [f64; NUM_JOINTS],
        since: Instant,
        to: [f64; NUM_JOINTS],
    },
    /// At the ramp's target with torque on — the home pose, or the seat. The policy drives when
    /// enabled.
    Ready,
}

impl Bringup {
    /// The interpolated target for this tick, or `None` once the ramp is done.
    ///
    /// Linear, like `DynamixelIo::interpolate_to` which `robotd init` uses — same shape, except this
    /// one is computed per tick instead of blocking the thread, because here the loop is running.
    fn homing_target(&self, now: Instant) -> Option<[f64; NUM_JOINTS]> {
        let Bringup::Homing { from, since, to } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / HOME_RAMP.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (to[i] - from[i]) * t;
        }
        Some(target)
    }
}

/// The shutdown's ramp from the seat to the rest pose — see [`REST_RAMP`].
struct RestRamp {
    /// The last targets the sit commanded, so the ramp starts where the servos were being held
    /// rather than where gravity had them: no step on the first tick.
    from: [f64; NUM_JOINTS],
    /// The gain the sit was running at, kept through the ramp and the hold.
    gain: u16,
    since: Instant,
}

impl RestRamp {
    /// This tick's target: along the ramp, then the rest pose itself for the hold.
    fn target(&self, now: Instant) -> [f64; NUM_JOINTS] {
        let t = (now.duration_since(self.since).as_secs_f64() / REST_RAMP.as_secs_f64()).min(1.0);
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = self.from[i] + (duck_control::REST_POSITION[i] - self.from[i]) * t;
        }
        target
    }

    /// Ramped and held: torque can go.
    fn done(&self, now: Instant) -> bool {
        now.duration_since(self.since) >= REST_RAMP + REST_HOLD
    }
}

/// One low-pass step toward `target`.
///
/// A non-finite target is dropped, not folded in: `ema += α·(inf − ema)` is `inf` on this
/// tick and on every tick after, because nothing finite can climb back out of it. The wire
/// can produce one — JSON parses `1e400` as infinity — and the safety layer below refuses
/// non-finite joint targets rather than clamping them, so a single bad `robot.move` would
/// otherwise freeze the robot on its hold pose until reboot.
fn slew(ema: &mut f64, target: f64, alpha: f64) {
    if target.is_finite() {
        *ema += alpha * (target - *ema);
    }
}

/// [`slew`], then at most `accel × dt` of change: the twist's per-axis acceleration limit
/// (`[policy] accel_*`, resolved per mode). `None` is the bare EMA, unchanged.
///
/// After the EMA rather than instead of it, so a small stick move is exactly the EMA it always
/// was: the EMA's rate is proportional to the jump, and only a large one — full forward to full
/// back — reaches the slope and becomes a ramp.
fn ramp(ema: &mut f64, target: f64, alpha: f64, accel: Option<f64>, dt: f64) {
    let before = *ema;
    slew(ema, target, alpha);
    if let Some(accel) = accel {
        let step = accel * dt;
        *ema = before + (*ema - before).clamp(-step, step);
    }
}

async fn adopt_startup_pose<T: RobotIo>(
    safety: &mut Safety<T>,
    state: &RobotState,
    period: Duration,
) -> Option<[f64; NUM_JOINTS]> {
    let mut attempt = 0u32;

    while !state.shutdown.load(Ordering::Relaxed) {
        match safety.read() {
            Ok(sensors) => {
                state.startup_bus_failures.store(0, Ordering::Relaxed);
                if attempt > 0 {
                    // Only worth a line if it had to wait — otherwise "control loop running"
                    // below already says everything, and this would just double it.
                    tracing::warn!(
                        attempt,
                        hz = 1.0 / period.as_secs_f64(),
                        "the motor bus answered; holding the pose found at startup"
                    );
                }
                return Some(sensors.positions);
            }
            Err(e) => {
                attempt += 1;
                // Published before sleeping, so `robot.health` can name the cause on the
                // very first failure rather than after the first log line.
                state.startup_bus_failures.store(attempt, Ordering::Relaxed);
                if attempt == 1 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY) {
                    tracing::warn!(
                        error = %e,
                        attempt,
                        "no answer from the motor bus; waiting, not commanding anything"
                    );
                }
                tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
            }
        }
    }

    None
}

/// The tick.
///
/// ```text
/// read → observe (fall) → gate (deadman) → policy → safety.apply
/// ```
///
/// Safety holds the only `RobotIo`, so everything above it can propose targets and nothing
/// above it can command a motor.
///
/// A policy that failed to load is survivable, and deliberately so: the loop keeps running
/// at rate, holds its pose, and `robot.health` says why. The updater then rolls the release
/// back. The alternative — refusing to start — becomes a crashloop under
/// `Restart=always` and reaches the health gate as `Unreachable`, which blames the wrong
/// thing in the journal.
/// Load one mode's policy bundle, reporting why not.
///
/// `Ok(None)` is "no policy was wanted", which is healthy; `Err` is "one was wanted and could not
/// be loaded", which is not. Collapsing those two would either make a bench robot look broken or
/// let a release with an unusable bundle pass the health gate.
///
/// Separate from [`build_controller`] because two callers want opposite things from a failure.
/// Startup and a mode switch want it recorded as *the* policy error, which is unhealthy and gets
/// the release rolled back. A `robot.loadPolicy` wants the reason handed back so it can keep the
/// controller it already had — a robot must not lose its gait because somebody tried a file.
/// A policy change between being asked for and being applied.
///
/// The networks load on a thread of their own. `Policy::load` validates and warms up every
/// session, which is most of a second on the board, and this loop cannot stop for that: the
/// swap used to happen only at the home pose, where a stalled command stream cost nothing, but
/// a change to a network that is not driving now happens wherever the robot is — mid-sit,
/// mid-stride — and a walking robot whose targets stop arriving for a second falls over.
/// What a policy-loading thread built: the controller, the configuration it was built from (the
/// one asked for, or that without a followed skill that would not load), and why not the first.
struct PendingSwap {
    change: intents::PolicyChange,
    /// The network that was driving when the request landed is one this change replaces. The
    /// robot goes home first and the new controller starts fresh there, as every change used to.
    /// Otherwise the new controller is swapped in wherever the robot is and continues from the
    /// old one's state — see [`Controller::carry_over`].
    disturbs: bool,
    loading: std::sync::mpsc::Receiver<Result<LoadedChange, String>>,
    /// What the thread came back with, once it has.
    built: Option<Result<LoadedChange, String>>,
}

/// A policy change that loaded: the controller, and the config it was built from.
struct LoadedChange {
    /// The config the change asks for, less whatever this board could not load.
    candidate: params::PolicyParams,
    cfg: params::ResolvedPolicy,
    errors: OverrideErrors,
    controller: Option<Controller>,
    /// Why a followed model from the Hub was left out so the rest could load, if one was.
    dropped: Option<String>,
}

/// Load what `candidate` asks for. On the loading thread, never inside a tick: checking a file
/// opens an ONNX session, which is most of a tick's budget for each one.
///
/// `errors` is what is already known to be wrong ([`OverrideErrors::after`]). A reload adds to it:
/// the file it re-read may name a slot or a skill this board cannot load, and the check startup
/// runs drops those and reports degraded rather than failing the whole change. The other changes
/// are somebody trying one file, whose failure is the answer they are waiting for.
fn load_change(
    change: &intents::PolicyChange,
    mut candidate: params::PolicyParams,
    mut errors: OverrideErrors,
    limp_fall: bool,
) -> Result<LoadedChange, String> {
    if matches!(change, intents::PolicyChange::Reload) {
        drop_unloadable_overrides(&mut candidate, &mut errors);
    }
    let (controller, cfg, dropped) =
        load_controller(&candidate.resolved(), limp_fall).map_err(|e| e.to_string())?;
    Ok(LoadedChange {
        candidate,
        cfg,
        errors,
        controller,
        dropped,
    })
}

impl PendingSwap {
    /// Collect the thread's answer if it has one. Called once a tick; never blocks.
    fn poll(&mut self) {
        if self.built.is_some() {
            return;
        }
        match self.loading.try_recv() {
            Ok(result) => self.built = Some(result),
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.built = Some(Err(
                    "the policy loading thread ended without a result".to_owned()
                ))
            }
        }
    }

    fn ready(&self) -> bool {
        self.built.is_some()
    }
}

/// Does a change replace the network that is driving the robot right now?
///
/// The report that made this a question: `policy load walk <file>`, a walk, a sit, then `policy
/// reset walk` — and the robot ramped to home and stood up. The reset was right about the config
/// and wrong about the robot: nothing it changed was running. The `sitstand` network had the
/// robot, and it was the same file before and after.
///
/// So a change is compared against what is driving, by the resolved path of that one network — or
/// the whole skill list when a skill is driving, because a skill is addressed by its index in it.
/// `None` driving, or a network that resolves to the same file, is a change the robot need not
/// move for.
///
/// A reload is the exception, and disturbs whatever is in motion: it exists for the case where
/// every path is unchanged and the bytes behind them are not, so the paths cannot say whether the
/// running network is affected. It is also the one change that is never issued while somebody is
/// trying a gait.
///
/// **A seated robot is disturbed by nothing.** The second report: `robotctl policy update` on a
/// robot sitting on the bench, and it ramped to home and stood up — the update ends in a reload,
/// and the reload took the mode switch's path because the sitstand network was driving. But the
/// home-first ramp exists to stop a network being swapped under a *moving* gait, and a seated
/// robot is parked: the network holds a static pose on a constant flag, and `busy()` already says
/// sitting is not travelling. Swapping bytes under that is exactly what `carry_over` was built
/// for — the seat, the flag and the filter anchor go across, and the next tick holds the same
/// pose from the same place. Standing it up to change a file it was not using was the surprise.
fn change_disturbs(
    driving: Option<&Driving>,
    change: &intents::PolicyChange,
    before: &params::ResolvedPolicy,
    after: &params::ResolvedPolicy,
) -> bool {
    let Some(driving) = driving else {
        return false;
    };
    if matches!(driving, Driving::Seated) {
        return false;
    }
    if matches!(change, intents::PolicyChange::Reload) {
        return true;
    }
    match driving {
        Driving::Walk => before.walk != after.walk,
        Driving::Stand => before.stand != after.stand,
        Driving::SitStand => before.sitstand != after.sitstand,
        Driving::Seated => false,
        Driving::GroundPick => before.ground_pick != after.ground_pick,
        Driving::Footsteps => {
            before.footsteps != after.footsteps || before.footstep_planner != after.footstep_planner
        }
        Driving::Skill(_) => before.skills != after.skills,
    }
}

/// The config a change asks for, from the one that is running.
///
/// `None` when it cannot be read — a reload of a file that will not parse — which leaves the robot
/// exactly as it is. It is the caller's file and their mistake to fix, and dropping a working
/// policy set over a syntax error would be the worse of the two outcomes.
fn candidate_params(
    change: &intents::PolicyChange,
    current: &params::PolicyParams,
    params_path: &std::path::Path,
) -> Option<params::PolicyParams> {
    let mut candidate = current.clone();
    match change {
        intents::PolicyChange::Slot { slot, path } => candidate.set_slot(*slot, path.clone()),
        intents::PolicyChange::ResetAll => {
            for slot in Slot::ALL {
                candidate.set_slot(slot, None);
            }
        }
        // Re-read `[policy]` from disk, so a skill added since startup is one this robot has
        // without a restart.
        //
        // **Only `[policy]`, and the mode is kept.** The daemons read their config once at
        // startup and that stays true of everything else here — re-reading `[safety]` or
        // `[control]` under a running loop is a different and much larger promise. The mode is
        // carried over because `robot.setMode` deliberately does not write config: adopting the
        // file's mode here would undo a live switch as a side effect of adding a skill.
        intents::PolicyChange::Reload => match params::Params::load(params_path, false) {
            Ok(fresh) => {
                let mode = candidate.mode;
                candidate = fresh.policy;
                candidate.mode = mode;
            }
            Err(e) => {
                tracing::error!(
                    error = %e,
                    path = %params_path.display(),
                    "reload: config will not parse; keeping what is running"
                );
                return None;
            }
        },
    }
    Some(candidate)
}

fn try_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
) -> Result<Option<Controller>, PolicyError> {
    if !policy_cfg.enabled {
        tracing::warn!("policy disabled; holding the startup pose");
        return Ok(None);
    }
    {
        let tuning = Tuning {
            action_scale: policy_cfg.action_scale,
            standing_action_scale: policy_cfg.standing_action_scale,
            standing_gain_ratio: policy_cfg.standing_gain_ratio,
            gain: policy_cfg.gain,
            head_lowpass: policy_cfg.head_lowpass,
            legs_lowpass: policy_cfg.legs_lowpass,
            footsteps_action_scale: policy_cfg.footsteps_action_scale,
            footsteps_legs_lowpass: policy_cfg.footsteps_legs_lowpass,
            getup_action_scale: policy_cfg.getup_action_scale,
        };
        let skills = SkillTuning {
            ground_pick_period: policy_cfg.ground_pick_period,
            ground_pick_end_phase: policy_cfg.ground_pick_end_phase,
            ground_pick_action_scale: policy_cfg.ground_pick_action_scale,
            ground_pick_gain_ratio: policy_cfg.ground_pick_gain_ratio,
            sitstand_rise_s: policy_cfg.sitstand_rise_s,
            sitstand_ramp_s: policy_cfg.sitstand_ramp_s,
            skills: policy_cfg.skills.clone(),
        };
        // `footstep_control` on before its files are there is a robot that walks as before and
        // says why, not one that holds a pose: the switch is on by default, and a missing file
        // here is not a broken bundle — the networks are fetched after an install, they do not
        // ship in the release. `updaterd` asks for a reload when they arrive, and so does a goal
        // refused for want of them (`footsteps_arrived`).
        let (footsteps, footstep_planner) = match (
            &policy_cfg.footsteps,
            &policy_cfg.footstep_planner,
        ) {
            (Some(policy), Some(planner)) if !policy.exists() || !planner.exists() => {
                // Once a start at warning level, then quietly: footstep control is on by
                // default, so a robot (or a simulator) without the networks rebuilds its
                // controller without them at every reload, and that is not news each time.
                static SAID: AtomicBool = AtomicBool::new(false);
                let level_warn = !SAID.swap(true, Ordering::Relaxed);
                let say = |text: &str| match level_warn {
                    true => {
                        tracing::warn!(policy = %policy.display(), planner = %planner.display(), "{text}")
                    }
                    false => {
                        tracing::debug!(policy = %policy.display(), planner = %planner.display(), "{text}")
                    }
                };
                say(
                    "footstep_control is on but its networks are not on this robot yet; \
                         walking without it until updaterd has fetched them \
                         (docs/robot/footsteps.md)",
                );
                (None, None)
            }
            (policy, planner) => (policy.clone(), planner.clone()),
        };
        let paths = PolicyPaths {
            walk: policy_cfg.walk.clone(),
            stand: policy_cfg.stand.clone(),
            sitstand: policy_cfg.sitstand.clone(),
            ground_pick: policy_cfg.ground_pick.clone(),
            footsteps,
            footstep_planner,
            // Only the skills whose file resolves — a slot switched off with `"none"` is
            // already filtered out by `resolved_skills`.
            skills: policy_cfg
                .skills
                .iter()
                .filter_map(|skill| skill.resolved_path())
                .collect(),
        };
        match Policy::load(&paths, DEFAULT_STANDING_THRESHOLD) {
            Ok(mut policy) => {
                // Roller mode's standing slot, when it has one, is the walking gait kept for
                // getting up (`[policy] roller_getup`) — command magnitude must never select it.
                // In walk mode nothing reserves it: limp-fall hands back by *letting* the
                // standing network be selected, which is what stands the robot up.
                let roller = policy_cfg.mode == Mode::Roller;
                if roller {
                    policy.set_standing_disabled(true);
                }
                tracing::warn!(
                    mode = policy_cfg.mode.as_str(),
                    walk = %policy_cfg.walk.display(),
                    stand = ?policy_cfg.stand.as_ref().map(|p| p.display().to_string()),
                    sitstand = ?policy_cfg.sitstand.as_ref().map(|p| p.display().to_string()),
                    ground_pick = ?policy_cfg.ground_pick.as_ref().map(|p| p.display().to_string()),
                    kicks = policy_cfg.kick_left.is_some() || policy_cfg.kick_right.is_some(),
                    roulade = ?policy_cfg.roulade.as_ref().map(|p| p.display().to_string()),
                    footsteps = policy.has_footsteps(),
                    limp_fall,
                    "policy loaded"
                );
                let mut controller = Controller::new(policy, tuning, skills);
                if roller {
                    controller.reserve_stand_for_getup();
                    controller.forbid_sitting();
                }
                Ok(Some(controller))
            }
            Err(e) => Err(e),
        }
    }
}

/// How many times the torque cut on the way to a power-off is tried before giving up.
const POWEROFF_TORQUE_ATTEMPTS: u32 = 3;

/// Cut torque before a power-off, and keep asking until every servo has heard.
///
/// This is the one bus write that has to land. The poweroff it precedes kills this process, so a
/// servo the cut did not reach stays stiff with nothing left running to tell it otherwise — and
/// a robot that sat down and switched off with its legs locked is exactly how a single dropped
/// ack presented, reported in the journal by the last tick that could have retried and acted on by
/// nobody. Torque writes are idempotent, so asking three times costs a few milliseconds on a tick
/// where the robot is sitting still, and it is the last thing this loop does that matters.
fn cut_torque_before_poweroff<T: RobotIo>(safety: &mut Safety<T>) {
    for attempt in 1..=POWEROFF_TORQUE_ATTEMPTS {
        match safety.set_torque(false) {
            Ok(()) => return,
            Err(e) => {
                tracing::warn!(error = %e, attempt, "cannot cut torque before power off")
            }
        }
    }
    tracing::error!(
        attempts = POWEROFF_TORQUE_ATTEMPTS,
        "torque may still be on; powering off anyway"
    );
}

/// Load the other mode's bundle, and only then say the mode changed.
///
/// `Policy::load` validates and warms up each network, so this blocks the loop for a moment.
/// Both callers are places where that costs nothing: a robot holding the home pose, or one with
/// no torque at all.
fn load_mode(
    target: Mode,
    policy_params: &mut params::PolicyParams,
    policy_cfg: &mut params::ResolvedPolicy,
    controller: &mut Option<Controller>,
    limp_fall: bool,
    state: &RobotState,
    slot_errors: &OverrideErrors,
) {
    policy_params.mode = target;
    let mut cfg = policy_params.resolved();
    state.policy_error.store(None);
    *controller = build_controller(&mut cfg, limp_fall, state);
    // Published together with the mode, and only after the load: a client that reads
    // `robot.mode` and gets the new one must not then be told the old mode's networks.
    state.policies.store(Arc::new(PolicyNames::of(&cfg)));
    state.mode.store(mode_code(target), Ordering::Relaxed);
    state
        .policy_slots
        .store(Arc::new(slot_report(policy_params, &cfg, slot_errors)));
    *policy_cfg = cfg;
    tracing::warn!(
        mode = target.as_str(),
        loaded = controller.is_some(),
        "mode switch complete"
    );
}

/// [`try_controller`], with a failure recorded as *the* policy error.
///
/// The startup and mode-switch path: a policy that was wanted and would not load makes the robot
/// unhealthy, which is what gets a bad release rolled back rather than leaving a duck that holds
/// a pose and never walks again.
fn build_controller(
    policy_cfg: &mut params::ResolvedPolicy,
    limp_fall: bool,
    state: &RobotState,
) -> Option<Controller> {
    match load_controller(policy_cfg, limp_fall) {
        Ok((controller, loaded, dropped)) => {
            if let Some(why) = dropped {
                state.policy_change_error.store(Some(Arc::new(why)));
            }
            *policy_cfg = loaded;
            controller
        }
        Err(e) => {
            tracing::error!(error = %e, "policy unavailable; holding the pose");
            state.policy_error.store(Some(Arc::new(e.to_string())));
            None
        }
    }
}

/// [`try_controller`], and when that fails, once more without the models this build follows from
/// the Hub: the skills (`params::HUB_SKILLS`) left out, the gait and the sit↔stand back to the
/// set's own — the configuration that was actually loaded comes back with it,
/// and why it is not the one asked for.
///
/// **A model `updaterd` brought in on its own must not take the robot's gait with it.** A grasp
/// network that will not load fails the whole controller, which at startup is a robot holding a
/// pose and unhealthy — for a file nobody chose by hand, downloaded in the background. Without
/// it the robot walks, and says which skill it is missing and why. Any other failure is the
/// configuration's, and stays a failure. The footstep pair needs none of this: it is optional in
/// the controller already.
fn load_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
) -> Result<(Option<Controller>, params::ResolvedPolicy, Option<String>), PolicyError> {
    let error = match try_controller(policy_cfg, limp_fall) {
        Ok(controller) => return Ok((controller, policy_cfg.clone(), None)),
        Err(e) => e,
    };
    // The gait last: a grasp that will not load is no reason to walk on another one.
    let skills = without_followed_skills(policy_cfg);
    let gaits = with_the_sets_gaits(policy_cfg);
    let both = skills.as_ref().and_then(|(reduced, dropped)| {
        let (reduced, mut more) = with_the_sets_gaits(reduced)?;
        more.splice(0..0, dropped.iter().cloned());
        Some((reduced, more))
    });
    for (reduced, dropped) in [skills, gaits, both].into_iter().flatten() {
        if let Ok(controller) = try_controller(&reduced, limp_fall) {
            let why = format!(
                "a model from the Hub would not load, so the robot runs without {} — {error}",
                dropped.join(", ")
            );
            tracing::error!(models = ?dropped, %error, "a followed model would not load; running without it");
            return Ok((controller, reduced, Some(why)));
        }
    }
    Err(error)
}

/// `policy_cfg` without the skills whose file is a followed Hub skill's, and their names; `None`
/// when it has none.
fn without_followed_skills(
    policy_cfg: &params::ResolvedPolicy,
) -> Option<(params::ResolvedPolicy, Vec<String>)> {
    let followed: Vec<PathBuf> = params::HUB_SKILLS
        .iter()
        .map(|hub| params::library_path(hub.repo, hub.file))
        .collect();
    let mut reduced = policy_cfg.clone();
    let mut dropped = Vec::new();
    reduced.skills.retain(|skill| {
        let theirs = skill
            .resolved_path()
            .is_some_and(|path| followed.contains(&path));
        if theirs {
            dropped.push(skill.name.clone());
        }
        !theirs
    });
    (!dropped.is_empty()).then_some((reduced, dropped))
}

/// `policy_cfg` with the set's own gait and sit↔stand where it has the followed ones, and the
/// repos given up; `None` when it has neither.
fn with_the_sets_gaits(
    policy_cfg: &params::ResolvedPolicy,
) -> Option<(params::ResolvedPolicy, Vec<String>)> {
    let mut reduced = policy_cfg.clone();
    let mut dropped = Vec::new();
    let set = |name: &str| PathBuf::from(params::POLICY_DIR).join(name);
    if reduced.walk == params::library_path(params::WALK_REPO, params::GAIT_FILE) {
        reduced.walk = set("velstand.onnx");
        dropped.push(params::WALK_REPO.to_owned());
    }
    if reduced.sitstand.as_deref()
        == Some(params::library_path(params::SITSTAND_REPO, params::GAIT_FILE).as_path())
    {
        reduced.sitstand = Some(set("alpha_sitstand.onnx"));
        dropped.push(params::SITSTAND_REPO.to_owned());
    }
    (!dropped.is_empty()).then_some((reduced, dropped))
}

/// The most steps the fetch's approach has planned ahead: 1.2 m of walking, more than the
/// planner is asked for, and a bound on what one tick spends planning.
const FETCH_PLAN_STEPS: usize = 24;

/// A plan for the fetch's approach that takes this long is worth a line: a whole tick, so the
/// loop ran late for it, and a tenth of the 200 ms between two plans. Under it — the 5 to 10 ms
/// a robot takes — it fits in the tick's slack and is nothing to report five times a second.
const FETCH_PLAN_SLOW: Duration = Duration::from_millis(20);

async fn control_loop<T: RobotIo>(
    io: T,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    params: Params,
    // Where `[policy]` is re-read from on a reload, so adding a skill needs no restart.
    params_path: PathBuf,
    period: Duration,
    poweroff: PowerOff,
) {
    // Owned rather than borrowed from `params`, because neither the mode nor the slots stay
    // what the file said: `robot.setMode` replaces the mode, `robot.loadPolicy` replaces one
    // slot, and the line below drops any override this board cannot actually load.
    let mut policy_params = params.policy.clone();
    // Slots running their default because an override would not load, and configured skills left
    // out for the same reason. Empty on nearly every
    // robot; anything in it makes health degraded and shows up in `robot.policies`.
    let mut slot_errors = OverrideErrors::default();
    drop_unloadable_overrides(&mut policy_params, &mut slot_errors);
    // `mut` because a mode switch replaces it: the resolved policy *is* the mode, once the
    // per-mode defaults have been applied.
    let mut policy_cfg = policy_params.resolved();
    // Republished, because `RobotState::new` built both from the file and the check above may
    // have dropped an override since. A client that asks before the first tick gets what this
    // loop is actually going to load, not what the file asked for.
    state.policies.store(Arc::new(PolicyNames::of(&policy_cfg)));
    state.policy_slots.store(Arc::new(slot_report(
        &policy_params,
        &policy_cfg,
        &slot_errors,
    )));
    state
        .skill_errors
        .store(Arc::new(slot_errors.skills.clone()));
    let mut safety = Safety::new(
        io,
        SafetyConfig {
            fall_gravity_z: params.safety.fall_gravity_z,
            fall_debounce: Duration::from_millis(params.safety.fall_debounce_ms),
            deadman: Duration::from_millis(params.safety.deadman_ms),
            gain_running: policy_cfg.gain,
            gain_limp: params.safety.gain_limp,
        },
    );

    let Some(mut hold) = adopt_startup_pose(&mut safety, &state, period).await else {
        return;
    };

    // A robot powered on sitting comes up the same way as one whose torque was cut: the first
    // Start ramps it slowly to the home pose and holds, the second hands it to the policy. It
    // used to rise through the sitstand network instead, which made the first Start a torque-on
    // in the seat and the second a rise straight into walking — two buttons that did something
    // different from every other bring-up.

    // Loaded once here and again on a mode switch — see `build_controller`.
    let mut controller = build_controller(&mut policy_cfg, params.safety.limp_fall, &state);
    // Again: a followed skill that would not load is not one the robot has.
    state.policies.store(Arc::new(PolicyNames::of(&policy_cfg)));

    // The vet book's tally for this process, and what each servo says it is. Read once, here,
    // before the loop has a deadline to keep: a servo is not going to change model mid-run.
    let mut vettally = vetbook::Tracker::default();
    // Which servos run ROBOTIS's impact guard firmware, from the same read. Any other firmware
    // still drives the robot: it is named here, once a start, and left out of the guard state.
    let mut guarded = [false; NUM_JOINTS];
    match safety.servo_identity() {
        Ok(Some(ids)) => {
            state.vetbook.identify(&ids);
            guarded =
                ids.map(|s| duck_control::model::IMPACT_GUARD_FIRMWARES.contains(&s.firmware));
            let unguarded: Vec<_> = (0..NUM_JOINTS)
                .filter(|&j| !guarded[j])
                .map(|j| format!("{}={}", duck_control::JOINT_NAMES[j], ids[j].firmware))
                .collect();
            if !unguarded.is_empty() {
                tracing::warn!(
                    servos = unguarded.join(" "),
                    want = ?duck_control::model::IMPACT_GUARD_FIRMWARES,
                    "servo firmware without the impact guard"
                );
            }
        }
        Ok(None) => {}
        Err(e) => tracing::debug!(error = %e, "vet book: servo identity read failed"),
    }
    let mut last_alert_read = Instant::now();
    // `None` until the first voltage reading, so the cap goes on with the first sample rather
    // than ten seconds after it.
    let mut last_goal_pwm: Option<Instant> = None;
    let pwm_follows_battery = params.bus.battery_voltage_based_pwm_limit;

    tracing::warn!(
        joints = NUM_JOINTS,
        hz = 1.0 / period.as_secs_f64(),
        driving = controller.is_some(),
        "control loop running"
    );

    let mut ticker = tokio::time::interval(period);
    // `Skip`, not `Burst` and not `Delay`.
    //
    // `Burst` replays a backlog back to back, stacking motor commands — clearly wrong. But
    // `Delay` is wrong too, and less obviously: it schedules the next tick at *now + period*
    // after each one, so every tick's wakeup latency is added to the period rather than
    // absorbed. A few milliseconds of scheduler jitter becomes a permanent rate loss.
    //
    // Measured, not reasoned about: with `Delay` this loop reported 43.1 Hz against a 50 Hz
    // target and `missed = 0` — not overrunning its work, just being rescheduled late every
    // time. With a real bus read costing 3–8 ms it would have been nearer 35 Hz, and it
    // would have looked like a hardware problem.
    //
    // `Skip` keeps the original schedule and drops missed ticks, which is what a control
    // loop wants: no backlog, no drift.
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    let mut window_start = Instant::now();
    let mut window_ticks = 0u64;
    let mut last_summary = Instant::now();
    // Dropped bus reads: when one was last reported, how many have gone unreported since, and how
    // many happened in this summary window. See [`BUS_DROP_QUIET`].
    let mut last_bus_drop: Option<Instant> = None;
    // When this run of failed reads last pinged the bus — see [`CENSUS_INTERVAL`]. `None` on a
    // working bus, which is also what says a good read has a census to clear.
    let mut last_census: Option<Instant> = None;
    let mut bus_drops_quiet = 0u32;
    let mut bus_drops_window = 0u32;
    let mut was_driving = false;
    // Whether this enable has had its posture check — see `posture`. Once per enable, so a bus
    // hiccup that pauses the driving for a few ticks does not re-judge a robot mid-stride.
    let mut posture_checked = false;
    let mut bringup = Bringup::Limp;
    // A mode switch in flight: the mode to end up in, once the robot is home. `None` the rest of
    // the time, which is nearly always.
    let mut mode_change: Option<Mode> = None;
    // A policy load in flight, for the same reason and on the same path as `mode_change`: the
    // robot goes home first, and the swap happens there.
    let mut pending_swap: Option<PendingSwap> = None;

    // Command smoothing, per the prototype: `cmd += α × (target − cmd)` at the tick rate.
    // A stick snap becomes a ramp the gait can follow; the state lives here because it is
    // per-tick, which the intent slots must not be.
    let dt = period.as_secs_f64();
    let cmd_alpha = params.control.cmd_alpha.clamp(0.0, 1.0);
    let head_alpha = params.control.head_alpha.clamp(0.0, 1.0);
    // Whether measured velocity and load go on the state stream. Read once: it is a startup
    // setting like the rest of `[control]`, and `robotctl configure` writing the file takes
    // effect on the next start of the daemon, not mid-tick.
    let publish_measurements = params.control.publish_velocity_and_load;
    let mut twist_ema = [0.0f64; 3];
    let mut head_ema = [0.0f64; 4];
    let mut body_ema = [0.0f64; 3];

    // Coasting over a dropped bus read, and where the robot actually is.
    //
    // `known_positions` is updated from every sample that arrives and is what a fallback
    // holds. It used to be `hold`, which is only assigned when driving *stops* — and the
    // assignment needed a sample, which is the one thing a failed read does not have. So a
    // drop mid-stride held whatever `hold` was last set to, which after bring-up is the home
    // pose: one tick of "snap to standing" at full gain, mid-motion.
    let mut coast = Coast::new();
    let mut stopped_driving_at: Option<Instant> = None;

    // Contact odometry, ticked at the loop's own rate on the sample the loop already
    // read — the prototype ran it at 100 Hz on extra bus reads, which is exactly the
    // bus pressure the spasms investigation taught this loop not to add.
    let mut odometry = odometry::Odometry::alpha();

    // The sit-then-power-off sequence: the policy sits, then `shutdown_rest` eases the joints
    // into the rest pose before torque is cut.
    let mut shutdown_sit: Option<Instant> = None;
    // Whether the sequence under way ends in a power-off (`robot.shutdown`, an empty pack) or limp
    // with the servos rebooted (`robot.rest`). Both sit and ease into the rest pose first.
    let mut shutdown_power_off = true;
    let mut shutdown_rest: Option<RestRamp> = None;
    // What the previous tick commanded, which is where the rest ramp starts.
    let mut last_targets = DEFAULT_POSITION;
    let mut powered_off = false;
    let mut warned_imu_warming = false;

    // Limp-fall (`[safety] limp_fall`): the predictor that sees a fall start, and where the
    // sequence it drives has got to. Built whether or not the mode is on — it costs a
    // multiply-subtract per tick, and having the numbers computed on every robot is what
    // makes the thresholds tunable against a recording from a robot that was not running
    // the mode.
    let mut falling = FallPredictor::new(FallPredictorConfig {
        tilt_z: params.safety.limp_fall_tilt_z,
        predicted_z: params.safety.limp_fall_predict_z,
        lookahead: Duration::from_millis(params.safety.limp_fall_lookahead_ms),
        debounce: Duration::from_millis(params.safety.limp_fall_debounce_ms),
        arm: Duration::from_millis(params.safety.limp_fall_arm_ms),
    });
    let limp_fall_still = Duration::from_millis(params.safety.limp_fall_still_ms);
    let limp_fall_max = Duration::from_millis(params.safety.limp_fall_max_ms);
    let limp_fall_pose = Duration::from_millis(params.safety.limp_fall_pose_ms);
    let mut limp_fall = LimpFall::Idle;
    // The stalled-stand-up watch ([`StandUp`]): started whenever the policy takes the robot,
    // gone once the robot is up, the retries are spent, or something else took over.
    let mut standup: Option<StandUp> = None;
    let standup_timeout = Duration::from_millis(params.safety.limp_fall_standup_ms);
    let standup_upright = Duration::from_millis(params.safety.limp_fall_arm_ms);
    // Retries spent: parked at home, policy off, until somebody stands it on its feet.
    let mut standup_parked: Option<Parked> = None;
    let standup_resume = Duration::from_millis(params.safety.limp_fall_standup_resume_ms);

    // The voice, and the ear. Both optional equipment: a robot without a codec or a bank
    // walks identically — the player degrades to a debug line, and the mic worker is only
    // spawned when configured, with its own retry loop when arecord flaps.
    //
    // A configured card this board lacks means ALSA's `default` instead (resolve_devices).
    let cards = robotd_params::alsa_card_ids(
        &std::fs::read_to_string("/proc/asound/cards").unwrap_or_default(),
    );
    let audio = params.audio.resolve_devices(&cards);
    // The speaker level, over whatever the board left (`aic3104-init.service` runs before this unit
    // and sets the HAT codec's full level). On the configured card, or the board's own codec where
    // it fell back to `default` — the face board's RK809 (`SpeakerCodec`).
    if params.audio.enabled
        && let Some(mixer) = params.audio.speaker_mixer(&cards)
    {
        match robotd_params::set_speaker_volume(&mixer, params.audio.volume) {
            Ok(()) => tracing::info!(
                volume = params.audio.volume,
                card = %mixer.card,
                "speaker level set"
            ),
            Err(e) => tracing::warn!(error = %e, "could not set the speaker level"),
        }
    }
    if params.audio.enabled
        && let Some(card) = &audio.missing_card
    {
        tracing::info!(
            configured = %params.audio.device,
            missing = %card,
            "no such sound card; playing and recording on ALSA's default"
        );
    }
    let mut voice = params
        .audio
        .enabled
        .then(|| sound::Sound::new(params.audio.bank.clone(), audio.playback.clone()));
    // The emotions' sounds, sung again in this duck's own voice (emotion.rs, "Whose voice").
    if let Some(own) = voice.as_mut().and_then(sound::Sound::personality) {
        state.emotions.revoice(own, emotion::voice_dir(own.seed));
    }
    // The mic worker, while `audio.pet_detect` resolves on — unset, that is while autonomous,
    // so the loop below starts and stops it as the mode flips.
    let spawn_pet = || -> Option<pet_detect::worker::PetHandle> {
        let model = params.audio.pet_model_resolved()?;
        if !model.exists() {
            return None;
        }
        match pet_detect::worker::PetHandle::spawn(pet_detect::worker::PetConfig {
            source: pet_detect::worker::AudioSource::Alsa(audio.capture.clone()),
            model_path: model.clone(),
            enter_threshold: params.audio.pet_enter_threshold,
            exit_threshold: params.audio.pet_exit_threshold,
        }) {
            Ok(handle) => {
                tracing::warn!(model = %model.display(), "petting detection listening");
                Some(handle)
            }
            Err(e) => {
                // Not unhealthy: the classifier is a feature, not the robot. A missing
                // model on a release that ships one is caught by the packaging tripwires.
                tracing::warn!(error = %e, "petting detection unavailable");
                None
            }
        }
    };
    // Configured on but nothing to run — a bench robotd, a board that predates the model, or
    // audio off — is None, quietly on purpose: the mic is optional equipment.
    let mut pet_wanted =
        params.audio.enabled && params.audio.pet_detect_resolved(intents.autonomous());
    let mut pet = if pet_wanted { spawn_pet() } else { None };

    // Pick-up detection (`[pickup]`). Off by default, and then this is `None` and nothing in
    // the loop below loads, scores or pauses anything. A model that will not load is a
    // warning, not unhealthy: the classifier is a convenience, and the robot walks without it.
    let mut pickup_watch = pickup::Watch::build(&params.pickup);

    // The theremin. `[theremin] enabled` is off by default, so on most ducks this is `None`
    // and nothing here subscribes to depth at all — `tofd` keeps its own counsel, and
    // `robotctl monitor` is unaffected either way, since it subscribes to `tofd` itself.
    //
    // On a duck that has turned it on, the depth reader starts *now* and parks on `tofd`'s
    // socket whether or not anyone ever asks for an instrument: one blocked read costs
    // nothing, and connecting lazily would make the first arming window wait for a
    // connection as well as for frames — a second of silence that reads as a broken feature.
    // Also off when audio is off, since a theremin with no voice is a mouth opening for no
    // reason.
    // What the microphone heard, for `robot.state.hearing`: petting as a level, noises and voices
    // as counters, so a subscriber that missed a frame still sees that something happened.
    let mut hearing = proto::HearingState::default();
    let mut theremin = (params.theremin.enabled && params.audio.enabled)
        .then(|| theremin::Theremin::spawn(params.theremin.socket.clone(), params.theremin.hand()));
    // Laser tracking. The reader holds no connection to `mediad` while tracking is off, so on a
    // duck that never switches it on this is one sleeping thread. `[laser]` is re-read by that
    // thread while it is on — tuning it must not need a restart that drops the robot.
    let mut laser = laser::Laser::spawn(params.laser.clone(), params_path.clone());
    // Autonomous soccer, the laser's sibling: likewise one sleeping thread until it is switched
    // on, and `[soccer]` re-read live while it is.
    let mut soccer = soccer::Soccer::spawn(params.soccer.clone(), params_path.clone());
    // Following a duck or a person, the laser's sibling again: one sleeping thread until `[follow]`
    // is on, and `[follow]` re-read live while it is — `enabled` included.
    let mut follow = follow::Follow::spawn(params.follow.clone(), params_path.clone());
    // Where the object on the floor is, for the grasp: the follower's sibling, and asleep until
    // somebody asks (`robot.object`) — it has no `enabled`.
    let mut object = object::Object::spawn(
        params.object.clone(),
        params.media.intrinsics.clone(),
        params_path.clone(),
    );
    // The fetch: the object's place, a walk on footsteps and the grasp skill, in order. Nothing
    // until `robot.fetch` starts one.
    let mut fetch = fetch::Fetch::new(mapping::head_joints_of(&DEFAULT_POSITION));
    // The footstep plan its approach steers the walking policy by, made when it asks.
    let fetch_record = fetch::record_path();
    let mut fetch_plan: Option<fetch::Plan> = None;
    let mut fetch_plans: u64 = 0;
    // The robot was picked up last tick — the pick-up watch runs further down the tick than
    // the fetch does.
    let mut was_picked_up = false;
    // What had the robot last tick, for the odometry's choice of the support foot. The gait with
    // nothing asking it to move is a robot standing on both feet.
    let mut driver = odometry::Driver::Other;
    // How far the beak is open for the chorale, slewed across ticks — see where it is written.
    let mut chorale_mouth = 0.0f64;
    // And how the head sways while singing, applied to the next tick's command.
    let mut chorale_head = [0.0f64; 4];
    // The mouth command a mouth-family policy observes, radians from home: the one source of the
    // mouth's target, whichever of the theremin, the chorale, a client or the idle yawn set it,
    // made at the end of a tick and read by the next (20 ms stale, like the chorale's head sway).
    // Unless the network declares the mouth its own, the loop writes the same target to the servo
    // and the network only observes it; only who applies it changes, so a swap between networks
    // does not move what the mouth was asked for.
    let mut mouth_command = PolicyCommand::default().mouth;
    // The emotion being played, if any — see `emotion`.
    let mut playing: Option<emotion::Playing> = None;
    // The robot looking around while nothing is happening — see `idle_head`. Seeded from the
    // clock, so two robots side by side do not glance in step.
    let mut idle_head = idle_head::IdleHead::new(
        params.idle,
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(1, |d| d.as_nanos() as u64),
    );

    // The note the theremin is holding, kept across ticks so a hand leaving the frame fades
    // the note at its own pitch instead of gliding to the bottom of the range on its way out.
    let mut theremin_hz = 0.0f64;

    // The chorale. Off unless the config opted in — see `[chorale] accept`, and note that off
    // means putting nothing on the air rather than declining politely.
    // Built too for `[social] presence`, which puts the duck on the air without singing; a chorale
    // itself is still refused without `accept` (`robot.chorale`).
    let mut chorale = ((params.chorale.accept
        || params.social.presence != Some(false)
        || params.social.sing == Some(true))
        && params.audio.enabled)
        .then(|| {
            let personality = voice.as_mut().and_then(|v| v.personality())?;
            // Downloaded pieces first, so a pin naming one is checked against them.
            chorale::use_library(params.chorale.library.clone().unwrap_or_else(|| {
                std::path::PathBuf::from(sounds::chorale::library::DEFAULT_DIR)
            }));
            // `DUCK_CHORALE_PIECE=<id>` pins the conductor's pick — a bench lever for testing
            // one piece, read once like everything else about this process's configuration.
            let forced_piece = std::env::var("DUCK_CHORALE_PIECE")
                .ok()
                .and_then(|v| v.parse::<u8>().ok());
            Some(chorale::Chorale::new(
                personality.pitch_center_hz,
                personality.seed,
                forced_piece,
            ))
        })
        .flatten();
    if chorale.is_some() && params.chorale.accept {
        tracing::warn!("chorale: this robot will sing with others");
    }

    // Say hello in this robot's own voice as the control loop comes up, as the prototype
    // does — the greet is also the audible "robotd is running" on a headless board. Its
    // own switch, because the reason to want it gone (restarting the daemon all day) is
    // not a reason to give up the triggers and the mic that `audio.enabled = false` takes
    // with it.
    if let Some(voice) = voice.as_mut()
        && params.audio.greet
    {
        voice.play("greet", false);
    }

    // The second quack of the two that say autonomous soccer has ended, and when it is due. Not
    // played back to back: a sound cuts off the one before it, so two in one tick are one.
    const SOCCER_QUACK_GAP: Duration = Duration::from_millis(350);
    let mut soccer_quack_again: Option<Instant> = None;

    // When the joints in `sensors` were actually read, `CLOCK_MONOTONIC` ns — the clock
    // `tof.frame` and a mapper share. Stamped at the read, not at publish, because
    // `controller.step()` (an ONNX forward pass) sits between the two and would bias every
    // `robot.state` timestamp by one inference otherwise. It rides the coast: a coasted tick
    // republishes the last fresh sample, so it must republish that sample's read time too.
    let mut sensors_read_ns = 0u64;
    while !state.shutdown.load(Ordering::Relaxed) {
        ticker.tick().await;
        let tick_start = Instant::now();

        let read_at = proto::clock::monotonic_ns();
        let fresh = match safety.read() {
            Ok(sensors) => {
                state.consecutive_errors.store(0, Ordering::Relaxed);
                if last_census.take().is_some() {
                    // Everything is answering again, or this read could not have worked.
                    state.bus_missing.store(Arc::new(Vec::new()));
                    state.imu_missing.store(false, Ordering::Relaxed);
                }
                sensors_read_ns = read_at;
                Some(sensors)
            }
            Err(e) => {
                // Only this loop writes the count, so it can be published after the census:
                // gated on the same threshold that turns the run into a health verdict, the bus is
                // asked why before health can read the run as one.
                let n = state.consecutive_errors.load(Ordering::Relaxed) + 1;
                if n >= state.max_consecutive_errors
                    && last_census.is_none_or(|at| at.elapsed() >= CENSUS_INTERVAL)
                {
                    last_census = Some(Instant::now());
                    take_census(&mut safety, &state);
                }
                state.consecutive_errors.store(n, Ordering::Relaxed);
                bus_drops_window += 1;

                // A run of them is a fault, and stays as loud as it was: every tenth, at once.
                // An isolated drop is ordinary, and `consecutive` resets on the next good read —
                // so `n == 1` was true of every drop on a bus that recovers each time, and
                // logging on it filled the journal. One line per [`BUS_DROP_QUIET`], saying how
                // many it stands for.
                let a_run = n.is_multiple_of(10);
                let due = last_bus_drop.is_none_or(|at| at.elapsed() >= BUS_DROP_QUIET);
                if a_run || due {
                    tracing::warn!(
                        error = %e,
                        consecutive = n,
                        // Zero on a run, and on the first drop after a quiet spell. Non-zero is
                        // the rate: that many more happened and were not worth their own lines.
                        also = bus_drops_quiet,
                        "bus read failed"
                    );
                    last_bus_drop = Some(Instant::now());
                    bus_drops_quiet = 0;
                } else {
                    bus_drops_quiet += 1;
                }
                None
            }
        };

        // Coast over a dropped read on the last good sample — see [`COAST_TICKS`]. The
        // distinction between "fresh" and "what the policy steps from" matters twice below:
        // safety only observes fresh samples, so a repeat cannot feed the fall debounce, and
        // `known_positions` only advances on fresh ones, so a coasted tick cannot pretend to
        // know where the joints have moved to.
        let sensors = coast.sample(fresh);

        if let Some(fresh) = fresh.as_ref() {
            safety.observe(fresh, period);
            // Only once the orientation filter has converged: seeding the anchor from a
            // quaternion that is still swinging would put the world origin somewhere the
            // robot never was. A coasted tick is skipped too — repeating a stale sample
            // into the estimator would tell it the robot froze, which it did not.
            if safety.imu_ready() {
                if safety.fallen() || !policy_cfg.footsteps_level_feet {
                    driver = odometry::Driver::Other;
                }
                odometry.update(&fresh.positions, fresh.imu.quat, driver);
            }
        }
        state.fallen.store(safety.fallen(), Ordering::Relaxed);

        let mut snapshot = intents.snapshot();

        // Laser tracking takes what nobody else is asking for. Before the emotion, so a playing
        // emotion still has the robot; and each half only when no client wants it: a fresh,
        // non-zero twist is somebody driving, and a pad's stick always wins over a dot on the
        // floor. A centred stick reads as zero, so the dot has the legs back the moment it is let
        // go — and with no dot in sight `tick` asks for nothing, and the client's command stands.
        if let Some(active) = intents.take_laser_request() {
            laser.set_active(active);
        }
        let mut laser_state = None;
        if let Some(sample) = sensors.as_ref() {
            let pose = laser::Pose {
                head: mapping::head_joints_of(&sample.positions),
                imu: sample.imu.quat,
                odom: odometry.position(),
                yaw: odometry.yaw(),
            };
            if let Some(drive) = laser.tick(&pose, snapshot.command.head[0], tick_start) {
                let mut block = drive.state;
                let client_twist = snapshot.twist_age
                    < Duration::from_millis(params.safety.deadman_ms)
                    && snapshot.command.twist.iter().any(|v| *v != 0.0);
                let client_head = snapshot.head_age < LASER_CLIENT_HEAD
                    && snapshot.command.head.iter().any(|v| v.abs() > 1e-3);
                if let Some(head) = drive.head
                    && !client_head
                {
                    snapshot.command.head = head;
                    // Somebody is steering the head, so the idle look-around keeps out.
                    snapshot.head_age = Duration::ZERO;
                    block.head = true;
                }
                if let Some(twist) = drive.twist
                    && !client_twist
                {
                    snapshot.command.twist = twist;
                    // A live driver for the deadman's purposes: the dot is as fresh as `[laser]
                    // memory_ms` allows, and the reader drops it the moment `mediad` goes quiet.
                    snapshot.twist_age = Duration::ZERO;
                    block.walk = true;
                }
                laser_state = Some(block);
            }
        }

        // Soccer mode. Manual soccer moves nothing here — it is the pad's bumpers — so its block
        // only says so; autonomous soccer shares the robot exactly as the laser does above, and
        // after it, so the two never both drive (`robot.soccer` and `robot.laserTrack` switch each
        // other off besides).
        let soccer_switch = intents.soccer();
        // A kick autonomous soccer queued this tick, by name, until the skill code below says
        // whether it started — which `soccer.kick_outcome` is then told, this same tick.
        let mut soccer_kick: Option<&'static str> = None;
        let mut soccer_kick_result: Option<Result<(), String>> = None;
        let soccer_was_autonomous = soccer.autonomous();
        soccer.set_autonomous(soccer_switch.autonomous);
        // Said aloud, for whoever holds the pad or the tag: one quack as the robot starts playing
        // by itself, two as it stops — whoever switched it, the pad, `robotctl` or `autod`. Always
        // the same quacks rather than the bank's random pick, so the cue is recognised: the
        // bank's first chirp, and for the second of the pair its second, so the two differ.
        if soccer_switch.autonomous != soccer_was_autonomous {
            if let Some(voice) = voice.as_mut() {
                voice.play_same("chirp", 0);
            }
            soccer_quack_again = (!soccer_switch.autonomous).then(|| tick_start + SOCCER_QUACK_GAP);
        }
        if soccer_quack_again.is_some_and(|at| tick_start >= at) {
            soccer_quack_again = None;
            if let Some(voice) = voice.as_mut() {
                voice.play_same("chirp", 1);
            }
        }
        let mut soccer_state = soccer_switch.active.then(|| proto::SoccerState {
            phase: "manual".into(),
            ..Default::default()
        });
        if let Some(sample) = sensors.as_ref() {
            let pose = laser::Pose {
                head: mapping::head_joints_of(&sample.positions),
                imu: sample.imu.quat,
                odom: odometry.position(),
                yaw: odometry.yaw(),
            };
            let driving = snapshot.enabled && bringup == Bringup::Ready;
            if let Some(drive) = soccer.tick(&pose, snapshot.command.head[0], driving, tick_start) {
                let mut block = drive.state;
                let client_twist = snapshot.twist_age
                    < Duration::from_millis(params.safety.deadman_ms)
                    && snapshot.command.twist.iter().any(|v| *v != 0.0);
                let client_head = snapshot.head_age < LASER_CLIENT_HEAD
                    && snapshot.command.head.iter().any(|v| v.abs() > 1e-3);
                if let Some(head) = drive.head
                    && !client_head
                {
                    snapshot.command.head = head;
                    snapshot.head_age = Duration::ZERO;
                    block.head = true;
                }
                if let Some(twist) = drive.twist
                    && !client_twist
                {
                    snapshot.command.twist = twist;
                    // Live for the deadman: the ball is as fresh as `[soccer] memory_ms` allows,
                    // and the search turn stops the moment autonomous is switched off.
                    snapshot.twist_age = Duration::ZERO;
                    block.walk = true;
                }
                // Queued like a pad's `robot.do`, and taken below in this same tick. Not while
                // somebody is steering: their stick says they have the robot.
                if let Some(kick) = drive.kick {
                    if client_twist {
                        soccer_kick_result = Some(Err("a stick is pushed".to_owned()));
                    } else if !queue_skill(&state, &intents, kick, None) {
                        soccer_kick_result =
                            Some(Err(format!("this robot has no {kick} skill configured")));
                    }
                    soccer_kick = Some(kick);
                }
                soccer_state = Some(block);
            }
        }

        // Following, after the laser and soccer and sharing the robot the same way: each half only
        // when nobody else is asking for it. The two before it count as somebody — they leave a
        // fresh, non-zero command — so the follower never drives against them. While the robot is
        // not walking, the twist goes nowhere and following is the head alone.
        let mut follow_state = None;
        if let Some(sample) = sensors.as_ref() {
            let pose = laser::Pose {
                head: mapping::head_joints_of(&sample.positions),
                imu: sample.imu.quat,
                odom: odometry.position(),
                yaw: odometry.yaw(),
            };
            if let Some(drive) = follow.tick(&pose, snapshot.command.head[0], tick_start) {
                let mut block = drive.state;
                let client_twist = snapshot.twist_age
                    < Duration::from_millis(params.safety.deadman_ms)
                    && snapshot.command.twist.iter().any(|v| *v != 0.0);
                let client_head = snapshot.head_age < LASER_CLIENT_HEAD
                    && snapshot.command.head.iter().any(|v| v.abs() > 1e-3);
                if let Some(head) = drive.head
                    && !client_head
                {
                    snapshot.command.head = head;
                    snapshot.head_age = Duration::ZERO;
                    block.head = true;
                }
                if let Some(twist) = drive.twist
                    && !client_twist
                {
                    snapshot.command.twist = twist;
                    // Live for the deadman: the target is as fresh as `[follow] memory_ms`
                    // allows, and the reader drops it the moment `mediad` goes quiet.
                    snapshot.twist_age = Duration::ZERO;
                    block.walk = true;
                }
                follow_state = Some(block);
            }
        }

        // Where the object on the floor is, while somebody is asking. It walks nothing; its head
        // mode takes the head last of all, so the laser, soccer and the follower — which leave a
        // fresh head pose — and any client keep it.
        if let Some(ask) = intents.take_object_request() {
            object.ask(
                ask.hold_ms.map(Duration::from_millis),
                ask.head
                    .as_deref()
                    .and_then(object::HeadMode::parse)
                    .unwrap_or_default(),
                ask.truth_m,
                tick_start,
            );
        }
        let mut object_state = None;
        let mut object_world = None;
        // The camera, for whoever draws the floor into its picture — worked out further down,
        // and only when there is something on the floor to draw.
        let mut camera_pose = None;
        if let Some(sample) = sensors.as_ref() {
            let pose = laser::Pose {
                head: mapping::head_joints_of(&sample.positions),
                imu: sample.imu.quat,
                odom: odometry.position(),
                yaw: odometry.yaw(),
            };
            camera_pose = Some(pose);
            if let Some(drive) = object.tick(
                &pose,
                &sample.positions,
                snapshot.command.head[0],
                tick_start,
            ) {
                object_world = drive.world;
                let mut block = drive.state;
                let client_head = snapshot.head_age < LASER_CLIENT_HEAD
                    && snapshot.command.head.iter().any(|v| v.abs() > 1e-3);
                if let Some(head) = drive.head
                    && !client_head
                {
                    snapshot.command.head = head;
                    snapshot.head_age = Duration::ZERO;
                    block.looking = true;
                }
                object_state = Some(block);
            }
        }

        // The fetch, after everything it reads and before everything it asks: the estimate above
        // is this tick's, and the footstep goal and the grasp it queues are taken further down
        // this same tick, by the code `robot.footstepGoal` and `robot.do` are taken by. Its
        // answers come back the same way ([`fetch::Fetch::goal_outcome`], `grasp_outcome`).
        match intents.take_fetch() {
            Some(intents::FetchRequest::Start(params)) => fetch.start(*params, tick_start),
            Some(intents::FetchRequest::Stop) => fetch.stop("stopped"),
            None => {}
        }
        // `in_range` of the object block follows what the fetch's grasp skill declares.
        let (fetch_range, fetch_angle_range) = {
            let policies = state.policies.load();
            let skill = fetch.skill().unwrap_or(params.fetch.skill.as_str());
            let declared = policies
                .skills
                .iter()
                .position(|s| s == skill)
                .map(|index| policies.command_ranges.get(index));
            match declared {
                Some(Some(range)) => (fetch::declared(range), fetch::declared_angle(range)),
                Some(None) => (Err("no such skill".to_owned()), None),
                None => (Err("this robot has no such skill".to_owned()), None),
            }
        };
        object.set_grasp_range(fetch_range.as_ref().ok().map(|range| (range.x, range.y)));
        let mut fetch_state = None;
        let mut fetch_goal_asked = false;
        let mut fetch_grasp: Option<String> = None;
        let mut fetch_grasp_result: Option<Result<(), String>> = None;
        let mut fetch_obstacle = None;
        if let Some(sample) = sensors.as_ref()
            && fetch.active()
        {
            let walk = controller.as_ref().and_then(Controller::footsteps_state);
            // The walk's next landings: the swing foot's, then the plan's.
            let landings: Vec<[f64; 3]> = walk
                .as_ref()
                .filter(|w| w.done.is_none())
                .map(|w| {
                    std::iter::once(w.target)
                        .chain(w.plan.iter().map(|step| step.pose))
                        .take(4)
                        .collect()
                })
                .unwrap_or_default();
            let client_twist = snapshot.twist_age < Duration::from_millis(params.safety.deadman_ms)
                && snapshot.command.twist.iter().any(|v| *v != 0.0);
            let client_head = snapshot.head_age < LASER_CLIENT_HEAD
                && snapshot.command.head.iter().any(|v| v.abs() > 1e-3)
                && !object_state.as_ref().is_some_and(|o| o.looking);
            let at = odometry.position();
            let inputs = fetch::Inputs {
                now: tick_start,
                trunk: [at[0], at[1]],
                yaw: odometry.yaw(),
                stance: safety
                    .imu_ready()
                    .then(|| duck_footstep_control::stance_frame(odometry.sole_poses())),
                head: mapping::head_joints_of(&sample.positions),
                head_command: snapshot.command.head,
                mouth: sample.positions[duck_control::model::MOUTH_INDEX],
                object: object_state.as_ref(),
                walking: controller.as_ref().is_some_and(Controller::footstepping),
                walk_done: walk.as_ref().and_then(|w| w.done.as_ref()),
                driving: snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !was_picked_up,
                fallen: safety.fallen(),
                stick: client_twist,
                other: if soccer_switch.autonomous {
                    Some("soccer")
                } else if laser_state.is_some() {
                    Some("laser tracking")
                } else if follow_state.as_ref().is_some_and(|f| f.walk) {
                    Some("following")
                } else if snapshot.pose.active {
                    Some("body-pose mode")
                } else if controller.as_ref().is_some_and(|c| c.is_sitting()) {
                    Some("the seat")
                } else if playing.is_some() {
                    Some("an emotion")
                } else {
                    None
                },
                busy: controller.as_ref().is_some_and(|c| c.busy()),
                range: fetch_range.clone(),
                angle_range: fetch_angle_range,
                landings: &landings,
                soles: safety.imu_ready().then(|| odometry.sole_poses()),
                plan: fetch_plan.as_ref(),
            };
            if let Some(drive) = fetch.tick(&inputs) {
                fetch_obstacle = drive.obstacle;
                // Before the plan below and the walk's own, both of which go round it.
                if let Some(c) = controller.as_mut() {
                    c.set_footstep_obstacle(drive.obstacle);
                }
                // The lease on the estimate, a little longer than a tick so a late tick does
                // not drop it: letting go is not asking any more.
                if let Some(mode) = drive.object {
                    object.ask(Some(FETCH_OBJECT_HOLD), mode, None, tick_start);
                }
                if let Some(head) = drive.head
                    && !client_head
                {
                    snapshot.command.head = head;
                    snapshot.head_age = Duration::ZERO;
                }
                if drive.stop_walk {
                    intents.request_footstep_stop();
                }
                // The approach: the walking policy, on the fetch's twist — the stick's place,
                // which a stick takes back by being pushed (that ends the fetch above).
                if let Some(twist) = drive.twist
                    && !client_twist
                {
                    snapshot.command.twist = twist;
                    snapshot.twist_age = Duration::ZERO;
                }
                // The plan that twist is read off, from where the feet are now. A few dozen
                // evaluations of a small network, a few times a second.
                if let Some(goal) = drive.plan_to {
                    let asked = Instant::now();
                    let steps = controller
                        .as_mut()
                        .filter(|_| safety.imu_ready())
                        .and_then(|c| {
                            c.plan_footsteps(
                                odometry.anchor_foot(),
                                odometry.sole_poses(),
                                goal,
                                FETCH_PLAN_STEPS,
                            )
                        });
                    // Planned inside the tick: said when it is a share of one worth knowing.
                    let took = asked.elapsed();
                    if took >= FETCH_PLAN_SLOW {
                        tracing::warn!(
                            ms = took.as_secs_f64() * 1e3,
                            "fetch: the approach's footstep plan was slow"
                        );
                    } else {
                        tracing::debug!(us = took.as_micros(), "fetch: approach plan");
                    }
                    fetch_plans += 1;
                    fetch_plan = steps.map(|steps| fetch::Plan {
                        id: fetch_plans,
                        soles: odometry.sole_poses(),
                        steps,
                    });
                }
                if let Some(goal) = drive.goal {
                    intents.request_footstep_goal(goal);
                    fetch_goal_asked = true;
                }
                // Queued like a `robot.do --command`, and asked the same question at the door:
                // a place outside what the skill declares is refused here, whatever the fetch
                // thought of it.
                if let Some((skill, command)) = drive.grasp {
                    let policies = state.policies.load();
                    let refusal = match policies.skills.iter().position(|s| *s == skill) {
                        Some(index) => policies
                            .command_ranges
                            .get(index)
                            .and_then(|range| params::command_refusal(range, command)),
                        None => Some(format!("this robot has no {skill} skill configured")),
                    };
                    if let Some(reason) = refusal {
                        fetch_grasp_result = Some(Err(reason));
                    } else if client_twist {
                        fetch_grasp_result = Some(Err("a stick is pushed".to_owned()));
                    } else if !queue_skill(&state, &intents, &skill, Some(command)) {
                        fetch_grasp_result =
                            Some(Err(format!("this robot has no {skill} skill configured")));
                    }
                    fetch_grasp = Some(skill);
                }
                fetch_state = Some(drive.state);
            }
            fetch::record(fetch_record.as_deref(), fetch.take_records());
        }
        // Nobody else gives the planner an obstacle: without a fetch there is none.
        if fetch_obstacle.is_none()
            && let Some(c) = controller.as_mut()
        {
            c.set_footstep_obstacle(None);
        }

        // An emotion in progress has the head, the body and the beak, and holds the robot still.
        if let Some(p) = playing.as_ref() {
            match p.frame(tick_start) {
                Some(frame) => frame.apply(&mut snapshot),
                None => {
                    tracing::info!(emotion = %p.name, "emotion over");
                    playing = None;
                }
            }
        }
        let (gated, deadman) = safety.gate(snapshot.command, snapshot.twist_age);
        let mut limits: Vec<duck_control::safety::Limit> = deadman.into_iter().collect();

        // An explicit `robot.init` / `robot.relax`, taken once.
        //
        // Before the enable-driven bring-up below, so a `relax` that arrives in the same tick as a
        // still-set `enabled` flag wins — `request_relax` clears that flag, and reading the request
        // first means the order cannot invert.
        match intents.take_power_request() {
            // The power-off has been asked for and torque is off. Standing the robot up now would
            // hand the poweroff a robot mid-ramp, stiff, which is the outcome the sit exists to
            // avoid.
            Some(intents::PowerRequest::Init) if powered_off => {
                tracing::warn!("robot.init ignored: the robot is powering off")
            }
            Some(intents::PowerRequest::Init) => match (bringup, sensors.as_ref()) {
                // Unlike `enable`, this needs no policy: "stand up" is a reasonable thing to ask of
                // a robot with no walking network at all, and it is what a bench robot needs before
                // anything else can be tested.
                (Bringup::Limp, Some(sensors)) => match safety.set_torque(true) {
                    Ok(()) => {
                        let to = ramp_target(sensors, safety.imu_ready(), controller.as_mut());
                        tracing::warn!(
                            ?HOME_RAMP,
                            "robot.init: torque on, ramping to the {}",
                            if to == SEAT_POSITION {
                                "seat"
                            } else {
                                "home pose"
                            }
                        );
                        bringup = Bringup::Homing {
                            from: sensors.positions,
                            since: tick_start,
                            to,
                        };
                    }
                    Err(e) => tracing::warn!(error = %e, "cannot enable torque"),
                },
                // Seated: stay seated, stiff. The home pose is the standing one, and ramping a
                // sitting robot to it straight-legged pushes it over backwards. The seat is held
                // where it is (the disable that comes with a stop already holds it), and the next
                // Start hands it back to the sitstand network, which is what stands it up.
                (Bringup::Ready, Some(_))
                    if controller.as_ref().is_some_and(|c| c.is_sitting()) =>
                {
                    tracing::warn!(
                        "robot.init: the robot is sitting — holding the seat, not re-homing"
                    )
                }
                // Already up: ramp back to home from wherever the joints are, as the
                // prototype's init_position always does — Start on a robot stopped
                // mid-crouch must not hand the policy that crouch as its starting pose.
                // The policy holds off while Homing runs and resumes at Ready.
                (Bringup::Ready, Some(sensors)) => {
                    tracing::warn!(?HOME_RAMP, "robot.init: re-homing from the current pose");
                    bringup = Bringup::Homing {
                        from: sensors.positions,
                        since: tick_start,
                        to: DEFAULT_POSITION,
                    };
                }
                // Mid-ramp, or no sample to ramp from: nothing to do, and saying so beats
                // a silent no-op.
                (state, _) => tracing::info!(?state, "robot.init: nothing to bring up"),
            },
            Some(intents::PowerRequest::Relax) => match safety.set_torque(false) {
                Ok(()) => {
                    tracing::warn!("robot.relax: torque off");
                    // Back to the start, so the next `init` or Start ramps from wherever the robot
                    // ends up rather than assuming it is still at the home pose.
                    bringup = Bringup::Limp;
                    was_driving = false;
                    // And the skill state with it: a limp robot is not sitting, kicking or
                    // picking anything, whatever it was doing when the torque went.
                    if let Some(controller) = controller.as_mut() {
                        controller.forget();
                    }
                }
                Err(e) => {
                    tracing::warn!(error = %e, "cannot cut torque; the robot is still powered")
                }
            },
            None => {}
        }

        // `robot.rebootMotors`: torque off everywhere, then REBOOT the named servos (every servo
        // when none are named). The rebooted servos are off the bus for a few hundred milliseconds
        // — the reads fail and the loop coasts through it — and come back with torque off and
        // EEPROM gains; the forgotten gain cache makes the next write restore the gains, and the
        // robot is back at limp, so the next `init` or Start brings it up like a fresh boot. Torque
        // off first on purpose: a tripped servo is usually a leg, and a robot standing on the other
        // leg while one reboots is not a robot to leave standing.
        if let Some(ids) = intents.take_reboot_motors() {
            let ids: Vec<u8> = if ids.is_empty() {
                duck_control::model::JOINT_IDS.to_vec()
            } else {
                ids
            };
            if let Err(e) = safety.set_torque(false) {
                tracing::warn!(error = %e, "robot.rebootMotors: torque off failed on a servo; rebooting anyway");
            }
            vettally.motor_reboot();
            match safety.reboot_motors(&ids) {
                Ok(()) => tracing::warn!(
                    ?ids,
                    "robot.rebootMotors: rebooted; init or Start brings the robot up"
                ),
                Err(e) => tracing::warn!(error = %e, ?ids, "robot.rebootMotors: failed part-way"),
            }
            bringup = Bringup::Limp;
            was_driving = false;
            // A rest ends here: its sit and rest pose are done with.
            if !shutdown_power_off {
                shutdown_sit = None;
                shutdown_rest = None;
                shutdown_power_off = true;
            }
            // As for a relax: the robot came back limp, and the seat or move it had is gone.
            if let Some(controller) = controller.as_mut() {
                controller.forget();
            }
        }

        // One-shot skill requests, taken once per tick like the power request. They need a
        // driving robot — the prototype's buttons likewise did nothing until the policy ran.
        let requests = intents.take_skills();
        if requests.any() {
            match controller.as_mut() {
                Some(controller)
                    if snapshot.enabled && bringup == Bringup::Ready && shutdown_sit.is_none() =>
                {
                    let outcome = |what: &str, result: Result<(), &'static str>| match result {
                        Ok(()) => tracing::warn!(skill = what, "skill started"),
                        Err(reason) => tracing::warn!(skill = what, reason, "skill refused"),
                    };
                    if requests.ground_pick {
                        outcome("ground_pick", controller.start_ground_pick());
                    }
                    if requests.sit_toggle {
                        match controller.sit_toggle() {
                            Ok(direction) => tracing::warn!(direction, "sit toggle"),
                            Err(reason) => tracing::warn!(reason, "sit toggle refused"),
                        }
                    }
                    // The configurable one-shots, in priority order. A held button lands here
                    // every tick, so only the *start* of one is journal-worthy: `Ok(false)` is a
                    // chain refresh and stays quiet.
                    for index in requests.requested() {
                        let name = controller
                            .skill_names()
                            .get(index)
                            .cloned()
                            .unwrap_or_else(|| index.to_string());
                        // The twist a `robot.do` gave for this run, if it gave one. A button
                        // never does, and holds on the skill's stored constant.
                        let aimed = requests.command_for(index);
                        let started = controller.start_skill(index, aimed);
                        if soccer_kick == Some(name.as_str()) {
                            soccer_kick_result = Some(started.map(|_| ()).map_err(str::to_owned));
                        }
                        if fetch_grasp.as_deref() == Some(name.as_str())
                            && fetch_grasp_result.is_none()
                        {
                            fetch_grasp_result = Some(started.map(|_| ()).map_err(|reason| {
                                match aimed {
                                    Some(command) => controller
                                        .aim_refusal(index, command)
                                        .unwrap_or_else(|| reason.to_owned()),
                                    None => reason.to_owned(),
                                }
                            }));
                        }
                        match started {
                            Ok(true) => match aimed {
                                Some(command) => {
                                    tracing::warn!(skill = %name, ?command, "skill started");
                                }
                                None => tracing::warn!(skill = %name, "skill started"),
                            },
                            Ok(false) => {}
                            // A request that came with a twist is one somebody is waiting on,
                            // not a held button: said out loud, with why the twist was not
                            // taken when that is the reason. It does not run on the stored
                            // constant instead.
                            Err(reason) => match aimed {
                                Some(command) => {
                                    let detail = controller.aim_refusal(index, command);
                                    tracing::warn!(
                                        skill = %name,
                                        ?command,
                                        reason,
                                        detail = detail.as_deref().unwrap_or(""),
                                        "aimed skill refused"
                                    );
                                }
                                None => tracing::debug!(skill = %name, reason, "skill refused"),
                            },
                        }
                    }
                }
                _ => tracing::info!("skill request ignored: the policy is not driving"),
            }
        }
        if let Some(kick) = soccer_kick {
            let outcome = soccer_kick_result.unwrap_or_else(|| {
                Err(format!("{kick} was not started: the policy is not driving"))
            });
            soccer.kick_outcome(outcome, tick_start);
        }
        if let Some(skill) = fetch_grasp {
            let outcome = fetch_grasp_result.unwrap_or_else(|| {
                Err(format!(
                    "{skill} was not started: the policy is not driving"
                ))
            });
            fetch.grasp_outcome(outcome, tick_start);
        }

        // Emotions, like the skills above: started on a robot the policy drove last tick with no
        // move in flight, and over the moment that stops being true, sound included. One at a
        // time: a request while one plays is dropped. X re-sends while held, so an emotion on X
        // plays again when it ends, the way a chaining skill would.
        let can_emote = was_driving && shutdown_sit.is_none() && !safety.fallen();
        if let Some(index) = intents.take_emotion()
            && let Some((name, wanted)) = state.emotions.get(index)
        {
            if playing.is_some() {
                tracing::debug!(emotion = name, "emotion dropped: one is playing");
            } else if can_emote && controller.as_ref().is_some_and(|c| !c.busy()) {
                tracing::warn!(emotion = name, "emotion started");
                if let (Some(voice), Some(wav)) = (voice.as_mut(), wanted.sound()) {
                    voice.play_file(wav);
                }
                playing = Some(emotion::Playing::start(
                    name,
                    Arc::clone(wanted),
                    tick_start,
                ));
            } else {
                tracing::debug!(emotion = name, "emotion refused: not driving, or busy");
            }
        }
        // Taken whether or not one plays, or it would cut short the next.
        let interrupted = intents.take_interrupt();
        if playing.is_some() && (!can_emote || interrupted) {
            playing = None;
            if let Some(voice) = voice.as_mut() {
                voice.stop();
            }
        }
        if let Some(p) = playing.as_mut()
            && p.sit_due(tick_start)
            && let Some(c) = controller.as_mut()
            && !c.is_sitting()
        {
            match c.sit_toggle() {
                Ok(_) => tracing::info!(emotion = %p.name, "emotion: sitting down"),
                Err(reason) => tracing::info!(emotion = %p.name, reason, "emotion: sit refused"),
            }
        }

        // Sounds: the wheee hold as a level, then the one-shot tags queued by clients. In
        // that order, because the ride owns the PCM while it lasts — the one-shots have to
        // see the ride this tick started (they wait) or the release this tick did (they
        // play). The hold is held only while `padd`'s re-notifications stay fresh; a client
        // that dies mid-ride leaves a ride that lands rather than one that loops forever.
        if let Some(voice) = voice.as_mut() {
            let hold = if powered_off {
                intents::WheeeHold::Released
            } else {
                intents.wheee_hold()
            };
            voice.theremin_settle();
            voice.set_muffled(intents.muffled());
            voice.wheee(hold);
            for tag in intents.take_sounds() {
                voice.play(tag.as_str(), false);
            }

            // The worker follows autonomous mode when `audio.pet_detect` is unset. Acted on at
            // the edge only, so a model that will not load is one warning, not one a tick.
            let want =
                params.audio.enabled && params.audio.pet_detect_resolved(intents.autonomous());
            if want != pet_wanted {
                pet_wanted = want;
                if want {
                    pet = spawn_pet();
                } else if let Some(handle) = pet.take() {
                    // Joining waits out a read of up to ~128 ms: not on the control loop.
                    std::thread::spawn(move || handle.shutdown());
                    hearing.petting = false;
                    tracing::info!("petting detection off");
                }
            }

            // Petting: coo, exactly when the prototype coos — not fallen, no scripted move
            // in flight. The verdict is used bare here (not the armed fall gate): this is a
            // sound cue, and cooing while face-down would be worse than staying quiet.
            if let Some(pet) = pet.as_ref() {
                while let Some(ev) = pet.try_recv_event() {
                    match ev {
                        pet_detect::PettingEvent::Start => {
                            vettally.pet();
                            let calm =
                                !safety.fallen() && controller.as_ref().is_none_or(|c| !c.busy());
                            if calm {
                                tracing::info!("petting started");
                                voice.play("coo", false);
                            } else {
                                tracing::debug!("petting detected (ignored: busy or down)");
                            }
                        }
                        pet_detect::PettingEvent::End => tracing::info!("petting ended"),
                    }
                    hearing.petting = matches!(ev, pet_detect::PettingEvent::Start);
                }
                // Counted for `robot.state.hearing`, where the autonomous brain reads them, and
                // still logged at debug so mic tuning on a bench has data to look at.
                while let Some(ev) = pet.try_recv_sound() {
                    tracing::debug!(event = ?ev, "ambient sound");
                    match ev {
                        pet_detect::worker::SoundEvent::Noise => {
                            hearing.noises = hearing.noises.wrapping_add(1);
                        }
                        pet_detect::worker::SoundEvent::Voice => {
                            hearing.voices = hearing.voices.wrapping_add(1);
                        }
                    }
                }
            }
        }

        // A drive-mode switch: `robot.setMode`, which the pad's held D-pad up sends.
        //
        // The robot goes back to its home pose first and the policies load there, for the reason
        // the prototype relaunched into pose 0: swapping the network under a moving gait means the
        // next tick is a different policy's idea of what the legs were doing. Torque stays on
        // throughout — the robot holds itself up across the swap rather than sitting down.
        if let Some(code) = intents.take_mode_switch() {
            let target = mode_of(code);
            if target == policy_params.mode {
                tracing::info!(
                    mode = target.as_str(),
                    "already in that mode; nothing to switch"
                );
            } else if mode_change.is_some() {
                tracing::warn!(mode = target.as_str(), "a mode switch is already in flight");
            } else if pending_swap.is_some() {
                // The other half of the guard on the policy change below. A change is derived
                // from the params that are running, so a switch accepted now would rebuild
                // everything at the home pose and then have the load land on top of it, putting
                // the old mode's params, networks and slot report back with `robot.mode` still
                // saying the new one.
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch refused: a policy change is still loading; ask again when it lands"
                );
            } else if shutdown_sit.is_some() || powered_off {
                // The robot is on its way down. Homing from inside the sit would stand it back
                // up at gain, and the sit would then cut the torque out from under it: the shape
                // of #159, by a third door after `robot.init` and the enable-driven bring-up.
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch refused: the robot is shutting down"
                );
            } else {
                // What happens next depends on where the robot is, so the line a human reads off
                // it should too: a limp robot swaps where it stands and does not move, and saying
                // "going home" about that describes a ramp nobody is going to see.
                if bringup == Bringup::Limp {
                    tracing::warn!(
                        from = policy_params.mode.as_str(),
                        to = target.as_str(),
                        "mode switch: swapping the policies now; the robot is limp and stays limp"
                    );
                } else {
                    tracing::warn!(
                        from = policy_params.mode.as_str(),
                        to = target.as_str(),
                        "mode switch: going home before loading the other policies"
                    );
                }
                // The prototype's cue, and worth keeping: one quack for walking, two for roller,
                // so the robot says which mode it is going to without anybody reading a log.
                if let Some(voice) = voice.as_mut() {
                    voice.play("chirp", false);
                    if target == Mode::Roller {
                        voice.play("chirp", false);
                    }
                }
                mode_change = Some(target);
            }
        }

        // A switch in flight, taken from whatever state the robot is in. Every tick rather than
        // only on the tick the request landed, because the two things it needs are not always
        // there on that tick, and a request that could not be acted on must wait rather than
        // vanish: it used to arm `mode_change` and do nothing else on a blind tick, and nothing
        // looked at `mode_change` again until the robot next homed for some other reason, with
        // every later request refused as "already in flight".
        //
        // Waiting is what makes "the robot went down while a switch was pending" a state of its
        // own, and the gate for it belongs here rather than in the arms below: every state the
        // robot can reach while waiting gets the same answer, and none of them can be written
        // without one. The request site refuses a switch on a robot that is shutting down; a
        // switch that was already waiting when the shutdown began is that same request arriving
        // late, and `robot.init` is turned away on this path for the same reason.
        if let Some(target) = mode_change {
            if shutdown_sit.is_some() || powered_off {
                mode_change = None;
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch dropped: the robot is shutting down"
                );
            } else {
                match bringup {
                    // Ramping. The end of the ramp does the swap, with the robot still at home.
                    Bringup::Homing { .. } => {}
                    // Nothing is moving, so there is no gait to protect and no home to ramp to.
                    // Swap now and stay limp: `Ready` means torque on and at home, and a ramp
                    // written to servos nobody powered is neither. Going through `Homing` from
                    // here used to leave the robot `Ready` with no torque write, so the next
                    // Start found no bring-up to do and the policy drove a robot that could
                    // not move.
                    Bringup::Limp => {
                        mode_change = None;
                        load_mode(
                            target,
                            &mut policy_params,
                            &mut policy_cfg,
                            &mut controller,
                            params.safety.limp_fall,
                            &state,
                            &slot_errors,
                        );
                    }
                    // Home the robot with the machinery `init` and a fall recovery already use: it
                    // ramps per tick, and `driving` is false until it reaches Ready. From a sample,
                    // which is where the ramp starts, so a blind tick waits for the next one.
                    Bringup::Ready => {
                        if let Some(sensors) = sensors.as_ref() {
                            bringup = Bringup::Homing {
                                from: sensors.positions,
                                since: tick_start,
                                to: DEFAULT_POSITION,
                            };
                        }
                    }
                }
            }
        }

        // A policy change: `robot.loadPolicy`. The networks load on their own thread, and where
        // the swap then happens depends on what is driving — see `change_disturbs`.
        //
        // A change to the network that has the robot takes the mode switch's path and for the
        // same reason: swapping a network under a moving gait means the next tick is a different
        // policy's idea of what the legs were doing. So the robot goes home first and the swap
        // happens there, torque on throughout. A change to any other network is swapped in
        // wherever the robot is, carrying the running state across, so a `walk` reset under a
        // seated robot is a config change and not a stand-up.
        if let Some(change) = intents.take_policy_change() {
            if mode_change.is_some() || pending_swap.is_some() {
                tracing::warn!("a policy change is already in flight; ignoring this one");
            } else if shutdown_sit.is_some() {
                // A change to the network driving takes the mode switch's path home, and from
                // inside the sit that stands the robot up at gain until the sit cuts the torque
                // out from under it: the shape of #159, by one more door. Nothing about a
                // shutdown wants a new network.
                tracing::warn!(
                    change = describe_change(&change),
                    "policy change refused: the robot is shutting down"
                );
            } else if let Some(candidate) = candidate_params(&change, &policy_params, &params_path)
            {
                let cfg = candidate.resolved();
                // Only a network that stepped last tick counts as driving: a robot that is
                // disabled, limp or mid-ramp has nothing running that a swap could interrupt.
                let driving = if was_driving {
                    controller.as_ref().and_then(|c| c.driving())
                } else {
                    None
                };
                let disturbs = change_disturbs(driving.as_ref(), &change, &policy_cfg, &cfg);
                let (tx, rx) = std::sync::mpsc::sync_channel(1);
                let load = change.clone();
                let errors = slot_errors.after(&change);
                let limp_fall = params.safety.limp_fall;
                let spawned = std::thread::Builder::new()
                    .name("policy-load".to_owned())
                    .spawn(move || {
                        // A receiver that has gone away is a loop that has stopped; nothing
                        // to do with the result then.
                        let _ = tx.send(load_change(&load, candidate, errors, limp_fall));
                    });
                match spawned {
                    Err(e) => tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "cannot start loading the policy; keeping what is running"
                    ),
                    Ok(_) => {
                        if disturbs {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(String::new, |d| d.to_string()),
                                "policy change replaces the network driving: going home before swapping"
                            );
                            // Home first only when the robot is actually up. The ramp exists to
                            // stop a network being swapped under a moving gait, and a robot
                            // lying limp on a bench has no gait to protect — while standing one
                            // up because somebody loaded a file would be a surprise of its own,
                            // and on a table a nasty one. So the swap below waits for the ramp
                            // when there is one and happens as soon as the load lands when
                            // there is not.
                            if bringup == Bringup::Ready
                                && let Some(sensors) = sensors.as_ref()
                            {
                                bringup = Bringup::Homing {
                                    from: sensors.positions,
                                    since: tick_start,
                                    to: DEFAULT_POSITION,
                                };
                            }
                        } else {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(|| "nothing".to_owned(), |d| d.to_string()),
                                "policy change leaves the network driving alone: swapping in place"
                            );
                        }
                        pending_swap = Some(PendingSwap {
                            change,
                            disturbs,
                            loading: rx,
                            built: None,
                        });
                    }
                }
            }
        }
        if let Some(pending) = pending_swap.as_mut() {
            pending.poll();
        }

        // The sit-then-power-off sequence: `robot.shutdown`, or a genuinely empty pack.
        // The battery reading is a ~10 s EMA refreshed once a second, so a load sag cannot
        // reach the floor — a pack that gets there is spent.
        let battery_v = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
        let battery_empty = params.safety.battery_empty_shutdown
            && battery_v > 0.0
            && battery_v <= duck_control::model::BATTERY_EMPTY_V;
        //
        // `robot.rest` runs the same sit and rest pose and ends limp, servos rebooted, instead of
        // powered off. A power-off asked for during a rest stays latched and runs once the rest
        // has ended — on a limp robot, so straight to the power-off.
        let (shutdown, rest) = if !powered_off && shutdown_sit.is_none() {
            (
                intents.take_shutdown() || battery_empty,
                intents.take_rest(),
            )
        } else {
            (false, false)
        };
        if !shutdown && rest {
            let can_sit = snapshot.enabled
                && bringup == Bringup::Ready
                && !safety.fallen()
                && controller.as_ref().is_some_and(|c| c.has_sitstand());
            if can_sit {
                tracing::warn!("rest: sitting down, then easing into the rest pose");
                controller
                    .as_mut()
                    .expect("can_sit checked the controller")
                    .begin_shutdown_sit();
                shutdown_sit = Some(tick_start);
                shutdown_power_off = false;
            } else {
                // Nothing driving to sit with: what is left of a rest is its end.
                tracing::warn!("rest: the robot cannot sit — torque off and servo reboot now");
                intents.request_reboot_motors(Vec::new());
            }
        }
        if shutdown {
            shutdown_power_off = true;
            let can_sit = snapshot.enabled
                && bringup == Bringup::Ready
                && !safety.fallen()
                && controller.as_ref().is_some_and(|c| c.has_sitstand());
            if can_sit {
                tracing::warn!(battery_empty, "shutdown: sitting down before power off");
                // Goodbye peck; non-blocking — it plays out during the sit.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", false);
                }
                controller
                    .as_mut()
                    .expect("can_sit checked the controller")
                    .begin_shutdown_sit();
                shutdown_sit = Some(tick_start);
            } else {
                tracing::warn!(battery_empty, "shutdown: cutting torque and powering off");
                cut_torque_before_poweroff(&mut safety);
                // Goodbye peck; blocking, so it is heard before the poweroff kills this
                // process's cgroup. The one deliberate block in the loop, on its last tick.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", true);
                }
                intents.set_enabled(false);
                bringup = Bringup::Limp;
                powered_off = true;
                vettally.power_off();
                poweroff();
            }
        }
        let shutdown_sit_hold = controller.as_ref().map_or(SHUTDOWN_SIT, |c| {
            Duration::from_secs_f64(c.shutdown_sit_secs())
        });
        if let Some(started) = shutdown_sit
            && !powered_off
        {
            match shutdown_rest.as_ref() {
                None if tick_start.duration_since(started) >= shutdown_sit_hold => {
                    tracing::warn!("sit complete: easing into the rest pose");
                    shutdown_rest = Some(RestRamp {
                        from: last_targets,
                        gain: safety.gain().unwrap_or(policy_cfg.gain),
                        since: tick_start,
                    });
                }
                Some(rest) if rest.done(tick_start) && !shutdown_power_off => {
                    // The rest's end: the servo reboot cuts torque on every joint and leaves the
                    // robot limp — and forgets the seat — on the next tick. Held at the rest pose
                    // until then, which is where the ramp just put it.
                    tracing::warn!("at rest: torque off and servo reboot");
                    intents.request_reboot_motors(Vec::new());
                    // The rest stays in place, holding the rest pose, until the reboot above
                    // takes it on the next tick and ends it: cleared here, the policy would have
                    // the robot for the tick in between.
                }
                Some(rest) if rest.done(tick_start) => {
                    tracing::warn!("at rest: cutting torque and powering off");
                    cut_torque_before_poweroff(&mut safety);
                    intents.set_enabled(false);
                    bringup = Bringup::Limp;
                    powered_off = true;
                    vettally.power_off();
                    poweroff();
                }
                _ => {}
            }
        }

        // Limp-fall (`[safety] limp_fall`): catch the fall on the way down.
        //
        // The standing policy is a good stand-up-er and a bad faller. It stands a still
        // robot up cleanly from face-down or face-up; asked to do it out of a dynamic fall
        // it tries, fails, tries again — at walking gain, against the floor — and the
        // motors pay for every attempt. So take the fall away from it: go soft before the
        // landing, let the robot arrive limp, put it back into the standing pose, and only
        // then hand it over. What the policy then sees is the case it is good at.
        //
        // Everything here is off the policy's path by construction: `driving` is false for
        // the whole sequence, so the controller is not stepped and the targets below come
        // from this block. Nothing in `safety` needs telling: the fall verdict gates
        // nothing, so the pose ramp moves a robot lying on the floor like any other tick.
        // Roller mode with the walking gait kept for getting up (`[policy] roller_getup`).
        let roller_getup =
            policy_cfg.mode == Mode::Roller && controller.as_ref().is_some_and(|c| c.can_get_up());
        if params.safety.limp_fall {
            // Abandoned mid-sequence: someone cut the torque, disabled the policy, or the
            // shutdown sit started. Whatever took over owns the robot now — drop out rather
            // than finishing a pose ramp nobody asked for, and hold where the robot is
            // rather than snapping back to a pose it collapsed out of a second ago.
            if limp_fall != LimpFall::Idle
                && !(snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !powered_off)
            {
                tracing::warn!("limp-fall abandoned — something else took the robot");
                limp_fall = LimpFall::Idle;
                falling.reset();
                hold = coast.known_positions(hold);
            }
            if requests.play_dead {
                let refused = if limp_fall != LimpFall::Idle || safety.fallen() {
                    Some("it is already down")
                } else if policy_cfg.mode == Mode::Roller {
                    Some(ROLLER_NOT_DEAD)
                } else if !was_driving || was_picked_up || standup_parked.is_some() {
                    Some("the policy is not driving")
                } else if !controller
                    .as_ref()
                    .is_some_and(|c| !c.busy() && !c.is_sitting() && !c.footstepping())
                {
                    Some("another move has the robot, or it is sitting")
                } else {
                    None
                };
                match refused {
                    Some(reason) => tracing::warn!(reason, "playing dead refused"),
                    None => {
                        tracing::warn!("playing dead: over backwards");
                        limp_fall = LimpFall::PlayDead(PlayDead::new(coast.known_positions(hold)));
                    }
                }
            }
            match limp_fall {
                // Its steps are taken with the targets below, where the head's are known.
                LimpFall::PlayDead(_) => {}
                LimpFall::Idle => {
                    // Only on a fresh sample: a coasted one is the same reading twice, and
                    // feeding it to a debounce would let one bad tick count three times.
                    let eligible = was_driving
                        // Already down. There is no fall left to catch, and this is what
                        // stops the sequence firing at a robot on the floor working its way
                        // upright: a stand-up rocks, and a rock is a tilt with a rate on it.
                        // Limping through that would be an endless limp-pose-retry loop.
                        && !safety.fallen()
                        && shutdown_sit.is_none()
                        && !powered_off
                        // A roulade tips the robot over on purpose, a ground pick pitches it
                        // forward, and a sit is not a fall. Limping through any of them would
                        // break a move that was working.
                        && controller
                            .as_ref()
                            .is_some_and(|c| !c.busy() && !c.is_sitting());
                    match fresh.as_ref() {
                        Some(fresh) if eligible && safety.imu_ready() => {
                            if falling.observe(&fresh.imu, period) {
                                tracing::warn!(
                                    gravity_z = format!("{:.2}", fresh.imu.gravity[2]),
                                    rate =
                                        format!("{:.2}", FallPredictor::gravity_z_rate(&fresh.imu)),
                                    gain = params.safety.gain_limp,
                                    "falling — going limp to land soft"
                                );
                                limp_fall = LimpFall::Limp {
                                    since: tick_start,
                                    landing: Landing::default(),
                                };
                            }
                        }
                        // Not eligible, or blind for this tick. Drop any debounce in
                        // progress rather than resuming it later against a robot that has
                        // moved on.
                        _ => falling.reset(),
                    }
                }
                LimpFall::Limp { since, mut landing } => {
                    let rate = fresh
                        .as_ref()
                        .map(|s| s.imu.gyro.iter().map(|w| w * w).sum::<f64>().sqrt());
                    let landed = landing.observe(
                        rate,
                        period,
                        params.safety.limp_fall_still_rate,
                        limp_fall_still,
                    );
                    // Whatever the gyro says: a robot held in someone's hands, or resting
                    // against something that keeps nudging it, must not stay limp forever.
                    let timed_out = tick_start.duration_since(since) >= limp_fall_max;
                    if landed || timed_out {
                        // From where the robot actually is. `hold` is where it was when
                        // driving stopped, which is a pose it has since collapsed out of —
                        // ramping from that would start with a jump.
                        let from = coast.known_positions(hold);
                        tracing::warn!(
                            limp_ms = tick_start.duration_since(since).as_millis(),
                            timed_out,
                            pose_ms = limp_fall_pose.as_millis(),
                            "landed — posing back to standing"
                        );
                        limp_fall = LimpFall::Posing {
                            from,
                            since: tick_start,
                        };
                        // The roller network was never trained to get up, and letting it try on
                        // the floor is a risk to the robot. With the walking gait kept for it
                        // (`[policy] roller_getup`), that gets up instead — see the hand-back
                        // below. Without, park: the same ramp to the home pose, then held there
                        // with the policy off until somebody stands it on its feet.
                        if policy_cfg.mode == Mode::Roller && !roller_getup {
                            tracing::warn!(
                                "roller: no stand-up — parking at the home pose; stand it on \
                                 its feet to hand it back, or Start twice"
                            );
                            standup = None;
                            standup_parked = Some(Parked::default());
                        }
                    } else {
                        limp_fall = LimpFall::Limp { since, landing };
                    }
                }
                LimpFall::Posing { since, .. } => {
                    if tick_start.duration_since(since) >= limp_fall_pose {
                        tracing::warn!("posed — handing back to the standing policy");
                        limp_fall = LimpFall::Idle;
                        falling.reset();
                        hold = DEFAULT_POSITION;
                        // Hand back to the policy, and let it choose. The twist has been
                        // held at zero through the whole sequence, so with nobody driving
                        // the standing network is what command magnitude selects — which
                        // is the stand-up. A client that *is* driving gets its walk back;
                        // the humans stay in charge, here as everywhere else.
                        if let Some(controller) = controller.as_mut() {
                            controller.reset();
                        }
                        // Roller mode: the walking gait gets it up, watched as walking mode's
                        // stand-up is, and hands back to the roller network once it is up. Not
                        // after the give-up's own ramp, which parks.
                        if roller_getup && standup_parked.is_none() && standup.is_none() {
                            tracing::warn!("roller: getting up with the walking gait");
                            standup = Some(StandUp::new(tick_start));
                        }
                    }
                }
            }

            // A stand-up that stalls: what Start twice does by hand, done by itself — see
            // [`StandUp`]. The watch is started on the driving edge further down.
            if let Some(watch) = standup.as_mut() {
                let still_ours = snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !powered_off
                    && controller
                        .as_ref()
                        .is_some_and(|c| !c.busy() && !c.is_sitting());
                if !still_ours
                    || params.safety.limp_fall_standup_retries == 0
                    || (policy_cfg.mode == Mode::Roller && !roller_getup)
                {
                    // A disable, a skill, a sit, a shutdown: somebody else has the robot. Or a
                    // roller with nothing to get up with.
                    standup = None;
                } else if limp_fall != LimpFall::Idle || !was_driving {
                    // Posing for a retry, limping through a fresh fall, paused: the policy is
                    // not the one failing to stand it up right now.
                    watch.restart(tick_start);
                } else {
                    // A roller hands back to the roller network on "up", so up has to be the
                    // stand-up finished rather than rocking through vertical: held longer, with
                    // the timeout stretched by as much.
                    let (upright_for, timeout) = if roller_getup {
                        (
                            ROLLER_GETUP_UPRIGHT,
                            standup_timeout + ROLLER_GETUP_UPRIGHT.saturating_sub(standup_upright),
                        )
                    } else {
                        (standup_upright, standup_timeout)
                    };
                    match watch.observe(
                        fresh.as_ref().map(|s| s.imu.gravity[2]),
                        tick_start,
                        period,
                        params.safety.limp_fall_tilt_z,
                        upright_for,
                        timeout,
                    ) {
                        StandUpVerdict::Waiting => {}
                        StandUpVerdict::Up => {
                            if watch.retries > 0 {
                                tracing::warn!(retries = watch.retries, "stood up after retrying");
                            }
                            if roller_getup {
                                tracing::warn!("roller: up — handing back to the roller network");
                            }
                            standup = None;
                        }
                        StandUpVerdict::Stuck
                            if watch.retries < params.safety.limp_fall_standup_retries =>
                        {
                            watch.retries += 1;
                            watch.restart(tick_start);
                            tracing::warn!(
                                retry = watch.retries,
                                of = params.safety.limp_fall_standup_retries,
                                after_ms = standup_timeout.as_millis(),
                                gravity_z =
                                    fresh.as_ref().map(|s| format!("{:.2}", s.imu.gravity[2])),
                                "stand-up stalled — posing back to standing and handing over again"
                            );
                            // The limp-fall sequence's own pose ramp, from where the robot is,
                            // and its hand-back resets the controller: the Start-off/Start-on a
                            // human does, through the path that already owns a robot on the floor.
                            limp_fall = LimpFall::Posing {
                                from: coast.known_positions(hold),
                                since: tick_start,
                            };
                            falling.reset();
                        }
                        StandUpVerdict::Stuck => {
                            tracing::warn!(
                                retries = watch.retries,
                                resume_ms = standup_resume.as_millis(),
                                "stand-up still stalled — parking at the home pose; stand it on \
                                 its feet to hand it back, or Start twice"
                            );
                            standup = None;
                            // The same ramp to the standing pose, and then held there: parked
                            // keeps `driving` false, so the hand-back at the end of the ramp
                            // leaves the robot at `hold`, which it sets to the home pose.
                            limp_fall = LimpFall::Posing {
                                from: coast.known_positions(hold),
                                since: tick_start,
                            };
                            falling.reset();
                            standup_parked = Some(Parked::default());
                        }
                    }
                }
            }

            // Parked after giving up: wait to be stood on its feet. Anything that takes the
            // robot — Start (a disable), a relax, a shutdown — ends the park, and the next
            // enable starts over with a fresh set of retries.
            if let Some(parked) = standup_parked.as_mut() {
                let still_ours = snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !powered_off;
                if !still_ours {
                    standup_parked = None;
                } else if limp_fall == LimpFall::Idle
                    && parked.observe(
                        fresh.as_ref().map(|s| {
                            (
                                s.imu.gravity[2],
                                s.imu.gyro.iter().map(|w| w * w).sum::<f64>().sqrt(),
                            )
                        }),
                        period,
                        params.safety.limp_fall_tilt_z,
                        params.safety.limp_fall_still_rate,
                        standup_resume,
                    )
                {
                    tracing::warn!("on its feet — handing the parked robot back to the policy");
                    standup_parked = None;
                }
            }
        }
        let in_limp_fall = limp_fall != LimpFall::Idle;
        // A roller getting up is the stand-up watch running: the walking gait drives until the
        // watch calls it up, gives up and parks, or something else takes the robot.
        if let Some(controller) = controller.as_mut() {
            controller.set_getup(roller_getup && standup.is_some());
        }

        // Pick-up detection (`[pickup]`): pause the walking/standing networks while somebody
        // holds the robot, hand it back when it is on the floor. Watches only while those two
        // networks have the robot — everything that owns it outright (a skill, a sit, the
        // limp-fall, a disable, the shutdown sit) ends a pause and resets the watch. Roller mode
        // only with `[pickup] roller`: the model has never seen wheels, so it is a trial.
        let pickup_paused = match pickup_watch.as_mut() {
            Some(watch) => {
                let watching = (policy_cfg.mode == Mode::Walk || params.pickup.roller)
                    && snapshot.enabled
                    && bringup == Bringup::Ready
                    && !in_limp_fall
                    && standup_parked.is_none()
                    && safety.imu_ready()
                    && shutdown_sit.is_none()
                    && shutdown_rest.is_none()
                    && !powered_off
                    && controller
                        .as_ref()
                        // Not a walk on footsteps either: the classifier learned the gait and
                        // the stand, and that policy's stepping is neither. It is not `busy()`,
                        // on purpose — `busy()` is what disarms the limp-fall predictor, and a
                        // walk on footsteps keeps its fall reflex.
                        .is_some_and(|c| !c.busy() && !c.is_sitting() && !c.footstepping());
                let p_held = watch.p_held().map(|p| format!("{p:.2}"));
                match watch.tick(watching, fresh.as_ref(), period) {
                    Some(pickup::Edge::Pause) => {
                        tracing::warn!(
                            p_held = watch.p_held().map(|p| format!("{p:.2}")),
                            "picked up — pausing the policy"
                        )
                    }
                    Some(pickup::Edge::Resume) if watching => {
                        tracing::warn!(
                            p_held = watch.p_held().map(|p| format!("{p:.2}")),
                            "put down — handing the robot back to the policy"
                        )
                    }
                    Some(pickup::Edge::Resume) => {
                        tracing::warn!(
                            p_held,
                            "pickup pause released: something else has the robot"
                        )
                    }
                    None => {}
                }
                watch.paused()
            }
            None => false,
        };
        was_picked_up = pickup_paused;

        // Smooth the command. The limp-fall sequence holds the twist at zero outright, so
        // the robot is not handed back mid-command; and leaving body-pose mode snaps the
        // body back to nominal rather than gliding, which is its B-button exit.
        let twist_target = if in_limp_fall { [0.0; 3] } else { gated.twist };
        if in_limp_fall {
            twist_ema = [0.0; 3];
        }
        for ((ema, target), accel) in twist_ema
            .iter_mut()
            .zip(twist_target)
            .zip(policy_cfg.twist_accel)
        {
            ramp(ema, target, cmd_alpha, accel, period.as_secs_f64());
        }
        let head_rate = snapshot.head_alpha.unwrap_or(head_alpha);
        for (ema, target) in head_ema.iter_mut().zip(gated.head) {
            slew(ema, target, head_rate);
        }
        if snapshot.pose.active {
            for (ema, target) in body_ema.iter_mut().zip(snapshot.pose.body) {
                slew(ema, target, cmd_alpha);
            }
        } else {
            body_ema = [0.0; 3];
        }
        // Still: the look-around is on in this mode, the policy has the robot, nothing asks it
        // to move or is moving it, nobody has steered the head lately, and it is not singing (the
        // chorale owns the head then). The mode is asked every tick because `robot.setMode`
        // changes it under the loop — and the roller has it off by default, its network folding
        // under a head command it was not trained with (`IdleParams::enabled_in`).
        let still = params.idle.enabled_in(policy_cfg.mode)
            && was_driving
            && !in_limp_fall
            && !pickup_paused
            && twist_target == [0.0; 3]
            && twist_ema.iter().all(|v| v.abs() < 1e-3)
            && snapshot.head_age >= idle_head.after()
            && chorale_head.iter().all(|v| v.abs() < 1e-3)
            && controller.as_ref().is_some_and(|c| !c.busy());
        let idle = idle_head.tick(tick_start, still, period);
        // The breath moves the body pose, which only the standing network is trained on — and
        // only while no client holds the body pose itself.
        let breath = if !snapshot.pose.active
            && controller
                .as_ref()
                .and_then(|c| c.driving())
                .is_some_and(|d| d == control::Driving::Stand)
        {
            idle.body_z
        } else {
            0.0
        };
        let idle_offset = idle.head;
        let command = PolicyCommand {
            twist: twist_ema,
            // The chorale's sway rides on top of whatever the head was asked to do, computed
            // last tick (20 ms stale, invisible at sway speed) and slewed to zero when the
            // singing stops so the head settles rather than snaps. The idle look-around takes
            // the head over instead, so it centres on the straight head and not on a pose the
            // pad left parked; the two never overlap: singing is not still.
            head: [0, 1, 2, 3]
                .map(|i| head_ema[i] * (1.0 - idle.takeover) + chorale_head[i] + idle_offset[i]),
            body: BodyPose {
                z: body_ema[0] + breath,
                roll: body_ema[1],
                pitch: body_ema[2],
            },
            mouth: mouth_command,
        };

        // Bring the robot up when someone asks it to drive and it has no torque yet.
        //
        // Not gated on the fall: a fallen robot ramps like any other, as the prototype
        // does. Being down is a report, and the humans stay in charge.
        //
        // Needs a sample: `from` is where the joints actually are, and starting a ramp from a
        // position nobody read would be the lurch this exists to avoid.
        // `controller.is_some()` as well, because this call means "enable the policy": powering the
        // joints to run a policy that is disabled or would not load is work towards nothing, and it
        // would make a release whose bundle is broken stand the robot up and then hold. A robot that
        // should stand without a policy is what `robotd init` is for.
        //
        // And never once the power-off has begun. `snapshot.enabled` was read at the top of this
        // tick, and the sit-complete path above clears the flag *and* sets `Limp` in the middle
        // of it — so without the guard, the very tick that cut torque for the poweroff turned it
        // back on and started ramping the robot to home. Seen on the robot as "sits, stands back
        // up, switches off", or when the poweroff was quicker, "sits, switches off, stiff".
        if !powered_off
            && let (Bringup::Limp, true, true, Some(sensors)) = (
                bringup,
                snapshot.enabled,
                controller.is_some(),
                sensors.as_ref(),
            )
        {
            match safety.set_torque(true) {
                Ok(()) => {
                    let to = ramp_target(sensors, safety.imu_ready(), controller.as_mut());
                    tracing::warn!(
                        ?HOME_RAMP,
                        "enabling the policy: torque on, ramping to the {}",
                        if to == SEAT_POSITION {
                            "seat"
                        } else {
                            "home pose"
                        }
                    );
                    bringup = Bringup::Homing {
                        from: sensors.positions,
                        since: tick_start,
                        to,
                    };
                }
                // Reported, not fatal, and it stays `Limp` so the next tick tries again: a bus that
                // dropped one transaction is ordinary, and a robot that refused to ever come up
                // because of it would be worse than one that keeps asking.
                Err(e) => tracing::warn!(error = %e, "cannot enable torque; the robot stays limp"),
            }
        }

        // The ramp finishing is what makes the policy eligible to drive.
        //
        // Unless the robot went home for a swap whose networks are still loading. Then it holds
        // here, at the pose the ramp reached, until they land: the ramp exists so the swap happens
        // at rest, and going `Ready` with the old controller for the second the load still needs
        // would hand it the robot for exactly that second.
        if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
            && pending_swap
                .as_ref()
                .is_some_and(|p| p.disturbs && !p.ready())
        {
            hold = DEFAULT_POSITION;
        } else if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
        {
            // Home, and a switch waiting: load the other mode's bundle here, where the robot is
            // standing still at a known pose with torque on. `Policy::load` validates and warms
            // up each network, so this blocks the loop for a moment — deliberately, and in the one
            // place where a stalled command stream costs nothing, because the robot is holding a
            // pose rather than mid-stride. Missed ticks in that window are expected.
            if let Some(target) = mode_change.take() {
                load_mode(
                    target,
                    &mut policy_params,
                    &mut policy_cfg,
                    &mut controller,
                    params.safety.limp_fall,
                    &state,
                    &slot_errors,
                );
            }

            if let Bringup::Homing { to, .. } = bringup {
                hold = to;
            }
            if hold == SEAT_POSITION {
                tracing::warn!("at the seat pose, holding it; Start again rises");
            } else {
                tracing::warn!("at the home pose; the policy has the robot");
            }
            bringup = Bringup::Ready;
        }
        // A loaded policy change, applied where it is safe to: at the home pose the ramp above
        // just reached when the change replaces the network driving, or wherever the robot is
        // when it does not. Never mid-ramp, which is the one state where the joints are moving
        // somewhere they have not arrived.
        //
        // What differs from a mode switch is the failure. A mode switch that will not load
        // leaves the robot unhealthy, because the release it shipped in is broken. A load is
        // somebody *trying* a file, and losing the gait you had over it would be a worse answer
        // than the file being refused — so nothing is swapped unless the new controller built.
        if !matches!(bringup, Bringup::Homing { .. })
            && let Some(swap) = pending_swap.take_if(|p| p.ready())
        {
            let PendingSwap {
                change,
                disturbs,
                built,
                ..
            } = swap;
            match built.expect("take_if checked the load has finished") {
                Ok(LoadedChange {
                    candidate,
                    cfg,
                    errors,
                    controller: mut built,
                    dropped,
                }) => {
                    // The network driving is unchanged, so the robot need not notice: the
                    // new controller takes over the old one's seat, skill and filter state
                    // and the next tick is the same network from the same place.
                    //
                    // A walk on footsteps does not carry across either way — the networks
                    // under it may be other networks, and half a swing on a plan made for the
                    // old ones is nobody's training. It is ended here, by name, and the new
                    // controller takes over its ending so that whoever is waiting on the walk
                    // hears it stopped instead of watching it vanish.
                    if let Some(old) = controller.as_mut() {
                        old.drop_footsteps("a policy was loaded");
                    }
                    if let (Some(new), Some(old)) = (built.as_mut(), controller.as_ref()) {
                        new.inherit_footsteps(old);
                        if !disturbs {
                            new.carry_over(old);
                        }
                    }
                    controller = built;
                    policy_params = candidate;
                    slot_errors = errors;
                    state.policy_error.store(None);
                    state.policy_change_error.store(dropped.map(Arc::new));
                    state.policies.store(Arc::new(PolicyNames::of(&cfg)));
                    state.policy_slots.store(Arc::new(slot_report(
                        &policy_params,
                        &cfg,
                        &slot_errors,
                    )));
                    state
                        .skill_errors
                        .store(Arc::new(slot_errors.skills.clone()));
                    // Here and not where the request was accepted: a load that fails to build
                    // never ran, and the book is a record of what did.
                    for text in community_policy_events(&policy_cfg, &cfg) {
                        state.vetbook.policy(&text);
                    }
                    policy_cfg = cfg;
                    tracing::warn!(
                        change = describe_change(&change),
                        loaded = controller.is_some(),
                        in_place = !disturbs,
                        "policy change complete"
                    );
                }
                Err(e) => {
                    // `candidate` is dropped, so config, the resolved paths and the running
                    // networks are all still the ones that were working a tick ago.
                    tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "policy change failed; keeping the policy that was running"
                    );
                    // Recorded against the slot so the failure outlives the log line: it is
                    // what `robot.policies` shows the caller polling for an outcome, and what
                    // makes health degraded until the slot is loaded or reset. It does not
                    // make the robot unhealthy — nothing about the release is wrong.
                    match change {
                        intents::PolicyChange::Slot { slot, .. } => {
                            slot_errors.set(slot, e);
                            state.policy_slots.store(Arc::new(slot_report(
                                &policy_params,
                                &policy_cfg,
                                &slot_errors,
                            )));
                        }
                        // A reload or a whole-robot reset names no slot to hang this on, and
                        // without somewhere to put it the failure was a log line on the robot
                        // and silence on the wire — while `robot.setSkill` answered "accepted"
                        // and triggered exactly this reload. Degraded, not unhealthy: the robot
                        // is still running what it had, so there is nothing for a rollback to
                        // repair.
                        intents::PolicyChange::Reload | intents::PolicyChange::ResetAll => {
                            state.policy_change_error.store(Some(Arc::new(e)));
                        }
                    }
                }
            }
        }

        state
            .homed
            .store(bringup == Bringup::Ready, Ordering::Relaxed);
        // Beside `homed` and for the same reason: a client deciding what to press needs the
        // robot's answer, not its own guess. No controller means no seat to be in.
        state.seat.store(
            controller
                .as_ref()
                .map_or(control::Seat::Up, |c| c.seat())
                .as_u8(),
            Ordering::Relaxed,
        );

        // The policy must not start on an unconverged orientation filter — the first
        // seconds of projected gravity are whatever the filter is mid-way through deciding,
        // and a gait stepping against that horizon is the prototype's "crazy start".
        let imu_warm = safety.imu_ready();
        if snapshot.enabled && !imu_warm && !warned_imu_warming {
            tracing::warn!(
                "IMU converging (keep the robot still) — the policy starts when it is ready"
            );
            warned_imu_warming = true;
        }

        // Drive only with a sample to drive from: a tick whose read failed has no
        // observation to build, and inventing one would feed the policy a stale robot.
        //
        // And only once the ramp is done, or the policy's first step would come from wherever the
        // robot was slumped. A fall does not stop the driving, as the prototype does not
        // stop it: the policy keeps going and the humans stay in charge.
        // Before the policy takes a robot over, look at it: the ramp to home is open-loop, and a
        // robot that started folded can end it standing, sat back on its seat or on its back.
        // Seated, the sitstand network stands it up first. Anything else, the gait takes over as
        // it always has: this only picks how the policy starts, never whether — a Start is the
        // person deciding the robot should drive. The verdict is logged either way.
        //
        // Measured again even when the seat is known — held in it since the first Start, or
        // stopped while sitting: the robot is where the sensors say, not where it was put.
        if !snapshot.enabled {
            posture_checked = false;
        }
        // Set below when the policy is about to take over a seated robot, so its feedback state
        // starts from the seat it is holding rather than from the home pose — see
        // `Controller::seed_from_pose`.
        let mut start_from_hold = false;
        if snapshot.enabled
            && !posture_checked
            && !was_driving
            && bringup == Bringup::Ready
            && !in_limp_fall
            && imu_warm
            && !powered_off
            && let (Some(controller), Some(sensors)) = (controller.as_mut(), sensors.as_ref())
        {
            posture_checked = true;
            if !controller.busy() {
                let reading = posture::classify(&sensors.positions, sensors.imu.quat);
                let height = format!("{:.0}%", 100.0 * reading.height_ratio);
                let tilt = format!("{:.0}°", reading.tilt_deg);
                match reading.posture {
                    posture::Posture::Seated if controller.has_sitstand() => {
                        tracing::warn!(
                            %height,
                            %tilt,
                            "posture: seated — settling into the seat, then rising via the sitstand policy"
                        );
                        controller.settle_then_rise();
                        start_from_hold = true;
                    }
                    verdict => {
                        let what = match verdict {
                            posture::Posture::Standing => "standing",
                            posture::Posture::Lying => "lying down",
                            posture::Posture::Seated => {
                                "seated, with no sitstand policy to rise with"
                            }
                            posture::Posture::Unsure => {
                                "neither clearly standing nor clearly seated"
                            }
                        };
                        // Whatever the controller believed about a seat, the robot is not in one
                        // now: the gait takes it from where it is.
                        controller.leave_seat();
                        tracing::warn!(%height, %tilt, "posture: {what} — the policy takes over");
                    }
                }
            }
        }

        let driving = snapshot.enabled
            && bringup == Bringup::Ready
            && controller.is_some()
            // The limp-fall sequence owns the robot for its duration: the whole point is
            // that the policy is *not* driving while the robot falls, lands and is posed.
            && !in_limp_fall
            // Parked at home after a stand-up that would not happen, until it is on its feet.
            && standup_parked.is_none()
            // Held in somebody's hand: the robot holds the pause pose until it is put down.
            && !pickup_paused
            // The rest ramp has the robot for the end of a shutdown.
            && shutdown_rest.is_none()
            && sensors.is_some()
            && imu_warm
            && !powered_off;

        if driving && !was_driving {
            // Starting fresh: a stale previous action in the observation, or a filter
            // anchored to where the robot was a minute ago, would both show up as a lurch.
            //
            // Only after a real pause, though. Past `COAST_TICKS` of a bad bus this edge
            // fires again within a few ticks, and resetting then re-introduces exactly the
            // discontinuity the reset is for: a zeroed action the policy observes, and a
            // low-pass filter with no anchor.
            if reset_on_resume(stopped_driving_at, tick_start)
                && let Some(controller) = controller.as_mut()
            {
                controller.reset();
            }
            // A seated robot is held in its seat, not at home: start the network from there.
            if start_from_hold && let Some(controller) = controller.as_mut() {
                controller.seed_from_pose(&hold);
            }
            // Every time the policy takes the robot, watch it get up — a robot that is already
            // standing passes in `limp_fall_arm_ms`. Kept, not restarted, across a retry's own
            // hand-back, or the retries would never run out.
            // In roller mode only for a robot enabled lying down, with the walking gait to get
            // it up: watching a roller enabled on its wheels would hand it to the walking gait.
            if params.safety.limp_fall
                && params.safety.limp_fall_standup_retries > 0
                && (policy_cfg.mode == Mode::Walk || (roller_getup && safety.fallen()))
                && standup.is_none()
            {
                standup = Some(StandUp::new(tick_start));
            }
        }
        if was_driving && !driving {
            stopped_driving_at = Some(tick_start);
            if !snapshot.enabled {
                // Even a brief explicit disable ends the recurrent episode. The resume
                // grace period below is for dropped sensor reads, not a user's stop.
                let seated = controller.as_mut().is_some_and(|controller| {
                    controller.reset();
                    // A move cut short is dropped rather than resumed on the next Start.
                    controller.stop_moves();
                    controller.is_sitting()
                });
                hold = if seated {
                    // Sitting: hold the seat. The home pose is the standing one, and driving a
                    // seated robot straight to it pushes it over backwards. The next Start hands
                    // the seat back to the sitstand network, and standing up is A from there.
                    coast.known_positions(hold)
                } else {
                    // A deliberate stop returns to the home pose — the prototype's Start-off
                    // ("policy DISABLED - returning to default pose"). Commanded directly, no
                    // ramp: the servos do the travel at their own speed, and the robot is
                    // standing at home when Start next hands it to the policy.
                    DEFAULT_POSITION
                };
            } else {
                // Any other stop — IMU cooling, a blind bus, the armed fall gate — freezes
                // where the robot *is*, from the last sample that arrived. Captured once,
                // not re-read each tick, or the hold target would sag under gravity.
                //
                // Deliberately not gated on a sample arriving this tick: the stop that
                // matters most is the one caused by a read failing, and requiring a reading
                // then is requiring the thing that just failed.
                hold = coast.known_positions(hold);
            }
        }
        was_driving = driving;

        // Voltage adaptation: the servos' effective kP tracks their supply, so scaling the
        // action by (nominal / measured) holds the robot's response steady as the pack
        // sags. The EMA is clamped to a plausible band so a bad reading cannot become a
        // wild scale.
        let scale_mult = if policy_cfg.voltage_adapt && battery_v > 0.0 {
            policy_cfg.nominal_voltage / battery_v.clamp(6.0, 9.5)
        } else {
            1.0
        };

        // Whether this tick's mouth target is the policy's own output — a mouth-family network
        // that declares the mouth its own (`duck_control::obs::MouthOwner`) drove. Then nothing
        // below writes the mouth servo: what wanted the mouth goes into the next tick's mouth
        // command instead. Any other network — legacy, or mouth-family without the claim, which
        // is every export to date — leaves the servo to the loop.
        let mut policy_mouth = false;
        // A walk on footsteps does not outlive the policy driving: a fall, a pick-up, a disable
        // or a shutdown each take the robot, and none of them hands it back to a goal. Requests
        // that arrived meanwhile are dropped too, not kept for whenever driving resumes.
        //
        // **The fall verdict ends it by itself**, limp-fall or not: with `limp_fall` off the
        // policy keeps driving a robot that is down, and the gait doing that is the old
        // behaviour, but a footstep policy stepping towards a goal from its back is not a walk.
        //
        // The clock of a walk that ended runs here and not in the policy step, so its ending
        // leaves the state stream on time whoever has the robot.
        if let Some(controller) = controller.as_mut() {
            controller.footsteps_elapsed(dt);
        }
        let fell = safety.fallen();
        if !driving || in_limp_fall || pickup_paused || shutdown_rest.is_some() || fell {
            if let Some(controller) = controller.as_mut() {
                controller.drop_footsteps(if fell || in_limp_fall {
                    "the robot fell"
                } else if pickup_paused {
                    "the robot was picked up"
                } else {
                    "the policy stopped driving"
                });
            }
            let _ = (
                intents.take_footstep_goal(),
                intents.take_footsteps(),
                intents.take_footstep_stop(),
            );
        }
        let (mut targets, gain, moving, policy_label) = match (driving, sensors.as_ref()) {
            // The limp-fall sequence, before anything else — `driving` is false throughout,
            // so without this it would fall through to the hold branch and the robot would
            // be commanded its pre-fall pose at walking gain, which is precisely the thing
            // the mode exists to stop.
            //
            // `moving` stays true for the whole sequence: the joints are travelling (down,
            // then back to the pose), and `safeToRestart` must not say yes in the middle of
            // a fall.
            _ if in_limp_fall => match limp_fall {
                // Command the joints where they already are, at limp gain. Following the
                // measurement rather than holding a fixed pose is what makes it soft: a
                // fixed target grows an error as the robot collapses, and an error at any
                // gain is a motor pushing back against the floor.
                LimpFall::Limp { .. } => (
                    coast.known_positions(hold),
                    params.safety.gain_limp,
                    true,
                    "limp_fall".into(),
                ),
                LimpFall::PlayDead(mut dead) => {
                    let positions = coast.known_positions(hold);
                    let look = play_dead::Look {
                        positions,
                        imu: fresh.as_ref().map(|s| {
                            (
                                s.imu.gravity,
                                s.imu.gyro.iter().map(|w| w * w).sum::<f64>().sqrt(),
                            )
                        }),
                        head: command.head,
                        mouth: snapshot.mouth,
                    };
                    match dead.tick(dt, &look, policy_cfg.gain) {
                        play_dead::Step::Drive { targets, gain } => {
                            limp_fall = LimpFall::PlayDead(dead);
                            (targets, gain, true, play_dead::NAME.into())
                        }
                        play_dead::Step::Done { why } => {
                            tracing::warn!(why, "played dead — posing back to standing");
                            limp_fall = LimpFall::Posing {
                                from: positions,
                                since: tick_start,
                            };
                            (
                                positions,
                                params.safety.limp_fall_pose_gain,
                                true,
                                "limp_pose".into(),
                            )
                        }
                    }
                }
                LimpFall::Posing { .. } => (
                    // Past the end of the ramp the target is the pose itself — the state
                    // machine above clears `Posing` on the same tick, so this is the one
                    // frame where the two can disagree.
                    limp_fall
                        .pose_target(tick_start, limp_fall_pose)
                        .unwrap_or(DEFAULT_POSITION),
                    params.safety.limp_fall_pose_gain,
                    true,
                    "limp_pose".into(),
                ),
                LimpFall::Idle => unreachable!("in_limp_fall excludes Idle"),
            },
            // The end of a shutdown, from the seat to the rest pose. `driving` is false while it
            // runs, so the policy is not stepped under it.
            _ if !powered_off && shutdown_rest.is_some() => {
                let rest = shutdown_rest.as_ref().expect("just checked it is Some");
                (rest.target(tick_start), rest.gain, true, "rest".into())
            }
            // Picked up: ramp from the policy's last target to the pause pose, at the policy gain —
            // the gain the pose was chosen and evaluated at. `moving` while the ramp travels.
            // Labelled `held` like any other tick the policy does not drive: being picked up is
            // a state of the robot, and it goes out as one (`safety.picked_up`).
            _ if pickup_paused => {
                let watch = pickup_watch
                    .as_ref()
                    .expect("pickup_paused implies a watch");
                (
                    watch.target(policy_cfg.mode == Mode::Roller),
                    policy_cfg.gain,
                    watch.ramping(),
                    "held".into(),
                )
            }
            (true, Some(sensors)) => {
                let controller = controller.as_mut().expect("driving implies a controller");
                // The footstep follower reads the estimate the state stream reports, from this
                // tick's sample: the support foot is the odometry's anchor foot, as in training.
                controller.set_odometry(safety.imu_ready().then(|| {
                    (
                        odometry.anchor_foot(),
                        odometry.sole_poses(),
                        odometry.yaw(),
                    )
                }));
                let foot = footstep_foot;
                // The stop first: a stop and a goal that arrive on the same tick are "not that
                // walk, this one", and the other order would cancel the walk just asked for.
                if intents.take_footstep_stop() {
                    controller.stop_footsteps();
                }
                if let Some(g) = intents.take_footstep_goal() {
                    let started =
                        controller.start_goal([g.x, g.y, g.yaw], g.foot.map(foot), g.odom);
                    if let Err(why) = &started {
                        tracing::warn!(why, "footstep goal dropped");
                    }
                    // The fetch's own goal, answered on the tick it asked.
                    if std::mem::take(&mut fetch_goal_asked) {
                        fetch.goal_outcome(started);
                    }
                }
                if let Some(steps) = intents.take_footsteps()
                    && let Err(why) = controller.start_pattern(
                        steps
                            .iter()
                            .map(|s| ([s.x, s.y, s.yaw], foot(s.foot)))
                            .collect(),
                    )
                {
                    tracing::warn!(why, "footstep pattern dropped");
                }
                match controller.step(sensors, &command, snapshot.pose.active, dt, scale_mult) {
                    Ok(step) => {
                        policy_mouth = step.drives_mouth;
                        (
                            step.targets,
                            step.gain,
                            // A scripted move is motion whatever the twist says; so is walking,
                            // by twist or on footsteps.
                            step.busy || step.walking || command.twist_magnitude() > 0.0,
                            step.label,
                        )
                    }
                    Err(e) => {
                        tracing::warn!(error = %e, "inference failed; holding");
                        (hold, policy_cfg.gain, false, "held".into())
                    }
                }
            }
            // Ramping to the home pose. `moving` is true, because it is: the joints are travelling,
            // and `safeToRestart` must not say yes in the middle of it.
            _ if bringup.homing_target(tick_start).is_some() => (
                bringup
                    .homing_target(tick_start)
                    .expect("just checked it is Some"),
                policy_cfg.gain,
                true,
                "homing".into(),
            ),
            _ => (hold, policy_cfg.gain, false, "held".into()),
        };
        state.moving.store(moving, Ordering::Relaxed);
        driver = match controller.as_ref().and_then(Controller::driving) {
            Some(control::Driving::Footsteps) if driving => odometry::Driver::Footsteps,
            Some(control::Driving::Walk | control::Driving::Stand) if driving && !moving => {
                odometry::Driver::Standing
            }
            _ => odometry::Driver::Other,
        };
        state.footsteps_ready.store(
            controller.as_ref().is_some_and(Controller::has_footsteps),
            Ordering::Relaxed,
        );
        state.busy.store(
            Busy::of(fetch.active(), controller.as_ref()) as u8,
            Ordering::Relaxed,
        );
        let at = odometry.position();
        for (slot, v) in state.odom_xy.iter().zip(at) {
            slot.store(v.to_bits(), Ordering::Relaxed);
        }

        // The theremin: a hand's distance in front of the beak, turned into a note and a
        // mouth opening. Before the mouth is written, because while an instrument is up it
        // *is* what the mouth is doing — the intent from a client is not competing with it.
        let mut theremin_state = None;
        let mut theremin_mouth = None;
        if let Some(instrument) = theremin.as_mut() {
            // Whether an instrument could be picked up right now, for the IPC side to
            // refuse on. Republished every tick because the sensor can go away under a
            // running daemon.
            state.theremin_ready.store(
                instrument.has_frames() && voice.is_some(),
                Ordering::Relaxed,
            );
            if let Some(active) = intents.take_theremin_request() {
                instrument.set_active(active);
            }
            // Nothing takes the instrument away but asking. Walking used to drop it, because
            // a captured background is a picture of one spot — with no background there is
            // nothing to invalidate, and a duck that plays while it walks is a feature.
            let note = instrument.tick(tick_start);
            match note {
                Some(note) => {
                    let mut block = note.state;
                    // Silence keeps the last pitch rather than gliding to the bottom of the
                    // range: a fade at the note you were playing is a note ending, and a fade
                    // on the way down is a note falling over.
                    let level = match note.closeness {
                        Some(closeness) => {
                            if let Some(voice) = voice.as_mut()
                                && let Some(hz) = voice.theremin_hz_at(closeness)
                            {
                                theremin_hz = hz;
                            }
                            block.note_hz = Some(theremin_hz);
                            1.0
                        }
                        None => 0.0,
                    };
                    if let Some(voice) = voice.as_mut() {
                        // Idempotent, so this is also what picks the instrument up on the
                        // first tick after the request — there is no separate start edge to
                        // get wrong.
                        if voice.theremin_start() {
                            voice.theremin_set(theremin_hz, level, note.mouth);
                        }
                    }
                    // Whatever the policy is doing, unlike the mouth *intent* below. A legacy
                    // policy has no mouth, and a duck playing a theremin while sitting — which
                    // is how anyone will first try this — has to be able to open its beak:
                    // gating on `driving` made the visible half of the whole gesture silently
                    // absent on a sitting robot. A policy that owns the mouth opens it from the
                    // command.
                    theremin_mouth = Some(note.mouth);
                    if snapshot.enabled && bringup == Bringup::Ready && !policy_mouth {
                        targets[duck_control::model::MOUTH_INDEX] =
                            duck_control::model::mouth_target(note.mouth);
                    }
                    theremin_state = Some(block);
                }
                // The instrument is down. Putting the voice down too is idempotent, so this
                // covers both "it was just dropped" and "there has never been one".
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.theremin_stop();
                    }
                }
            }
        }

        // The chorale: where in the piece the ensemble is, and this duck's line of it. Before the
        // mouth, like the theremin, because while a duck is singing its beak is doing that.
        let mut chorale_state = None;
        let mut ducks_around = Vec::new();
        if let Some(ensemble) = chorale.as_mut() {
            if let Some((active, piece_pin)) = intents.take_chorale_request() {
                ensemble.set_active(active, tick_start, piece_pin);
            }
            // A chorale `[social] sing` let in ends with what let it in: autonomy switched off.
            if ensemble.active()
                && !params.chorale.accept
                && !params.social.sing.unwrap_or_else(|| intents.autonomous())
            {
                tracing::info!("chorale: no longer on its own — falling silent");
                ensemble.set_active(false, tick_start, None);
            }
            ensemble.set_present(
                params
                    .social
                    .presence
                    .unwrap_or_else(|| intents.autonomous()),
            );
            ducks_around = ensemble.around(tick_start);
            for heard in intents.take_chorale_heard() {
                ensemble.heard(&heard, tick_start);
            }
            let tick = ensemble.tick(tick_start);
            if let Some(advertise) = tick.advertise {
                // Handed to whatever `btd` connection is subscribed. Only when it changes, which
                // is about once a beat rather than fifty times a second.
                let _ = state.chorale_tx.send(advertise);
            }
            // The mouth: a target from the vowel being sung, written on every tick **while a
            // chorale is up** — which is the bug this replaced. Writing it only while a note
            // actually sounded left the target at whatever the hold pose had put there between
            // notes, so a beak could simply stay open.
            //
            // "While a chorale is up" and not "while this robot may sing", which was the *second*
            // bug: owning the mouth whenever `[chorale] accept` was true meant the trigger could
            // not open it any more, on a robot that was not singing and might never sing. Opting in
            // grants the chorale nothing until it is actually running.
            let mut head_target = [0.0f64; 4];
            let mouth_target = match tick.singing {
                Some((part, beats)) => {
                    if let Some(voice) = voice.as_mut()
                        && voice.sing_start(ensemble.score(), part)
                    {
                        voice.sing_at(beats, true);
                    }
                    let line = ensemble.score().line(part);
                    let (mut low, mut high) = (127.0f64, 0.0f64);
                    let mut current = None;
                    for note in line {
                        low = low.min(f64::from(note.midi));
                        high = high.max(f64::from(note.midi));
                        if beats >= note.start_beat && beats < note.end_beat() {
                            current = Some(*note);
                        }
                    }
                    match current {
                        Some(note) => {
                            // Where this note sits in the duck's own line, for the head lift.
                            let reach = ((f64::from(note.midi) - low) / (high - low).max(1.0))
                                .clamp(0.0, 1.0);
                            head_target = chorale::head_expression(beats, reach);
                            // The audio releases the last 8% of a note so a repeated pitch
                            // re-articulates; the beak does the same, visibly — without this a
                            // run of same-vowel notes reads as one long weird note.
                            let sung = (beats - note.start_beat) / note.beats;
                            if sung < 0.92 {
                                note.vowel.open()
                            } else {
                                note.vowel.open() * 0.2
                            }
                        }
                        // Between notes: beak closed, but keep swaying — a singer breathing is
                        // still part of the choir.
                        None => {
                            head_target = chorale::head_expression(beats, 0.0);
                            0.0
                        }
                    }
                }
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.sing_stop();
                    }
                    0.0
                }
            };
            if ensemble.active() {
                // Slewed, not snapped. A vowel is a step — `ah` is 0.90 and `mm` is 0.05 — and a
                // servo asked to jump between them on a 20 ms tick twitches rather than sings.
                // The head rides the same slew: the sway targets are already smooth sinusoids,
                // and the slew is what makes the *start and stop* of singing gentle.
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                chorale_mouth += (mouth_target - chorale_mouth) * alpha;
                for (offset, target) in chorale_head.iter_mut().zip(head_target) {
                    *offset += (target - *offset) * alpha;
                }
                if snapshot.enabled && bringup == Bringup::Ready && !policy_mouth {
                    targets[duck_control::model::MOUTH_INDEX] =
                        duck_control::model::mouth_target(chorale_mouth);
                }
                chorale_state = Some(proto::ChoraleState {
                    listening: true,
                    part: tick.singing.map(|(part, _)| part.as_str().to_owned()),
                    beats: tick.singing.map(|(_, beats)| beats),
                    joining: tick.joining,
                    voices: tick.voices as u32,
                });
            } else {
                // Nothing on the wire and nothing on the servo: the mouth belongs to whoever else
                // wants it, which is the trigger — and the head settles back to where it was
                // asked to look, through the same slew rather than a snap.
                chorale_mouth = 0.0;
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                for offset in chorale_head.iter_mut() {
                    *offset += (0.0 - *offset) * alpha;
                }
            }
        }

        // Unless the policy owns the mouth, the intent and the idle yawn are what move it. Only
        // while driving — a held or homing robot keeps whatever its hold pose says, so a restart
        // cannot snap a mouth. An idle yawn opens it further than a client asked, never less: the
        // yawn only runs while nothing asks the robot to move, and a client holding the beak open
        // keeps it so. The same opening is the next mouth command either way: a mouth-family
        // network observes the mouth it is getting, and one that owns it, the mouth to make.
        let open = snapshot.mouth.max(idle.mouth);
        if driving && theremin_state.is_none() && chorale_state.is_none() && !policy_mouth {
            targets[duck_control::model::MOUTH_INDEX] = duck_control::model::mouth_target(open);
        }
        mouth_command = duck_control::model::mouth_command(mouth_wanted(
            theremin_mouth,
            chorale_state.is_some().then_some(chorale_mouth),
            open,
        ));

        // The next feature row pairs its reading with this command.
        if let Some(watch) = pickup_watch.as_mut() {
            watch.commanded(&targets);
        }

        last_targets = targets;
        match safety.apply(targets, hold, gain) {
            Ok(applied) => limits.extend(applied.limits),
            Err(e) => tracing::warn!(error = %e, "bus write failed"),
        }

        state.laser_on.store(laser.active(), Ordering::Relaxed);
        state
            .theremin_on
            .store(theremin_state.is_some(), Ordering::Relaxed);

        vettally.tick(&vetbook::Facts {
            dt,
            torqued: bringup != Bringup::Limp && !powered_off,
            label: &policy_label,
            twist: command.twist,
            in_hands: pickup_paused,
            fallen: safety.fallen(),
            limp_falling: matches!(limp_fall, LimpFall::Limp { .. }),
            theremin: theremin_state.is_some(),
            singing: chorale_state.as_ref().is_some_and(|c| c.part.is_some()),
            odom: (odometry.position(), odometry.yaw()),
            fresh: fresh.as_ref(),
            overran: tick_start.elapsed() > period,
            flashlight: state.flashlight.load(Ordering::Relaxed) != 0,
            // What a client asked the beak to do, or the chorale singing through it.
            mouth: snapshot.mouth.max(chorale_mouth),
            sounds_played: voice.as_ref().map(|v| v.played()),
        });

        // Only assemble a frame when somebody is subscribed. On a robot nobody usually is,
        // and this would otherwise be a per-tick allocation on the thread that should not
        // be visiting the allocator without a reason.
        if state.state_tx.receiver_count() > 0
            && let Some(sensors) = sensors.as_ref()
        {
            // A bus transaction of its own (~1 ms), so here: after the goal positions went out,
            // where it cannot delay a read or a write the policy depends on, and only while
            // someone is recording.
            let impact_guard = match guarded.contains(&true).then(|| safety.impact_guard()) {
                Some(Ok(Some(states))) => (0..NUM_JOINTS)
                    .map(|j| guarded[j].then_some(states[j]))
                    .collect(),
                Some(Err(e)) => {
                    tracing::debug!(error = %e, "impact guard state read failed");
                    Vec::new()
                }
                _ => Vec::new(),
            };
            let _ = state.state_tx.send(proto::RobotState {
                t: state.started.elapsed().as_secs_f64(),
                movement: proto::MoveState {
                    requested: snapshot.command.twist,
                    applied: command.twist,
                    source: intents.twist_source(),
                    limited_by: limits.iter().map(|l| limit_name(*l).to_owned()).collect(),
                },
                head: command.head,
                policy: policy_label.into_owned(),
                safety: proto::SafetyState {
                    fallen: safety.fallen(),
                    // Limp means "the robot is actually at limp gain" — which now happens
                    // in exactly one place, the limp-fall sequence riding a fall down. A
                    // bare fall verdict is a report, not a state.
                    limp: matches!(limp_fall, LimpFall::Limp { .. }),
                    gravity: sensors.imu.gravity,
                    gain: safety.gain(),
                    picked_up: pickup_paused,
                },
                control_loop: proto::LoopState {
                    hz: f64::from_bits(state.achieved_hz.load(Ordering::Relaxed)),
                    missed: state.missed.load(Ordering::Relaxed),
                },
                joints: sensors.positions.to_vec(),
                targets: targets.to_vec(),
                // Empty is *not reported* on this wire, and both of these have two ways of
                // being that: `[control] publish_velocity_and_load = false` on a robot whose
                // operator does not want the bytes, and a backend with nothing to report —
                // `--fake` has no servos, and a simulator may send no load. Neither may become
                // a block of zeros, which reads as a robot at rest under no load.
                velocities: if publish_measurements && safety.measures_velocity() {
                    sensors.velocities.to_vec()
                } else {
                    Vec::new()
                },
                currents_ma: if publish_measurements && safety.measures_load() {
                    sensors.currents_ma.to_vec()
                } else {
                    Vec::new()
                },
                impact_guard,
                odom: proto::OdomState {
                    position: odometry.position(),
                    yaw: odometry.yaw(),
                },
                theremin: theremin_state.clone(),
                laser: laser_state.clone(),
                soccer: soccer_state.clone(),
                follow: follow_state.clone(),
                // The walk's own view, with the object the estimator is tracking put on it: the
                // two are in the same odometry frame, and the console draws them on one floor.
                fetch: fetch_state.clone(),
                // The camera, while either of those has something on the floor to draw.
                camera_view: camera_pose
                    .as_ref()
                    .filter(|_| {
                        fetch_state.is_some()
                            || controller
                                .as_ref()
                                .is_some_and(|c| c.footsteps_state().is_some())
                    })
                    .map(|pose| object.view(pose)),
                footsteps: controller
                    .as_ref()
                    .and_then(Controller::footsteps_state)
                    .map(|mut view| {
                        view.object = view.object.or(object_world);
                        view
                    }),
                object: object_state.clone(),
                autonomous: intents.autonomous(),
                reserved: intents.reserved(),
                chorale: chorale_state.clone(),
                ducks: ducks_around.clone(),
                t_ns: sensors_read_ns,
                imu: Some(proto::ImuState {
                    gyro: sensors.imu.gyro,
                    quat: sensors.imu.quat,
                }),
                frames: Some(mapping::frames_at(mapping::head_joints_of(
                    &sensors.positions,
                ))),
                skeleton: mapping::skeleton_at(&sensors.positions),
                hearing: pet.as_ref().map(|_| hearing),
            });
        }

        let ticks = state.ticks.fetch_add(1, Ordering::Relaxed) + 1;
        state.last_tick_us.store(
            state.started.elapsed().as_micros() as u64,
            Ordering::Relaxed,
        );
        if tick_start.elapsed() > period {
            state.missed.fetch_add(1, Ordering::Relaxed);
        }

        window_ticks += 1;
        let window = window_start.elapsed();
        if window >= RATE_WINDOW {
            let hz = window_ticks as f64 / window.as_secs_f64();
            state.achieved_hz.store(hz.to_bits(), Ordering::Relaxed);
            window_start = Instant::now();
            window_ticks = 0;

            let temps = publish_slow_sensors(&mut safety, &state);
            let volts = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
            vettally.slow(
                temps.as_ref(),
                volts,
                f64::from_bits(state.cpu_temp_c.load(Ordering::Relaxed)),
                state
                    .cpu_throttle
                    .load()
                    .as_ref()
                    .is_some_and(|t| t.khz < t.max_khz),
                window.as_secs_f64(),
            );
            // The servos' latched alerts, for the vet book. A third small transaction, so not on
            // every second: a latch holds until a reboot, and ten seconds cannot miss one.
            if last_alert_read.elapsed() >= vetbook::ALERT_INTERVAL {
                last_alert_read = Instant::now();
                match safety.hardware_errors() {
                    Ok(Some(alerts)) => vettally.alerts(&alerts),
                    Ok(None) => {}
                    Err(e) => tracing::debug!(error = %e, "vet book: hardware error read failed"),
                }
            }
            vettally.handoff(&state.vetbook, volts, false);

            // `bus.battery_voltage_based_pwm_limit`: Goal PWM follows the pack, so the motors see
            // ~6 V whether it is full or nearly flat, rewritten every interval even when
            // unchanged — see `Safety::set_goal_pwm`. Off writes full duty once: Goal PWM is
            // servo RAM, so a cap from an earlier run outlives a robotd restart otherwise.
            let want = if pwm_follows_battery {
                duck_control::goal_pwm_for(volts)
            } else {
                last_goal_pwm
                    .is_none()
                    .then_some(duck_control::model::GOAL_PWM_MAX)
            };
            if last_goal_pwm.is_none_or(|t| t.elapsed() >= GOAL_PWM_INTERVAL)
                && let Some(pwm) = want
            {
                last_goal_pwm = Some(Instant::now());
                let previous = safety.goal_pwm();
                let result = safety.set_goal_pwm(pwm);
                if pwm_follows_battery && result.is_ok() {
                    state.goal_pwm.store(u32::from(pwm), Ordering::Relaxed);
                }
                match result {
                    Ok(()) if previous.is_none() => tracing::info!(
                        goal_pwm = pwm,
                        battery_v = format!("{volts:.2}"),
                        follows_battery = pwm_follows_battery,
                        "goal PWM set"
                    ),
                    Ok(()) => tracing::debug!(goal_pwm = pwm, battery_v = volts, "goal PWM"),
                    // Retried by the next apply, and again in ten seconds.
                    Err(e) => tracing::debug!(error = %e, goal_pwm = pwm, "goal PWM write failed"),
                }
            }

            if last_summary.elapsed() >= LOOP_SUMMARY_INTERVAL {
                tracing::info!(
                    total = ticks,
                    hz = format!("{hz:.1}"),
                    missed = state.missed.load(Ordering::Relaxed),
                    // Every dropped bus read in this window, reported or suppressed. The warnings
                    // above are rate-limited, so this is where the true rate lives.
                    bus_drops = bus_drops_window,
                    driving,
                    fallen = safety.fallen(),
                    battery_v = format!(
                        "{:.2}",
                        f64::from_bits(state.battery_v.load(Ordering::Relaxed))
                    ),
                    goal_pwm = safety.goal_pwm(),
                    motor_max_c = format!(
                        "{:.0}",
                        f64::from_bits(state.motor_max_c.load(Ordering::Relaxed))
                    ),
                    cpu_c = format!(
                        "{:.0}",
                        f64::from_bits(state.cpu_temp_c.load(Ordering::Relaxed))
                    ),
                    "control loop"
                );
                last_summary = Instant::now();
                bus_drops_window = 0;
            }
        }
    }
    // The last second's counting, waiting for the book this once: the loop has no deadline left.
    vettally.handoff(
        &state.vetbook,
        f64::from_bits(state.battery_v.load(Ordering::Relaxed)),
        true,
    );
    tracing::info!("control loop stopped");
}

/// Stable wire names for the reasons a command was altered.
///
/// Spelled out rather than `Debug`-formatted: this goes over the wire, and a client
/// branching on it must not break because a variant was renamed in Rust.
/// A path's file name, for reporting which policy is loaded. `None` for a path that ends in
/// something that is not a file name — reported as unknown rather than as an empty string,
/// which would read as "no policy".
fn file_name(path: &std::path::Path) -> Option<String> {
    Some(path.file_name()?.to_string_lossy().into_owned())
}

/// The sample a tick steps from, and how stale it may get.
///
/// Exists as a type rather than three variables in the loop because it *was* three variables
/// in the loop, and the bug lived in the gap between them: a failed read stopped the policy
/// for one tick, which commanded `hold` — a pose only ever assigned when driving stops, and
/// the assignment needed a sample, which is the one thing a failed read does not have. Mid
/// stride that meant one tick of "snap to the home pose" at full gain, then a controller
/// reset on the way back in. Roughly eight times a minute on a loaded board.
struct Coast {
    last: Option<duck_control::Sensors>,
    ticks: u32,
}

impl Coast {
    fn new() -> Self {
        Self {
            last: None,
            ticks: 0,
        }
    }

    /// Feed a tick's read result; get back what the policy may step from.
    fn sample(&mut self, fresh: Option<duck_control::Sensors>) -> Option<duck_control::Sensors> {
        match fresh {
            Some(sensors) => {
                self.ticks = 0;
                self.last = Some(sensors);
                Some(sensors)
            }
            None if self.ticks < COAST_TICKS => {
                self.ticks += 1;
                self.last
            }
            None => None,
        }
    }

    /// Where the joints were the last time anything was actually read — what a fallback
    /// holds. `fallback` covers the ticks before the first successful read.
    fn known_positions(&self, fallback: [f64; NUM_JOINTS]) -> [f64; NUM_JOINTS] {
        self.last.map_or(fallback, |sensors| sensors.positions)
    }
}

/// Whether resuming from `stopped_at` warrants resetting the controller.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor.
/// After a real pause that is right — the robot may be somewhere else entirely. After a
/// 20 ms bus hiccup it is itself the discontinuity the reset exists to prevent.
fn reset_on_resume(stopped_at: Option<Instant>, now: Instant) -> bool {
    stopped_at.is_none_or(|since| now.duration_since(since) >= RESET_AFTER_PAUSE)
}

/// Whether a voice bank has anything to play. One directory walk at startup: the bank is a
/// tree of per-tag directories, and an empty one (postinstall's `ensure-bank` failed, which
/// the hook deliberately downgrades to a warning) is exactly the case a `robot.sound` must
/// not answer "accepted" to.
fn has_any_wav(bank: &std::path::Path) -> bool {
    let Ok(tags) = std::fs::read_dir(bank) else {
        return false;
    };
    tags.filter_map(Result::ok).any(|tag| {
        std::fs::read_dir(tag.path()).is_ok_and(|mut wavs| {
            wavs.any(|w| w.is_ok_and(|w| w.path().extension().is_some_and(|ext| ext == "wav")))
        })
    })
}

fn limit_name(limit: duck_control::safety::Limit) -> &'static str {
    use duck_control::safety::Limit;
    match limit {
        Limit::Deadman => "deadman",
        Limit::Range => "joint_range",
        Limit::NotFinite => "not_finite",
    }
}

/// Sample and publish everything that does not need sampling every tick, once per
/// [`RATE_WINDOW`].
///
/// Not part of the tick. The voltage/temperature registers are a second bus transaction —
/// about a millisecond — which is nothing once a second and would be 5% of the budget at
/// 50 Hz. A second is also faster than a pack can drain or a servo can heat up.
///
/// Called from the loop thread because that thread owns the IO, and nothing else may touch
/// the bus: a transaction issued from the IPC side would interleave bytes with a tick and
/// corrupt both. The IMU counters come from the same `io`, so they are mirrored here rather
/// than reached for from the socket.
/// Returns this sample's per-joint temperatures, `None` when the bus read missed.
fn publish_slow_sensors<T: RobotIo>(
    io: &mut Safety<T>,
    state: &RobotState,
) -> Option<[f64; NUM_JOINTS]> {
    let stale = io.imu_stale();
    state.imu_stale_blocks.store(stale.total, Ordering::Relaxed);
    state.imu_stale_run.store(stale.run, Ordering::Relaxed);
    state.imu_ready.store(io.imu_ready(), Ordering::Relaxed);

    // Before the bus read, and unconditionally: this is a `sysfs` read that owes the motor bus
    // nothing, and a board cooking behind a blocked vent is *more* likely to be worth seeing on
    // a robot whose servos have stopped answering, not less.
    if let Some(celsius) = soc::hottest_zone_c() {
        state.cpu_temp_c.store(celsius.to_bits(), Ordering::Relaxed);
    }
    // Same read, same reason, and kept as the last good one on a miss rather than cleared:
    // `None` from here means the board has no `cpufreq` sysfs at all, which does not become
    // true halfway through an uptime.
    if let Some(throttle) = soc::cpu_throttle() {
        state
            .cpu_throttle
            .store(Some(std::sync::Arc::new(throttle)));
    }

    match io.slow_sensors() {
        Ok(slow) => {
            let previous = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
            // Seed from the first reading rather than blending up from zero, which would
            // spend ten seconds reporting a battery flatter than it is.
            let smoothed = if previous > 0.0 {
                BATTERY_EMA_ALPHA * slow.volts + (1.0 - BATTERY_EMA_ALPHA) * previous
            } else {
                slow.volts
            };
            state.battery_v.store(smoothed.to_bits(), Ordering::Relaxed);

            // Temperature is not smoothed: a servo's case is already a slow signal, and an
            // EMA would only delay the one reading anybody cares about — the joint climbing
            // towards its overheat shutdown.
            let (hottest, max_c) = slow.temps_c.iter().enumerate().fold(
                (0usize, f64::MIN),
                |(best, high), (joint, &t)| {
                    if t > high { (joint, t) } else { (best, high) }
                },
            );
            let mean_c = slow.temps_c.iter().sum::<f64>() / slow.temps_c.len() as f64;
            state.motor_max_c.store(max_c.to_bits(), Ordering::Relaxed);
            state
                .motor_mean_c
                .store(mean_c.to_bits(), Ordering::Relaxed);
            state.motor_hottest.store(hottest as u32, Ordering::Relaxed);
            Some(slow.temps_c)
        }
        // Keep the last sample. A single failed transaction is ordinary on a serial bus, and
        // dropping to "unknown" over one would make the reported battery flicker. A bus that
        // is really gone already shows up in the verdict and in `bus.consecutive_errors`.
        Err(e) => {
            tracing::debug!(error = %e, "slow-sensor read failed; keeping the last sample");
            None
        }
    }
}

/// Own an endpoint even when no listener exists, as during startup or standalone init.
fn claim_lock(socket_path: &Path) -> std::io::Result<std::fs::File> {
    use std::fs::{OpenOptions, TryLockError};
    use std::io::{Error, ErrorKind};

    if let Some(parent) = socket_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent)?;
    }

    // Append, rather than replace the extension: distinct --socket paths need distinct
    // locks. Never unlink this file, even at shutdown — a waiter could already have the
    // old inode open. The kernel releases the lock on exit, including SIGKILL.
    let mut lock_path = socket_path.as_os_str().to_os_string();
    lock_path.push(".lock");
    let lock = OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(lock_path)?;
    match lock.try_lock() {
        Ok(()) => (),
        Err(TryLockError::WouldBlock) => {
            return Err(Error::new(
                ErrorKind::AddrInUse,
                "another robotd owns this socket",
            ));
        }
        Err(TryLockError::Error(e)) => return Err(e),
    }
    Ok(lock)
}

/// Claim one daemon endpoint, including the window before there is a listener to probe.
async fn claim_socket(socket_path: &Path) -> std::io::Result<(std::fs::File, UnixListener)> {
    use std::io::ErrorKind;
    use std::os::unix::fs::{FileTypeExt, PermissionsExt};

    let lock = claim_lock(socket_path)?;
    // Before bind, not after it. A regular file or a symlink at the path is a typo, and it is
    // refused here on every platform rather than left to the kernel: Linux fails to bind over
    // either, which is what made this look enforced, but macOS follows a dangling symlink and
    // creates the socket at its target, so a daemon there came up serving through a path nobody
    // asked for. That is the one platform `cargo test --workspace` is promised on.
    match std::fs::symlink_metadata(socket_path) {
        Ok(existing) if !existing.file_type().is_socket() => {
            return Err(std::io::Error::new(
                ErrorKind::AddrInUse,
                "the socket path exists and is not a socket; refusing to bind over it",
            ));
        }
        Ok(_) => (),
        Err(e) if e.kind() == ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    let listener = match UnixListener::bind(socket_path) {
        Ok(listener) => listener,
        Err(e) if e.kind() == ErrorKind::AddrInUse => {
            // An older daemon may own the socket without holding our new lock. Only a
            // real socket that refuses connections is stale; a timeout or a permission error
            // is not permission to remove somebody else's path.
            match tokio::time::timeout(Duration::from_secs(1), UnixStream::connect(socket_path))
                .await
            {
                Ok(Err(probe)) if probe.kind() == ErrorKind::ConnectionRefused => {
                    tracing::warn!(path = %socket_path.display(), "removing stale socket");
                    std::fs::remove_file(socket_path)?;
                    UnixListener::bind(socket_path)?
                }
                Ok(Err(probe)) => return Err(probe),
                _ => return Err(e),
            }
        }
        Err(e) => return Err(e),
    };
    std::fs::set_permissions(socket_path, std::fs::Permissions::from_mode(SOCKET_MODE))?;
    Ok((lock, listener))
}

/// Read the head IMU on its own thread, if this board's head IMU is robotd's and it is on.
///
/// Only the `beta`'s is: on `zero3` the BMI088 is tofd's (it shares the HAT's bus with the ToF),
/// and a subscriber here is told so rather than handed silence.
fn start_head_imu(state: &Arc<RobotState>, params: &Params, no_hardware: bool) {
    let board = params.board.version;
    if !board.is_beta_main_board() {
        state.head_imu.lost(format!(
            "on this board the head IMU is read by {}: subscribe to head_imu.stream on its socket",
            robotd_params::HeadImuParams::reader(board)
        ));
        return;
    }
    if !params.head_imu.enabled_on(board) {
        tracing::info!("the head IMU is off; [head_imu] enabled = true to read it");
        state.head_imu.off();
        return;
    }
    if no_hardware {
        state
            .head_imu
            .lost("--fake/--sim: there is no head IMU behind either".to_owned());
        return;
    }
    let state = Arc::clone(state);
    let spawned = std::thread::Builder::new()
        .name("head-imu".into())
        .spawn(move || head_imu::run(&state.head_imu, &state.head_imu_tx, &state.shutdown));
    if let Err(e) = spawned {
        tracing::error!(error = %e, "cannot start the head IMU reader");
    }
}

/// A `head_imu.stream` subscription: frames as notifications until the client goes away.
///
/// The connection is the stream from here on, as on `tofd`'s socket: one request, then only
/// server notifications. Input is read and discarded so a hang-up is noticed even while no frame
/// is coming (an IMU that is off or absent never wakes the channel).
async fn stream_head_imu(
    write_half: &mut tokio::net::unix::OwnedWriteHalf,
    lines: &mut tokio::io::Lines<BufReader<tokio::net::unix::OwnedReadHalf>>,
    frames: &mut tokio::sync::broadcast::Receiver<proto::HeadImuFrame>,
) -> std::io::Result<()> {
    loop {
        tokio::select! {
            line = lines.next_line() => {
                if line?.is_none() {
                    return Ok(());
                }
            }
            received = frames.recv() => match received {
                Ok(frame) => {
                    write_line(write_half, &proto::Request::notify_head_imu_frame(&frame)).await?;
                }
                // Lagged: the gap shows in `seq`; carry on from the newest.
                Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                    tracing::debug!(dropped = n, "head IMU subscriber fell behind");
                }
                Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
            },
        }
    }
}

async fn serve(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    listener: UnixListener,
    socket_path: PathBuf,
) -> std::io::Result<()> {
    tracing::info!(
        path = %socket_path.display(),
        mode = format!("{SOCKET_MODE:o}"),
        model_api = MODEL_API,
        "serving robot IPC"
    );

    loop {
        let (stream, _) = match listener.accept().await {
            Ok(pair) => pair,
            Err(e) => {
                tracing::warn!(error = %e, "accept failed");
                continue;
            }
        };
        let state = Arc::clone(&state);
        let intents = Arc::clone(&intents);
        tokio::spawn(async move {
            if let Err(e) = handle(state, intents, stream).await {
                tracing::debug!(error = %e, "connection ended");
            }
        });
    }
}

/// Which state samples a subscription that asked for `hz` gets.
///
/// **On a schedule, not "a period since the last one sent".** The samples come a control tick
/// apart, give or take the loop's jitter; comparing each one with the last *sent* drops every
/// sample that lands a hair early, so a 50 Hz request off a 50 Hz loop got ~32 Hz. Here each send
/// moves the due time on by exactly one period, and a sample counts as on time within half a
/// tick of it — so 50 Hz is every tick, 25 Hz every other one, 30 Hz alternates one and two
/// ticks and averages 30, and none of them drifts.
///
/// Decided on the sample's own `t_ns` (the tick's read time), so jitter in when this task runs
/// does not matter, and the check is integer compares: cheaper than the clock read it replaces.
#[derive(Debug, Clone, Copy)]
struct Decimator {
    /// Requested spacing, ns. Zero: every sample.
    period_ns: u64,
    /// Half the control tick: how early a sample may be and still be the due one.
    slack_ns: u64,
    next_due_ns: Option<u64>,
}

impl Decimator {
    fn every_tick() -> Self {
        Self {
            period_ns: 0,
            slack_ns: 0,
            next_due_ns: None,
        }
    }

    fn new(hz: Option<u32>, tick_ns: u64) -> Self {
        Self {
            period_ns: hz
                .filter(|hz| *hz > 0)
                .map_or(0, |hz| 1_000_000_000 / u64::from(hz)),
            slack_ns: tick_ns / 2,
            next_due_ns: None,
        }
    }

    /// Whether the sample captured at `t_ns` goes out.
    fn take(&mut self, t_ns: u64) -> bool {
        if self.period_ns == 0 {
            return true;
        }
        if let Some(due) = self.next_due_ns
            && t_ns.saturating_add(self.slack_ns) < due
        {
            return false;
        }
        self.next_due_ns = Some(match self.next_due_ns {
            // A whole period behind (a stall, a lagged receiver, a rate above the loop's): start
            // again from this sample rather than sending a burst to catch up.
            Some(due) if t_ns < due.saturating_add(self.period_ns) => {
                due.saturating_add(self.period_ns)
            }
            _ => t_ns.saturating_add(self.period_ns),
        });
        true
    }
}

async fn handle(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    stream: UnixStream,
) -> std::io::Result<()> {
    let (read_half, mut write_half) = stream.into_split();
    let mut lines = BufReader::new(read_half).lines();

    // `None` until the client subscribes. Once set, the connection is both a request
    // channel and a state stream, so the loop below waits on whichever speaks first.
    let mut states: Option<tokio::sync::broadcast::Receiver<proto::RobotState>> = None;
    // What to advertise, once `btd` has subscribed. A second stream on the same connection, which
    // is why the read loop selects over a pair of options rather than one receiver.
    let mut beacons: Option<tokio::sync::broadcast::Receiver<proto::ChoraleAdvertise>> = None;
    let mut decimate = Decimator::every_tick();
    // What the client called itself in `hello`, for `move.source`: the brain's only way to see a
    // pad that has taken over, since nothing here arbitrates between drivers.
    let mut client: Option<Arc<str>> = None;

    loop {
        // Three things can happen: a request arrives, a state frame is due for a subscriber, or a
        // beacon is due for `btd`. Written as nested selects rather than one, because the two
        // streams are independent options and a client normally has neither.
        let line = match (states.as_mut(), beacons.as_mut()) {
            (None, None) => lines.next_line().await?,
            (None, Some(rx)) => {
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = rx.recv() => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            // Lagged: `btd` fell behind on beats. The newest beacon is the only
                            // one worth having — an old beat is a beat that has already passed.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
            (Some(rx), beacon_rx) => {
                let mut pending = beacon_rx;
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = async {
                        match pending.as_mut() {
                            Some(rx) => rx.recv().await,
                            // Never resolves, so the select falls to the other arms.
                            None => std::future::pending().await,
                        }
                    } => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                    received = rx.recv() => {
                        match received {
                            Ok(state) => {
                                // Decimate per subscriber: a dashboard asking for 10 Hz
                                // should not cost what a digital twin asking for 50 does.
                                if decimate.take(state.t_ns) {
                                    write_line(&mut write_half, &proto::Request::notify_state(&state))
                                        .await?;
                                }
                            }
                            // Lagged: the client fell behind and lost frames. That is the
                            // designed behaviour — state is advisory and must never apply
                            // backpressure to the control loop — so carry on from the newest.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "state subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
        };
        let Some(line) = line else { return Ok(()) };

        if line.trim().is_empty() {
            continue;
        }
        if line.len() > MAX_LINE {
            let response = proto::Response::err(
                None,
                proto::Error::new(proto::code::INVALID_REQUEST, "request too large"),
            );
            write_line(&mut write_half, &response).await?;
            continue;
        }

        let request: proto::Request = match serde_json::from_str(&line) {
            Ok(request) => request,
            Err(e) => {
                let response = proto::Response::err(
                    None,
                    proto::Error::new(proto::code::PARSE_ERROR, e.to_string()),
                );
                write_line(&mut write_half, &response).await?;
                continue;
            }
        };

        let call = request.as_call();

        if let Ok(proto::Call::Hello(hello)) = &call {
            client = hello.client.as_deref().map(Arc::from);
        }
        // The twist is stamped with who sent it, so it is set here, where the connection is known,
        // rather than in `apply_intent`, which serves every connection alike.
        if let Ok(proto::Call::RobotMove(p)) = &call {
            intents.set_twist_from([p.vx, p.vy, p.vyaw], client.clone());
            if let Some(id) = request.id.clone() {
                let response = proto::Response::ok(Some(id), &proto::IntentResult::accepted());
                write_line(&mut write_half, &response).await?;
            }
            continue;
        }

        // Notifications get no reply, per the spec. Continuous intents arrive this way —
        // at 50 Hz a response per message would be pure overhead, and there is nothing
        // useful to say about a velocity that is superseded 20 ms later.
        let Some(id) = request.id.clone() else {
            if let Ok(call) = call {
                apply_intent(&state, &intents, &call);
            }
            continue;
        };

        if let Ok(proto::Call::HeadImuStream) = &call {
            let response = proto::Response::ok(Some(id), &state.head_imu.result());
            write_line(&mut write_half, &response).await?;
            let mut frames = state.head_imu_tx.subscribe();
            return stream_head_imu(&mut write_half, &mut lines, &mut frames).await;
        }

        if let Ok(proto::Call::ChoraleSubscribe) = &call {
            // `btd` asking what to put on the air. One connection carries both directions: this
            // stream down, and `chorale.heard` notifications up.
            beacons = Some(state.chorale_tx.subscribe());
        }

        if let Ok(proto::Call::RobotSubscribe(params)) = &call {
            decimate = Decimator::new(params.hz, state.tick_ns);
            // Subscribing again replaces the rate rather than opening a second stream.
            states = Some(state.state_tx.subscribe());
        }

        let response = match call {
            Ok(call) => dispatch(&state, &intents, id, &call),
            Err(e) => proto::Response::err(Some(id), e),
        };
        write_line(&mut write_half, &response).await?;
    }
}

/// Answer one request.
///
/// Synchronous and allocation-light on purpose: these answers must be available even when
/// everything else is broken.
/// Apply a continuous intent. Shared by the notification path and the request path, so a
/// client that sends `robot.move` with an `id` is not silently ignored — the spec permits
/// either, and refusing one because of a framing choice would be a surprise.
fn apply_intent(state: &RobotState, intents: &Intents, call: &proto::Call) -> bool {
    match call {
        proto::Call::RobotMove(p) => {
            intents.set_twist([p.vx, p.vy, p.vyaw]);
            true
        }
        proto::Call::RobotHead(p) => {
            intents.set_head_at(
                [p.neck_pitch, p.head_pitch, p.head_yaw, p.head_roll],
                p.alpha,
            );
            true
        }
        proto::Call::RobotPose(p) => {
            intents.set_pose(intents::PoseIntent {
                body: [p.z, p.roll, p.pitch],
                active: p.active,
            });
            true
        }
        proto::Call::RobotMouth(p) => {
            intents.set_mouth(p.open);
            true
        }
        // A beacon `btd` heard. A notification because it is one-way and frequent, and because
        // there is nothing to say back about a beat.
        proto::Call::ChoraleHeard(p) => {
            intents.heard_chorale(p.clone());
            true
        }
        // A skill as a notification: how a client spells "the button is held" — `padd`
        // resends `roulade` every tick to keep a chain alive, and an answer per resend
        // would be pure overhead. The one-shot press stays a request (`dispatch` refuses
        // it with a reason); the loop arbitrates either way.
        //
        // One that carries a twist it cannot have is dropped whole rather than run on the stored
        // constant: a move aimed somewhere, run aimed somewhere else, is worse than no move.
        proto::Call::RobotDo(p) => {
            match command_refusal(state, p) {
                Some(reason) => tracing::warn!(skill = %p.skill, reason, "skill refused"),
                None => {
                    queue_skill(state, intents, &p.skill, p.command);
                }
            }
            true
        }
        // Same story for the wheee hold, which arrives per tick while the trigger is down.
        proto::Call::RobotSound(p) => {
            intents.request_sound(*p);
            true
        }
        _ => false,
    }
}

/// One phrase for the journal: which of the three things a pending change is.
fn describe_change(change: &intents::PolicyChange) -> String {
    match change {
        intents::PolicyChange::Slot {
            slot,
            path: Some(path),
        } => format!("{slot} <- {}", path.display()),
        intents::PolicyChange::Slot { slot, path: None } => format!("{slot} reset"),
        intents::PolicyChange::ResetAll => "all slots reset".to_owned(),
        intents::PolicyChange::Reload => "reload".to_owned(),
    }
}

/// Is the robot already in the state a `robot.loadPolicy` is asking for?
///
/// `Some(reason)` when the answer is yes and there is nothing to queue. The alternative is a
/// visible ten-second non-event: the robot goes home, reloads seven networks, and comes back to
/// exactly what it was running. `robot.setMode` has treated "already in that mode" as an
/// acceptance since it existed, and for the same reason — the caller asked for a state and that
/// state is what they have.
///
/// **A slot carrying an error is never already-done, whatever its path says.** An override that
/// failed at boot has been dropped in memory, so the slot reads as not-overridden and running the
/// default — which looks exactly like a slot that was never touched. Resetting it is how the
/// error and the config line that caused it get cleared, so that request has to go through.
fn already_loaded(
    state: &RobotState,
    slot: Option<Slot>,
    path: Option<&std::path::Path>,
) -> Option<String> {
    let slots = state.policy_slots.load();
    let settled = |reported: &proto::PolicySlot| -> bool {
        if reported.error.is_some() {
            return false;
        }
        match path {
            Some(path) => reported.path.as_deref() == Some(path.display().to_string().as_str()),
            None => !reported.overridden,
        }
    };

    match slot {
        Some(slot) => {
            let reported = slots.iter().find(|s| s.slot == slot.as_str())?;
            settled(reported).then(|| match path {
                Some(path) => format!("{slot} is already running {}", path.display()),
                None => format!("{slot} is already this robot's own policy"),
            })
        }
        None => slots
            .iter()
            .all(settled)
            .then(|| "every slot is already this robot's own policy".to_owned()),
    }
}

/// Validate a `robot.loadPolicy` and, if it holds up, queue it for the loop.
///
/// **The file is opened here**, on the IPC runtime rather than the control thread. The swap
/// itself happens at the home pose seconds later, so without this the answer to
/// `robotctl policy load walk some-51d-thing.onnx` would be "accepted" followed by a robot that
/// did not change, and the reason would be a journal line. Validating first turns that into
/// `observation width is 51, expected 61` before the caller's command returns.
///
/// It is not a guarantee — the file can still be replaced between here and the home pose — which
/// is why the loop keeps the controller it has when the real load fails.
/// Every skill this robot has, as the table a client edits and sends back.
///
/// Read from the config file rather than from the running snapshot, because the two answer
/// different questions: the snapshot says what is *loaded*, and this says what is *configured* —
/// which is what an editor needs, including an entry whose file has gone missing.
///
/// `built_in` carries the two names `robot.do` answers to that are not table entries at all:
/// `ground_pick` writes a scripted phase and `sit_toggle` is latched. A client offering "what can
/// this robot do" needs both lists, and would otherwise conclude those two do not exist.
fn skills_report(state: &RobotState) -> proto::SkillsResult {
    let configured = params::Params::load(&state.config_path, false)
        .map(|p| p.policy.clone())
        .unwrap_or_default();
    let overridden: std::collections::HashSet<String> =
        configured.skills.iter().map(|s| s.name.clone()).collect();

    let names = state.policies.load();
    let errors = state.skill_errors.load();
    proto::SkillsResult {
        skills: configured
            .resolved_skills()
            .iter()
            .map(|skill| proto::SkillParams {
                name: skill.name.clone(),
                path: skill.path.as_ref().map(|p| p.display().to_string()),
                duration: Some(skill.duration),
                command: Some(skill.command),
                unwind: Some(skill.unwind),
                unwind_s: Some(skill.unwind_s),
                chain: Some(skill.chain),
                action_scale: skill.params.action_scale,
                gain_ratio: skill.params.gain_ratio,
                entry_pose: (!skill.entry_pose.is_standing())
                    .then(|| skill.entry_pose.as_str().to_owned()),
                overridden: overridden.contains(&skill.name),
                error: errors
                    .iter()
                    .find(|(name, _)| *name == skill.name)
                    .map(|(_, reason)| reason.clone()),
            })
            .collect(),
        built_in: params::DAEMON_OWNED_SKILLS
            .into_iter()
            .filter(|name| {
                names.skills.iter().all(|s| s != name)
                    && match *name {
                        "ground_pick" => names.ground_pick.is_some(),
                        play_dead::NAME => state.plays_dead,
                        _ => names.sitstand.is_some(),
                    }
            })
            .map(str::to_owned)
            .collect(),
    }
}

/// Add a skill, or change one.
///
/// **Written to the config file and reloaded here**, so one call is the whole operation. The
/// alternative was a client writing and then remembering to call `robot.reloadPolicies`, and a
/// client that forgot would leave a robot whose file and behaviour disagree until the next
/// restart — the exact state `robotctl policy load` exists to reconcile.
///
/// The reload is what checks the policy: it opens the file and refuses the shape, reporting the
/// skill as degraded rather than taking the robot down. So this validates what it cheaply can —
/// a name, a length, a path that exists — and leaves the network to the loader.
fn set_skill_request(
    p: &proto::SkillParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    if p.name.trim().is_empty() {
        return proto::IntentResult::refused(
            "a skill needs a name; it is what `robot.do` asks for",
        );
    }
    // The two the daemon drives itself. Checked here so the refusal arrives before the file is
    // read and the answer names the caller's own request; `edit::set_skill` refuses the same
    // names for whoever comes the other way, which is the writer `robotctl policy add` uses.
    if params::DAEMON_OWNED_SKILLS.contains(&p.name.as_str()) {
        return proto::IntentResult::refused(format!(
            "{} is driven by the robot itself and cannot be a table entry",
            p.name
        ));
    }

    // An existing entry supplies whatever this call leaves out, so a client may send one field.
    let existing = params::Params::load(&state.config_path, false)
        .ok()
        .and_then(|params| {
            params
                .policy
                .resolved_skills()
                .into_iter()
                .find(|s| s.name == p.name)
        });

    let duration = match p.duration.or(existing.as_ref().map(|s| s.duration)) {
        Some(duration) if duration > 0.0 => duration,
        Some(_) => {
            return proto::IntentResult::refused("a skill's duration must be more than zero");
        }
        None => {
            return proto::IntentResult::refused(format!(
                "{:?} is new here, so it needs a duration — how long it runs, in seconds",
                p.name
            ));
        }
    };

    let path = match &p.path {
        Some(path) => Some(std::path::PathBuf::from(path)),
        None => existing.as_ref().and_then(|s| s.path.clone()),
    };
    // **Through the same gate `robot.loadPolicy` puts a slot's file through.** Without it, a skill
    // pointed at something that is not a policy is accepted and written, the reload it triggers
    // drops it, and the caller is told the skill was added and finds out from `robot.health` or by
    // pressing the button.
    if let Some(path) = &path
        && !params::is_none_sentinel(path)
    {
        if !path.exists() {
            return proto::IntentResult::refused(format!("no such file: {}", path.display()));
        }
        // Only when the error is about the *file*. A board with no ONNX runtime cannot validate
        // anything, and refusing a config edit on those grounds would send somebody to replace a
        // policy that is fine — the same distinction `drop_unloadable_overrides` draws at
        // startup, and what `PolicyError::path` exists for.
        if let Err(e) = duck_control::policy::validate(path)
            && e.path().is_some()
        {
            return proto::IntentResult::refused(e.to_string());
        }
    }

    let skill = params::SkillDef {
        name: p.name.clone(),
        path,
        duration,
        command: p
            .command
            .or(existing.as_ref().map(|s| s.command))
            .unwrap_or_default(),
        // `robot.setSkill` does not carry a range, so retuning a skill through it keeps the one
        // `robotctl policy add` wrote rather than quietly taking the guard off.
        command_min: existing.as_ref().and_then(|s| s.command_min),
        command_max: existing.as_ref().and_then(|s| s.command_max),
        unwind: p
            .unwind
            .or(existing.as_ref().map(|s| s.unwind))
            .unwrap_or_default(),
        unwind_s: p
            .unwind_s
            .or(existing.as_ref().map(|s| s.unwind_s))
            .unwrap_or(0.0),
        chain: p
            .chain
            .or(existing.as_ref().map(|s| s.chain))
            .unwrap_or(false),
        entry_pose: match p.entry_pose.as_deref() {
            Some(pose) => match params::EntryPose::from_manifest(pose) {
                Some(pose) => pose,
                None => {
                    return proto::IntentResult::refused(format!(
                        "entry_pose {pose:?} is not a pose a skill can start from: \
                         \"standing\" or \"seated\""
                    ));
                }
            },
            None => existing.as_ref().map(|s| s.entry_pose).unwrap_or_default(),
        },
        params: params::SkillOverrides {
            action_scale: p
                .action_scale
                .or(existing.as_ref().and_then(|s| s.params.action_scale)),
            gain_ratio: p
                .gain_ratio
                .or(existing.as_ref().and_then(|s| s.params.gain_ratio)),
        },
    };

    if let Err(e) = params::edit::set_skill(&state.config_path, &skill) {
        return proto::IntentResult::refused(e);
    }
    intents.request_policy_change(intents::PolicyChange::Reload);
    proto::IntentResult::accepted()
}

/// Take a skill out of the table.
///
/// A skill this robot's release ships comes back when the override is removed, which is why this
/// says which happened rather than only that it worked.
fn remove_skill_request(
    p: &proto::SkillNameParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    match params::edit::remove_skill(&state.config_path, &p.name) {
        Ok(false) => {
            proto::IntentResult::already(format!("no configured skill called {:?}", p.name))
        }
        Err(e) => proto::IntentResult::refused(e),
        Ok(true) => {
            intents.request_policy_change(intents::PolicyChange::Reload);
            proto::IntentResult::accepted()
        }
    }
}

/// The seat the ramp brings a sitting robot to, in wire order.
///
/// The sitstand policy's own SIT keyframe (`mjlab_microduck`, `microduck_sit_env_cfg.py`,
/// `SITTING_TARGET_OVERRIDES`): knees ±1.35, hip pitch the home pose's tilted 0.05 forward, ankles
/// and hip roll at 0. Stability-verified there — held, it settles at 3–5° of tilt, where the
/// keyframe before it tipped over backwards within a second. The hip yaw and the head, which the
/// keyframe leaves alone, stay at the home pose. Keep in step with that file: the rise is trained
/// from this seat.
const SEAT_POSITION: [f64; NUM_JOINTS] = [
    0.0,     // left_hip_yaw
    0.0,     // left_hip_roll
    -0.4079, // left_hip_pitch
    1.35,    // left_knee
    0.0,     // left_ankle
    DEFAULT_POSITION[5],
    DEFAULT_POSITION[6],
    DEFAULT_POSITION[7],
    DEFAULT_POSITION[8],
    DEFAULT_POSITION[9],
    0.0,    // right_hip_yaw
    0.0,    // right_hip_roll
    0.4079, // right_hip_pitch
    -1.35,  // right_knee
    0.0,    // right_ankle
];

/// Torque has just come on: where should the ramp take the robot?
///
/// A robot that reads seated goes to [`SEAT_POSITION`] — ramping it straight-legged to the standing
/// home pose drags it out of the seat and over backwards — and the seat is marked on the
/// controller; the next Start rises it. Only on a clear seated verdict, with a converged IMU and a
/// network to rise with. Anything else goes home, as it always has.
fn ramp_target(
    sensors: &duck_control::Sensors,
    imu_ready: bool,
    controller: Option<&mut Controller>,
) -> [f64; NUM_JOINTS] {
    let Some(controller) = controller.filter(|c| c.has_sitstand()) else {
        return DEFAULT_POSITION;
    };
    if !imu_ready {
        tracing::warn!("posture: the IMU has not converged — ramping to home without a check");
        return DEFAULT_POSITION;
    }
    let reading = posture::classify(&sensors.positions, sensors.imu.quat);
    let height = format!("{:.0}%", 100.0 * reading.height_ratio);
    let tilt = format!("{:.0}°", reading.tilt_deg);
    if reading.posture != posture::Posture::Seated {
        tracing::info!(%height, %tilt, posture = ?reading.posture, "posture at torque on");
        return DEFAULT_POSITION;
    }
    tracing::warn!(%height, %tilt, "posture: seated at torque on — ramping to the seat");
    controller.enter_seat();
    SEAT_POSITION
}

/// What each bindable pad button runs, with the two things a client cannot work out alone.
///
/// `overridden` saves it knowing the defaults, and `error` names a binding that will do nothing
/// when pressed — a skill somebody removed, or a name typed wrong before this daemon could check
/// it. Pressing the button is otherwise the only way to discover that, and a button that silently
/// does nothing reads as a broken robot rather than a stale config.
fn pad_bindings_report(config: &std::path::Path, state: &RobotState) -> proto::PadBindingsResult {
    let bindings = params::edit::pad_bindings(config).unwrap_or_default();
    let defaults = params::PadParams::default();
    let known = do_names(&state.policies.load(), &state.emotions);

    proto::PadBindingsResult {
        bindings: params::PadParams::BUTTONS
            .iter()
            .filter_map(|button| {
                let skill = bindings.skill(button)?;
                Some(proto::PadBinding {
                    button: (*button).to_owned(),
                    skill: skill.to_owned(),
                    overridden: Some(skill) != defaults.skill(button),
                    // An empty binding is a button switched off on purpose, not a fault.
                    error: (!skill.is_empty() && !known.iter().any(|s| s == skill)).then(|| {
                        dropped_skill(state, skill)
                            .unwrap_or_else(|| format!("this robot has no skill called {skill:?}"))
                    }),
                })
            })
            .collect(),
    }
}

/// Put a skill on a button, or clear it.
///
/// **Written to the config file, because there is nowhere else it could go.** `padd` re-reads
/// `[pad]` every second, so a binding held in memory here would be reverted before the caller let
/// go of the phone. That also means this needs no reload call and no restart: the change is live
/// within a second of the write.
///
/// The name is checked against the skills this robot has, which is the reason this call is served
/// here rather than beside the rest of `pad.*` in `configd`. A refusal naming the real skills is
/// worth much more than a button that turns out to do nothing.
/// The speaker level in the config, and whether this board has the mixer it is written to.
fn volume_now(config: &std::path::Path) -> Result<proto::VolumeResult, String> {
    let params = params::Params::load(config, false).map_err(|e| e.to_string())?;
    Ok(proto::VolumeResult {
        volume: params.audio.volume,
        applies: speaker_mixer(&params.audio).is_some(),
    })
}

/// This board's speaker mixer, when it has one this build can drive and audio is on.
fn speaker_mixer(audio: &params::AudioParams) -> Option<params::SpeakerMixer> {
    if !audio.enabled {
        return None;
    }
    audio.speaker_mixer(&robotd_params::alsa_card_ids(
        &std::fs::read_to_string("/proc/asound/cards").unwrap_or_default(),
    ))
}

/// `robot.setVolume`: written to `[audio] volume` — through the same editor and validation
/// `robotctl configure` uses — then to the mixer, so it is heard at once and kept.
///
/// The file first: a level that could not be kept is refused rather than heard until the next
/// restart quietly undoes it. A mixer that will not take it is logged, not refused — the level is
/// stored, and `applies` already tells a client whether this board can hear it.
fn set_volume_request(
    p: &proto::VolumeParams,
    config: &std::path::Path,
) -> Result<proto::VolumeResult, String> {
    if p.volume > 100 {
        return Err(format!("volume {} is over 100 %", p.volume));
    }
    params::edit::set_key(config, "audio.volume", &p.volume.to_string())?;
    let loaded = params::Params::load(config, false).map_err(|e| e.to_string())?;
    let mixer = speaker_mixer(&loaded.audio);
    if let Some(speaker) = &mixer
        && let Err(e) = robotd_params::set_speaker_volume(speaker, loaded.audio.volume)
    {
        tracing::warn!(error = %e, "speaker level stored but not applied");
    }
    let now = proto::VolumeResult {
        volume: loaded.audio.volume,
        applies: mixer.is_some(),
    };
    Ok(now)
}

fn bind_pad_request(p: &proto::PadBindParams, state: &RobotState) -> proto::IntentResult {
    let defaults = params::PadParams::default();
    if defaults.skill(&p.button).is_none() {
        return proto::IntentResult::refused(format!(
            "no bindable button called {:?}; expected one of {}",
            p.button,
            params::PadParams::names()
        ));
    }

    // Absent is "put it back", exactly as an absent path is for `robot.loadPolicy`.
    let wanted = match p.skill.as_deref() {
        Some(skill) => skill,
        None => defaults.skill(&p.button).unwrap_or_default(),
    };

    if !wanted.is_empty() {
        if let Some(reason) = dropped_skill(state, wanted) {
            return proto::IntentResult::refused(reason);
        }
        let known = do_names(&state.policies.load(), &state.emotions);
        if !known.iter().any(|s| s == wanted) {
            return proto::IntentResult::refused(format!(
                "this robot has no skill called {wanted:?} — it has {}",
                if known.is_empty() {
                    "none".to_owned()
                } else {
                    known.join(", ")
                }
            ));
        }
    }

    let current = params::edit::pad_bindings(&state.config_path).unwrap_or_default();
    if current.skill(&p.button) == Some(wanted) {
        return proto::IntentResult::already(format!("{} already runs {wanted:?}", p.button));
    }

    match params::edit::bind_pad(&state.config_path, &p.button, wanted) {
        Ok(()) => proto::IntentResult::accepted(),
        Err(e) => proto::IntentResult::refused(e),
    }
}

fn load_policy_request(
    p: &proto::LoadPolicyParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    // The one combination the wire type allows and nothing means: there is no such thing as
    // loading one file into every slot.
    if p.slot.is_none() && p.path.is_some() {
        return proto::IntentResult::refused(
            "a path needs a slot; omit both to reset every slot to its default",
        );
    }

    let slot = match p.slot.as_deref() {
        None => None,
        Some(name) => match Slot::parse(name) {
            Some(slot) => Some(slot),
            None => {
                return proto::IntentResult::refused(format!(
                    "no policy slot named {name:?}; expected one of {}",
                    Slot::names()
                ));
            }
        },
    };

    // Writing an override a disabled loop will never read is a config edit that silently does
    // nothing, which is the failure `robotctl policy load` exists to remove.
    if !state.policy_enabled {
        return proto::IntentResult::refused(
            "policies are disabled on this robot; set [policy] enabled = true first",
        );
    }

    let path = match p.path.as_deref() {
        None => None,
        // The literal that turns a slot off, exactly as `[policy] <slot> = "none"` does. It names
        // no file, so there is nothing to make absolute and nothing to open — and it has to be
        // reachable from here, because the one published community policy that needs a slot
        // disabled is the reason a person would ever want to.
        Some(path) if params::is_none_sentinel(std::path::Path::new(path)) => {
            match slot {
                None => {
                    return proto::IntentResult::refused(
                        "a slot to disable, or omit both to reset",
                    );
                }
                // The one slot that cannot be empty: a robot with no walking network has nothing
                // to run, and every other slot resolving to it is what makes the rest optional.
                // Refused here rather than left to the config layer, which now falls back
                // instead of honouring it — a request that would be quietly ignored is worse
                // than one that is answered.
                Some(Slot::Walk) => {
                    return proto::IntentResult::refused(
                        "the walking policy cannot be switched off — it is what every other \
                         slot falls back to. `policy reset walk` returns it to this robot's own",
                    );
                }
                Some(_) => {}
            }
            Some(PathBuf::from("none"))
        }
        Some(path) => {
            let path = PathBuf::from(path);
            // `robotd`'s working directory is not the caller's, so a relative path would name a
            // different file at each end — a refusal is better than loading the wrong one.
            if !path.is_absolute() {
                return proto::IntentResult::refused(format!(
                    "{} is not an absolute path",
                    path.display()
                ));
            }
            if let Err(e) = duck_control::policy::validate(&path) {
                return proto::IntentResult::refused(e.to_string());
            }
            Some(path)
        }
    };

    // **Written down before it is asked for.** A slot is a config key and nothing else, so a
    // load the file does not record is one the next restart undoes — which is the ephemeral
    // "try it until reboot" mode §3 of the policy-channel design considered and rejected. It
    // was that mode by accident for as long as `robotctl` wrote the file and the method did
    // not, which made `policy load` and `robot.loadPolicy` the same words with different
    // durability depending on who asked.
    //
    // Before the request rather than after, because the write is the half that can still
    // refuse: a file this daemon cannot write is a refusal the caller can act on, where a
    // robot that swapped and then failed to record it is a surprise saved up for the next boot.
    let slots = match slot {
        Some(slot) => vec![slot],
        None => Slot::ALL.to_vec(),
    };
    let recorded = match params::edit::set_slots(&state.config_path, &slots, path.as_deref()) {
        Ok(recorded) => recorded,
        Err(e) => return proto::IntentResult::refused(e),
    };

    // Last, because it is the only check that needs the file to have been resolved and found
    // valid: "already running this" is a claim about a policy that exists.
    if let Some(reason) = already_loaded(state, slot, path.as_deref()) {
        tracing::info!(reason, recorded, "policy load: nothing to do");
        // A robot already running it whose file said otherwise is not a robot with nothing to
        // do — the file has just stopped disagreeing, and the caller is the only one who can
        // see that this is why their next reboot will behave differently.
        return proto::IntentResult::already(match recorded {
            true => format!("{reason}; {} now says so too", state.config_path.display()),
            false => reason,
        });
    }

    intents.request_policy_change(match slot {
        Some(slot) => intents::PolicyChange::Slot { slot, path },
        None => intents::PolicyChange::ResetAll,
    });
    proto::IntentResult::accepted()
}

/// Turn a skill name into a request the loop will see, or `false` if this robot has no such
/// skill.
///
/// The two that are not in the configurable list keep their names: `ground_pick` writes a
/// scripted phase rather than a constant, and `sit_toggle` is latched and is driven internally
/// by the shutdown sit as well as by a button. Everything else is an
/// index into what config says this robot can do.
///
/// One load of the published names for the whole decision: they are the *current* mode's, and
/// reading them twice could straddle a mode switch.
/// Every name `robot.do` answers to on this robot, in the order [`queue_skill`] tries them.
///
/// **`policies.skills` is not that list**, and the difference is a real trap: `ground_pick` and
/// `sit_toggle` are driven by their own arm of the cascade rather than being config entries, so
/// they are absent from it while being perfectly good things to ask for. A caller validating a
/// skill name against `skills` alone rejects two of the five the pad ships bound to — which is
/// exactly what `pad.bindings` did until a test caught it.
///
/// Both are conditional on the policy behind them being loaded, because a robot whose `sitstand`
/// slot is switched off genuinely cannot sit.
///
/// The emotions come last: a policy skill of the same name wins, because it is the one
/// [`queue_skill`] finds first.
fn do_names(policies: &PolicyNames, emotions: &emotion::Library) -> Vec<String> {
    let mut names: Vec<String> = Vec::new();
    if policies.ground_pick.is_some() {
        names.push("ground_pick".to_owned());
    }
    if policies.sitstand.is_some() {
        names.push("sit_toggle".to_owned());
    }
    names.push(play_dead::NAME.to_owned());
    names.extend(policies.skills.iter().cloned());
    names.extend(emotions.names().map(str::to_owned));
    names
}

/// Where the loop last said the robot is in the sit↔stand cycle.
fn seat_of(state: &RobotState) -> control::Seat {
    control::Seat::from_u8(state.seat.load(Ordering::Relaxed))
}

/// Why the robot's pose rules out `skill`, or `None` when it does not.
///
/// The loop starts each move only from the pose it was trained from, and says so only in the
/// journal at debug level — it cannot do more, because a held pad button lands there fifty times
/// a second. A request is the one place a caller is waiting for an answer, so it is refused here,
/// by the same rule ([`control::pose_blocks`]) on the seat the loop published, in the loop's own
/// words. The glide down and the rise included: those were where "queued" used to mean dropped.
///
/// What is left is one queue hop — a `sit_toggle` and a move sent back to back, before the loop
/// has ticked in between — which is 20 ms rather than two seconds. Emotions and `sit_toggle` are
/// not moves this rule is about: the loop already sits for the emotions that sit.
fn pose_refusal(state: &RobotState, skill: &str) -> Option<&'static str> {
    // A roller does not sit: refused here, where the caller hears it — the photo tag goes on
    // standing — rather than queued and refused in the loop. Standing up from a seat still goes.
    if skill == "sit_toggle"
        && mode_of(state.mode.load(Ordering::Relaxed)) == Mode::Roller
        && seat_of(state) == control::Seat::Up
    {
        return Some(control::ROLLER_NO_SIT);
    }
    if skill == play_dead::NAME {
        if mode_of(state.mode.load(Ordering::Relaxed)) == Mode::Roller {
            return Some(ROLLER_NOT_DEAD);
        }
        if !state.plays_dead {
            return Some("playing dead needs [safety] limp_fall, which is what gets it up again");
        }
        if state.fallen.load(Ordering::Relaxed) {
            return Some("it is already down");
        }
    }
    let policies = state.policies.load();
    let entry = if policies.seated.iter().any(|s| s == skill) {
        params::EntryPose::Seated
    } else if skill == "ground_pick"
        || skill == play_dead::NAME
        || policies.skills.iter().any(|s| s == skill)
    {
        params::EntryPose::Standing
    } else {
        return None;
    };
    control::pose_blocks(seat_of(state), entry)
}

/// Why a walk on footsteps (goal or pattern) cannot start now, if it cannot: the policy not
/// driving, the robot still homing or in its seat, or no footstep networks — what this side can
/// know, like a skill. The loop still arbitrates against whatever move is mid-flight.
fn footstep_foot(side: proto::FootSide) -> duck_footstep_control::Foot {
    match side {
        proto::FootSide::Left => duck_footstep_control::Foot::Left,
        proto::FootSide::Right => duck_footstep_control::Foot::Right,
    }
}

/// How far `goal` is from the robot, metres: its norm in the robot's frame, its distance from
/// the odometry's trunk position in the odometry's world.
fn footstep_goal_distance(state: &RobotState, goal: &proto::FootstepGoalParams) -> f64 {
    if !goal.odom {
        return goal.x.hypot(goal.y);
    }
    let [x, y] = [0, 1].map(|i| f64::from_bits(state.odom_xy[i].load(Ordering::Relaxed)));
    (goal.x - x).hypot(goal.y - y)
}

fn footstep_refusal(state: &RobotState, intents: &Intents) -> Option<proto::IntentResult> {
    let seat = control::Seat::from_u8(state.seat.load(Ordering::Relaxed));
    if !intents.enabled() {
        Some(proto::IntentResult::refused(
            "the policy is not driving — press Start on the pad",
        ))
    } else if !state.homed.load(Ordering::Relaxed) {
        Some(proto::IntentResult::refused(
            "the robot is still going to its home pose; try again in a moment",
        ))
    } else if state.fallen.load(Ordering::Relaxed) {
        // Unlike a skill, which a fallen robot is not refused: a skill there is the human's
        // call, and a walk to a pose from a robot on its back is not one anybody means.
        Some(proto::IntentResult::refused(
            "the robot is down — stand it up before walking it somewhere",
        ))
    } else if !state.footsteps_ready.load(Ordering::Relaxed) {
        Some(proto::IntentResult::refused(
            match footsteps_arrived(state, intents, Instant::now()) {
                true => {
                    "the footstep networks arrived after the controller was built; loading them \
                     now — try again in a few seconds"
                }
                false => {
                    "no footstep networks loaded: [policy] footstep_control must be on and its \
                     two networks installed (updaterd fetches them a minute after it starts) — \
                     `robotctl logs robotd | grep -i footstep` says what is missing \
                     (docs/robot/footsteps.md)"
                }
            },
        ))
    } else {
        control::pose_blocks(seat, params::EntryPose::Standing).map(proto::IntentResult::refused)
    }
}

/// What the robot is in the middle of, for `robot.safeToRestart`: anything here is a reason not
/// to restart `robotd` or reload its policies now. Standing, sitting and walking on the stick are
/// not here (walking is `moving`'s): a reload goes home from those and nothing is lost.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Busy {
    Idle = 0,
    Fetching = 1,
    Footsteps = 2,
    Skill = 3,
    Move = 4,
}

impl Busy {
    fn of(fetching: bool, controller: Option<&Controller>) -> Busy {
        if fetching {
            return Busy::Fetching;
        }
        let Some(controller) = controller else {
            return Busy::Idle;
        };
        if controller.footstepping() {
            return Busy::Footsteps;
        }
        match controller.driving() {
            Some(Driving::Skill(_)) => Busy::Skill,
            Some(Driving::GroundPick | Driving::SitStand) => Busy::Move,
            _ => Busy::Idle,
        }
    }

    fn from_u8(code: u8) -> Busy {
        match code {
            1 => Busy::Fetching,
            2 => Busy::Footsteps,
            3 => Busy::Skill,
            4 => Busy::Move,
            _ => Busy::Idle,
        }
    }

    fn reason(self) -> Option<&'static str> {
        match self {
            Busy::Idle => None,
            Busy::Fetching => Some("a fetch is running"),
            Busy::Footsteps => Some("the robot is walking to a place"),
            Busy::Skill => Some("a skill is running"),
            Busy::Move => Some("the robot is sitting down, standing up or picking something up"),
        }
    }
}

/// The footstep files a reload was asked for, and when.
#[derive(Debug, Clone, PartialEq)]
struct FootstepsAsked {
    files: [Option<std::time::SystemTime>; 2],
    at: Instant,
}

/// How long after asking for a reload onto newly arrived footstep networks a refusal still says
/// they are loading. Past it, they did not load, and the ordinary answer points at the journal.
const FOOTSTEPS_LOADING: Duration = Duration::from_secs(20);

/// **The footstep networks are on disk now but were not when the controller was built**: ask the
/// loop to rebuild, once per arrival, and say so.
///
/// The trap this closes: footstep control on before the networks exist is a controller built
/// without them, and nothing rebuilt it when `updaterd` (or `robotctl policy fetch`) put them in
/// place — `goto` stayed refused until `robotd` restarted. `updaterd` asks for a reload itself
/// after it fetches them; this is the same thing from the side that refuses, so it holds however
/// the files arrived. Asked once per pair of files (by modification time), so networks that are
/// there and will not load are not rebuilt on every refused goal.
fn footsteps_arrived(state: &RobotState, intents: &Intents, now: Instant) -> bool {
    // Never a reload under a robot that is in the middle of something: the next goal asks again.
    if !state.safe_to_restart().safe {
        return false;
    }
    let Ok(config) = params::Params::load(&state.config_path, false) else {
        return false;
    };
    let resolved = config.policy.resolved();
    let (Some(policy), Some(planner)) = (resolved.footsteps, resolved.footstep_planner) else {
        return false;
    };
    let files = [&policy, &planner].map(|p| std::fs::metadata(p).and_then(|m| m.modified()).ok());
    if files.iter().any(Option::is_none) {
        return false;
    }
    let mut asked = state
        .footsteps_reload_asked
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    match &*asked {
        Some(last) if last.files == files => now.duration_since(last.at) < FOOTSTEPS_LOADING,
        _ => {
            if intents.request_reload_unless_pending() {
                tracing::warn!(
                    policy = %policy.display(),
                    planner = %planner.display(),
                    "the footstep networks are here now; reloading onto them"
                );
            }
            *asked = Some(FootstepsAsked { files, at: now });
            true
        }
    }
}

/// Why a fetch cannot start now, or the `[fetch]` section it starts with.
///
/// Everything it needs, asked in the order somebody setting a robot up meets them: the policy
/// driving a robot on its feet with the footstep networks loaded (the walk's own refusal), no
/// other game on, a `[fetch]` that loads, the grasp skill it names — configured, with a command
/// range, and an aim inside it — and the `object` detector's model on the disk.
fn fetch_refusal(state: &RobotState, intents: &Intents) -> Result<params::FetchParams, String> {
    if let Some(refused) = footstep_refusal(state, intents) {
        return Err(refused
            .reason
            .unwrap_or_else(|| "the robot cannot walk on footsteps now".to_owned()));
    }
    if intents.soccer().autonomous {
        return Err("autonomous soccer is on — switch it off first".to_owned());
    }
    let config = params::Params::load(&state.config_path, false)
        .map_err(|e| format!("the configuration will not load: {e}"))?;
    let fetch = config.fetch.clone();
    let policies = state.policies.load();
    let Some(index) = policies.skills.iter().position(|s| *s == fetch.skill) else {
        let followed = params::HUB_SKILLS.iter().find(|s| s.name == fetch.skill);
        return Err(match followed {
            Some(hub) => format!(
                "the grasp skill {:?} is not on this robot yet: updaterd fetches it from {} a \
                 minute after it starts — `robotctl logs updaterd | grep -i model` says how that \
                 went (docs/robot/fetch.md)",
                fetch.skill, hub.repo
            ),
            None => format!(
                "this robot has no skill named {:?} ([fetch] skill): add it with `sudo robotctl \
                 policy add {} REPO --command X,Y,0 --command-min X,Y,0 --command-max X,Y,0` \
                 (docs/robot/fetch.md)",
                fetch.skill, fetch.skill
            ),
        });
    };
    let range = policies
        .command_ranges
        .get(index)
        .map_or_else(|| Err("it has no entry".to_owned()), fetch::declared)
        .map_err(|why| format!("{}: {why}", fetch.skill))?;
    if fetch::accept_box(&fetch, &range).is_none() {
        return Err(format!(
            "{} takes x {} to {} and y {} to {}, and [fetch] aims at ({}, {}): move the aim \
             inside the range",
            fetch.skill,
            range.x[0],
            range.x[1],
            range.y[0],
            range.y[1],
            fetch.aim_x_m,
            fetch.aim_y_m
        ));
    }
    // A robot in MuJoCo has no detector: its object is `DUCK_SIM_OBJECT`'s.
    if std::env::var_os("DUCK_SIM_OBJECT").is_none()
        && let Some(kind) = params::detector_kind(Some("object"))
    {
        let models = config.object_detector.models_for(kind);
        if !models.iter().any(|model| model.exists()) {
            return Err(format!(
                "the object detector is not installed ({}): updaterd fetches it a minute after \
                 it starts, `sudo robotctl detector update object` at once",
                models.first().map_or_else(
                    || "no model configured".to_owned(),
                    |m| m.display().to_string()
                )
            ));
        }
    }
    Ok(fetch)
}

/// Why `robot.do`'s `command` cannot be honoured for this request, or `None` when it can — which
/// includes every request that carries none.
///
/// **Only a configured skill takes a twist.** Its network reads a constant in those three slots,
/// and the request is naming the constant for one run. `ground_pick` writes its scripted phase
/// there and the sit↔stand its posture flag, so a twist handed to either would have to be
/// silently dropped or silently break the move; an emotion has no network at all. Each is refused
/// by name instead. A name this robot does not know is left to the caller's own "no skill named"
/// answer, which is the more useful one.
fn command_refusal(state: &RobotState, params: &proto::DoParams) -> Option<String> {
    let command = params.command?;
    let skill = params.skill.as_str();
    let policies = state.policies.load();
    match skill {
        "ground_pick" if policies.ground_pick.is_some() => Some(
            "ground_pick takes no command: its twist slots carry the pick's own phase".to_owned(),
        ),
        "sit_toggle" if policies.sitstand.is_some() => {
            Some("sit_toggle takes no command: its twist slots carry the sit/stand flag".to_owned())
        }
        play_dead::NAME => Some("play_dead takes no command: no network runs it".to_owned()),
        // The skill's own range, which it must have: a skill that declares none was trained on
        // its one constant and takes no command. Refused, not clamped: an aim that is off by
        // more than the policy can reach is not an aim at the edge of its reach.
        //
        // The loop asks again when the skill starts, against the controller's own definition
        // (`Controller::start_skill`); this is the answer the caller gets to hear.
        name if policies.skills.iter().any(|s| s == name) => {
            let index = policies.skills.iter().position(|s| s == name)?;
            let range = policies.command_ranges.get(index)?;
            params::command_refusal(range, command).map(|reason| format!("{name}: {reason}"))
        }
        name if state.emotions.index(name).is_some() => Some(format!(
            "{name:?} is an emotion, which takes no command; only a policy skill does"
        )),
        // No such move: the caller's own "no skill named" is the better answer — unless the
        // numbers are not numbers, which is wrong whatever they were for.
        _ => (!command.iter().all(|v| v.is_finite()))
            .then(|| format!("command {command:?} is not three finite numbers")),
    }
}

/// Queue `skill` for the loop. `command` is the twist a configured skill holds on for this one
/// run, in place of its stored constant; [`command_refusal`] has already said it may have one.
fn queue_skill(
    state: &RobotState,
    intents: &Intents,
    skill: &str,
    command: Option<[f64; 3]>,
) -> bool {
    let policies = state.policies.load();
    match skill {
        "ground_pick" if policies.ground_pick.is_some() => {
            intents.request_ground_pick();
            true
        }
        "sit_toggle" if policies.sitstand.is_some() => {
            intents.request_sit_toggle();
            true
        }
        play_dead::NAME if state.plays_dead => {
            intents.request_play_dead();
            true
        }
        name => match policies.skills.iter().position(|s| s == name) {
            Some(index) => {
                match command {
                    Some(command) => intents.request_skill_with(index, command),
                    None => intents.request_skill(index),
                }
                true
            }
            None => match state.emotions.index(name) {
                Some(index) => {
                    intents.request_emotion(index);
                    true
                }
                None => false,
            },
        },
    }
}

fn dispatch(
    state: &RobotState,
    intents: &Intents,
    id: proto::Id,
    call: &proto::Call,
) -> proto::Response {
    match call {
        proto::Call::RobotMove(_)
        | proto::Call::RobotHead(_)
        | proto::Call::RobotPose(_)
        | proto::Call::RobotMouth(_) => {
            apply_intent(state, intents, call);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Gaze as a point: the IK runs here, against the same MJCF the policies train on,
        // and the answer is the joints the head was sent to — so a client can hold the gaze
        // by resending them as `robot.head`, or notice `clamped` and move the robot instead.
        // Never refused: an aim is an intent like `robot.head`, and the closest-possible
        // gaze at a clamped target is still the most useful thing the head can do.
        proto::Call::RobotLook(p) => {
            static HEAD_FK: std::sync::LazyLock<kinematics::head::HeadFk> =
                std::sync::LazyLock::new(kinematics::head::HeadFk::alpha);
            let gaze = HEAD_FK.look_at([p.x, p.y, p.z], p.neck_pitch);
            intents.set_head(gaze.joints);
            let [neck_pitch, head_pitch, head_yaw, head_roll] = gaze.joints;
            proto::Response::ok(
                Some(id),
                &proto::LookResult {
                    head: proto::HeadParams {
                        neck_pitch,
                        head_pitch,
                        head_yaw,
                        head_roll,
                        alpha: None,
                    },
                    clamped: gaze.clamped,
                },
            )
        }

        // A skill request is queued for the loop's next tick. Refused here only for what
        // this side can already know — the skill was never configured, or the robot is
        // down; the loop still arbitrates against whatever move is mid-flight, exactly as
        // the prototype's buttons did.
        proto::Call::RobotDo(p) => {
            // Not refused for being down. A skill on a fallen robot is the human's call, and
            // refusing it is how a robot ends up unable to do the thing that would have
            // righted it.
            // Refused before the name is even looked at, because "accepted" followed by
            // nothing is the worst answer available: the loop drops a skill request whenever
            // the policy is not driving, and it says so only in the journal. That silence cost
            // an evening once already.
            let result = if !intents.enabled() {
                // Only the pad can start the policy: `robotctl robot` has `init` and `relax`
                // and no `enable`, so naming a command here would be naming one that does not
                // exist.
                proto::IntentResult::refused("the policy is not driving — press Start on the pad")
            } else if !state.homed.load(Ordering::Relaxed) {
                proto::IntentResult::refused(
                    "the robot is still going to its home pose; try again in a moment",
                )
            } else if let Some(reason) = pose_refusal(state, &p.skill) {
                proto::IntentResult::refused(reason)
            } else if let Some(reason) = command_refusal(state, p) {
                proto::IntentResult::refused(reason)
            } else if queue_skill(state, intents, &p.skill, p.command) {
                proto::IntentResult::accepted()
            } else if let Some(reason) = dropped_skill(state, &p.skill) {
                proto::IntentResult::refused(reason)
            } else {
                let known = do_names(&state.policies.load(), &state.emotions);
                proto::IntentResult::refused(if known.is_empty() {
                    "this robot has no skills configured".to_owned()
                } else {
                    format!(
                        "no skill named {:?}; this robot has {}",
                        p.skill,
                        known.join(", ")
                    )
                })
            };
            proto::Response::ok(Some(id), &result)
        }

        // A goal to walk to on planned footsteps. Refused for what this side can know, like a
        // skill; a goal out of FootstepNet's trained range (±1 m starts and goals) is refused
        // rather than planned into the unknown.
        proto::Call::RobotFootstepGoal(g) => {
            let result = match footstep_refusal(state, intents) {
                Some(refused) => refused,
                None if !(g.x.is_finite() && g.y.is_finite() && g.yaw.is_finite()) => {
                    proto::IntentResult::refused("the goal is not a number")
                }
                // In the robot's frame the goal's norm is its distance. In the odometry's world
                // it is measured from where the odometry has the trunk — a few centimetres from
                // the stance centre the loop measures from, hence the margin; the loop's answer
                // is the one that counts (`Footsteps::start_goal`).
                None if footstep_goal_distance(state, g) > footsteps::GOAL_MAX_M + 0.05 => {
                    proto::IntentResult::refused(format!(
                        "the goal is {:.2} m from the robot; FootstepNet plans up to {} m",
                        footstep_goal_distance(state, g),
                        footsteps::GOAL_MAX_M
                    ))
                }
                None => {
                    intents.request_footstep_goal(*g);
                    proto::IntentResult::accepted()
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // A footstep pattern for the bench: the same refusals, and a pattern too long to be a
        // sheet of paper.
        proto::Call::RobotFootsteps(p) => {
            let result = match footstep_refusal(state, intents) {
                Some(refused) => refused,
                None if p.steps.is_empty() || p.steps.len() > 64 => proto::IntentResult::refused(
                    format!("{} steps; a pattern has 1 to 64", p.steps.len()),
                ),
                None if !p
                    .steps
                    .iter()
                    .all(|s| s.x.is_finite() && s.y.is_finite() && s.yaw.is_finite()) =>
                {
                    proto::IntentResult::refused("a step is not a number")
                }
                // A mark more than a step from the one before it: said here, by number, and
                // not left to be clipped into a pattern that is no longer the one on the floor.
                None => match footsteps::pattern_refusal(
                    &p.steps
                        .iter()
                        .map(|s| ([s.x, s.y, s.yaw], footstep_foot(s.foot)))
                        .collect::<Vec<_>>(),
                    duck_footstep_control::FEET_SPACING,
                ) {
                    Some(reason) => proto::IntentResult::refused(reason),
                    None => {
                        intents.request_footsteps(p.steps.clone());
                        proto::IntentResult::accepted()
                    }
                },
            };
            proto::Response::ok(Some(id), &result)
        }

        // Never refused: with nothing walking there is nothing to stop, and that is not an error
        // to whoever is reaching for the way out.
        proto::Call::RobotFootstepStop => {
            intents.request_footstep_stop();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Picking the theremin up, or putting it down. Refused here for what this side can
        // already know — no voice, no depth frames, the feature switched off — and *not* for
        // circumstance: the loop puts the instrument down by itself when the robot starts
        // walking or goes over, which is a thing that happens after the answer.
        //
        // Note what the answer does not promise: arming. That takes about half a second of
        // depth frames, because the theremin's zero is whatever is in front of the duck at
        // that moment, and one frame is not a background. Whether it took, and the one
        // refusal a player will actually hit — a hand already in front of the beak — arrive
        // in `robot.state`'s theremin block.
        proto::Call::RobotTheremin(p) => {
            let result = if !state.has_voice {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some("this robot has no voice to play a theremin in".to_owned()),
                }
            } else if p.active && !state.theremin_allowed {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "the theremin is off by default — turn `[theremin] enabled` on with \
                         `robotctl configure`, which offers the robotd restart it needs"
                            .to_owned(),
                    ),
                }
            } else if p.active && !state.theremin_ready.load(Ordering::Relaxed) {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "no depth frames — the ToF sensor is not delivering (is tofd running?)"
                            .to_owned(),
                    ),
                }
            } else {
                intents.request_theremin(p.active);
                proto::ThereminResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Laser tracking on or off. Nothing to refuse at the door: whether `mediad` answers is a
        // circumstance that changes under a running daemon, and the reader says what it is
        // waiting for in `robot.state`'s laser block rather than here.
        proto::Call::RobotLaserTrack(p) => {
            intents.request_laser(p.active);
            // One chaser at a time: a dot and a ball would fight over the legs.
            if p.active {
                intents.set_soccer(false, false);
            }
            proto::Response::ok(Some(id), &proto::LaserTrackResult::default())
        }

        // Where the object on the floor is, for the next few seconds. Refused only for a head
        // mode that does not exist; whether `mediad` answers and whether the model is installed
        // are circumstances, and the object block in `robot.state` says which.
        proto::Call::RobotObject(p) => {
            let result = match p.head.as_deref() {
                Some(mode) if object::HeadMode::parse(mode).is_none() => proto::IntentResult {
                    accepted: false,
                    reason: Some(format!(
                        "no head mode {mode:?}: {}",
                        proto::OBJECT_HEAD_MODES.join(", ")
                    )),
                },
                _ if p.truth_m.is_some_and(|t| t.iter().any(|v| !v.is_finite())) => {
                    proto::IntentResult {
                        accepted: false,
                        reason: Some("truth_m must be two numbers, metres".to_owned()),
                    }
                }
                _ => {
                    intents.request_object(p.clone());
                    proto::IntentResult::accepted()
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Somebody's for a while. What the robot plays at by itself ends once, at the start; a
        // skill under way finishes, and soccer by hand is a pad's. `autod` reads the rest in
        // `robot.state`.
        proto::Call::RobotReserve(p) => {
            let hold = std::time::Duration::from_millis(p.hold_ms.min(60_000));
            if intents.reserve(&p.by, hold) {
                tracing::warn!(by = %p.by, "the robot is reserved");
                intents.request_laser(false);
                if intents.soccer().autonomous {
                    intents.set_soccer(false, false);
                }
                intents.request_fetch(intents::FetchRequest::Stop);
                intents.stop();
            } else if hold.is_zero() {
                tracing::warn!(by = %p.by, "the robot is given back");
            }
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Fetch the object, or stop fetching. A stop is always taken. A start is refused for
        // everything this side can know is missing — the loop then only has circumstances left
        // to abort on, and each of those is a reason in the fetch block of `robot.state`.
        proto::Call::RobotFetch(p) => {
            let result = if p.stop {
                intents.request_fetch(intents::FetchRequest::Stop);
                proto::IntentResult::accepted()
            } else {
                match fetch_refusal(state, intents) {
                    Err(reason) => proto::IntentResult::refused(reason),
                    Ok(params) => {
                        intents.request_fetch(intents::FetchRequest::Start(Box::new(params)));
                        proto::IntentResult::accepted()
                    }
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Soccer mode, and autonomous soccer on it. Nothing to refuse at the door, for the
        // laser's reason: whether `mediad` answers is a circumstance, and the soccer block in
        // `robot.state` says what it is waiting for. Laser tracking goes off, as above.
        proto::Call::RobotSoccer(p) => {
            if p.active {
                intents.request_laser(false);
            }
            intents.set_soccer(p.active, p.autonomous);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // The duck on its own. A switch `autod` reads in `robot.state`; it moves nothing here, so
        // there is nothing to refuse. Whether `autod` is running is `systemctl`'s to say.
        //
        // Switched off, the laser and a ball game the duck may have been playing go off here, not
        // only in `autod`: an `autod` that is down, or restarting, when the switch goes off would
        // otherwise leave the camera looking for a dot and the legs following it, on a robot
        // somebody just switched back to being theirs. Soccer by hand is left alone — it is a pad's.
        proto::Call::RobotAutonomous(p) => {
            // Not on wheels, for now: the duck on its own was built for walking — its get-up
            // watcher, its moves and its games — and has not been tried on a roller. The mode it
            // is about to be in counts: the `autonomous_mode` tag switches to walk and then asks,
            // before the loop has made the switch. A switch to roller turns it off (`games_off`).
            let mode = intents
                .pending_mode_switch()
                .unwrap_or_else(|| state.mode.load(Ordering::Relaxed));
            if p.active && mode_of(mode) == Mode::Roller {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult::refused(ROLLER_NOT_AUTONOMOUS),
                );
            }
            if intents.autonomous() && !p.active {
                intents.request_laser(false);
                if intents.soccer().autonomous {
                    intents.set_soccer(false, false);
                }
            }
            if intents.autonomous() != p.active {
                tracing::warn!(on = p.active, "the duck on its own switched");
            }
            intents.set_autonomous(p.active);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // A sound is queued for the loop's next tick. Never refused for *circumstance* —
        // unlike a skill it moves nothing, and a chirp out of a fallen robot is
        // diagnostics, not danger — but refused when this robot has no voice at all, the
        // same way `robot.do` refuses a skill that was never configured.
        //
        // That refusal is the whole value of `robotctl quack`: its job is to tell you which
        // duck you are talking to, and an accepted-then-silent quack inverts the answer —
        // you hear nothing, conclude you are on the wrong duck, and go looking.
        proto::Call::RobotSound(p) => {
            let result = if state.has_voice {
                intents.request_sound(*p);
                proto::IntentResult::accepted()
            } else {
                proto::IntentResult::refused(
                    "this robot has no voice: audio is disabled, or its bank is empty \
                     (run `sounds ensure-bank`)",
                )
            };
            proto::Response::ok(Some(id), &result)
        }

        // The task that owns the LED switches it; this only records what was asked and wakes it.
        proto::Call::RobotFlashlight(p) => {
            let result = if state.has_flashlight {
                let current = state.flashlight.load(Ordering::Relaxed);
                let after = leds::flashlight_after(current, p);
                if after != 0 {
                    state
                        .flashlight_level
                        .store(leds::flashlight_level(p), Ordering::Relaxed);
                }
                state.flashlight.store(after, Ordering::Relaxed);
                state.leds_changed.notify_one();
                proto::IntentResult::accepted()
            } else {
                proto::IntentResult::refused("this board has no flashlight")
            };
            proto::Response::ok(Some(id), &result)
        }

        // Sit, then power the machine off. Never refused for being inconvenient — a robot
        // that cannot sit (no sitstand policy, not driving) cuts torque and powers off
        // directly, which is still what was asked for.
        proto::Call::RobotShutdown => {
            intents.request_shutdown();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Switch drive mode. Refused here for the two things this side knows: a mode nobody has
        // heard of, and a robot with no policy to switch between — the loop arbitrates the rest.
        //
        // "Already in that mode" is an acceptance rather than a refusal: the caller asked for a
        // state and that state is what they get, and a pad held a beat too long should not report
        // an error.
        proto::Call::RobotSetMode(p) => {
            let target = match p.mode.as_str() {
                "walk" => Some(Mode::Walk),
                "roller" => Some(Mode::Roller),
                _ => None,
            };
            let result = match target {
                None => proto::IntentResult::refused("mode must be \"walk\" or \"roller\""),
                Some(_) if state.policies.load().walk.is_none() => proto::IntentResult::refused(
                    "no policy on this robot, so there is nothing to switch between",
                ),
                Some(mode) => {
                    // The games off with a real switch, as the mode tag has always done, so that
                    // the new mode does not start by chasing an old dot or ball on the other
                    // policy — whoever asked: the app, `robotctl`, the tag. Here rather than in
                    // the loop, because a caller that switches a game on right after (the
                    // `laser_mode` tag on a roller robot) must find the switch already made.
                    // Not for the mode it is already in: that is a no-op, and stays one.
                    if mode != mode_of(state.mode.load(Ordering::Relaxed)) {
                        games_off(intents);
                    }
                    intents.request_mode_switch(mode_code(mode));
                    state.vetbook.bump(proto::vetbook::key::GAIT_CHANGES, 1.0);
                    proto::IntentResult::accepted()
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // What each slot is running, from where, and why it is not running what was asked. Served
        // from the snapshot the control loop publishes, so it answers during startup too rather
        // than racing the first load.
        // The geometry the mapping fields of `robot.state` are stated in. Constant for the
        // life of the process, read from the same asset the FK runs on.
        proto::Call::RobotModel => proto::Response::ok(Some(id), &mapping::model()),

        // The vet book, as of the loop's last handoff — at most a second behind.
        proto::Call::RobotVetbook => proto::Response::ok(Some(id), &state.vetbook.snapshot()),
        // Another daemon's counts: photos, laser sweep. Accepted and merged, never refused — a
        // name the cards do not know yet is kept until one does.
        proto::Call::RobotVetbookTally(p) => {
            state.vetbook.tally(p);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }
        // Not gated on `[chorale] accept`: what a robot *could* sing is worth knowing before
        // deciding to let it.
        proto::Call::RobotChoralePieces => proto::Response::ok(
            Some(id),
            &proto::ChoralePieces {
                pieces: chorale::pieces(),
            },
        ),

        proto::Call::RobotVolume => match volume_now(&state.config_path) {
            Ok(result) => proto::Response::ok(Some(id), &result),
            Err(e) => {
                proto::Response::err(Some(id), proto::Error::new(proto::code::INTERNAL_ERROR, e))
            }
        },
        proto::Call::RobotSetVolume(p) => match set_volume_request(p, &state.config_path) {
            Ok(result) => proto::Response::ok(Some(id), &result),
            Err(e) => {
                proto::Response::err(Some(id), proto::Error::new(proto::code::INVALID_PARAMS, e))
            }
        },
        proto::Call::RobotVetbookNote(p) => {
            let result = match state.vetbook.note(&p.text) {
                Ok(()) => proto::IntentResult::accepted(),
                Err(e) => proto::IntentResult::refused(e),
            };
            proto::Response::ok(Some(id), &result)
        }

        proto::Call::RobotPolicies => proto::Response::ok(
            Some(id),
            &proto::PoliciesResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
                enabled: state.policy_enabled,
                slots: state.policy_slots.load().as_ref().clone(),
                skills: state.policies.load().skills.clone(),
                // The same flag `robot.do` refuses on, so a client can wait for it rather than
                // be told no and guess whether asking again would help.
                homed: Some(state.homed.load(Ordering::Relaxed)),
                sitting: Some(seat_of(state).is_sitting()),
                change_error: state
                    .policy_change_error
                    .load_full()
                    .map(|e| e.as_ref().clone()),
            },
        ),

        // What each pad button runs. `robotd` answers rather than `configd`, which owns the rest
        // of `pad.*`, because this is the daemon that knows which skills exist — see the routing
        // comment on `Call::PadBindings`.
        proto::Call::PadBindings => {
            proto::Response::ok(Some(id), &pad_bindings_report(&state.config_path, state))
        }

        proto::Call::PadBind(p) => proto::Response::ok(Some(id), &bind_pad_request(p, state)),

        proto::Call::RobotSkills => proto::Response::ok(Some(id), &skills_report(state)),

        proto::Call::RobotSetSkill(p) => {
            proto::Response::ok(Some(id), &set_skill_request(p, state, intents))
        }

        proto::Call::RobotRemoveSkill(p) => {
            proto::Response::ok(Some(id), &remove_skill_request(p, state, intents))
        }

        proto::Call::RobotLoadPolicy(p) => {
            let result = load_policy_request(p, state, intents);
            if result.accepted {
                state.vetbook.bump(proto::vetbook::key::GAIT_CHANGES, 1.0);
            }
            proto::Response::ok(Some(id), &result)
        }

        // Re-read every slot, whatever the paths say.
        //
        // The one case `robot.loadPolicy` cannot serve, and not for want of trying: installing a
        // newer official set swaps `/opt/robot/policies/current` underneath the slots, so every
        // path still resolves to the same string and `already_loaded` correctly concludes there
        // is nothing to do. It is right about the paths and wrong about the bytes. This is how
        // whatever moved the symlink says so.
        //
        // No short-circuit for the same reason: "already loaded" is the answer this exists to
        // disbelieve.
        proto::Call::RobotReloadPolicies => {
            let result = if !state.policy_enabled {
                proto::IntentResult::refused(
                    "policies are disabled on this robot; set [policy] enabled = true first",
                )
            } else {
                intents.request_policy_change(intents::PolicyChange::Reload);
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        proto::Call::RobotMode => proto::Response::ok(
            Some(id),
            &proto::ModeResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
                soccer: Some(intents.soccer()).filter(|s| s.active),
                autonomous: intents.autonomous(),
                laser: state.laser_on.load(Ordering::Relaxed),
                theremin: state.theremin_on.load(Ordering::Relaxed),
                flashlight: state.flashlight.load(Ordering::Relaxed) != 0,
            },
        ),

        // Handled by the caller, which owns the connection; answering here keeps the
        // request/response pairing in one place.
        // The acknowledgement carries the policy identity: it is constant for the life of the
        // process, so sending it once here costs nothing, where putting it on every frame
        // would allocate two strings per tick on the control thread.
        // Start or stop looking for other ducks. Refused for what this side can know: no voice to
        // sing with, and — the one that matters — a robot whose config has not opted in. A chorale
        // moves the mouth and the head, so an un-opted-in robot does not merely decline, it never
        // goes on the air at all.
        proto::Call::RobotChorale(p) => {
            let sing = state.chorale_sing.unwrap_or_else(|| intents.autonomous());
            let result = if p.active && !state.chorale_accepted && !sing {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(
                        "this robot has not opted in to singing with others (`[chorale] accept` \
                         in robotd.toml, or `[social] sing` while it is on its own)"
                            .to_owned(),
                    ),
                }
            } else if !state.has_voice {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some("this robot has no voice to sing with".to_owned()),
                }
            } else if let Some(id) = p.piece.filter(|id| {
                // What is on disk *now*: the pin most often names a piece downloaded a moment ago.
                chorale::refresh_library(true);
                !chorale::known_piece(*id)
            }) {
                // Refused at the door with the catalogue, rather than accepted into the coin:
                // a pin that silently did not pin is exactly the confusion it exists to end.
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(format!(
                        "piece {id} is not on this robot — it has {}",
                        chorale::piece_catalogue()
                    )),
                }
            } else {
                intents.request_chorale(p.active, p.piece);
                proto::ChoraleResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // `btd` subscribing to what to advertise. The stream itself is set up by the caller; this
        // only acknowledges, and is deliberately not refused for a robot that has not opted in —
        // `btd` may subscribe at boot and the answer can change without it reconnecting.
        proto::Call::ChoraleSubscribe => proto::Response::ok(
            Some(id),
            &proto::ChoraleResult {
                accepted: true,
                reason: None,
            },
        ),

        proto::Call::RobotSubscribe(_) => {
            let policies = state.policies.load();
            proto::Response::ok(
                Some(id),
                &proto::SubscribeResult {
                    accepted: true,
                    walk: policies.walk.clone(),
                    stand: policies.stand.clone(),
                    sitstand: policies.sitstand.clone(),
                    ground_pick: policies.ground_pick.clone(),
                    // The emotions too: this list is the names `robot.do` answers to, and it is
                    // what `robotctl pad bind` checks a name against.
                    skills: policies
                        .skills
                        .iter()
                        .cloned()
                        .chain(state.emotions.names().map(str::to_owned))
                        .collect(),
                    unavailable: state.policy_error.load_full().map_or_else(
                        || {
                            policies.walk.is_none().then(|| {
                                "no policy configured; holding the startup pose".to_owned()
                            })
                        },
                        |e| Some(format!("policy would not load: {e}")),
                    ),
                },
            )
        }

        proto::Call::RobotStop => {
            intents.stop();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // A refusal here is a normal answer with a reason, not an error: the client asked
        // something reasonable and the daemon declined. Gravity is never one of those
        // reasons — see below.
        proto::Call::RobotEnable(p) => {
            // `toggle` flips the robot's own state — the pad's Start. Evaluated here, not
            // in the client, because a client-side belief drifts (relax, shutdown, either
            // side restarting) and a stale one turns Start into a no-op every other press.
            let on = if p.toggle { !intents.enabled() } else { p.on };
            // Never refused for being down. Start on a robot lying on the floor is exactly
            // how someone asks it to stand back up, and it brings the robot up and hands it
            // to the standing policy like any other enable.
            let result = {
                intents.set_enabled(on);
                // No init here: stopping is what returns the robot to its home pose (the
                // loop commands it directly on the disable — the prototype's "returning
                // to default pose"), so the next start already begins from home. From
                // limp, the enable-triggered bring-up still ramps torque on as ever.
                proto::IntentResult {
                    accepted: true,
                    reason: Some(
                        if on {
                            "enabled — driving"
                        } else {
                            "disabled — returning to the home pose"
                        }
                        .to_owned(),
                    ),
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Power to the joints, which is the pair `robot.enable` is not: enabling asks the *policy*
        // to drive and brings a limp robot up on the way, while these two are the decision itself.
        //
        // Both only *ask*. The control loop owns the only `RobotIo` handle, so nothing here touches
        // the bus — which is also why `robotd init` needs the daemon stopped and these do not.
        proto::Call::RobotInit => {
            // Never refused for gravity: init works whatever the robot is lying on, which
            // is the prototype's behaviour and what a bench actually needs.
            let result = {
                intents.request_init();
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        // Never refused. Going limp is always safe *for the robot* — it is the people around it who
        // need to know, which is why `robotctl` asks for `--yes` and BLE cannot reach this at all.
        proto::Call::RobotRelax => {
            intents.request_relax();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Never refused, like the shutdown it is the first half of: the loop decides whether the
        // robot can sit first or is rebooted where it is.
        proto::Call::RobotRest => {
            intents.request_rest();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Never refused: a robot with a tripped servo is exactly the one that needs it.
        proto::Call::RobotRebootMotors(p) => {
            intents.request_reboot_motors(p.ids.clone());
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        proto::Call::RobotHealth => proto::Response::ok(Some(id), &state.health()),
        proto::Call::RobotSafeToRestart => proto::Response::ok(Some(id), &state.safe_to_restart()),
        proto::Call::RobotModelApi => proto::Response::ok(
            Some(id),
            &proto::ModelApiResult {
                model_api: MODEL_API,
            },
        ),
        proto::Call::Hello(_) => proto::Response::ok(
            Some(id),
            &proto::HelloResult {
                api_version: proto::API_VERSION,
                daemon_version: proto::semver::Version::parse(env!("CARGO_PKG_VERSION")).ok(),
                revision: proto::build_info!().revision.map(str::to_owned),
            },
        ),
        // `update.*` is `updaterd`'s namespace. A client reaching here aimed at the wrong
        // socket, so say that rather than report a generic failure.
        other => proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::METHOD_NOT_FOUND,
                format!("{} is not served by robotd", other.method()),
            ),
        ),
    }
}

async fn write_line<T: serde::Serialize>(
    out: &mut tokio::net::unix::OwnedWriteHalf,
    message: &T,
) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(message)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
    line.push(b'\n');
    out.write_all(&line).await?;
    out.flush().await
}

/// Resolve on SIGTERM (systemd stop) or SIGINT (Ctrl-C).
async fn shutdown() {
    use tokio::signal::unix::{SignalKind, signal};
    let mut term = match signal(SignalKind::terminate()) {
        Ok(s) => s,
        Err(e) => {
            tracing::warn!(error = %e, "cannot listen for SIGTERM");
            return std::future::pending().await;
        }
    };
    let mut int = match signal(SignalKind::interrupt()) {
        Ok(s) => s,
        Err(_) => return std::future::pending().await,
    };
    tokio::select! {
        _ = term.recv() => {}
        _ = int.recv() => {}
    }
}

/// What `robot.state` carries for a mapper, and what `robot.model` answers: sensor poses from
/// the head FK, and the static geometry they are stated in. One place, the `kinematics` crate,
/// so a laptop or a server that pairs a picture with a pose asks rather than transcribes.
mod mapping {
    use std::sync::LazyLock;

    use duck_ipc_proto as proto;

    static FK: LazyLock<kinematics::head::HeadFk> = LazyLock::new(kinematics::head::HeadFk::alpha);
    static TOF: LazyLock<kinematics::tof::Reprojector> =
        LazyLock::new(kinematics::tof::Reprojector::alpha);

    /// The head joints, in [`kinematics::head::HeadFk`]'s order, out of a full joint vector.
    const HEAD: [&str; 4] = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"];

    pub fn head_joints_of(positions: &[f64]) -> [f64; 4] {
        let mut out = [0.0; 4];
        for (slot, name) in out.iter_mut().zip(HEAD) {
            if let Some(i) = proto::JOINT_NAMES.iter().position(|n| *n == name) {
                *slot = positions.get(i).copied().unwrap_or(0.0);
            }
        }
        out
    }

    fn pose(p: kinematics::Pose) -> proto::PoseState {
        proto::PoseState {
            pos: p.pos,
            quat: p.quat.wxyz(),
        }
    }

    /// Every body's pose in the trunk frame, in [`Model::body_names`] order, from the full measured
    /// joint vector — the whole skeleton for a viewer. The model's joint order is the MJCF's, not
    /// the wire's, so the angles are gathered by name from [`proto::JOINT_NAMES`]-ordered positions.
    pub fn skeleton_at(positions: &[f64]) -> Vec<proto::PoseState> {
        let model = kinematics::Model::alpha();
        let angles: Vec<f64> = model
            .joint_names()
            .map(|n| {
                proto::JOINT_NAMES
                    .iter()
                    .position(|w| *w == n)
                    .and_then(|i| positions.get(i).copied())
                    .unwrap_or(0.0)
            })
            .collect();
        model.body_poses(&angles).into_iter().map(pose).collect()
    }

    fn skeleton_links() -> Vec<proto::SkeletonLink> {
        let model = kinematics::Model::alpha();
        let parents = model.body_parents();
        model
            .body_names()
            .enumerate()
            .map(|(i, name)| proto::SkeletonLink {
                name: name.to_owned(),
                parent: parents[i],
            })
            .collect()
    }

    pub fn frames_at(head: [f64; 4]) -> proto::FramesState {
        proto::FramesState {
            camera: pose(FK.camera_in_trunk_cv2(head)),
            tof: pose(FK.tof_in_trunk(head)),
            head_imu: FK.head_imu_in_trunk(head).map(pose),
        }
    }

    pub fn model() -> proto::ModelResult {
        let model = kinematics::Model::alpha();
        proto::ModelResult {
            asset: "dvt".to_owned(),
            trunk_height_m: model.trunk_height_m(),
            joint_names: proto::JOINT_NAMES.iter().map(|s| (*s).to_owned()).collect(),
            head_joints: HEAD.iter().map(|s| (*s).to_owned()).collect(),
            tof_beams: TOF.beams().to_vec(),
            tof_fov_deg: kinematics::tof::FOV_DEG,
            frames_at_zero: frames_at([0.0; 4]),
            skeleton: skeleton_links(),
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn head_joints_come_out_of_the_wire_order() {
            let mut joints = [0.0; 15];
            joints[5] = 0.1;
            joints[6] = 0.2;
            joints[7] = 0.3;
            joints[8] = 0.4;
            assert_eq!(head_joints_of(&joints), [0.1, 0.2, 0.3, 0.4]);
        }

        #[test]
        fn the_model_says_what_the_frames_are_stated_in() {
            let m = model();
            assert_eq!(m.tof_beams.len(), 64);
            assert_eq!(m.joint_names.len(), 15);
            assert!(m.trunk_height_m > 0.05 && m.trunk_height_m < 0.3);
            // Camera and ToF are parallel, a couple of centimetres apart.
            let f = m.frames_at_zero;
            let d: f64 = (0..3)
                .map(|i| (f.camera.pos[i] - f.tof.pos[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            assert!(d > 0.01 && d < 0.05, "camera-tof distance {d}");
        }

        #[test]
        fn the_skeleton_topology_and_poses_line_up() {
            let links = model().skeleton;
            assert!(!links.is_empty(), "a skeleton is served");
            assert_eq!(links[0].parent, None, "the root has no parent");
            assert!(
                links[1..].iter().all(|l| l.parent.is_some()),
                "every other link has a parent"
            );
            // A pose per link, in the same order, and every parent precedes its child.
            let poses = skeleton_at(&[0.0; 15]);
            assert_eq!(poses.len(), links.len(), "one pose per link");
            assert!(
                links
                    .iter()
                    .enumerate()
                    .all(|(i, l)| l.parent.is_none_or(|p| p < i))
            );
        }

        #[test]
        fn the_skeleton_moves_with_a_leg_joint() {
            let mut bent = [0.0; 15];
            let knee = proto::JOINT_NAMES
                .iter()
                .position(|n| n.contains("knee"))
                .expect("a knee joint");
            bent[knee] = 0.8;
            // Bending a knee moves some body, but never the root (trunk_base sits at identity).
            let rest = skeleton_at(&[0.0; 15]);
            let moved = skeleton_at(&bent);
            assert_eq!(rest[0].pos, moved[0].pos, "the root does not move");
            assert!(
                rest.iter().zip(&moved).any(|(a, b)| a.pos != b.pos),
                "a leg body moved"
            );
        }

        #[test]
        fn frames_move_with_the_head() {
            let a = frames_at([0.0; 4]).camera.pos;
            let b = frames_at([0.0, 0.0, 1.0, 0.0]).camera.pos;
            assert!(a != b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Full forward to full back on the roller's 1 m/s² limit: never faster than the slope, and
    /// there in the 1.1 s that 1.1 m/s takes at it, plus the EMA's own tail for the last few
    /// hundredths — where the bare EMA got there in a quarter of a second and the robot fell over.
    #[test]
    fn an_acceleration_limit_turns_a_reversal_into_a_ramp() {
        let dt = 0.02;
        let mut v = 0.6;
        let mut ticks = 0;
        while (v - -0.5f64).abs() > 1e-3 {
            let before = v;
            ramp(&mut v, -0.5, 0.2, Some(1.0), dt);
            assert!((before - v) <= 1.0 * dt + 1e-12, "faster than the slope");
            ticks += 1;
            assert!(ticks < 500, "never got there");
        }
        let seconds = f64::from(ticks) * dt;
        assert!((1.1..1.6).contains(&seconds), "{seconds} s");
    }

    /// Without a limit it is the EMA, bit for bit: walking must not move by a hair.
    #[test]
    fn without_a_limit_the_ramp_is_the_ema() {
        let (mut a, mut b) = (0.6, 0.6);
        for _ in 0..50 {
            slew(&mut a, -0.5, 0.2);
            ramp(&mut b, -0.5, 0.2, None, 0.02);
            assert_eq!(a.to_bits(), b.to_bits());
        }
    }

    /// A small stick move stays the EMA under the limit, and a bad target is still dropped.
    #[test]
    fn the_limit_only_bites_on_a_large_jump() {
        let (mut a, mut b) = (0.0, 0.0);
        slew(&mut a, 0.05, 0.2);
        ramp(&mut b, 0.05, 0.2, Some(1.0), 0.02);
        assert_eq!(a, b, "0.01 m/s in a tick is under 0.02");

        let mut v = 0.3;
        ramp(&mut v, f64::INFINITY, 0.2, Some(1.0), 0.02);
        assert_eq!(v, 0.3);
    }

    /// A `RobotState` over a real config file, for the two calls that write one.
    fn state_over(text: &str) -> (tempfile::TempDir, Arc<RobotState>) {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, text).expect("write");
        let params = Params::load(&path, true).expect("valid config");
        let state = Arc::new(RobotState::new(&params, &path, false, false));
        (dir, state)
    }

    /// **A new skill needs a duration and an existing one does not**, so a client may send one
    /// field. Without the fallback, changing a skill's command would silently reset its length.
    #[test]
    fn setting_a_skill_keeps_what_the_call_left_out() {
        let dir = tempfile::tempdir().expect("tempdir");
        let onnx = dir.path().join("bow.onnx");
        std::fs::write(&onnx, b"not really an onnx").expect("write");
        let (_cfg, state) = state_over("");
        let intents = Intents::default();

        // New, with no duration: refused, and it says why rather than guessing one.
        let bare = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(!bare.accepted);
        assert!(
            bare.reason.unwrap_or_default().contains("duration"),
            "the missing field is named"
        );

        let added = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(added.accepted, "{added:?}");

        // Now change only the command. The duration and the path must survive.
        let changed = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                command: Some([1.0, 0.0, 0.0]),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(changed.accepted, "{changed:?}");

        let written = params::Params::load(&state.config_path, false).expect("valid");
        let skill = written
            .policy
            .resolved_skills()
            .into_iter()
            .find(|s| s.name == "polite-bow")
            .expect("still there");
        assert_eq!(skill.duration, 4.0, "kept");
        assert_eq!(skill.command, [1.0, 0.0, 0.0], "changed");
        assert_eq!(skill.path.as_deref(), Some(onnx.as_path()), "kept");
    }

    /// **A path that is not there is refused now rather than reported degraded later.**
    /// The alternative is a robot that says it is unwell at every restart over a typo.
    #[test]
    fn a_skill_pointing_at_nothing_is_refused() {
        let (_cfg, state) = state_over("");
        let result = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some("/var/lib/robot/policies/nope.onnx".to_owned()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &Intents::default(),
        );
        assert!(!result.accepted);
        assert!(result.reason.unwrap_or_default().contains("no such file"));
    }

    /// The two the daemon drives itself may not become table entries: an entry answering to
    /// either would shadow it with a network fed an all-zero command it never trained on.
    #[test]
    fn a_skill_cannot_take_a_name_the_daemon_drives() {
        let (_cfg, state) = state_over("");
        for name in params::DAEMON_OWNED_SKILLS {
            let result = set_skill_request(
                &proto::SkillParams {
                    name: name.to_owned(),
                    duration: Some(4.0),
                    ..Default::default()
                },
                &state,
                &Intents::default(),
            );
            assert!(!result.accepted, "{name} was accepted");
        }
    }

    /// **`robot.skills` lists the built-ins separately**, because they are not table entries and
    /// a client that only read the table would conclude they do not exist.
    #[test]
    fn the_skills_report_names_the_daemon_driven_ones_apart() {
        let (_cfg, state) = state_over("");
        let report = skills_report(&state);

        assert!(
            report.skills.iter().any(|s| s.name == "roulade"),
            "the table has the configurable ones"
        );
        assert!(
            report.skills.iter().all(|s| !s.overridden),
            "nothing is overridden on a bare config"
        );
        assert!(
            !report.skills.iter().any(|s| s.name == "ground_pick"),
            "the scripted one is not a table entry"
        );
    }

    /// Removing something that was never configured is not a failure — asking twice must not
    /// look like one — and a skill the release ships comes back rather than vanishing.
    #[test]
    fn removing_a_skill_that_is_not_configured_says_so() {
        let (_cfg, state) = state_over("");
        let result = remove_skill_request(
            &proto::SkillNameParams {
                name: "polite-bow".to_owned(),
            },
            &state,
            &Intents::default(),
        );
        assert!(result.accepted, "not an error");
        assert!(result.reason.unwrap_or_default().contains("no configured"));
    }

    /// **A binding naming a skill this robot does not have is reported, not silently kept.**
    ///
    /// Pressing the button is otherwise the only way to find out, and a button that does nothing
    /// reads as a broken robot rather than a stale config. The skill somebody removed is the
    /// realistic way to arrive here, not a typo.
    #[test]
    fn a_binding_for_a_missing_skill_is_named() {
        let (_dir, state) = state_over("[pad]\nx = \"polite-bow\"\n");
        let report = pad_bindings_report(&state.config_path, &state);

        let x = report
            .bindings
            .iter()
            .find(|b| b.button == "x")
            .expect("x is bindable");
        assert_eq!(x.skill, "polite-bow");
        assert!(x.overridden, "it is not the default");
        assert!(
            x.error
                .as_deref()
                .unwrap_or_default()
                .contains("polite-bow"),
            "the name is in the reason: {:?}",
            x.error
        );

        // A button nobody touched is neither overridden nor in error.
        let a = report
            .bindings
            .iter()
            .find(|b| b.button == "a")
            .expect("a is bindable");
        assert!(!a.overridden);
        assert_eq!(a.error, None);
    }

    /// **`policies.skills` is not the list of names `robot.do` answers to**, and validating
    /// against it rejects two of the skills the pad ships bound to. This is the test that caught
    /// it: `ground_pick` and `sit_toggle` have their own arm of the cascade rather than being
    /// config entries, so they are absent from `skills` while being perfectly good asks.
    #[test]
    fn the_daemon_driven_skills_count_as_skills() {
        let names = do_names(
            &PolicyNames {
                ground_pick: Some("alpha_ground_pick.onnx".to_owned()),
                sitstand: Some("alpha_sitstand.onnx".to_owned()),
                skills: vec!["roulade".to_owned()],
                ..Default::default()
            },
            &emotion::Library::default(),
        );
        assert_eq!(names, ["ground_pick", "sit_toggle", "play_dead", "roulade"]);

        // And a slot switched off takes its name away, because that robot really cannot sit.
        let without = do_names(
            &PolicyNames {
                ground_pick: None,
                sitstand: None,
                skills: vec!["roulade".to_owned()],
                ..Default::default()
            },
            &emotion::Library::default(),
        );
        assert_eq!(without, ["play_dead", "roulade"]);
    }

    /// **An unknown skill is refused with the list, before anything is written.**
    ///
    /// The whole reason this call is served by `robotd` rather than beside the rest of `pad.*` in
    /// `configd`: a refusal naming the real skills is worth much more than a dead button.
    #[test]
    fn binding_an_unknown_skill_is_refused_naming_the_real_ones() {
        let (_dir, state) = state_over("");
        let before = std::fs::read_to_string(state.config_path.clone()).expect("read");

        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some("nonsense".to_owned()),
            },
            &state,
        );

        assert!(!result.accepted, "{result:?}");
        let reason = result.reason.unwrap_or_default();
        assert!(reason.contains("nonsense"), "{reason}");
        assert!(
            reason.contains("roulade"),
            "names what it does have: {reason}"
        );
        assert_eq!(
            std::fs::read_to_string(&state.config_path).expect("read"),
            before,
            "nothing was written"
        );
    }

    /// A button this build does not have is refused with the ones it does, the same shape a bad
    /// policy slot is.
    #[test]
    fn binding_an_unknown_button_names_the_real_ones() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "triangle".to_owned(),
                skill: Some("roulade".to_owned()),
            },
            &state,
        );
        assert!(!result.accepted);
        let reason = result.reason.unwrap_or_default();
        assert!(
            reason.contains("triangle") && reason.contains("lb"),
            "{reason}"
        );
    }

    /// **An empty skill switches a button off; an absent one puts it back.** Two different
    /// wishes, and neither may be spelled the way the other is — the same three-state field
    /// `robot.loadPolicy` uses for a path.
    #[test]
    fn an_empty_skill_is_off_and_an_absent_one_is_the_default() {
        let (_dir, state) = state_over("");

        let off = bind_pad_request(
            &proto::PadBindParams {
                button: "b".to_owned(),
                skill: Some(String::new()),
            },
            &state,
        );
        assert!(off.accepted, "{off:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().b,
            "",
            "switched off"
        );

        let back = bind_pad_request(
            &proto::PadBindParams {
                button: "b".to_owned(),
                skill: None,
            },
            &state,
        );
        assert!(back.accepted, "{back:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().b,
            "ground_pick",
            "back to what the robot ships with"
        );
    }

    /// Asking for what is already there does no work and says so, like `policy reset` on an
    /// untouched slot. A write would be a file change with nothing behind it.
    #[test]
    fn binding_what_is_already_bound_writes_nothing() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "b".to_owned(),
                skill: Some("ground_pick".to_owned()),
            },
            &state,
        );
        assert!(result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("already"),
            "an acceptance that queued no work"
        );
    }

    /// The limp-fall pose ramp: starts where the robot landed, ends at the standing pose,
    /// and reports itself finished rather than pinning at the end — the state machine reads
    /// `None` as "hand back to the policy".
    #[test]
    fn the_limp_fall_pose_ramp_ends_at_the_standing_pose() {
        let landed = [0.7; NUM_JOINTS];
        let over = Duration::from_secs(1);
        let since = Instant::now();
        let posing = LimpFall::Posing {
            from: landed,
            since,
        };

        let start = posing.pose_target(since, over).expect("t = 0");
        assert_eq!(start, landed, "the ramp starts from where the robot landed");

        let half = posing
            .pose_target(since + over / 2, over)
            .expect("mid-ramp");
        for (i, value) in half.iter().enumerate() {
            let expected = landed[i] + (DEFAULT_POSITION[i] - landed[i]) * 0.5;
            assert!((value - expected).abs() < 1e-9);
        }

        assert!(
            posing.pose_target(since + over, over).is_none(),
            "a finished ramp is None, not the endpoint held forever"
        );
    }

    /// Only the posing phase has a ramp. Asking the limp phase for one must not hand back
    /// a target — that phase follows the joints down, it does not drive them anywhere.
    #[test]
    fn only_the_posing_phase_ramps() {
        let over = Duration::from_secs(1);
        let now = Instant::now();
        assert!(LimpFall::Idle.pose_target(now, over).is_none());
        assert!(
            LimpFall::Limp {
                since: now,
                landing: Landing::default(),
            }
            .pose_target(now, over)
            .is_none()
        );
    }

    /// The landing detector. The limp ends when the robot has been still for the full hold,
    /// not on the first quiet sample — a robot tumbling over passes through instants of
    /// near-zero rate on the way, and ending the limp on one of those is landing stiff
    /// after all.
    #[test]
    fn the_landing_needs_the_robot_to_stay_still() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        // Still, but not for long enough yet.
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        // One tumbling sample restarts the count from zero.
        assert!(!landing.observe(Some(4.0), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            landing.observe(Some(0.1), period, 1.0, held),
            "three ticks still"
        );
    }

    /// A tick with no fresh sample is not evidence of stillness. A robot nobody can read is
    /// not a robot anybody has seen stop moving, and a bad bus must not end the limp.
    #[test]
    fn a_blind_tick_is_not_a_landing() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            !landing.observe(None, period, 1.0, held),
            "blind, not still"
        );
        assert!(
            !landing.observe(Some(0.1), period, 1.0, held),
            "counting again"
        );
    }

    /// The stalled-stand-up watch: a robot that gets up passes once it has stood for the
    /// arming time, and one that stays tipped past the timeout is stuck.
    #[test]
    fn a_stand_up_passes_on_standing_and_stalls_on_the_timeout() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let timeout = Duration::from_secs(3);
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);

        // Lying on its back, then up: three upright ticks and it is standing.
        let mut w = StandUp::new(t0);
        assert_eq!(
            w.observe(Some(0.0), at(1_000), period, -0.9, held, timeout),
            StandUpVerdict::Waiting
        );
        for ms in [1_020, 1_040] {
            assert_eq!(
                w.observe(Some(-0.98), at(ms), period, -0.9, held, timeout),
                StandUpVerdict::Waiting
            );
        }
        assert_eq!(
            w.observe(Some(-0.98), at(1_060), period, -0.9, held, timeout),
            StandUpVerdict::Up
        );

        // Stuck half-way — rocking through vertical for a tick now and then is not standing.
        let mut w = StandUp::new(t0);
        assert_eq!(
            w.observe(Some(-0.95), at(2_000), period, -0.9, held, timeout),
            StandUpVerdict::Waiting
        );
        assert_eq!(
            w.observe(Some(-0.4), at(2_980), period, -0.9, held, timeout),
            StandUpVerdict::Waiting
        );
        assert_eq!(
            w.observe(Some(-0.4), at(3_000), period, -0.9, held, timeout),
            StandUpVerdict::Stuck
        );
    }

    /// The clock counts only the policy's own time: restarting it — the retry's pose ramp, a
    /// pause — gives the next hand-back the whole timeout, and a blind tick is not upright.
    #[test]
    fn a_restart_gives_the_stand_up_its_whole_time_again() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let timeout = Duration::from_secs(3);
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);

        let mut w = StandUp::new(t0);
        w.observe(Some(-0.98), at(2_000), period, -0.9, held, timeout);
        w.observe(Some(-0.98), at(2_020), period, -0.9, held, timeout);
        w.restart(at(2_900));
        assert_eq!(
            w.observe(None, at(3_500), period, -0.9, held, timeout),
            StandUpVerdict::Waiting,
            "timed from the restart, and the upright count went with it"
        );
        assert_eq!(
            w.observe(Some(-0.4), at(5_900), period, -0.9, held, timeout),
            StandUpVerdict::Stuck
        );
    }

    /// A parked robot goes back to the policy only once it is on its feet *and* still for the
    /// whole hold: lying there is not it, being carried upright is not it, and a blind tick
    /// restarts the count.
    #[test]
    fn a_parked_robot_resumes_only_standing_still_on_its_feet() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let observe = |p: &mut Parked, imu| p.observe(imu, period, -0.9, 1.0, held);
        let mut p = Parked::default();

        // Still on its back, as it was parked: never.
        for _ in 0..50 {
            assert!(!observe(&mut p, Some((0.1, 0.0))));
        }
        // Upright but swinging in somebody's hands: never.
        for _ in 0..50 {
            assert!(!observe(&mut p, Some((-0.98, 2.0))));
        }
        // Set down: two still ticks, a blind one, then the full three.
        assert!(!observe(&mut p, Some((-0.98, 0.2))));
        assert!(!observe(&mut p, Some((-0.98, 0.2))));
        assert!(!observe(&mut p, None), "blind, not standing");
        assert!(!observe(&mut p, Some((-0.98, 0.2))));
        assert!(!observe(&mut p, Some((-0.98, 0.2))));
        assert!(
            observe(&mut p, Some((-0.98, 0.2))),
            "on its feet and let go"
        );
    }

    /// Limp-fall ships ON, and it must refuse a fallen robot nothing.
    ///
    /// This is the contract that answers "I booted it face-down and pressed Start": enable
    /// and init are never refused for gravity, whatever the mode is set to.
    #[test]
    fn limp_fall_ships_on_and_refuses_nothing() {
        let params = Params::default();
        assert!(params.safety.limp_fall, "on by default");

        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        s.fallen.store(true, Ordering::Relaxed);

        let enabled: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotEnable(proto::EnableParams {
                on: true,
                toggle: false,
            }),
        )
        .result_as()
        .unwrap();
        assert!(
            enabled.accepted,
            "Start on a robot lying on the floor is how someone asks it to stand up"
        );
        assert!(intents.enabled());

        let init: proto::IntentResult = dispatch(&s, &intents, id(), &proto::Call::RobotInit)
            .result_as()
            .unwrap();
        assert!(init.accepted, "nor may init refuse for gravity");
    }

    /// The theremin ships **off**, and the refusal has to name the switch.
    ///
    /// The switch and a silent depth stream are different problems with the same symptom, and
    /// they used to share one message. Now that off is the default, that message would send
    /// every first-time player to inspect a `tofd` that is running perfectly.
    #[test]
    fn a_switched_off_theremin_names_the_switch_and_not_tofd() {
        let ask = |params: &Params| -> proto::ThereminResult {
            let mut s = RobotState::new(
                params,
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            );
            // A voice, which `RobotState::new` decides by looking for wavs on disk: a test
            // machine has no bank, and without this every answer here is "no voice to play in".
            s.has_voice = true;
            dispatch(
                &s,
                &Arc::new(Intents::new()),
                proto::Id::Number(1),
                &proto::Call::RobotTheremin(proto::ThereminParams { active: true }),
            )
            .result_as()
            .expect("a theremin answer")
        };

        let params = Params::default();
        assert!(!params.theremin.enabled, "the theremin ships off");
        let refused = ask(&params);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("[theremin] enabled"), "{reason}");
        assert!(!reason.contains("tofd"), "not tofd's fault: {reason}");

        // Switched on, and the honest complaint becomes the one about depth — `theremin_ready`
        // is published by the loop, which is not running under a dispatch test.
        let mut on = Params::default();
        on.theremin.enabled = true;
        let refused = ask(&on);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("tofd"), "{reason}");
    }

    fn state() -> RobotState {
        RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        )
    }

    /// **Footstep networks that arrive after the controller was built are loaded, not ignored
    /// until a restart** — the trap of switching footstep control on before they were fetched.
    /// A refused goal that finds them on disk asks the loop for one reload and says they are
    /// loading; asking again does not queue another, and neither does the same pair once the
    /// reload has had its time — that pair did not load, and the answer points at the journal.
    /// A new pair (a refresh) is asked for again.
    #[test]
    fn footstep_networks_that_arrive_later_are_reloaded_onto() {
        let dir = tempfile::tempdir().unwrap();
        let (policy, planner) = (dir.path().join("f.onnx"), dir.path().join("p.onnx"));
        let config = dir.path().join("robotd.toml");
        std::fs::write(
            &config,
            format!(
                "[policy]\nfootsteps = {:?}\nfootstep_planner = {:?}\n",
                policy.display().to_string(),
                planner.display().to_string()
            ),
        )
        .unwrap();
        let params = Params::load(&config, false).unwrap();
        assert!(params.policy.footstep_control, "on by default");
        let state = RobotState::new(&params, &config, false, false);
        state.homed.store(true, Ordering::Relaxed);
        let intents = Intents::new();
        intents.set_enabled(true);
        let goal = proto::Call::RobotFootstepGoal(proto::FootstepGoalParams {
            x: 0.3,
            y: 0.0,
            yaw: 0.0,
            foot: None,
            odom: false,
        });
        let reason = || {
            dispatch(&state, &intents, proto::Id::Number(1), &goal)
                .result_as::<proto::IntentResult>()
                .unwrap()
                .reason
                .unwrap()
        };

        assert!(reason().contains("footstep_control"));
        assert!(intents.take_policy_change().is_none(), "nothing there yet");

        std::fs::write(&policy, b"policy").unwrap();
        assert!(
            reason().contains("footstep_control"),
            "half a pair is no pair"
        );
        std::fs::write(&planner, b"planner").unwrap();
        assert!(reason().contains("arrived"));
        assert!(matches!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Reload)
        ));
        assert!(reason().contains("arrived"), "still loading");
        assert!(intents.take_policy_change().is_none(), "asked once");

        // The reload has had its time and the pair is still not in: it did not load.
        let later = Instant::now() + FOOTSTEPS_LOADING + Duration::from_secs(1);
        assert!(!footsteps_arrived(&state, &intents, later));
        assert!(intents.take_policy_change().is_none());

        // A new pair is worth another try.
        std::fs::File::options()
            .write(true)
            .open(&planner)
            .unwrap()
            .set_modified(std::time::SystemTime::now() + Duration::from_secs(60))
            .unwrap();
        assert!(footsteps_arrived(&state, &intents, later));
        assert!(intents.take_policy_change().is_some());

        // A change somebody asked for is never replaced by this one.
        intents.request_policy_change(intents::PolicyChange::ResetAll);
        assert!(!intents.request_reload_unless_pending());
        assert!(matches!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::ResetAll)
        ));
    }

    /// A walk on footsteps is refused at the door on a robot whose footstep networks did not
    /// load — the default — and queued for the loop on one where they did. Accepted and then
    /// dropped is the failure this guards: `robotctl robot goto` would wait on a walk that
    /// never starts.
    #[test]
    fn footstep_calls_need_the_footstep_networks() {
        let pattern = || {
            proto::Call::RobotFootsteps(proto::FootstepsParams {
                steps: vec![proto::Footstep {
                    foot: proto::FootSide::Left,
                    x: 0.05,
                    y: 0.0475,
                    yaw: 0.0,
                }],
            })
        };
        let goal = |x: f64, odom: bool| {
            proto::Call::RobotFootstepGoal(proto::FootstepGoalParams {
                x,
                y: 0.1,
                yaw: 0.5,
                foot: Some(proto::FootSide::Left),
                odom,
            })
        };
        let id = || proto::Id::Number(1);
        let ask = |state: &RobotState, intents: &Intents, call: &proto::Call| {
            dispatch(state, intents, id(), call)
                .result_as::<proto::IntentResult>()
                .unwrap()
        };
        let intents = Intents::new();
        intents.set_enabled(true);
        let state = state();
        state.homed.store(true, Ordering::Relaxed);

        for call in [pattern(), goal(0.3, false)] {
            let refused = ask(&state, &intents, &call);
            assert!(!refused.accepted);
            assert!(refused.reason.unwrap().contains("footstep_control"));
        }
        assert!(intents.take_footsteps().is_none());
        assert!(intents.take_footstep_goal().is_none());

        // The loop publishes this once the controller holds both networks.
        state.footsteps_ready.store(true, Ordering::Relaxed);
        let accepted = ask(&state, &intents, &pattern());
        assert!(accepted.accepted, "{:?}", accepted.reason);
        assert_eq!(intents.take_footsteps().map(|s| s.len()), Some(1));

        let accepted = ask(&state, &intents, &goal(0.3, false));
        assert!(accepted.accepted, "{:?}", accepted.reason);
        assert_eq!(intents.take_footstep_goal().map(|g| g.x), Some(0.3));
        // Past what FootstepNet was trained to plan.
        assert!(!ask(&state, &intents, &goal(3.0, false)).accepted);
        assert!(intents.take_footstep_goal().is_none());
        // A goal in the odometry's world is measured from where the robot is, not from the
        // world's origin: refused from 3 m away, taken by a robot that has walked there.
        assert!(!ask(&state, &intents, &goal(3.0, true)).accepted);
        state.odom_xy[0].store(2.8f64.to_bits(), Ordering::Relaxed);
        assert!(ask(&state, &intents, &goal(3.0, true)).accepted);
        assert!(intents.take_footstep_goal().is_some());
        assert!(
            !ask(&state, &intents, &goal(0.3, true)).accepted,
            "the origin is now far"
        );

        // A pattern whose second mark is two steps from its first is refused, by number.
        let far = proto::Call::RobotFootsteps(proto::FootstepsParams {
            steps: vec![
                proto::Footstep {
                    foot: proto::FootSide::Left,
                    x: 0.05,
                    y: 0.0475,
                    yaw: 0.0,
                },
                proto::Footstep {
                    foot: proto::FootSide::Right,
                    x: 0.20,
                    y: -0.0475,
                    yaw: 0.0,
                },
            ],
        });
        let refused = ask(&state, &intents, &far);
        assert!(
            refused
                .reason
                .unwrap()
                .starts_with("mark 2 is out of reach")
        );
        assert!(intents.take_footsteps().is_none());

        // A robot that is down is not walked anywhere.
        state.fallen.store(true, Ordering::Relaxed);
        let refused = ask(&state, &intents, &goal(2.9, true));
        assert!(refused.reason.unwrap().contains("down"));
        state.fallen.store(false, Ordering::Relaxed);

        // Not driving: refused, whatever is installed. Stopping is never refused.
        intents.set_enabled(false);
        assert!(!ask(&state, &intents, &goal(0.3, false)).accepted);
        assert!(ask(&state, &intents, &proto::Call::RobotFootstepStop).accepted);
        assert!(intents.take_footstep_stop());
    }

    /// A poweroff that powers nothing off — the loop under test must never reach the real
    /// one, and a test that wants to observe the call builds its own counter.
    fn noop_poweroff() -> PowerOff {
        Arc::new(|| {})
    }

    /// Mark the loop as having just ticked, `ticks` times.
    fn ticked(s: &RobotState, ticks: u64) {
        s.ticks.store(ticks, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);
    }

    /// Before the loop has run, health must be false. Claiming readiness early would let an
    /// update commit against a robot that never actually started.
    #[test]
    fn not_healthy_until_the_loop_has_ticked() {
        let s = state();
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("not completed a cycle"));

        ticked(&s, 1);
        assert!(s.health().healthy);
    }

    /// **The point of slice 1.** A loop that ticked once and then wedged must report
    /// unhealthy, not stay healthy forever on the strength of that one tick. This is what
    /// the updater's auto-rollback actually gates on.
    /// `robot.setMode` is accepted, refused or a no-op — and never a parse error.
    ///
    /// The refusals are what this test is for. A robot with no policy has nothing to switch
    /// between, and a mode nobody has heard of must come back naming the two that exist rather
    /// than as a decode failure the caller cannot act on.
    #[test]
    fn setting_the_mode_accepts_refuses_and_says_which() {
        let params = Params::default();
        assert_eq!(params.policy.mode, Mode::Walk, "the shipped default");
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        let set = |mode: &str| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                id(),
                &proto::Call::RobotSetMode(proto::SetModeParams {
                    mode: mode.to_owned(),
                }),
            )
            .result
            .expect("a result")
            .as_object()
            .map(|o| serde_json::from_value(serde_json::Value::Object(o.clone())).expect("shape"))
            .expect("an object")
        };

        // Default params name a walking bundle, so there is something to switch between. The
        // robot is playing when the switch comes: the games go off before the new mode starts.
        intents.set_soccer(true, true);
        intents.set_autonomous(true);
        assert!(set("roller").accepted, "a real mode is accepted");
        assert!(!intents.soccer().active, "soccer goes off with a switch");
        assert!(!intents.autonomous(), "so does the duck on its own");
        assert_eq!(intents.take_laser_request(), Some(false), "and the laser");
        assert_eq!(
            intents.take_mode_switch(),
            Some(mode_code(Mode::Roller)),
            "the loop is the thing that switches; dispatch only queues it"
        );

        // The same mode is an acceptance, not a refusal: the caller asked for a state. And it
        // switches nothing, so a game being played is left to play.
        intents.set_soccer(true, false);
        intents.set_autonomous(true);
        assert!(set("walk").accepted);
        assert_eq!(intents.take_mode_switch(), Some(mode_code(Mode::Walk)));
        assert!(
            intents.soccer().active && intents.autonomous(),
            "the mode it is already in stops no game"
        );
        assert_eq!(intents.take_laser_request(), None);

        // A game switched on right after the switch — the `laser_mode` tag on a roller robot —
        // stays on: the games went off at the request, not later in the loop.
        assert!(set("roller").accepted);
        dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotLaserTrack(proto::LaserTrackParams { active: true }),
        );
        assert_eq!(intents.take_laser_request(), Some(true));
        assert_eq!(intents.take_mode_switch(), Some(mode_code(Mode::Roller)));
        intents.set_soccer(false, false);
        intents.set_autonomous(false);

        let refused = set("hovercraft");
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap_or_default();
        assert!(
            reason.contains("walk") && reason.contains("roller"),
            "{reason}"
        );
        assert_eq!(
            intents.take_mode_switch(),
            None,
            "a refused switch must not reach the loop"
        );

        // A robot with no policy at all: nothing to switch between, and saying so beats homing
        // the robot for a swap that would load nothing.
        let mut bare = Params::default();
        bare.policy.enabled = false;
        let s = RobotState::new(
            &bare,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let response = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotSetMode(proto::SetModeParams {
                mode: "roller".to_owned(),
            }),
        );
        let result: proto::IntentResult =
            serde_json::from_value(response.result.expect("a result")).expect("shape");
        assert!(!result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("no policy"),
            "the reason must name the cause"
        );
    }

    /// Roller mode's standing slot is the walking gait kept for getting up, and the published
    /// set must say so.
    ///
    /// This is the reason the names are swapped as a set rather than left at what startup
    /// resolved: `dispatch` refuses a `robot.do` for a skill whose slot is `None`, so a stale set
    /// would have the robot accepting a kick in a mode with no kick network — or refusing the
    /// crouch that roller mode does have.
    #[test]
    fn the_published_policy_names_are_one_modes_answer() {
        let mut walking = Params::default();
        walking.policy.stand = Some(PathBuf::from("/srv/alpha_stand.onnx"));
        let walk = PolicyNames::of(&walking.policy.resolved());
        assert!(walk.stand.is_some(), "walking can carry a standing network");

        let mut rolling = Params::default();
        rolling.policy.mode = Mode::Roller;
        let roller = PolicyNames::of(&rolling.policy.resolved());
        assert_eq!(
            roller.stand.as_deref(),
            Some("roller_stand_up.onnx"),
            "roller mode's standing slot is the get-up"
        );
        rolling.policy.roller_getup = false;
        assert!(
            PolicyNames::of(&rolling.policy.resolved()).stand.is_none(),
            "and empty without one"
        );
        assert_ne!(
            walk.walk, roller.walk,
            "the driving network differs by mode"
        );
        assert_ne!(
            walk.ground_pick, roller.ground_pick,
            "the ground-pick slot holds the crouch in roller mode"
        );

        // Disabled means every slot empty, which is what `robot.subscribe` reports as "no policy
        // configured" rather than as a load failure.
        let mut off = Params::default();
        off.policy.enabled = false;
        let none = PolicyNames::of(&off.policy.resolved());
        assert!(none.walk.is_none() && none.skills.is_empty());
    }

    #[test]
    fn a_stalled_loop_reports_unhealthy() {
        // A short window so the test does not sleep for the real 500 ms default. Two
        // periods at 50 Hz is 40 ms.
        let mut params = Params::default();
        params.update_gate.stall_periods = 2;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );

        s.ticks.store(1, Ordering::Relaxed);
        // Last tick stamped at time zero while `started` keeps advancing — the shape of a
        // loop that stopped.
        s.last_tick_us.store(0, Ordering::Relaxed);
        std::thread::sleep(Duration::from_millis(60));

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.reason.as_deref().unwrap().contains("stalled"),
            "{:?}",
            health.reason
        );
    }

    /// **Regression.** The stall check must not fire on ordinary scheduler jitter.
    ///
    /// It was originally three periods — 60 ms at 50 Hz — which a loaded machine exceeds
    /// routinely. That failed the gate test outright, and on a board it would report a
    /// perfectly good release unhealthy and roll it back: exactly the false positive the
    /// health gate exists not to produce. Stall detects a *wedged* loop; `min_achieved_hz`
    /// owns degradation, and conflating them makes both worse.
    #[test]
    fn a_late_tick_is_not_a_stalled_loop() {
        let s = state();
        let params = Params::default();
        s.ticks.store(100, Ordering::Relaxed);

        // 100 ms late: five whole periods, far past anything the old threshold tolerated,
        // and still nowhere near a loop that has died.
        let late_by = Duration::from_millis(100);
        assert!(
            late_by.as_micros() as u64 > params.period().as_micros() as u64 * 3,
            "the jitter under test must exceed the old three-period threshold"
        );
        let now_us = s.started.elapsed().as_micros() as u64;
        s.last_tick_us.store(
            now_us.saturating_sub(late_by.as_micros() as u64),
            Ordering::Relaxed,
        );

        let health = s.health();
        assert!(
            health.healthy,
            "a merely late loop must stay healthy, got {:?}",
            health.reason
        );
    }

    /// A loop running at 60% of target is alive and answers every request. Rate is the only
    /// thing that distinguishes it from a healthy one.
    #[test]
    fn a_slow_loop_reports_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.achieved_hz.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(reason.contains("30.0"), "{reason}");
        assert!(reason.contains("45.0"), "{reason}");
    }

    /// The rate is unknown until the first window closes, and unknown must not read as
    /// failing — otherwise every startup would report unhealthy for its first second and the
    /// update gate would roll back a perfectly good release.
    #[test]
    fn an_unmeasured_rate_is_not_treated_as_a_slow_one() {
        let s = state();
        ticked(&s, 5);
        assert_eq!(s.achieved_hz.load(Ordering::Relaxed), 0);
        assert!(s.health().healthy);
    }

    /// One dropped transaction is ordinary; a sustained run of them means the bus is gone,
    /// and a robot that cannot read its own joints is not healthy whatever the loop rate.
    #[test]
    fn sustained_bus_failures_report_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.consecutive_errors.store(9, Ordering::Relaxed);
        assert!(
            s.health().healthy,
            "9 errors is under the default floor of 10"
        );

        s.consecutive_errors.store(10, Ordering::Relaxed);
        let health = s.health();
        assert!(!health.healthy);
        assert!(health.reason.unwrap().contains("consecutive"));
    }

    /// `--unhealthy` must win over a healthy loop: it exists to exercise rollback.
    #[test]
    fn forced_unhealthy_overrides_a_running_loop() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            true,
            false,
        );
        ticked(&s, 100);
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("--unhealthy"));
    }

    /// **Not while the robot is in the middle of something.** A fetch, a walk to a place, a skill
    /// or a scripted move each make `robot.safeToRestart` say no, naming it — which is what an
    /// update and a background model refresh wait on before restarting or reloading `robotd`.
    /// Standing still is safe.
    #[test]
    fn not_safe_to_restart_mid_fetch_walk_or_skill() {
        let s = state();
        assert!(s.safe_to_restart().safe);
        for (busy, word) in [
            (Busy::Fetching, "fetch"),
            (Busy::Footsteps, "walking to a place"),
            (Busy::Skill, "skill"),
            (Busy::Move, "picking"),
        ] {
            assert_eq!(Busy::from_u8(busy as u8), busy);
            s.busy.store(busy as u8, Ordering::Relaxed);
            let answer = s.safe_to_restart();
            assert!(!answer.safe, "{busy:?}");
            assert!(answer.reason.unwrap().contains(word), "{busy:?}");
        }
        s.busy.store(Busy::Idle as u8, Ordering::Relaxed);
        assert!(s.safe_to_restart().safe);
        assert_eq!(Busy::of(true, None), Busy::Fetching);
        assert_eq!(Busy::of(false, None), Busy::Idle);
        assert_eq!(Busy::from_u8(200), Busy::Idle);
    }

    /// And a followed gait or sit↔stand that will not load gives way to the set's, which is in the
    /// release; one the robot does not follow is left alone.
    #[test]
    fn a_followed_gait_gives_way_to_the_sets() {
        let mut cfg = params::PolicyParams::default().resolved_with(None);
        cfg.walk = PathBuf::from("/home/duck/mine.onnx");
        cfg.sitstand = None;
        assert!(with_the_sets_gaits(&cfg).is_none());
        cfg.walk = params::library_path(params::WALK_REPO, params::GAIT_FILE);
        cfg.sitstand = Some(params::library_path(
            params::SITSTAND_REPO,
            params::GAIT_FILE,
        ));
        let (reduced, dropped) = with_the_sets_gaits(&cfg).unwrap();
        let set = |name: &str| PathBuf::from(params::POLICY_DIR).join(name);
        assert_eq!(reduced.walk, set("velstand.onnx"));
        assert_eq!(reduced.sitstand, Some(set("alpha_sitstand.onnx")));
        assert_eq!(dropped, [params::WALK_REPO, params::SITSTAND_REPO]);
    }

    /// A controller that will not build is retried without the followed Hub skills — and only
    /// those: a grasp `updaterd` downloaded must not cost the robot its gait. Nothing to drop is
    /// no second try.
    #[test]
    fn only_followed_skills_are_dropped_from_a_failed_build() {
        let mut cfg = params::PolicyParams::default().resolved_with(None);
        cfg.skills.retain(|s| s.name != params::GRASP_SKILL_V3.name);
        assert!(without_followed_skills(&cfg).is_none());
        let others = cfg.skills.len();
        cfg.skills.push(params::SkillDef {
            name: params::GRASP_SKILL_V3.name.to_owned(),
            path: Some(params::library_path(
                params::GRASP_SKILL_V3.repo,
                params::GRASP_SKILL_V3.file,
            )),
            duration: 3.0,
            ..Default::default()
        });
        cfg.skills.push(params::SkillDef {
            name: "my-grasp".to_owned(),
            path: Some(PathBuf::from("/home/duck/grasp.onnx")),
            duration: 3.0,
            ..Default::default()
        });
        let (reduced, dropped) = without_followed_skills(&cfg).unwrap();
        assert_eq!(dropped, [params::GRASP_SKILL_V3.name]);
        assert_eq!(reduced.skills.len(), others + 1);
        assert!(reduced.skills.iter().any(|s| s.name == "my-grasp"));
        assert!(
            reduced
                .skills
                .iter()
                .all(|s| s.name != params::GRASP_SKILL_V3.name)
        );
    }

    #[test]
    fn safe_to_restart_unless_forced_busy() {
        assert!(state().safe_to_restart().safe);
        let busy = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            true,
        )
        .safe_to_restart();
        assert!(!busy.safe);
        assert!(busy.reason.unwrap().contains("--busy"));
    }

    /// Every method must come back off `dispatch` in the shape the updater parses.
    ///
    /// The health tests call `state.health()` directly, which type-checks but says nothing
    /// about what goes over the socket — `dispatch` could answer with a completely different
    /// JSON shape and they would all still pass. `tests/updater_gate.rs` catches that
    /// against a live process; this runs in microseconds and fails on the exact method.
    #[test]
    fn dispatch_answers_every_method_in_the_typed_shape() {
        let s = state();
        ticked(&s, 1);
        let id = || proto::Id::Number(1);

        let health: proto::HealthResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotHealth)
                .result_as()
                .expect("robot.health must deserialize as HealthResult");
        assert!(health.healthy);

        let safe: proto::SafeToRestartResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotSafeToRestart)
                .result_as()
                .expect("robot.safeToRestart must deserialize as SafeToRestartResult");
        assert!(safe.safe);

        let mode: proto::ModeResult = dispatch(&s, &Intents::new(), id(), &proto::Call::RobotMode)
            .result_as()
            .expect("robot.mode must deserialize as ModeResult");
        assert_eq!(mode.mode, "walk");
    }

    /// Soccer mode is read back in `robot.mode`, which is how a pad learns an NFC tag switched it;
    /// autonomous implies soccer mode; and laser tracking and soccer switch each other off.
    #[test]
    fn soccer_is_answered_in_robot_mode_and_excludes_the_laser() {
        let s = state();
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let mode = |intents: &Intents| -> Option<proto::SoccerParams> {
            dispatch(&s, intents, id(), &proto::Call::RobotMode)
                .result_as::<proto::ModeResult>()
                .unwrap()
                .soccer
        };
        let soccer = |active, autonomous| {
            proto::Call::RobotSoccer(proto::SoccerParams { active, autonomous })
        };
        assert_eq!(mode(&intents), None);

        let answer: proto::IntentResult = dispatch(&s, &intents, id(), &soccer(true, true))
            .result_as()
            .unwrap();
        assert!(answer.accepted);
        assert_eq!(
            mode(&intents),
            Some(proto::SoccerParams {
                active: true,
                autonomous: true
            })
        );
        assert_eq!(
            intents.take_laser_request(),
            Some(false),
            "the laser goes off"
        );
        // Off is both off, whatever `autonomous` says.
        dispatch(&s, &intents, id(), &soccer(false, true));
        assert_eq!(mode(&intents), None);

        dispatch(&s, &intents, id(), &soccer(true, false));
        dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotLaserTrack(proto::LaserTrackParams { active: true }),
        );
        assert_eq!(mode(&intents), None, "the laser switches soccer off");
    }

    /// `robot.reserve`: what the robot plays at by itself ends once, not on each renewal; soccer by
    /// hand stays; the lease runs out by itself or is given back.
    #[test]
    fn a_reserved_robot_ends_its_games_once() {
        let s = state();
        let intents = Intents::new();
        let reserve = |hold_ms| {
            let call = proto::Call::RobotReserve(proto::ReserveParams {
                by: "photo".into(),
                hold_ms,
            });
            let answer: proto::IntentResult = dispatch(&s, &intents, proto::Id::Number(1), &call)
                .result_as()
                .unwrap();
            assert!(answer.accepted);
        };
        intents.set_soccer(true, true);
        reserve(3000);
        assert_eq!(intents.reserved().as_deref(), Some("photo"));
        assert!(!intents.soccer().active);
        assert_eq!(intents.take_laser_request(), Some(false));
        assert!(matches!(
            intents.take_fetch(),
            Some(intents::FetchRequest::Stop)
        ));
        assert!(intents.take_interrupt() && !intents.take_interrupt());

        intents.set_soccer(true, false);
        reserve(3000);
        assert_eq!(intents.take_laser_request(), None);
        assert!(intents.take_fetch().is_none() && !intents.take_interrupt());
        assert!(intents.soccer().active);

        reserve(0);
        assert_eq!(intents.reserved(), None);
        reserve(1);
        std::thread::sleep(std::time::Duration::from_millis(5));
        assert_eq!(intents.reserved(), None, "it runs out");
    }

    /// **No duck on its own on wheels, for now.** Refused in roller mode, in words — but not when
    /// a switch to walk is already asked for and the loop has not made it yet, which is what the
    /// `autonomous_mode` tag does; and a switch *to* roller pending refuses it too.
    #[test]
    fn a_roller_refuses_the_duck_on_its_own() {
        let mut params = Params::default();
        params.policy.mode = Mode::Roller;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        let ask = |intents: &Intents, active: bool| -> proto::IntentResult {
            dispatch(
                &s,
                intents,
                proto::Id::Number(1),
                &proto::Call::RobotAutonomous(proto::AutonomyParams { active }),
            )
            .result_as()
            .unwrap()
        };

        let refused = ask(&intents, true);
        assert!(!refused.accepted);
        assert_eq!(refused.reason.as_deref(), Some(ROLLER_NOT_AUTONOMOUS));
        assert!(!intents.autonomous());
        assert!(ask(&intents, false).accepted, "off is always fine");

        intents.request_mode_switch(mode_code(Mode::Walk));
        assert!(ask(&intents, true).accepted, "the tag's walk-then-on");
        assert!(intents.autonomous());

        intents.set_autonomous(false);
        s.mode.store(mode_code(Mode::Walk), Ordering::Relaxed);
        intents.request_mode_switch(mode_code(Mode::Roller));
        assert!(!ask(&intents, true).accepted, "about to be a roller");
    }

    /// The duck on its own is a level `robot.autonomous` sets and `robot.mode` reads back — the
    /// pad daemons' way to learn an NFC tag switched it — and it touches no other switch: the
    /// brain manages the laser and the ball itself.
    #[test]
    fn autonomy_is_a_switch_answered_in_robot_mode() {
        let s = state();
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let on = |intents: &Intents| -> bool {
            dispatch(&s, intents, id(), &proto::Call::RobotMode)
                .result_as::<proto::ModeResult>()
                .unwrap()
                .autonomous
        };
        assert!(!on(&intents));
        let answer: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotAutonomous(proto::AutonomyParams { active: true }),
        )
        .result_as()
        .unwrap();
        assert!(answer.accepted);
        assert!(on(&intents));
        assert_eq!(
            intents.take_laser_request(),
            None,
            "the laser is left alone"
        );
        // The duck playing ball when it is switched off: the game and the laser go with it.
        intents.set_soccer(true, true);
        dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotAutonomous(proto::AutonomyParams { active: false }),
        );
        assert!(!on(&intents));
        assert_eq!(
            intents.take_laser_request(),
            Some(false),
            "the laser goes off"
        );
        assert!(!intents.soccer().active, "the ball game ends");
        // Off when already off touches nothing; soccer by hand is a pad's, never the switch's.
        intents.set_soccer(true, false);
        dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotAutonomous(proto::AutonomyParams { active: false }),
        );
        assert_eq!(intents.take_laser_request(), None);
        assert!(intents.soccer().active && !intents.soccer().autonomous);
    }

    /// `robot.look` is a promise with two halves: the head actually moves (the intent is
    /// set), and the answer names the joints it moves to — so a client can hold the gaze by
    /// resending them as `robot.head`. A left-of-robot target must come back with a
    /// left-turning yaw, or the IK's sign conventions broke between the crate and the wire.
    #[test]
    fn robot_look_moves_the_head_and_answers_with_the_joints() {
        let intents = Intents::new();
        let state = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let look: proto::LookResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLook(proto::LookParams {
                x: 0.5,
                y: 0.5,
                z: 0.0,
                neck_pitch: 0.1,
            }),
        )
        .result_as()
        .expect("robot.look must answer with a LookResult");

        assert!(!look.clamped, "an ahead-left point is well inside reach");
        assert!(look.head.head_yaw > 0.2, "left target, leftward yaw");
        assert!((look.head.neck_pitch - 0.1).abs() < 1e-9, "posture is held");

        let sent = intents.snapshot().command.head;
        assert_eq!(
            sent,
            [
                look.head.neck_pitch,
                look.head.head_pitch,
                look.head.head_yaw,
                look.head.head_roll
            ],
            "the answer must be exactly what the head was sent"
        );
    }

    /// A board without a flashlight says so; one with it records the toggle for the LED task.
    #[test]
    fn robot_flashlight_is_refused_without_one_and_toggles_with_one() {
        let intents = Intents::new();
        let toggle = proto::Call::RobotFlashlight(proto::FlashlightParams {
            toggle: true,
            ..Default::default()
        });
        let ask = |s: &RobotState| -> proto::IntentResult {
            dispatch(s, &intents, proto::Id::Number(1), &toggle)
                .result_as()
                .unwrap()
        };

        let mut s = state();
        s.has_flashlight = false;
        let refused = ask(&s);
        assert!(!refused.accepted);
        assert!(refused.reason.is_some(), "a refusal must say why");
        assert_eq!(s.flashlight.load(Ordering::Relaxed), 0);

        s.has_flashlight = true;
        assert!(ask(&s).accepted);
        assert_ne!(s.flashlight.load(Ordering::Relaxed), 0);
        assert!(ask(&s).accepted);
        assert_eq!(s.flashlight.load(Ordering::Relaxed), 0);
    }

    /// `robotctl quack` exists to answer "which duck am I talking to", and it answers by
    /// making a noise. A robot that cannot make one must say so — accepting the call and
    /// staying silent inverts the answer, sending whoever asked off to look for a duck they
    /// were already connected to.
    #[test]
    fn robot_sound_is_refused_by_a_robot_with_no_voice() {
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let quack = || {
            proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Chirp,
                hold: None,
                muffled: false,
            })
        };

        // Audio off: the robot is quiet by configuration, and says so.
        let mut params = Params::default();
        params.audio.enabled = false;
        let mute = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&mute, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted);
        assert!(refused.reason.is_some(), "a refusal must say why");
        assert!(intents.take_sounds().is_empty(), "a refusal must not queue");

        // Audio on, but the bank never rendered (`ensure-bank` failed, which the
        // postinstall downgrades to a warning): same silence, so the same answer.
        let empty = std::env::temp_dir().join(format!("bank-empty-{}", std::process::id()));
        std::fs::create_dir_all(&empty).unwrap();
        let mut params = Params::default();
        params.audio.bank = empty.clone();
        let bankless = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&bankless, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted, "an empty bank is a robot with no voice");

        // A rendered bank: accepted, and actually queued for the loop to play.
        std::fs::create_dir_all(empty.join("chirp")).unwrap();
        std::fs::write(empty.join("chirp/chirp_a.wav"), b"RIFF").unwrap();
        let voiced = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let accepted: proto::IntentResult = dispatch(&voiced, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(accepted.accepted);
        assert_eq!(intents.take_sounds(), vec![proto::SoundTag::Chirp]);
        std::fs::remove_dir_all(&empty).ok();
    }

    /// **`robot.do`'s `command` reaches the loop with the skill it was given for, and only a
    /// configured skill may carry one.** The moves with their own encoding in the twist slots
    /// refuse it by name rather than run without it, and so does an emotion — "accepted", then a
    /// move aimed somewhere other than where the caller said, is the answer to avoid.
    #[test]
    fn robot_do_carries_a_command_to_a_skill_and_refuses_it_elsewhere() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(
            dir.path().join("yes.json"),
            r#"{"keyframes": [{"t": 0.0}]}"#,
        )
        .unwrap();
        let mut params = Params::default();
        params.emotions.dir = dir.path().to_owned();
        // The one skill here that says what it may be asked: a twist needs a range to be in.
        params.policy.skills = vec![params::SkillDef {
            name: "grasp".into(),
            path: Some(PathBuf::from("/test/grasp.onnx")),
            duration: 3.0,
            command_min: Some([0.0, -0.1, 0.0]),
            command_max: Some([0.2, 0.1, 0.0]),
            ..Default::default()
        }];
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);
        let ask = |skill: &str, command: Option<[f64; 3]>| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotDo(proto::DoParams {
                    skill: skill.into(),
                    command,
                }),
            )
            .result_as()
            .unwrap()
        };
        let grasp = s
            .policies
            .load()
            .skills
            .iter()
            .position(|name| name == "grasp")
            .expect("configured above");

        // Given a twist, it is queued with the skill it is for.
        assert!(ask("grasp", Some([0.11, -0.02, 0.0])).accepted);
        let queued = intents.take_skills();
        assert_eq!(queued.requested().collect::<Vec<_>>(), [grasp]);
        assert_eq!(queued.command_for(grasp), Some([0.11, -0.02, 0.0]));
        assert_eq!(queued.command_for(grasp + 1), None, "for that skill only");

        // Given none, none is queued — and the one before does not linger.
        assert!(ask("grasp", None).accepted);
        let queued = intents.take_skills();
        assert_eq!(queued.requested().collect::<Vec<_>>(), [grasp]);
        assert!(!queued.aimed());

        // The moves that write their own encoding, an emotion, and a number that is not one.
        for (skill, command, says) in [
            (
                "ground_pick",
                [0.1, 0.0, 0.0],
                "ground_pick takes no command",
            ),
            ("sit_toggle", [0.1, 0.0, 0.0], "sit_toggle takes no command"),
            ("yes", [0.1, 0.0, 0.0], "emotion"),
            ("grasp", [f64::NAN, 0.0, 0.0], "finite"),
            ("grasp", [0.1, f64::INFINITY, 0.0], "finite"),
        ] {
            let refused = ask(skill, Some(command));
            assert!(!refused.accepted, "{skill} took {command:?}");
            let reason = refused.reason.unwrap();
            assert!(reason.contains(says), "{skill}: {reason}");
            let queued = intents.take_skills();
            assert!(!queued.any(), "{skill}: a refusal must not queue");
            assert!(!queued.aimed());
            assert_eq!(intents.take_emotion(), None, "{skill}");
        }

        // An unknown name keeps its own answer, twist or no twist.
        let unknown = ask("no-such-move", Some([0.1, 0.0, 0.0]));
        assert!(unknown.reason.unwrap().contains("no skill named"));

        // The notification is the same request without an answer: the twist rides along, and one
        // that cannot be honoured drops the request whole.
        apply_intent(
            &s,
            &intents,
            &proto::Call::RobotDo(proto::DoParams {
                skill: "grasp".into(),
                command: Some([0.09, 0.01, 0.0]),
            }),
        );
        assert_eq!(
            intents.take_skills().command_for(grasp),
            Some([0.09, 0.01, 0.0])
        );
        apply_intent(
            &s,
            &intents,
            &proto::Call::RobotDo(proto::DoParams {
                skill: "ground_pick".into(),
                command: Some([0.09, 0.01, 0.0]),
            }),
        );
        assert!(!intents.take_skills().any());
    }

    /// **A skill with a command range refuses a `robot.do` command outside it** — on any axis,
    /// naming the axis, the value and what it may be — and queues nothing, so the move does not
    /// run on the stored constant instead. Refused, never clamped. A skill with no range takes
    /// no command at all.
    #[test]
    fn robot_do_refuses_a_command_outside_the_skills_range() {
        let skill = |name: &str| params::SkillDef {
            name: name.into(),
            path: Some(PathBuf::from("/test/grasp.onnx")),
            duration: 3.0,
            command: [0.10, 0.0, 0.0],
            ..Default::default()
        };
        let mut params = Params::default();
        params.policy.skills = vec![
            params::SkillDef {
                command_min: Some([0.05, -0.05, 0.0]),
                command_max: Some([0.15, 0.05, 0.0]),
                ..skill("object-grasp")
            },
            skill("unbounded"),
            // Half a range: a typo in the file, which must not read as "no range".
            params::SkillDef {
                command_min: Some([0.05, -0.05, 0.0]),
                ..skill("half")
            },
        ];
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);
        let ask = |skill: &str, command: Option<[f64; 3]>| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotDo(proto::DoParams {
                    skill: skill.into(),
                    command,
                }),
            )
            .result_as()
            .unwrap()
        };
        let index = |name: &str| {
            s.policies
                .load()
                .skills
                .iter()
                .position(|n| n == name)
                .expect("configured")
        };

        // Inside, the bounds included, is taken as given.
        for inside in [[0.11, -0.02, 0.0], [0.05, -0.05, 0.0], [0.15, 0.05, 0.0]] {
            assert!(ask("object-grasp", Some(inside)).accepted, "{inside:?}");
            assert_eq!(
                intents.take_skills().command_for(index("object-grasp")),
                Some(inside)
            );
        }

        // Outside on each axis in turn: refused by name, and nothing queued.
        for (outside, says) in [
            (
                [1.0, 0.0, 0.0],
                "command x is 1, outside the allowed 0.05 to 0.15",
            ),
            (
                [0.10, 0.5, 0.0],
                "command y is 0.5, outside the allowed -0.05 to 0.05",
            ),
            ([0.10, 0.0, 0.3], "command z is 0.3, and must be exactly 0"),
        ] {
            let refused = ask("object-grasp", Some(outside));
            assert!(!refused.accepted, "{outside:?} was taken");
            let reason = refused.reason.unwrap();
            assert!(reason.contains(says), "{reason}");
            assert!(reason.contains("object-grasp"), "{reason}");
            let queued = intents.take_skills();
            assert!(!queued.any(), "a refusal must not queue");
            assert!(!queued.aimed());
        }

        // The range is about what a request gives: with no command the skill runs as stored.
        assert!(ask("object-grasp", None).accepted);
        assert!(intents.take_skills().any());

        // **No range, no command.** A skill that does not say what it may be asked was trained
        // on its one constant — the stock roulade and kicks included — and is refused any twist,
        // its own stored one too, with the way to give it a range. It still runs when asked
        // plainly.
        for name in ["unbounded", "roulade", "kick_left"] {
            for command in [[1.0, 0.5, 0.3], [0.10, 0.0, 0.0], [0.0; 3]] {
                let refused = ask(name, Some(command));
                assert!(!refused.accepted, "{name} took {command:?}");
                let reason = refused.reason.unwrap();
                assert!(reason.contains("declares no command range"), "{reason}");
                assert!(reason.contains("--command-min"), "{reason}");
                assert!(
                    !intents.take_skills().any(),
                    "{name}: a refusal must not queue"
                );
            }
            assert!(ask(name, None).accepted, "{name}");
            let queued = intents.take_skills();
            assert_eq!(queued.requested().collect::<Vec<_>>(), [index(name)]);
            assert!(!queued.aimed());
        }

        // A pinned axis is pinned: minus zero is zero, and nothing else is, however small.
        assert!(ask("object-grasp", Some([0.10, 0.0, -0.0])).accepted);
        assert!(intents.take_skills().aimed());
        let tiny = ask("object-grasp", Some([0.10, 0.0, 1e-9]));
        assert!(tiny.reason.unwrap().contains("must be exactly 0"));
        assert!(!intents.take_skills().any());

        // A malformed range fails closed for commands, and only for commands.
        let refused = ask("half", Some([0.10, 0.0, 0.0]));
        assert!(!refused.accepted);
        assert!(refused.reason.unwrap().contains("no command_max"));
        assert!(!intents.take_skills().any());
        assert!(ask("half", None).accepted);
        assert!(intents.take_skills().any());

        // The notification path drops an out-of-range request whole.
        apply_intent(
            &s,
            &intents,
            &proto::Call::RobotDo(proto::DoParams {
                skill: "object-grasp".into(),
                command: Some([1.0, 0.0, 0.0]),
            }),
        );
        assert!(!intents.take_skills().any());
    }

    /// A skill whose network was never configured is refused at the door with a reason —
    /// not queued for a loop that would silently drop it. And a configured one is queued:
    /// the request must reach the intents for the loop to take.
    #[test]
    fn robot_do_refuses_what_is_not_configured_and_queues_what_is() {
        let s = state(); // default params: every walk-mode skill configured
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        // A skill needs the policy driving, which is the pad's Start and the home ramp done.
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);

        let accepted: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "ground_pick".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(accepted.accepted);
        assert!(
            intents.take_skills().ground_pick,
            "the request must be queued"
        );

        // A skill switched off with the `"none"` sentinel is a robot without it; asking must
        // refuse, not queue — and the refusal names what this robot *does* have, since the set
        // is config and a client cannot assume it.
        let mut params = Params::default();
        params.policy.skills = vec![params::SkillDef {
            name: "kick_left".into(),
            path: Some(PathBuf::from("none")),
            duration: 0.5,
            chain: false,
            ..Default::default()
        }];
        let unconfigured = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        unconfigured.homed.store(true, Ordering::Relaxed);
        let refused: proto::IntentResult = dispatch(
            &unconfigured,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "kick_left".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap();
        assert!(reason.contains("roulade"), "names what it has: {reason}");
        assert_eq!(intents.take_skills().skills, 0, "a refusal must not queue");

        // A fall never refuses a skill: `fallen` is a report, not a wall. Refusing here is
        // how a robot ends up unable to do the thing that would have righted it.
        s.fallen.store(true, Ordering::Relaxed);
        let down: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "sit_toggle".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(down.accepted, "fallen must not refuse a skill");
        assert!(intents.take_skills().sit_toggle);
    }

    /// **A roller does not sit**: `robot.do sit_toggle` on a standing roller is refused, in words,
    /// and nothing is queued — the photo tag hears it and goes on standing. A seated one (a mode
    /// switch under a seat) may still stand up, and walking mode sits as ever.
    #[test]
    fn a_roller_refuses_to_sit() {
        use control::Seat;
        let mut params = Params::default();
        params.policy.mode = Mode::Roller;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);
        let ask = || -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotDo(proto::DoParams {
                    skill: "sit_toggle".into(),
                    command: None,
                }),
            )
            .result_as()
            .unwrap()
        };

        let refused = ask();
        assert!(!refused.accepted);
        assert_eq!(refused.reason.as_deref(), Some(control::ROLLER_NO_SIT));
        assert!(!intents.take_skills().sit_toggle, "nothing queued");

        s.seat.store(Seat::Seated.as_u8(), Ordering::Relaxed);
        assert!(ask().accepted, "a seated roller may stand up");
        assert!(intents.take_skills().sit_toggle);

        s.seat.store(Seat::Up.as_u8(), Ordering::Relaxed);
        s.mode.store(mode_code(Mode::Walk), Ordering::Relaxed);
        assert!(ask().accepted, "walking mode sits");
    }

    /// **A move in the wrong pose is refused at the door**, with the loop's reason, rather than
    /// answering "queued" and having the loop drop it into the debug log — at every seat the loop
    /// publishes, the glide down and the rise included. Standing up is always accepted, and what
    /// is accepted is queued while what is refused is not.
    #[test]
    fn robot_do_refuses_a_move_in_the_wrong_pose() {
        use control::Seat;
        let mut params = Params::default();
        params.policy.skills.push(params::SkillDef {
            name: "scoot".into(),
            duration: 2.5,
            entry_pose: params::EntryPose::Seated,
            ..Default::default()
        });
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);
        let ask = |skill: &str| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotDo(proto::DoParams {
                    skill: skill.into(),
                    command: None,
                }),
            )
            .result_as()
            .unwrap()
        };

        // (seat, the standing moves' answer, the seated skill's answer); `None` is accepted.
        let rising = Some("the robot is standing up");
        let cases = [
            (Seat::Up, None, Some(control::STANDING)),
            (
                Seat::SittingDown,
                Some(control::SITTING),
                Some("still sitting down"),
            ),
            (Seat::Seated, Some(control::SITTING), None),
            (Seat::Rising, rising, rising),
        ];
        for (seat, standing, seated) in cases {
            s.seat.store(seat.as_u8(), Ordering::Relaxed);
            intents.take_skills();
            for skill in ["kick_left", "roulade", "ground_pick"] {
                let answer = ask(skill);
                assert_eq!(answer.accepted, standing.is_none(), "{skill} at {seat:?}");
                assert_eq!(answer.reason.as_deref(), standing, "{skill} at {seat:?}");
            }
            let answer = ask("scoot");
            assert_eq!(answer.accepted, seated.is_none(), "scoot at {seat:?}");
            assert_eq!(answer.reason.as_deref(), seated, "scoot at {seat:?}");

            let queued = intents.take_skills();
            let expected = if standing.is_none() { 2 } else { 0 } + u32::from(seated.is_none());
            assert_eq!(queued.skills.count_ones(), expected, "queued at {seat:?}");
            assert_eq!(queued.ground_pick, standing.is_none(), "pick at {seat:?}");

            assert!(ask("sit_toggle").accepted, "sit_toggle at {seat:?}");
            assert!(intents.take_skills().sit_toggle);
        }
    }

    /// An emotion is a skill as far as a client can tell: `robot.do` queues it, and it is in the
    /// names a button is bound against — on this side and in the subscribe answer `robotctl pad
    /// bind` checks. Missing either is a button refused for an emotion the robot plays fine.
    #[test]
    fn robot_do_queues_an_emotion_and_lists_it() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(
            dir.path().join("yes.json"),
            r#"{"keyframes": [{"t": 0.0}]}"#,
        )
        .unwrap();
        let mut params = Params::default();
        params.emotions.dir = dir.path().to_owned();
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Intents::new();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);

        let accepted: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "yes".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(accepted.accepted);
        assert_eq!(intents.take_emotion(), Some(0));
        assert_eq!(intents.take_skills().skills, 0, "not a policy skill");

        assert!(do_names(&s.policies.load(), &s.emotions).contains(&"yes".to_owned()));
        let ack: proto::SubscribeResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(2),
            &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(1) }),
        )
        .result_as()
        .unwrap();
        assert!(ack.skills.contains(&"yes".to_owned()), "{:?}", ack.skills);
    }

    /// **The mouth command a mouth-family policy sees.** Nobody asking — every pad with its
    /// triggers let go — is closed, −5°, as a legacy mouth is: the squeeze is by design. A
    /// client's opening or the yawn is its servo angle; a chorale and a theremin that are up own
    /// the mouth over both, even shut. And the answer
    /// takes no family: it is the one source both families' mouths come from, so a swap between
    /// them changes who applies it and nothing else.
    #[test]
    fn the_mouth_command_comes_from_the_same_sources_as_the_legacy_mouth() {
        use duck_control::model::{MOUTH_CLOSED, MOUTH_OPEN, mouth_command, mouth_target};
        assert_eq!(mouth_wanted(None, None, 0.0), mouth_target(0.0));
        assert_eq!(
            mouth_command(mouth_wanted(None, None, 0.0)),
            MOUTH_CLOSED,
            "closed, not home"
        );
        assert_eq!(mouth_wanted(None, None, 0.5), mouth_target(0.5));
        assert_eq!(mouth_command(mouth_wanted(None, None, 1.0)), MOUTH_OPEN);
        assert_eq!(
            mouth_command(mouth_wanted(None, None, 9.0)),
            MOUTH_OPEN,
            "clamped"
        );
        // The chorale, then the theremin, then the client — the chorale's write to a legacy
        // policy's mouth lands last — and owning it closed is still owning it.
        assert_eq!(mouth_wanted(Some(0.2), Some(0.9), 1.0), mouth_target(0.9));
        assert_eq!(mouth_wanted(Some(0.2), None, 1.0), mouth_target(0.2));
        assert_eq!(
            mouth_command(mouth_wanted(Some(0.0), None, 1.0)),
            MOUTH_CLOSED
        );
        assert_eq!(
            mouth_command(mouth_wanted(None, Some(0.0), 0.0)),
            MOUTH_CLOSED
        );
    }

    /// The pose and mouth intents land in their slots like move and head do — including via
    /// the notification path, which is how they actually arrive at 50 Hz.
    #[test]
    fn pose_and_mouth_intents_reach_their_slots() {
        let intents = Intents::new();
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotPose(proto::PoseParams {
                z: -0.01,
                roll: 0.1,
                pitch: -0.2,
                active: true,
            }),
        ));
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotMouth(proto::MouthParams { open: 0.5 }),
        ));

        let snap = intents.snapshot();
        assert_eq!(snap.pose.body, [-0.01, 0.1, -0.2]);
        assert!(snap.pose.active);
        assert_eq!(snap.mouth, 0.5);
    }

    /// `robot.shutdown` on a robot that cannot sit (no policy driving) cuts torque and
    /// powers off — the request must never be silently lost. The sit-first path needs a
    /// policy and therefore ONNX Runtime, so it is exercised on a board rather than here.
    #[tokio::test(start_paused = true)]
    async fn a_shutdown_request_without_a_sit_cuts_torque_and_powers_off() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        // The battery must read as healthy, or this would also exercise the empty-pack path.
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            poweroff,
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            powered.load(Ordering::Relaxed),
            "poweroff must have been asked for"
        );
    }

    /// `robot.rest` on a robot that cannot sit (no policy driving) is what is left of a rest: a
    /// servo reboot, every servo, here and now — and no power-off. The sit-first path needs a
    /// policy and therefore ONNX Runtime, so it is exercised on a board rather than here.
    #[tokio::test]
    async fn a_rest_request_without_a_sit_reboots_every_servo() {
        let io = FakeIo::at(DEFAULT_POSITION);
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_rest();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.reboots.clone(), io.torque)).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 10 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (reboots, torque) = rx.recv().unwrap();
        assert_eq!(
            reboots.len(),
            duck_control::model::JOINT_IDS.len(),
            "every servo rebooted: {reboots:?}"
        );
        assert_eq!(torque, Some(false), "and left limp");
    }

    /// **Nothing powers the joints again after the poweroff has been asked for.**
    ///
    /// The report from a board: Select held, the robot sat, and then either stood back up before
    /// the board went dark or went dark with its legs locked. Two causes, one guard: the
    /// sit-complete tick cut torque and set `Limp` with the enabled flag already snapshotted as
    /// `true`, so the "limp and enabled" block later in the same tick turned torque straight back
    /// on and started the home ramp. That block needs a loaded controller, which needs ONNX
    /// Runtime, so it is exercised on a board; `robot.init`, the other way to power a limp robot,
    /// is checked here — it must not either.
    #[tokio::test(start_paused = true)]
    async fn a_powered_off_robot_is_not_stood_up_again() {
        let params = Params::default();
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            control_loop(
                Borrowed(&mut io),
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(2),
                poweroff,
            )
            .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(powered.load(Ordering::Relaxed), "poweroff was asked for");

        // Somebody presses the button that stands a limp robot up.
        intents.request_init();
        let ticks = s.ticks.load(Ordering::Relaxed);
        while s.ticks.load(Ordering::Relaxed) < ticks + 10 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "torque is off at power off and stays off"
        );
        assert_eq!(
            writes, 1,
            "one write: the cut. Anything more powered the joints again"
        );
    }

    /// Run the loop on a `FakeIo` until the first battery sample lands, and a few ticks more;
    /// return every Goal PWM it wrote. The slow-sensor window is a `std` second, so this takes
    /// one real second whatever tokio's clock does.
    async fn goal_pwms_after_first_battery_sample(params: Params) -> Vec<u16> {
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            control_loop(
                Borrowed(&mut io),
                loop_state,
                Arc::new(Intents::new()),
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(2),
                Arc::new(|| {}),
            )
            .await;
            tx.send(io.goal_pwms).unwrap();
        });

        let deadline = Instant::now() + Duration::from_secs(5);
        while s.battery_v.load(Ordering::Relaxed) == 0 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert_ne!(
            s.battery_v.load(Ordering::Relaxed),
            0,
            "a battery sample landed"
        );
        let ticks = s.ticks.load(Ordering::Relaxed);
        while s.ticks.load(Ordering::Relaxed) < ticks + 10 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        rx.recv().unwrap()
    }

    /// On, the cap goes on with the first voltage sample — `FakeIo`'s 7.4 V pack is 718 of 885 —
    /// and is not rewritten every tick.
    #[tokio::test(start_paused = true)]
    async fn goal_pwm_follows_the_battery_when_asked() {
        let mut params = Params::default();
        params.bus.battery_voltage_based_pwm_limit = true;
        let written = goal_pwms_after_first_battery_sample(params).await;
        assert_eq!(written, vec![duck_control::goal_pwm_for(7.4).unwrap()]);
        assert_eq!(written, vec![718]);
    }

    /// Off, the default, writes full duty once: Goal PWM is servo RAM, and a cap from an earlier
    /// run with the setting on would otherwise outlive the restart that turned it off.
    #[tokio::test(start_paused = true)]
    async fn goal_pwm_is_reset_to_full_duty_when_off() {
        let params = Params::default();
        assert!(
            !params.bus.battery_voltage_based_pwm_limit,
            "off by default"
        );
        let written = goal_pwms_after_first_battery_sample(params).await;
        assert_eq!(written, vec![duck_control::model::GOAL_PWM_MAX]);
    }

    /// `FakeIo` by reference, so a test can read what the loop did to it after the loop ends.
    struct Borrowed<'a, T>(&'a mut T);
    impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.0.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.0.write(t)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.0.set_gain(kp)
        }
        fn set_goal_pwm(&mut self, pwm: u16) -> duck_control::io::Result<()> {
            self.0.set_goal_pwm(pwm)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.0.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.0.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.0.slow_sensors()
        }
        fn census(&mut self) -> duck_control::io::Result<Option<duck_control::Census>> {
            self.0.census()
        }
        fn servo_identity(
            &mut self,
        ) -> duck_control::io::Result<Option<[duck_control::io::ServoIdentity; NUM_JOINTS]>>
        {
            self.0.servo_identity()
        }
        fn impact_guard(&mut self) -> duck_control::io::Result<Option<[u8; NUM_JOINTS]>> {
            self.0.impact_guard()
        }
    }

    /// **A change to a network that is not driving does not move the robot.**
    ///
    /// The report from a board: `policy load walk <file>`, a walk, a sit, `policy reset walk` —
    /// and the robot ramped to home and stood up. The `sitstand` network had the robot and the
    /// reset did not touch it. Only a change to the file behind the network that is running is a
    /// reason to go home first.
    #[test]
    fn resetting_a_slot_that_is_not_driving_does_not_disturb() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let before = overridden.resolved();
        let mut reset = overridden.clone();
        reset.set_slot(Slot::Walk, None);
        let after = reset.resolved();
        assert_ne!(
            before.walk, after.walk,
            "the fixture must change the walk file"
        );
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(
            !change_disturbs(Some(&Driving::SitStand), &change, &before, &after),
            "a seated robot keeps sitting through a walk reset"
        );
        assert!(
            !change_disturbs(Some(&Driving::Stand), &change, &before, &after),
            "a standing robot keeps standing through a walk reset"
        );
        assert!(
            change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "a walking robot is running the file being replaced"
        );
        assert!(
            !change_disturbs(None, &change, &before, &after),
            "nothing driving, nothing to protect"
        );
    }

    /// The whole-robot reset compares every slot, and still only the driving one decides.
    #[test]
    fn a_whole_reset_disturbs_only_through_the_driving_slot() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        overridden.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let before = overridden.resolved();
        let after = Params::default().policy.resolved();

        assert!(!change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        assert!(change_disturbs(
            Some(&Driving::Walk),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        // The roulade slot feeds the skill list, and a skill is addressed by its index in that
        // list — so a reset that changes the list is a change to whichever skill is running.
        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
    }

    /// A skill is addressed by its index in the skill list, so any change to the list is a
    /// change to the skill running — even one that only adds an entry after it.
    #[test]
    fn a_changed_skill_list_disturbs_a_running_skill() {
        let before = Params::default().policy.resolved();
        let with_bow = params::PolicyParams {
            skills: vec![params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                ..Default::default()
            }],
            ..Default::default()
        };
        let after = with_bow.resolved();
        assert_ne!(before.skills, after.skills, "the fixture must add a skill");
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &change,
            &before,
            &after
        ));
        assert!(
            !change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "and a gait does not care about the skill list"
        );
    }

    /// A reload cannot read its effect off the paths — same names, maybe different bytes — so it
    /// disturbs whatever is in motion, and nothing when nothing is.
    #[test]
    fn a_reload_disturbs_whatever_is_driving() {
        let cfg = Params::default().policy.resolved();
        for moving in [
            Driving::Walk,
            Driving::Stand,
            Driving::SitStand,
            Driving::GroundPick,
        ] {
            assert!(
                change_disturbs(Some(&moving), &intents::PolicyChange::Reload, &cfg, &cfg),
                "{moving} is in motion"
            );
        }
        assert!(!change_disturbs(
            None,
            &intents::PolicyChange::Reload,
            &cfg,
            &cfg
        ));
    }

    /// **`robotctl policy update` on a seated robot must not stand it up.** The update ends in a
    /// reload; the reload found the sitstand network driving and went home first — which is the
    /// stand-up. A seated robot is parked, and no change moves it: the swap happens in place and
    /// the seat carries across.
    #[test]
    fn nothing_disturbs_a_seated_robot() {
        let before = Params::default().policy.resolved();
        let mut other = Params::default().policy;
        other.sitstand = Some(std::path::PathBuf::from("/srv/other_sitstand.onnx"));
        let after = other.resolved();
        assert_ne!(before.sitstand, after.sitstand);

        for change in [
            intents::PolicyChange::Reload,
            intents::PolicyChange::ResetAll,
            intents::PolicyChange::Slot {
                slot: Slot::SitStand,
                path: Some(std::path::PathBuf::from("/srv/other_sitstand.onnx")),
            },
        ] {
            assert!(
                !change_disturbs(Some(&Driving::Seated), &change, &before, &after),
                "{} under a seated robot swaps in place",
                describe_change(&change)
            );
        }
        // And the same network in motion — the rise — still goes home first.
        assert!(change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::Reload,
            &before,
            &before
        ));
    }

    /// Loading the same file a slot already resolves to changes nothing, whoever is driving.
    #[test]
    fn a_change_to_the_same_file_disturbs_nothing() {
        let cfg = Params::default().policy.resolved();
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: Some(cfg.walk.clone()),
        };
        assert!(!change_disturbs(Some(&Driving::Walk), &change, &cfg, &cfg));
    }

    /// Subscribing answers with the policy this process is running.
    ///
    /// Sent once, in the acknowledgement, rather than on every frame: it cannot change while
    /// the process lives, and two strings per tick on the control thread is a cost paid fifty
    /// times a second for an answer that never differs.
    #[test]
    fn subscribing_names_the_policy() {
        let mut params = Params::default();
        params.policy.enabled = true;
        params.policy.walk = Some("/opt/robot/releases/7/alpha_walking.onnx".into());
        params.policy.stand = Some("/opt/robot/releases/7/alpha_stand.onnx".into());
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));

        let result: proto::SubscribeResult = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(10) }),
        )
        .result_as()
        .expect("robot.subscribe must deserialize as SubscribeResult");

        assert!(result.accepted);
        // File names, not paths: the directory is what `robotctl version` reports, and the
        // name is the part that differs between two builds someone is comparing.
        assert_eq!(result.walk.as_deref(), Some("alpha_walking.onnx"));
        assert_eq!(result.stand.as_deref(), Some("alpha_stand.onnx"));
        assert_eq!(result.unavailable, None);
    }

    /// A policy that was wanted and would not load is a different situation from one that was
    /// never wanted, and both end up as `policy: "held"` on the stream. The acknowledgement is
    /// where they are told apart.
    #[test]
    fn subscribing_distinguishes_no_policy_from_a_broken_one() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let disabled = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let result: proto::SubscribeResult = dispatch(
            &disabled,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        assert_eq!(result.walk, None);
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("no policy configured")),
            "{:?}",
            result.unavailable
        );

        params.policy.enabled = true;
        let broken = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        broken
            .policy_error
            .store(Some(Arc::new("ONNX Runtime not loadable".to_owned())));
        let result: proto::SubscribeResult = dispatch(
            &broken,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        // The name it tried is still reported: "which policy failed" is the question.
        assert!(result.walk.is_some(), "{result:?}");
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("ONNX Runtime not loadable")),
            "{:?}",
            result.unavailable
        );
    }

    /// `update.*` is a valid call that this daemon does not serve. It must be refused with a
    /// message naming the right daemon, not answered with something invented.
    #[test]
    fn calls_belonging_to_updaterd_are_refused() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::Status,
        );
        let error = response.error.expect("update.status must be refused");
        assert_eq!(error.code, proto::code::METHOD_NOT_FOUND);
        assert!(error.message.contains("robotd"), "{}", error.message);
    }

    #[test]
    fn model_api_is_reported() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotModelApi,
        );
        let result: proto::ModelApiResult = response.result_as().unwrap();
        assert_eq!(result.model_api, MODEL_API);
    }

    #[test]
    fn durations_accept_seconds_and_millis() {
        assert_eq!(parse_duration("2s").unwrap(), Duration::from_secs(2));
        assert_eq!(parse_duration("500ms").unwrap(), Duration::from_millis(500));
        assert_eq!(parse_duration("3").unwrap(), Duration::from_secs(3));
        assert!(parse_duration("soon").is_err());
    }

    /// **The spasm.** One dropped bus read is ordinary — `robotd` logs it as such — and it
    /// must be invisible. It was not: the tick lost its sample, so the policy stopped, the
    /// loop commanded `hold`, and `hold` was the home pose left over from bring-up. On a
    /// board with a monitor attached that happened ~8 times a minute, each one a jerk toward
    /// standing mid-stride, followed by a controller reset on the way back.
    ///
    /// Three assertions, one per link in that chain.
    #[test]
    fn a_dropped_read_is_survived_rather_than_jerked_through() {
        let mut walking = duck_control::Sensors::default();
        walking.positions[2] = 0.9; // mid-stride, nowhere near the home pose
        let mut coast = Coast::new();

        // A fresh sample is what it says it is, and it is remembered.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.known_positions(DEFAULT_POSITION), walking.positions);

        // 1. A drop keeps the policy driving on the last sample rather than dropping it.
        for tick in 1..=COAST_TICKS {
            assert_eq!(
                coast.sample(None),
                Some(walking),
                "drop {tick} must coast, not go blind"
            );
        }

        // 2. Past the coast the robot really is blind, and says so.
        assert_eq!(
            coast.sample(None),
            None,
            "a bus that stays down must stop the policy"
        );

        // 3. And even then the fallback holds where the robot *was*, never the home pose:
        // this is the assertion whose absence was the bug.
        assert_eq!(
            coast.known_positions(DEFAULT_POSITION),
            walking.positions,
            "a blind tick must hold the last known pose, not snap to home"
        );
        assert_ne!(coast.known_positions(DEFAULT_POSITION), DEFAULT_POSITION);

        // A sample arriving clears the coast, so the next drop gets the full allowance.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.sample(None), Some(walking));
    }

    /// The other half of the same jerk: coming back from a one-tick interruption must not
    /// reset the controller, because that zeroes the action the policy observes and drops the
    /// low-pass anchor — the discontinuity the reset is meant to avoid.
    #[test]
    fn a_hiccup_does_not_reset_the_controller_but_a_pause_does() {
        let now = Instant::now();

        assert!(
            !reset_on_resume(Some(now - Duration::from_millis(20)), now),
            "one tick of a bad bus is not a pause"
        );
        assert!(
            !reset_on_resume(Some(now - (RESET_AFTER_PAUSE / 2)), now),
            "nor is anything inside the window"
        );
        assert!(
            reset_on_resume(Some(now - RESET_AFTER_PAUSE), now),
            "a real pause resets"
        );
        assert!(
            reset_on_resume(None, now),
            "the first time the policy ever drives is a reset"
        );
    }

    /// **The startup invariant.** The loop must command the pose it *found*, not the home
    /// pose and nothing interpolated — an update restarting `robotd` while the robot stands
    /// must not move it.
    ///
    /// `frozen()` so the fake robot does not follow commands: if the loop were re-reading
    /// and re-adopting each tick, a tracking fake would hide the bug.
    #[tokio::test]
    async fn the_loop_holds_the_pose_it_started_in() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42; // deliberately not the home pose
        let io = FakeIo::at(resting).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(
            written.positions, resting,
            "the loop moved the robot instead of holding where it found it"
        );
    }

    /// `move.source` is how the autonomous brain sees a pad that has taken over, and nothing else
    /// tells it. So a client that named itself in `hello` must be the name on its twist, on both
    /// framings of `robot.move`, and an unnamed client must not inherit the previous driver's name.
    #[tokio::test]
    async fn a_named_client_is_the_source_of_its_twist() {
        use tokio::io::{AsyncBufReadExt, AsyncWriteExt};
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let (client, server) = tokio::net::UnixStream::pair().unwrap();
        let served = tokio::spawn(handle(Arc::clone(&s), Arc::clone(&intents), server));
        let (read, mut write) = client.into_split();
        let mut replies = tokio::io::BufReader::new(read).lines();

        let hello = proto::Request::call(
            proto::Id::Number(1),
            &proto::Call::Hello(proto::HelloParams {
                api_version: proto::API_VERSION,
                client: Some("padd".into()),
            }),
        );
        let twist = proto::Call::RobotMove(proto::MoveParams {
            vx: 0.2,
            vy: 0.0,
            vyaw: 0.0,
        });
        for line in [
            serde_json::to_string(&hello).unwrap(),
            serde_json::to_string(&proto::Request::notify(&twist)).unwrap(),
        ] {
            write
                .write_all(format!("{line}\n").as_bytes())
                .await
                .unwrap();
        }
        replies.next_line().await.unwrap().expect("hello answered");
        // A request after the notification: once it is answered, the notification before it has
        // been applied too, since one connection is served in order.
        let request = proto::Request::call(proto::Id::Number(2), &twist);
        write
            .write_all(format!("{}\n", serde_json::to_string(&request).unwrap()).as_bytes())
            .await
            .unwrap();
        let reply: proto::Response =
            serde_json::from_str(&replies.next_line().await.unwrap().unwrap()).unwrap();
        assert!(reply.result_as::<proto::IntentResult>().unwrap().accepted);
        assert_eq!(intents.twist_source().as_deref(), Some("padd"));
        assert_eq!(intents.snapshot().command.twist, [0.2, 0.0, 0.0]);

        drop(write);
        served.await.unwrap().unwrap();

        // A second, anonymous connection drives: the name goes with it.
        let (client, server) = tokio::net::UnixStream::pair().unwrap();
        let served = tokio::spawn(handle(Arc::clone(&s), Arc::clone(&intents), server));
        let (read, mut write) = client.into_split();
        let mut replies = tokio::io::BufReader::new(read).lines();
        write
            .write_all(format!("{}\n", serde_json::to_string(&request).unwrap()).as_bytes())
            .await
            .unwrap();
        replies.next_line().await.unwrap().expect("move answered");
        assert_eq!(intents.twist_source(), None);
        drop(write);
        served.await.unwrap().unwrap();
    }

    /// A head target may carry its own smoothing rate; the next one without it goes back to the
    /// shared rate rather than keeping the last client's.
    #[test]
    fn a_head_rate_applies_to_its_own_target_only() {
        let intents = Intents::new();
        intents.set_head_at([0.0, 0.1, 0.0, 0.0], Some(0.9));
        assert_eq!(intents.snapshot().head_alpha, Some(0.9));
        intents.set_head_at([0.0, 0.1, 0.0, 0.0], Some(7.0));
        assert_eq!(intents.snapshot().head_alpha, Some(1.0), "clamped");
        intents.set_head([0.0; 4]);
        assert_eq!(intents.snapshot().head_alpha, None);
    }

    /// **The policy-failure contract.** A policy that cannot load must not stop the robot
    /// working: the loop keeps ticking at rate, holds its pose, and health says why.
    ///
    /// This is the branch that makes a broken bundle a rollback instead of an outage. It
    /// nearly did not work at all — `ort` does not return an error when ONNX Runtime is
    /// missing, it `expect`s deep inside a lazy init, so the control thread died, no tick
    /// ever landed, and health reported "the loop has not completed a cycle" forever. The
    /// daemon looked wedged rather than saying what was wrong.
    ///
    /// Works whether or not ONNX Runtime is installed: with it, the bogus path fails to
    /// load; without it, the runtime probe fails first. Either way the contract is the same.
    #[tokio::test]
    async fn an_unloadable_policy_holds_the_pose_and_reports_why() {
        let mut params = Params::default();
        params.policy.walk = Some(PathBuf::from("/nonexistent/definitely-not-a-policy.onnx"));
        params.policy.stand = None;

        let resting = DEFAULT_POSITION;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        // Enabled, so this is not passing merely because nothing asked the robot to move.
        intents.set_enabled(true);
        intents.set_twist([0.4, 0.0, 0.0]);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(resting).frozen(),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while s.ticks.load(Ordering::Relaxed) < 5 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks = s.ticks.load(Ordering::Relaxed);
        let health = s.health();
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            ticks >= 5,
            "the loop must keep running without a policy, got {ticks} ticks"
        );
        assert!(!health.healthy, "a robot that cannot walk is not healthy");
        let reason = health.reason.unwrap_or_default();
        assert!(
            reason.contains("policy"),
            "health must name the policy as the cause, got {reason:?}"
        );
        // The detail, not just the category. The updater quotes this string as the reason it
        // rolled a release back, so "policy unavailable" on its own is not actionable — that
        // is the same failure as the useless "loop has not completed a cycle" this branch
        // exists to avoid. Which detail arrives depends on the machine: the bogus path where
        // ONNX Runtime is installed, the runtime's own diagnosis where it is not.
        assert!(
            reason.contains("definitely-not-a-policy.onnx") || reason.contains("ONNX Runtime"),
            "health must carry the underlying cause, got {reason:?}"
        );
        assert!(
            !s.moving.load(Ordering::Relaxed),
            "nothing should be reported as moving"
        );
    }

    /// **The reporting claim.** Safety says it reports what it refused rather than silently
    /// altering commands — that is only true if the reason reaches the state stream.
    ///
    /// The deadman is the easiest limit to provoke: intents start maximally stale, so a
    /// loop with the policy enabled and nothing driving it must publish a frame whose twist
    /// was zeroed and whose `limited_by` says why. Without this, a client watching the robot
    /// ignore its command has no way to tell a limit from a bug.
    #[tokio::test]
    async fn the_state_stream_reports_why_a_command_was_refused() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        // Asked for, but never refreshed — so already past the deadman.
        intents.set_twist([0.4, 0.0, 0.0]);
        tokio::time::sleep(Duration::from_millis(params.safety.deadman_ms + 20)).await;

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(
            frame.movement.requested,
            [0.4, 0.0, 0.0],
            "what the client asked for must survive to the stream"
        );
        assert_eq!(
            frame.movement.applied, [0.0; 3],
            "a stale twist must be zeroed"
        );
        assert!(
            frame.movement.limited_by.contains(&"deadman".to_owned()),
            "the reason must be named, got {:?}",
            frame.movement.limited_by
        );
        assert_eq!(frame.policy, "held", "no policy was loaded");
        assert_eq!(frame.joints.len(), NUM_JOINTS);
    }

    /// Samples `n` ticks of a 50 Hz loop with ±0.4 ms of jitter, through a decimator for `hz`:
    /// how many went out, and the largest gap between two that did.
    fn decimated(hz: Option<u32>, n: u64) -> (usize, u64) {
        let tick = 20_000_000u64;
        let mut d = Decimator::new(hz, tick);
        let mut sent = Vec::new();
        for k in 0..n {
            // A fixed pseudo-random jitter pattern, early and late, up to 0.4 ms.
            let jitter = [0i64, -400_000, 250_000, -100_000, 400_000, -300_000][(k % 6) as usize];
            let t = (1_000_000_000 + k * tick)
                .checked_add_signed(jitter)
                .unwrap();
            if d.take(t) {
                sent.push(t);
            }
        }
        let gap = sent.windows(2).map(|w| w[1] - w[0]).max().unwrap_or(0);
        (sent.len(), gap)
    }

    /// The bug this replaced: 50 Hz asked of a 50 Hz loop came out at ~32 Hz, because a tick a
    /// hair early was a tick dropped.
    #[test]
    fn a_rate_the_loop_runs_at_gets_every_tick() {
        let (n, gap) = decimated(Some(50), 500);
        assert_eq!(n, 500);
        assert!(gap <= 20_800_000, "{gap}");
        assert_eq!(decimated(None, 500).0, 500);
        assert_eq!(decimated(Some(0), 500).0, 500);
        // Faster than the loop is every tick, not a burst.
        assert_eq!(decimated(Some(200), 500).0, 500);
    }

    #[test]
    fn a_divisor_of_the_loop_rate_is_exactly_every_nth_tick() {
        let (n, gap) = decimated(Some(25), 500);
        assert_eq!(n, 250);
        assert!(gap <= 40_800_000, "{gap}");
        let (n, gap) = decimated(Some(10), 500);
        assert_eq!(n, 100);
        assert!(gap <= 100_800_000, "{gap}");
    }

    /// A rate that is not a divisor alternates gaps and averages what was asked, without drift.
    #[test]
    fn any_other_rate_averages_what_was_asked() {
        let (n, gap) = decimated(Some(30), 1500); // 30 s
        assert!((898..=902).contains(&n), "{n}");
        assert!(gap <= 40_800_000, "{gap}");
    }

    /// After a stall the stream resumes at its rate from the next sample, with no catch-up burst.
    #[test]
    fn a_stall_does_not_cause_a_burst() {
        let mut d = Decimator::new(Some(25), 20_000_000);
        assert!(d.take(1_000_000_000));
        assert!(d.take(1_040_000_000));
        // Two seconds without a sample.
        assert!(d.take(3_040_000_000));
        assert!(!d.take(3_060_000_000));
        assert!(d.take(3_080_000_000));
    }

    /// Measured velocity and load must reach the state stream.
    ///
    /// They arrive in the same twelve-byte block as position (`bus.rs`, register 124), so the
    /// loop has had them all along and only ever published position. A client outside the
    /// daemon cannot recover either one: differencing `joints` across frames is wrong for any
    /// subscriber that asked for a decimated rate, and load has no substitute at all.
    ///
    /// The fake reports values that are distinguishable from each other and from the joint
    /// angles, so a block landing in the wrong field fails here rather than on a robot.
    #[tokio::test]
    async fn the_state_stream_carries_measured_velocity_and_load() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            &PathBuf::from("/nonexistent/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let mut io = FakeIo::at(DEFAULT_POSITION);
        let velocities = std::array::from_fn(|i| (i as f64 + 1.0) * 0.01);
        let currents = std::array::from_fn(|i| 100.0 + i as f64);
        io.set_velocities(velocities);
        io.set_currents_ma(currents);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            io,
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(
            frame.velocities.len(),
            duck_control::NUM_JOINTS,
            "one velocity per joint, mouth included, indexed as JOINT_NAMES"
        );
        assert_eq!(
            frame.currents_ma.len(),
            duck_control::NUM_JOINTS,
            "one current per joint"
        );
        assert_eq!(frame.velocities, velocities.to_vec(), "velocity block");
        assert_eq!(frame.currents_ma, currents.to_vec(), "load block");
        // ...and not confused with each other, or with the angles the robot is holding.
        assert_ne!(frame.velocities, frame.currents_ma);
        assert_ne!(frame.velocities, frame.joints);
    }

    /// A backend with no servos must report *nothing*, not a robot at rest.
    ///
    /// `FakeIo` fills `Sensors` with zeros and `--fake` is the default backend on any host that
    /// is not the robot, so without this the loop puts fifteen zero velocities and zero
    /// milliamps on the stream while `joints` sweeps through the home ramp — a dashboard draws
    /// a robot moving under no load rather than a robot that cannot say. Empty is how this wire
    /// says "not reported", and a backend that measures neither has to reach it.
    #[tokio::test]
    async fn a_backend_that_measures_neither_publishes_neither() {
        let frame = a_frame_from(FakeIo::at(DEFAULT_POSITION), Params::default()).await;

        assert!(
            frame.velocities.is_empty(),
            "a fake robot reports no velocity, not zero velocity: {:?}",
            frame.velocities
        );
        assert!(
            frame.currents_ma.is_empty(),
            "and no load, not zero load: {:?}",
            frame.currents_ma
        );
        // The frame is otherwise the frame it always was.
        assert_eq!(frame.joints.len(), NUM_JOINTS);
    }

    /// `[control] publish_velocity_and_load = false` takes both blocks off the stream, on a
    /// backend that does measure them.
    ///
    /// The way out if the bytes turn out to cost something on a particular robot, or a consumer
    /// turns out to mishandle the fields: off is *absent*, which is what a daemon predating them
    /// sends, and never a block of zeros.
    #[tokio::test]
    async fn the_config_can_take_both_blocks_off_the_stream() {
        let mut io = FakeIo::at(DEFAULT_POSITION);
        io.set_velocities([0.3; NUM_JOINTS]);
        io.set_currents_ma([250.0; NUM_JOINTS]);

        let mut params = Params::default();
        params.control.publish_velocity_and_load = false;

        let frame = a_frame_from(io, params).await;

        assert!(frame.velocities.is_empty(), "{:?}", frame.velocities);
        assert!(frame.currents_ma.is_empty(), "{:?}", frame.currents_ma);
    }

    /// Servos on ROBOTIS's impact guard firmwares, V3 and one on V4, every one but the mouth
    /// here, with the guard holding after an impact.
    fn guarded_io() -> FakeIo {
        use duck_control::model::{IMPACT_GUARD_ENABLE_FIRMWARE, IMPACT_GUARD_FIRMWARES};
        let mut io = FakeIo::at(DEFAULT_POSITION);
        let mut identity = [duck_control::io::ServoIdentity {
            model: 1200,
            firmware: IMPACT_GUARD_FIRMWARES[0],
        }; NUM_JOINTS];
        identity[0].firmware = IMPACT_GUARD_ENABLE_FIRMWARE;
        identity[duck_control::model::MOUTH_INDEX].firmware = 53;
        io.identity = Some(identity);
        io.impact_guard = Some([2; NUM_JOINTS]);
        io
    }

    /// An untouched `[bus]` is off, `impact_guard = true` is setting R, a retuned one is written
    /// as asked, and `impact_guard = false` is off whatever the six settings say.
    #[test]
    fn bus_params_pick_the_impact_guard() {
        use duck_control::model::ImpactGuard;
        let mut bus = params::Bus::default();
        assert_eq!(impact_guard(&bus), ImpactGuard::OFF);
        bus.impact_guard = true;
        assert_eq!(impact_guard(&bus), ImpactGuard::DEFAULT);
        bus.impact_guard_decel = 1000;
        bus.impact_guard_i_hold_ma = 800;
        assert_eq!(
            impact_guard(&bus),
            ImpactGuard {
                decel: 1000,
                i_hold_ma: 800,
                ..ImpactGuard::DEFAULT
            }
        );
        bus.impact_guard = false;
        assert_eq!(impact_guard(&bus), ImpactGuard::OFF);
    }

    /// The guard's state reaches the stream for the servos that have one, and a servo on any
    /// other firmware is `null` — what its unused register 66 holds is not a state, and a 0 there
    /// would read as a guard that never fired.
    #[tokio::test]
    async fn the_frame_carries_the_impact_guard_of_the_servos_that_have_one() {
        let frame = a_frame_from(guarded_io(), Params::default()).await;

        let mouth = duck_control::model::MOUTH_INDEX;
        assert_eq!(frame.impact_guard.len(), NUM_JOINTS);
        assert_eq!(frame.impact_guard[mouth], None);
        assert!(
            (0..NUM_JOINTS)
                .filter(|&j| j != mouth)
                .all(|j| frame.impact_guard[j] == Some(2)),
            "{:?}",
            frame.impact_guard
        );
    }

    /// The guard's state is a bus transaction of its own, so a robot nobody is recording must not
    /// pay for it: the tick's bus traffic is what it was before the guard existed.
    #[tokio::test]
    async fn nobody_recording_means_no_impact_guard_read() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = guarded_io();
            control_loop(
                Borrowed(&mut io),
                loop_state,
                Arc::new(Intents::new()),
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(2),
                noop_poweroff(),
            )
            .await;
            tx.send(io.impact_guard_reads).unwrap();
        });
        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(rx.recv().unwrap(), 0);
    }

    /// Run the loop over one backend until it publishes a frame, and stop it.
    async fn a_frame_from(io: FakeIo, params: Params) -> proto::RobotState {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params.policy
            },
            ..params
        };
        let s = Arc::new(RobotState::new(
            &params,
            &PathBuf::from("/nonexistent/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            io,
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        frame
    }

    /// Assembling a frame allocates, on the thread that should not be visiting the
    /// allocator without reason. With nobody subscribed — the normal case on a robot —
    /// nothing should be built at all.
    #[tokio::test]
    async fn no_subscribers_means_no_frames() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        assert_eq!(s.state_tx.receiver_count(), 0);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));
        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // Subscribing afterwards must find an empty channel: nothing was published while
        // no one was listening.
        let mut late = s.state_tx.subscribe();
        assert!(
            late.try_recv().is_err(),
            "frames were built with nobody subscribed"
        );
    }

    /// **The regression.** A board powered on before its servos gets no answer from the bus.
    /// That used to kill the control thread outright — `robotd` stayed up, kept serving the
    /// socket, and never ticked again no matter what happened to the robot afterwards. Only
    /// `systemctl restart robotd` recovered it, and nothing said so.
    ///
    /// So: fail the first few reads, then answer, and require the loop to be running.
    #[tokio::test(start_paused = true)]
    async fn the_loop_waits_for_the_bus_rather_than_giving_up() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42;
        // Three failures is arbitrary; one is enough to have broken the old code.
        let io = FakeIo::at(resting).failing_reads(3).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        // Bounded, so a regression fails the test instead of hanging CI forever.
        for _ in 0..10_000 {
            if s.ticks.load(Ordering::Relaxed) >= 3 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(
            s.ticks.load(Ordering::Relaxed) >= 3,
            "the loop never started ticking; it gave up on the bus instead of waiting"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // And it still adopted the pose it found rather than the home pose — waiting must
        // not cost the startup invariant.
        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(written.positions, resting);
    }

    /// **The invariant the battery field lives or dies by.** A flat pack must be reported and
    /// must not touch the verdict.
    ///
    /// If it ever did, updating a robot on a low battery would roll the release back — and the
    /// replacement would be judged on the same low battery, so the robot could not be updated
    /// at all until someone noticed and charged it. The whole reason `degraded` exists is to
    /// keep board conditions out of the rollback decision; a battery that gated would walk
    /// straight back into it.
    #[test]
    fn a_flat_battery_is_reported_and_changes_no_verdict() {
        let s = state();
        ticked(&s, 100);
        // Below BATTERY_EMPTY_V: the pack is done and the robot is struggling.
        s.battery_v.store(6.1f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        let battery = health.battery.expect("a flat battery is still a reading");
        assert!(battery.volts < duck_control::BATTERY_EMPTY_V);
        assert_eq!(battery.percent, 0.0);

        assert!(health.healthy, "{:?}", health.reason);
        assert!(!health.degraded);
    }

    /// Zero volts is what the atomic holds before the first read lands, and it must reach the
    /// wire as absent rather than as a pack at 0 V — otherwise `robotctl health` announces a
    /// flat battery on every robot that has been up for less than a second.
    #[test]
    fn an_unread_battery_is_absent_not_empty() {
        let s = state();
        ticked(&s, 1);
        assert_eq!(s.battery_v.load(Ordering::Relaxed), 0);
        assert!(s.health().battery.is_none());
    }

    /// The reading travels on every answer, not only the healthy one — a robot that is
    /// unhealthy *because* it is out of power is exactly when someone wants to see the pack.
    #[test]
    fn battery_is_reported_alongside_an_unhealthy_verdict() {
        let s = state();
        s.startup_bus_failures.store(4, Ordering::Relaxed);
        s.battery_v.store(7.5f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.battery.is_some(),
            "battery dropped from a bad answer"
        );
        // The rest of the description too: an unhealthy robot is exactly when someone needs
        // the whole picture, not a verdict on its own.
        assert!(health.motors.is_some(), "thermals dropped");
        assert!(health.control_loop.is_some(), "loop section dropped");
        assert!(health.imu.is_some(), "imu section dropped");
        // And the number *this* verdict was based on: "no robot on the motor bus" is only
        // actionable next to the count of attempts behind it.
        assert_eq!(health.bus.startup_failures, 4);
    }

    /// The loop section must carry the numbers the verdict was decided from, so a reader can
    /// check it rather than take it on faith.
    ///
    /// That distinction has already paid once: 43.9 Hz with `missed = 0` is a loop being
    /// *woken* late, not a loop doing too much, and the two have entirely different fixes.
    #[test]
    fn the_loop_section_reports_what_the_verdict_used() {
        let s = state();
        ticked(&s, 2490);
        s.achieved_hz.store(49.8f64.to_bits(), Ordering::Relaxed);
        s.missed.store(3, Ordering::Relaxed);

        let l = s.health().control_loop.expect("loop section");
        assert_eq!(l.achieved_hz, Some(49.8));
        assert_eq!(l.target_hz, 50.0);
        assert_eq!(l.ticks, 2490);
        assert_eq!(l.missed, 3);

        // Unmeasured stays unmeasured rather than becoming 0 Hz — that would describe a
        // stopped loop, which is the opposite of "started less than a second ago".
        s.achieved_hz.store(0, Ordering::Relaxed);
        assert_eq!(s.health().control_loop.unwrap().achieved_hz, None);
    }

    /// The hottest joint is named, not merely measured. "48 °C" prompts "which one?", and the
    /// answer decides whether it is the knee holding the robot up or something wrong.
    #[test]
    fn thermals_name_the_hottest_joint() {
        let s = state();
        ticked(&s, 100);
        let knee = duck_control::JOINT_NAMES
            .iter()
            .position(|n| *n == "left_knee")
            .unwrap();
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(36.0f64.to_bits(), Ordering::Relaxed);
        s.motor_hottest.store(knee as u32, Ordering::Relaxed);

        let motors = s.health().motors.expect("thermals");
        assert_eq!(motors.hottest, "left_knee");
        assert_eq!(motors.max_c, 48.0);
        assert_eq!(motors.mean_c, 36.0);

        // A servo cooking must not change the verdict, for the same reason a flat pack must
        // not: it is a fact about the robot, not evidence about the release.
        assert!(s.health().healthy);
    }

    /// Unread thermals are absent, not 0 °C — which would read as a robot in a freezer.
    #[test]
    fn unread_thermals_are_absent() {
        let s = state();
        ticked(&s, 1);
        assert!(s.health().motors.is_none());
        assert!(s.health().cpu_temp_c.is_none());
        assert!(s.health().cpu_throttle.is_none());
    }

    /// Board and servo temperatures are separate readings, and the case that justifies both is
    /// them disagreeing: a board cooking behind a blocked vent while the motors sit idle and
    /// cool. One number could not express it.
    #[test]
    fn a_hot_board_and_cool_motors_are_both_reported() {
        let s = state();
        ticked(&s, 100);
        s.cpu_temp_c.store(84.0f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(31.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert_eq!(health.cpu_temp_c, Some(84.0));
        assert_eq!(health.motors.expect("thermals").max_c, 31.0);
        // And neither touches the verdict — a warm afternoon is not a bad release.
        assert!(health.healthy);
    }

    /// A board wound down to a fraction of its clock is still healthy. The rule the battery
    /// and the servos already follow, and it matters most here: a duck throttled to 408 MHz
    /// walks badly, and rolling the release back would judge its replacement on the same hot
    /// board — so a robot that got warm once could never be updated again.
    #[test]
    fn a_throttled_board_is_reported_and_still_healthy() {
        let s = state();
        ticked(&s, 100);
        s.cpu_temp_c.store(95.0f64.to_bits(), Ordering::Relaxed);
        s.cpu_throttle
            .store(Some(std::sync::Arc::new(proto::CpuThrottle {
                level: 6,
                max_level: 6,
                khz: 408_000,
                max_khz: 1_800_000,
            })));

        let health = s.health();
        let throttle = health.cpu_throttle.expect("the reading was published");
        assert!(throttle.throttled());
        assert_eq!(throttle.khz, 408_000);
        assert!(health.healthy);
    }

    /// **A quack while the bus is down is played, not left queued.** Before this, sounds were
    /// taken only by the control loop's tick, and a robot with servos missing never ticks.
    #[test]
    fn the_waiting_voice_takes_sounds_while_there_is_no_loop() {
        let dir = tempfile::tempdir().unwrap();
        let mut params = Params::default();
        params.audio.enabled = true;
        // No bank: `play` logs once and spawns nothing, so this runs off a board.
        params.audio.bank = dir.path().join("no-bank");
        let intents = Arc::new(Intents::new());

        let voice = WaitingVoice::start(&params, Arc::clone(&intents)).expect("audio is on");
        intents.request_sound(proto::SoundParams {
            tag: proto::SoundTag::Chirp,
            hold: None,
            muffled: false,
        });
        std::thread::sleep(WAITING_VOICE_POLL * 10);
        assert!(
            intents.take_sounds().is_empty(),
            "the waiting voice should have taken it"
        );

        // Dropped, it stops taking: from here the loop owns the sounds.
        drop(voice);
        intents.request_sound(proto::SoundParams {
            tag: proto::SoundTag::Chirp,
            hold: None,
            muffled: false,
        });
        std::thread::sleep(WAITING_VOICE_POLL * 5);
        assert_eq!(intents.take_sounds(), vec![proto::SoundTag::Chirp]);
    }

    /// Audio off is no voice at all, waiting or not.
    #[test]
    fn no_waiting_voice_with_audio_off() {
        let mut params = Params::default();
        params.audio.enabled = false;
        assert!(WaitingVoice::start(&params, Arc::new(Intents::new())).is_none());
    }

    /// While waiting, health must say *why*. The update system quotes this string as the
    /// reason it rolled a release back, and "control loop has not completed a cycle yet"
    /// describes a robot that is about to start, not one that cannot see its servos.
    #[test]
    fn health_names_the_bus_while_waiting_for_it() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(
            reason.contains("motor bus") && reason.contains("servo power"),
            "unactionable reason: {reason}"
        );
    }

    /// Some servos answering is a robot with parts unplugged, and the reason names those parts
    /// rather than sending someone to the power switch.
    #[test]
    fn health_names_the_servos_that_did_not_answer() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);
        s.bus_missing.store(Arc::new(vec![32, 33, 34]));

        let health = s.health();
        assert!(
            health.degraded,
            "a bench board must not roll a release back"
        );
        assert_eq!(health.bus.missing, vec![32, 33, 34]);
        let reason = health.reason.unwrap();
        assert!(
            reason.contains("servos 32 head_yaw, 33 head_roll, 34 mouth not answering"),
            "{reason}"
        );
        assert!(!reason.contains("servo power"), "{reason}");

        s.bus_missing.store(Arc::new(vec![13]));
        let reason = s.health().reason.unwrap();
        assert!(
            reason.starts_with("servo 13 right_knee not answering"),
            "{reason}"
        );
        assert!(reason.contains("is it plugged in?"), "{reason}");
    }

    /// Every servo answering and the IMU board silent is a robot with its IMU unplugged, not "no
    /// robot on the motor bus" — which is what this said, because the first combined read was the
    /// only thing that ever asked the IMU anything.
    #[test]
    fn health_names_a_silent_imu_board_rather_than_the_whole_bus() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);
        s.imu_missing.store(true, Ordering::Relaxed);

        let health = s.health();
        assert!(
            health.degraded,
            "a bench board must not roll a release back"
        );
        assert!(health.imu.expect("always attached").missing);
        let reason = health.reason.unwrap();
        assert!(
            reason.starts_with("the IMU board (id 200) is not answering"),
            "{reason}"
        );
        assert!(!reason.contains("no robot"), "{reason}");
    }

    /// **The regression.** A bus that cannot be *opened* — or whose register check fails,
    /// which is what an unpowered board does — used to fall off the end of the control
    /// thread. No loop was created and nothing had been recorded, so health fell back to
    /// "control loop has not completed a cycle yet" for the life of the process: the one
    /// message that says nothing about the cause. Retrying the first *read* did not help,
    /// because execution never reached it.
    #[tokio::test(start_paused = true)]
    async fn a_bus_that_cannot_be_opened_is_reported_rather_than_abandoned() {
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let waiter_state = Arc::clone(&s);
        let nowhere = params::Bus {
            port: "/dev/definitely-not-a-bus".into(),
            ..Default::default()
        };
        let handle =
            tokio::spawn(async move { open_bus_waiting(&nowhere, &waiter_state).await.is_none() });

        // Bounded, so a regression fails rather than hanging CI.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            s.startup_bus_failures.load(Ordering::Relaxed) > 0,
            "an unopenable bus must be recorded, or health cannot explain the silence"
        );
        // Which is exactly what health needs to name it and to pass the update gate.
        assert!(s.health().degraded);

        s.shutdown.store(true, Ordering::Relaxed);
        assert!(handle.await.unwrap(), "must give up only on shutdown");
    }

    /// A silent bus must be *degraded*, not unhealthy: it reports the same before and after
    /// a swap, so rolling a release back cannot fix it and only wastes an update. An
    /// unpowered bench board is the case that has to keep updating.
    #[test]
    fn a_silent_bus_is_degraded_rather_than_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.degraded,
            "an unpowered board would roll back releases"
        );
    }

    // ── the policy channel ───────────────────────────────────────────────
    //
    // `docs/design/policy-channel-design.md`. These are the rules that keep `policy load` from
    // being a way to break a robot: what is refused before anything is queued, and what a
    // failure costs.

    fn shape_error(path: &str) -> PolicyError {
        PolicyError::Shape {
            path: PathBuf::from(path),
            what: "observation width",
            expected: "61".into(),
            got: "51".into(),
        }
    }

    /// **A board with no ONNX Runtime must keep its overrides.**
    ///
    /// The failure this prevents is quiet and total: without the check, a missing dylib fails
    /// every path in turn, each failure reads as "that slot's file is bad", and a robot silently
    /// loses its whole policy configuration because a library was not installed. The daemon then
    /// runs release defaults it was told not to, while the config file still says otherwise.
    #[test]
    fn a_fault_that_names_no_file_drops_nothing() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        policy.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| {
            Err(PolicyError::RuntimeMissing {
                searched: "libonnxruntime.so".into(),
                detail: "cannot open shared object file".into(),
            })
        });

        assert_eq!(
            policy.slot(Slot::Walk).as_deref(),
            Some(std::path::Path::new("/srv/mine.onnx")),
            "a missing runtime is not evidence against anybody's file"
        );
        assert!(policy.slot(Slot::Roulade).is_some());
        assert!(errors.get(Slot::Walk).is_none(), "and nothing to report");
    }

    /// An override that will not load costs its slot, and the slot falls back to the default
    /// rather than emptying — a robot that loses `walk` cannot walk at all.
    #[test]
    fn an_unloadable_override_falls_back_to_the_default() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            Err(shape_error(&path.display().to_string()))
        });

        assert!(policy.slot(Slot::Walk).is_none(), "the override is dropped");
        assert_eq!(
            policy.resolved().walk,
            PathBuf::from(params::POLICY_DIR).join("velstand.onnx"),
            "and the slot resolves to this robot's own policy"
        );
        let reason = errors.get(Slot::Walk).expect("the reason is kept");
        assert!(reason.contains("51"), "and it names the shape: {reason}");
    }

    /// **Only overrides are dropped.** An official path that will not load is a broken release,
    /// and it has to reach the health gate as unhealthy — that is what rolls it back. Quietly
    /// falling back would leave a duck standing still and a release that passed.
    #[test]
    fn an_official_path_is_never_validated_away() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let asked = std::cell::RefCell::new(Vec::new());
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            asked.borrow_mut().push(path.display().to_string());
            Ok(())
        });

        assert_eq!(
            asked.into_inner(),
            vec!["/srv/mine.onnx".to_string()],
            "the six slots resolving to release defaults are not this check's business"
        );
    }

    fn skill(name: &str, path: &str) -> params::SkillDef {
        params::SkillDef {
            name: name.to_owned(),
            path: Some(PathBuf::from(path)),
            duration: 4.0,
            ..Default::default()
        }
    }

    fn missing(path: &std::path::Path) -> PolicyError {
        PolicyError::Read {
            path: path.to_owned(),
            source: std::io::Error::from(std::io::ErrorKind::NotFound),
        }
    }

    /// Refuses exactly the files listed, as a board without them would.
    fn all_but<'a>(
        gone: &'a [&'a str],
    ) -> impl Fn(&std::path::Path) -> Result<(), PolicyError> + 'a {
        move |path| match gone.iter().any(|g| std::path::Path::new(g) == path) {
            true => Err(missing(path)),
            false => Ok(()),
        }
    }

    /// The names a resolved config answers to, which is what the controller is built from.
    fn skill_names(policy: &params::PolicyParams) -> Vec<String> {
        PolicyNames::of(&policy.resolved()).skills
    }

    /// **A configured skill whose file is gone costs that skill and nothing else.** It used to fail
    /// the whole load: no controller, no walking, and an unhealthy verdict that rolled back every
    /// daemon release over a file none of them could have supplied.
    #[test]
    fn a_missing_skill_is_dropped_and_the_rest_are_kept() {
        let mut policy = params::PolicyParams {
            skills: vec![
                skill("grasp", "/srv/grasp.onnx"),
                skill("bow", "/srv/bow.onnx"),
            ],
            ..Default::default()
        };
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, all_but(&["/srv/grasp.onnx"]));

        assert_eq!(
            skill_names(&policy),
            ["roulade", "kick_left", "kick_right", "bow"]
        );
        assert!(policy.slot(Slot::Walk).is_some(), "the slots are untouched");
        assert_eq!(errors.skills.len(), 1);
        let (name, reason) = &errors.skills[0];
        assert_eq!(name, "grasp");
        assert!(reason.contains("/srv/grasp.onnx"), "{reason}");
        assert!(!reason.contains("instead"), "nothing replaced it: {reason}");
    }

    /// **An entry running the release's own file is never dropped.** Retuning a built-in writes one,
    /// with the path or without, and that file not loading is a broken bundle: it has to reach the
    /// health gate as unhealthy.
    #[test]
    fn a_skill_running_the_releases_own_file_is_not_dropped() {
        let shipped = PathBuf::from(params::POLICY_DIR).join("ball_kick_left.onnx");
        let mut policy = params::PolicyParams {
            skills: vec![
                skill("kick_left", &shipped.display().to_string()),
                params::SkillDef {
                    path: None,
                    ..skill("roulade", "")
                },
            ],
            ..Default::default()
        };
        let before = policy.skills.clone();
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| Err(missing(path)));

        assert_eq!(policy.skills, before);
        assert!(errors.skills.is_empty());
    }

    /// No ONNX Runtime fails every file alike, so it is evidence against none of them.
    #[test]
    fn a_fault_that_names_no_file_drops_no_skill() {
        let mut policy = params::PolicyParams {
            skills: vec![skill("grasp", "/srv/grasp.onnx")],
            ..Default::default()
        };
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| {
            Err(PolicyError::RuntimeMissing {
                searched: "libonnxruntime.so".into(),
                detail: "cannot open shared object file".into(),
            })
        });

        assert_eq!(policy.skills.len(), 1);
        assert!(errors.skills.is_empty());
    }

    /// An entry that replaced a shipped skill gives the shipped one back, with its own timing.
    #[test]
    fn an_unloadable_replacement_falls_back_to_the_shipped_skill() {
        let shipped = params::PolicyParams::default().resolved();
        let mut policy = params::PolicyParams {
            skills: vec![skill("roulade", "/srv/roll.onnx")],
            ..Default::default()
        };
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| Err(missing(path)));

        assert_eq!(policy.resolved().skills, shipped.skills);
        let (name, reason) = &errors.skills[0];
        assert_eq!(name, "roulade");
        assert!(reason.contains("this robot's own roulade"), "{reason}");
    }

    /// `[policy] roulade` decides what the skill runs, so the entry's own file is not opened — but
    /// once that slot is itself dropped, the entry is what would run, and it is checked.
    #[test]
    fn a_skill_entry_is_judged_only_when_its_file_would_run() {
        let policy = || {
            let mut policy = params::PolicyParams {
                skills: vec![skill("roulade", "/srv/entry.onnx")],
                ..Default::default()
            };
            policy.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/slot.onnx")));
            policy
        };

        let (mut shadowed, mut errors) = (policy(), OverrideErrors::default());
        let check = all_but(&["/srv/entry.onnx"]);
        drop_unloadable_overrides_with(&mut shadowed, &mut errors, check);
        assert_eq!(shadowed.skills.len(), 1, "its timing is still in use");
        assert!(errors.skills.is_empty());

        let (mut both, mut errors) = (policy(), OverrideErrors::default());
        drop_unloadable_overrides_with(&mut both, &mut errors, |path| Err(missing(path)));
        assert!(both.skills.is_empty() && both.slot(Slot::Roulade).is_none());
        assert!(errors.get(Slot::Roulade).is_some());
        assert_eq!(errors.skills.len(), 1);
    }

    /// A slot loaded or reset says nothing about a skill whose file is still gone; only a reload,
    /// which checks every entry again, starts clean.
    #[test]
    fn a_dropped_skill_stays_reported_until_a_reload() {
        let mut errors = OverrideErrors::default();
        errors.set(Slot::Walk, "gone".into());
        errors.skills.push(("grasp".into(), "gone".into()));

        let reset_walk = errors.after(&intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        });
        assert!(reset_walk.get(Slot::Walk).is_none());
        assert_eq!(reset_walk.skills.len(), 1);

        let reset_all = errors.after(&intents::PolicyChange::ResetAll);
        assert!(reset_all.slots.is_empty());
        assert_eq!(reset_all.skills.len(), 1);

        let reloaded = errors.after(&intents::PolicyChange::Reload);
        assert!(reloaded.slots.is_empty() && reloaded.skills.is_empty());
    }

    /// **The whole of what a person sees for a dropped skill**: degraded and not unhealthy, the
    /// entry still listed with why, and the same reason from `robot.do` and from a button bound to
    /// it — rather than "no such skill" about a name that is plainly in the config.
    #[test]
    fn a_dropped_skill_is_named_everywhere_it_is_asked_about() {
        let text = "[pad]\nx = \"grasp\"\n[[policy.skill]]\nname = \"grasp\"\n\
                    path = \"/srv/grasp.onnx\"\nduration = 4.0\n";
        let (_dir, s) = state_over(text);
        s.ticks.store(1, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);
        // What the loop publishes at startup on a board without the file.
        let mut policy = params::Params::load(&s.config_path, false).unwrap().policy;
        let mut errors = OverrideErrors::default();
        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| Err(missing(path)));
        s.policies
            .store(Arc::new(PolicyNames::of(&policy.resolved())));
        s.skill_errors.store(Arc::new(errors.skills));

        let health = s.health();
        assert!(!health.healthy);
        assert!(health.degraded, "this must not roll a release back");
        let reason = health.reason.unwrap();
        assert!(reason.contains("grasp: "), "it names the skill: {reason}");
        assert!(reason.contains("/srv/grasp.onnx"), "and why: {reason}");

        let listed = skills_report(&s);
        let grasp = listed.skills.iter().find(|k| k.name == "grasp").unwrap();
        assert!(grasp.error.as_deref().unwrap().contains("/srv/grasp.onnx"));
        let mut others = listed.skills.iter().filter(|k| k.name != "grasp");
        assert!(others.all(|k| k.error.is_none()));

        let intents = Intents::default();
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);
        let refused: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "grasp".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap();
        assert!(reason.contains("would not load"), "{reason}");
        assert!(!intents.take_skills().any(), "a refusal must not queue");

        let bindings = pad_bindings_report(&s.config_path, &s).bindings;
        let x = bindings.iter().find(|b| b.button == "x").unwrap();
        assert!(x.error.as_deref().unwrap().contains("would not load"));

        let bind = bind_pad_request(
            &proto::PadBindParams {
                button: "y".into(),
                skill: Some("grasp".into()),
            },
            &s,
        );
        assert!(!bind.accepted);
        assert!(bind.reason.unwrap().contains("would not load"));
        assert_eq!(
            std::fs::read_to_string(&s.config_path).unwrap(),
            text,
            "the config file is not ours to repair"
        );
    }

    /// **The health-gate rule.** A slot running its default because somebody's override went
    /// missing is degraded, never unhealthy.
    ///
    /// Get this wrong and a stale config line rolls back every daemon release that follows it:
    /// the robot is unhealthy at boot, the gate reverts, the next release fails the same way, and
    /// nothing in the update could ever have supplied the file. Degraded passes the gate and
    /// still says what is wrong.
    #[test]
    fn a_slot_that_fell_back_is_degraded_and_not_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/mine.onnx: observation width is 51, expected 61".into());
        s.policy_slots.store(Arc::new(slots));

        let health = s.health();
        assert!(!health.healthy);
        assert!(health.degraded, "this must not roll a release back");
        let reason = health.reason.unwrap();
        assert!(reason.contains("walk"), "it names the slot: {reason}");
        assert!(reason.contains("51"), "and the reason: {reason}");
    }

    /// A slot name this build does not have must come back as a refusal listing the ones it does.
    /// `ground_pick` against `groundPick` is the mistake worth costing one line rather than a
    /// debugging session.
    #[test]
    fn an_unknown_slot_is_refused_with_the_names() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("groundPick".into()),
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("ground_pick"), "{reason}");
        assert!(intents.take_policy_change().is_none(), "nothing was queued");
    }

    /// **`robot.loadPolicy` writes the file.** A slot is a config key and nothing else, so a
    /// swap nothing records is one the next restart undoes — which made the method and
    /// `robotctl policy load` the same words with different durability depending on who asked.
    ///
    /// A reset is the half testable without a runtime: it takes the same path and skips only the
    /// shape gate. It also covers the case worth being sure about, where the loop has nothing to
    /// do and the *file* does — a hand-edited override nobody restarted into is reconciled here,
    /// and the caller is told, because it is the only visible sign that the next boot changed.
    #[test]
    fn a_reset_clears_the_config_key_even_when_the_loop_has_nothing_to_do() {
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\nwalk = \"/srv/never-loaded.onnx\"\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(!written.contains("never-loaded"), "{written}");
        let reason = result.reason.expect("the loop had nothing to do");
        assert!(
            reason.contains("robotd.toml"),
            "it says the file moved: {reason}"
        );
    }

    /// `robotd`'s working directory is not the caller's, so a relative path names a different
    /// file at each end. Refused rather than resolved against whatever the daemon happens to be
    /// sitting in.
    #[test]
    fn a_relative_policy_path_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("mine.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("absolute"));
        assert!(intents.take_policy_change().is_none());
    }

    /// The one combination the wire type can express and nothing means. Refused with the thing
    /// the caller probably meant, because "omit both" is not guessable from a rejection.
    #[test]
    fn a_path_without_a_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("omit both"));
    }

    /// The sentinel that switches a slot off has to reach the loop: it names no file, so the
    /// absolute-path rule and the shape check both have to stand aside for it. This is what
    /// `RemiFabre/microduck-flamingo-cycle` needs — it does its own two-foot stand, so the
    /// standing network must not be selectable by command magnitude.
    #[test]
    fn a_slot_can_be_switched_off_by_name() {
        // A real file, because an accepted load is recorded in one before it is queued.
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("stand".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Slot {
                slot: Slot::Stand,
                path: Some(PathBuf::from("none"))
            })
        );
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(
            written.contains("stand = \"none\""),
            "the sentinel is recorded, or the next boot undoes it: {written}"
        );
    }

    /// **The walking slot cannot be switched off**, and asking must be refused rather than
    /// accepted-then-ignored.
    ///
    /// It was accepted, and `resolved` panicked on the result — in the control thread, so the
    /// robot stopped ticking while the daemon carried on answering its socket, and the config it
    /// had already written panicked the same way at every restart after.
    #[test]
    fn the_walking_slot_cannot_be_switched_off() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(
            reason.contains("policy reset walk"),
            "with the way out: {reason}"
        );
        assert!(intents.take_policy_change().is_none(), "and nothing queued");
    }

    /// A board that already has `walk = "none"` — written before it was refused — must come up
    /// walking and say why, not carry the fault forever. Degraded, like every other override this
    /// board cannot honour: the release is fine, and rolling one back would fix nothing.
    #[test]
    fn a_config_that_disables_walking_is_repaired_at_startup() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("none")));
        let mut errors = OverrideErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| Ok(()));

        assert!(policy.slot(Slot::Walk).is_none(), "the line is dropped");
        assert!(
            policy.resolved().walk.starts_with(params::POLICY_DIR),
            "and the robot walks"
        );
        assert!(
            errors
                .get(Slot::Walk)
                .unwrap()
                .contains("cannot be switched off"),
            "and health says so"
        );
    }

    /// But "switch off" needs a slot to switch off. Without one it is indistinguishable from
    /// asking to reset everything, and guessing between those two is not on.
    #[test]
    fn switching_off_with_no_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(intents.take_policy_change().is_none());
    }

    /// Writing an override a disabled loop will never read is a config edit that silently does
    /// nothing — the exact failure `robotctl policy load` exists to remove.
    #[test]
    fn loading_is_refused_while_policies_are_disabled() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("disabled"));
    }

    /// **Resetting a slot nobody overrode is an acceptance with nothing behind it.**
    ///
    /// The report from a board: `policy reset` on an untouched robot still sent it home, reloaded
    /// seven networks and came back to exactly what it was running. The caller asked for a state
    /// and already had it, which is what `robot.setMode` has always called an acceptance.
    #[test]
    fn resetting_an_untouched_slot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(
            result.accepted,
            "asking for the state you have is not an error"
        );
        let reason = result
            .reason
            .expect("an acceptance that did nothing says so");
        assert!(reason.contains("already"), "{reason}");
        assert!(
            intents.take_policy_change().is_none(),
            "and the loop is never told to go home"
        );
    }

    /// The same for the whole-robot reset, which is the one somebody types when they are not sure
    /// what they changed — and therefore the one most often already true.
    #[test]
    fn resetting_everything_on_an_untouched_robot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_some(), "nothing to do, and it says so");
        assert!(intents.take_policy_change().is_none());
    }

    /// One overridden slot is enough to make a whole-robot reset real work. The short-circuit is
    /// an optimisation, and an optimisation that skipped a reset somebody needed would be a bug
    /// that hides the file they are trying to get rid of.
    #[test]
    fn one_override_makes_a_whole_reset_real_work() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::KickLeft, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "there is work to do: {:?}",
            result.reason
        );
        // Also the proof that the naming-neither-slot-nor-file shape reaches the loop at all,
        // rather than being caught by one of the refusals above it.
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::ResetAll)
        );
    }

    /// **A slot that fell back is never "already done".**
    ///
    /// An override that failed at boot was dropped in memory, so the slot reads as
    /// not-overridden and running the default — indistinguishable from a slot nobody touched.
    /// Short-circuiting there would make `policy reset` refuse to clear the one thing it is most
    /// needed for: the error, and the config line still causing it at every boot.
    #[test]
    fn a_slot_that_fell_back_is_never_already_done() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/gone.onnx: No such file".into());
        s.policy_slots.store(Arc::new(slots));

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "clearing the error is the work: {:?}",
            result.reason
        );
        assert!(intents.take_policy_change().is_some());
    }

    /// **The index a client's skill name resolves to must be the index the loop runs.**
    ///
    /// Three lists are derived from the resolved skills — the names `robot.policies` publishes,
    /// the paths handed to `Policy`, and the definitions the controller reads for durations —
    /// and a client's request is routed by *position* in the first. If they ever disagreed in
    /// length or order, asking for one skill would run another, which is the kind of wrong that
    /// looks like a bad policy rather than a bad index.
    ///
    /// They agree because `resolved_skills` drops anything whose path does not resolve, so every
    /// surviving entry contributes exactly one element to each list. This pins that.
    #[test]
    fn every_derived_skill_list_is_the_same_length_and_order() {
        let mut params = Params::default();
        params.policy.skills = vec![
            params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                chain: false,
                ..Default::default()
            },
            // Switched off, so it must contribute to none of the three.
            params::SkillDef {
                name: "kick_right".into(),
                path: Some(PathBuf::from("none")),
                duration: 0.5,
                chain: false,
                ..Default::default()
            },
        ];
        let resolved = params.policy.resolved();

        let published = PolicyNames::of(&resolved).skills;
        let paths: Vec<_> = resolved
            .skills
            .iter()
            .filter_map(|s| s.resolved_path())
            .collect();

        assert_eq!(
            published,
            vec![
                "roulade".to_string(),
                "kick_left".to_string(),
                "polite-bow".to_string()
            ],
            "kick_right is switched off and roulade keeps its place"
        );
        assert_eq!(paths.len(), published.len(), "one path per published name");
        assert_eq!(
            resolved.skills.len(),
            published.len(),
            "and one definition per path"
        );
    }

    /// **A skill asked for while the policy is not driving is refused, not accepted.**
    ///
    /// The loop drops a skill request unless `enabled` and homed, and said so only in the
    /// journal — so the answer to a client was "accepted" followed by a robot that did nothing.
    /// That is the same silence that made a policy load look broken earlier, and it is worth a
    /// sentence rather than a log line nobody is tailing.
    ///
    /// The message names the pad and nothing else, because nothing else can start the policy:
    /// `robotctl robot` has `init` and `relax` and no `enable`.
    #[test]
    fn a_skill_before_start_is_refused_with_what_to_do() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("Start"), "{reason}");
        assert_eq!(intents.take_skills().skills, 0, "and nothing was queued");
    }

    /// Enabled but still ramping home is its own answer — it resolves on its own in a second,
    /// which "press Start" would send somebody chasing the wrong thing.
    #[test]
    fn a_skill_mid_ramp_says_to_wait() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
                command: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("home pose"));
    }

    /// **A reload picks up a skill added since startup.**
    ///
    /// Adding one is a config write, and a robot only has the skills its loop resolved — so
    /// without re-reading the file, `policy add` meant `systemctl restart robotd`, which is a
    /// poor answer to "I want to try a gait".
    #[test]
    fn a_reload_re_reads_the_skills_from_disk() {
        let dir = tempfile::tempdir().unwrap();
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").unwrap();
        assert_eq!(
            params::Params::load(&config, false)
                .unwrap()
                .policy
                .resolved()
                .skills
                .len(),
            3,
            "the built-in three"
        );

        std::fs::write(
            &config,
            "[policy]\n[[policy.skill]]\nname = \"polite-bow\"\npath = \"/srv/bow.onnx\"\nduration = 4.0\n",
        )
        .unwrap();
        let names: Vec<String> = params::Params::load(&config, false)
            .unwrap()
            .policy
            .resolved()
            .skills
            .iter()
            .map(|s| s.name.clone())
            .collect();
        assert!(names.contains(&"polite-bow".to_string()), "{names:?}");
    }

    /// **A live mode switch survives a reload.** `robot.setMode` deliberately does not write
    /// config, so adopting the file's mode would undo a switch as a side effect of adding a
    /// skill — a duck on wheels quietly going back to legs because somebody tried a bow.
    #[test]
    fn a_reload_keeps_the_mode_the_robot_is_in() {
        let mut on_disk = params::PolicyParams::default();
        assert_eq!(on_disk.mode, Mode::Walk, "the file says walk");

        // What the loop does: take the file's `[policy]`, keep the mode it is running.
        let live = Mode::Roller;
        on_disk.mode = live;
        assert_eq!(on_disk.resolved().mode, Mode::Roller);
        assert!(
            on_disk.resolved().walk.ends_with("roller.onnx"),
            "and the roller's own networks with it"
        );
    }

    /// **A reload must not touch anybody's overrides.**
    ///
    /// `Reload` and `ResetAll` both name no slot and no path, and while the intent was a pair of
    /// `Option`s they were the same value — so installing a newer policy set, which ends in a
    /// reload, would have silently thrown away every `robotctl policy load` on the board. Three
    /// things to say needs three things to say them with.
    #[test]
    fn a_reload_is_not_a_reset() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Reload),
            "a reload must be distinguishable from resetting every slot"
        );
    }

    /// And a reload is never short-circuited, because "already loaded" is exactly the answer it
    /// exists to disbelieve: installing a set swaps a symlink underneath unchanged paths, so
    /// every slot still resolves to the same string while the bytes behind it are new.
    #[test]
    fn a_reload_is_queued_even_when_nothing_looks_changed() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        // A robot with no overrides at all — the state `policy reset` would call already done.
        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_none(), "{:?}", result.reason);
        assert!(intents.take_policy_change().is_some());
    }

    /// `homed` rides the read a client already makes, and it has to *move* — a field that is
    /// always false is as useless as no field, because the thing a caller wants to know is when it
    /// stopped being false. A client that installs a policy triggers a reload, the reload sends
    /// the robot home, and the `robot.do` that follows is refused by its own previous call; this
    /// is what it waits on instead.
    #[test]
    fn robot_policies_publishes_the_flag_robot_do_refuses_on() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let read = |s: &RobotState| -> proto::PoliciesResult {
            dispatch(
                s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotPolicies,
            )
            .result_as()
            .unwrap()
        };

        s.homed.store(false, Ordering::Relaxed);
        assert_eq!(
            read(&s).homed,
            Some(false),
            "a robot on its way home says so, rather than saying nothing"
        );

        s.homed.store(true, Ordering::Relaxed);
        assert_eq!(read(&s).homed, Some(true), "and says when it has arrived");

        // The seat, for the same reason and with the same shape: a client choosing between
        // `robot.init` and `robot.do sit_toggle` has no other way to know which one stands a duck
        // up, and guessing sits a standing one down every other press.
        assert_eq!(read(&s).sitting, Some(false), "a duck on its feet says so");
        for (seat, sitting) in [
            (control::Seat::SittingDown, true),
            (control::Seat::Seated, true),
            (control::Seat::Rising, false),
            (control::Seat::Up, false),
        ] {
            s.seat.store(seat.as_u8(), Ordering::Relaxed);
            assert_eq!(read(&s).sitting, Some(sitting), "{seat:?}");
        }
    }

    /// `robot.policies` answers for every slot, including the empty ones, and says where each
    /// file came from. A client rendering a table needs the empty rows too — "this robot has no
    /// standing network" is an answer, not a gap.
    #[test]
    fn robot_policies_reports_every_slot_with_its_origin() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        assert_eq!(result.mode, "walk");
        assert!(result.enabled);
        assert_eq!(result.slots.len(), Slot::ALL.len());
        for slot in &result.slots {
            // `stand` is the empty row by default — velstand stands on its own — and an
            // empty slot has no file to have come from anywhere.
            let expected = (slot.slot != "stand").then_some("official");
            assert_eq!(
                slot.origin.as_deref(),
                expected,
                "a default robot runs the release's own set: {slot:?}"
            );
            assert!(!slot.overridden, "{slot:?}");
            assert!(slot.error.is_none(), "{slot:?}");
        }
    }

    /// The book hears when a slot or a skill starts or stops running a community policy, and
    /// about nothing official.
    #[test]
    fn community_policies_coming_and_going_are_vet_book_events() {
        let library = std::path::Path::new(params::POLICY_LIBRARY);
        let flamingo = library.join("RemiFabre/microduck-flamingo-cycle/main/policy.onnx");
        let ours = library.join("pollen-robotics/microduck-flamingo/main/policy.onnx");
        let bow = library.join("fffiloni/microduck-polite-bow/v2/policy.onnx");

        let base = params::PolicyParams::default();
        let with = |edit: &dyn Fn(&mut params::PolicyParams)| {
            let mut p = base.clone();
            edit(&mut p);
            p.resolved()
        };
        let plain = base.resolved();
        let community_walk = with(&|p| p.walk = Some(flamingo.clone()));
        let official_walk = with(&|p| p.walk = Some(ours.clone()));
        let community_skill = with(&|p| {
            p.skills.push(params::SkillDef {
                name: "polite-bow".into(),
                path: Some(bow.clone()),
                duration: 4.0,
                ..Default::default()
            })
        });

        assert_eq!(
            community_policy_events(&plain, &community_walk),
            vec!["walk now runs RemiFabre/microduck-flamingo-cycle@main (community)"]
        );
        assert_eq!(
            community_policy_events(&community_walk, &plain),
            vec!["walk no longer runs RemiFabre/microduck-flamingo-cycle@main (community)"]
        );
        assert!(
            community_policy_events(&plain, &official_walk).is_empty(),
            "an official policy is not what the book is asking about"
        );
        assert!(community_policy_events(&community_walk, &community_walk).is_empty());
        assert_eq!(
            community_policy_events(&plain, &community_skill),
            vec!["skill polite-bow now runs fffiloni/microduck-polite-bow@v2 (community)"]
        );
        assert_eq!(
            community_policy_events(&community_skill, &plain),
            vec!["skill polite-bow no longer runs fffiloni/microduck-polite-bow@v2 (community)"]
        );
    }

    /// The three origins, told apart by the path — because the path is made of the answer.
    #[test]
    fn origin_comes_from_where_the_file_lives() {
        use std::path::Path;

        assert_eq!(
            origin_of(&Path::new(params::POLICY_DIR).join("alpha_walking.onnx")),
            "official",
            "the set the robot fetched from our own repo"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("pollen-robotics/microduck-flamingo/main/policy.onnx")
            ),
            "official",
            "and one fetched singly from the same org"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("RemiFabre/microduck-flamingo-cycle/main/policy.onnx")
            ),
            "community",
            "a stranger's, which is the whole point of the label"
        );
        assert_eq!(
            origin_of(Path::new("/home/pierre/my_walking.onnx")),
            "local",
            "and something somebody scp'd, which has no provenance at all"
        );
    }

    /// The library root itself, with no org under it, must not read as official — the org is the
    /// evidence, and a path with none of it is not a claim to anything.
    #[test]
    fn the_bare_library_root_is_not_official() {
        assert_eq!(
            origin_of(std::path::Path::new(params::POLICY_LIBRARY)),
            "local"
        );
    }

    /// An overridden slot must report as such, and a file outside the release is not `official`
    /// — the badge is what the whole origin split rests on, so it cannot be decoration.
    #[test]
    fn an_override_reports_as_local_and_overridden() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        let walk = result
            .slots
            .iter()
            .find(|s| s.slot == "walk")
            .expect("walk is always reported");
        assert_eq!(walk.origin.as_deref(), Some("local"));
        assert!(walk.overridden);
        assert_eq!(walk.path.as_deref(), Some("/srv/mine.onnx"));
    }

    /// A user config layer that was set aside is degraded, for the same reason as a slot that
    /// fell back: it is this board's file, and an update that rolled back over it would roll back
    /// every release after it too. It still names the file somebody has to fix.
    #[test]
    fn a_set_aside_user_config_is_degraded_and_names_the_file() {
        let params = Params {
            user_layer_rejected: Some(
                "parsing /var/lib/robot/robotd.toml: expected `]` at line 1".into(),
            ),
            ..Params::default()
        };
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(health.degraded, "this must not roll a release back");
        let reason = health.reason.unwrap();
        assert!(reason.contains("/var/lib/robot/robotd.toml"), "{reason}");
    }

    /// The other unhealthy states *are* evidence about the release, so they must not be
    /// degraded — otherwise auto-rollback stops working for the cases it exists for.
    #[test]
    fn a_broken_control_loop_is_not_degraded() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(!health.degraded, "this must still roll back");
    }

    /// A run of failed reads on a running loop, with servos the ping round found silent, is the
    /// robot it would be on its next boot: degraded, naming them. It was unhealthy — the verdict
    /// that blames the release — for no reason but having been unplugged after `robotd` started.
    #[test]
    fn servos_unplugged_on_a_running_loop_are_degraded_not_unhealthy() {
        let s = state();
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);
        s.bus_missing.store(Arc::new(vec![32, 33]));

        let health = s.health();
        assert!(health.degraded, "a cable must not roll a release back");
        assert_eq!(health.bus.missing, vec![32, 33]);
        let reason = health.reason.unwrap();
        assert!(
            reason.starts_with("servos 32 head_yaw, 33 head_roll not answering on the motor bus"),
            "{reason}"
        );
        assert!(reason.contains("consecutive failed reads"), "{reason}");
        assert!(reason.contains("are they plugged in?"), "{reason}");
    }

    /// Every servo silent mid-run is servo power gone, which is degraded at boot too.
    #[test]
    fn servo_power_lost_on_a_running_loop_is_degraded() {
        let s = state();
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);
        s.bus_missing.store(Arc::new(proto::JOINT_IDS.to_vec()));

        let health = s.health();
        assert!(health.degraded);
        let reason = health.reason.unwrap();
        assert!(
            reason.starts_with("no robot on the motor bus after"),
            "{reason}"
        );
    }

    /// And the IMU board, when it is the one that went quiet.
    #[test]
    fn an_imu_board_unplugged_on_a_running_loop_is_degraded() {
        let s = state();
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);
        s.imu_missing.store(true, Ordering::Relaxed);

        let health = s.health();
        assert!(health.degraded);
        assert!(health.imu.expect("always attached").missing);
        let reason = health.reason.unwrap();
        assert!(reason.starts_with("the IMU board (id 200)"), "{reason}");
    }

    /// Before any read is attempted there is nothing to blame, so the plain starting-up
    /// message is still the honest one.
    #[test]
    fn health_says_merely_starting_before_the_first_read_fails() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let reason = s.health().reason.unwrap();
        assert!(reason.contains("not completed a cycle"), "{reason}");
    }

    /// A robot whose bus never answers must still shut down promptly. Waiting forever is
    /// correct; ignoring `systemctl stop` while doing it is not.
    #[tokio::test(start_paused = true)]
    async fn waiting_for_the_bus_still_honours_shutdown() {
        let io = FakeIo::at(DEFAULT_POSITION).failing_reads(u32::MAX);

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
        });

        // Let it fail at least once, so shutdown lands mid-wait rather than before the start.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(s.startup_bus_failures.load(Ordering::Relaxed) > 0);

        s.shutdown.store(true, Ordering::Relaxed);
        handle
            .await
            .expect("the loop must exit when asked, even with no bus");
        assert_eq!(
            s.ticks.load(Ordering::Relaxed),
            0,
            "nothing should have been commanded without a successful read"
        );
    }

    /// `control_loop` takes its IO by value, which makes the fake unreachable afterwards.
    /// This borrows instead so a test can inspect what was written.
    async fn control_loop_probe<T: RobotIo>(io: &mut T, state: Arc<RobotState>, period: Duration) {
        control_loop_probe_with(io, state, Arc::new(Intents::new()), period).await
    }

    /// As above, with the intents the caller wants to drive — for the tests that need to press
    /// Start.
    async fn control_loop_probe_with<T: RobotIo>(
        io: &mut T,
        state: Arc<RobotState>,
        intents: Arc<Intents>,
        period: Duration,
    ) {
        struct Borrowed<'a, T>(&'a mut T);
        impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
            fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
                self.0.read()
            }
            fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
                self.0.write(t)
            }
            fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
                self.0.set_gain(kp)
            }
            fn set_goal_pwm(&mut self, pwm: u16) -> duck_control::io::Result<()> {
                self.0.set_goal_pwm(pwm)
            }
            fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
                self.0.set_torque(on)
            }
            fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
                self.0.reboot(id)
            }
            fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
                self.0.slow_sensors()
            }
            fn census(&mut self) -> duck_control::io::Result<Option<duck_control::Census>> {
                self.0.census()
            }
        }
        control_loop(
            Borrowed(io),
            state,
            intents,
            Params::default(),
            PathBuf::from("/nonexistent/robotd.toml"),
            period,
            noop_poweroff(),
        )
        .await
    }

    /// **A restart must not move the robot**, and that is the invariant the old "never touch torque"
    /// rule existed to protect. It is unchanged: the loop reads, publishes and holds, and asks for no
    /// torque at all until someone enables the policy.
    ///
    /// `torque: None` is the assertion — not `Some(false)`. Nothing wrote to those registers, so an
    /// update that restarts `robotd` mid-stand leaves the servos exactly as they were.
    #[tokio::test]
    async fn a_restart_asks_for_no_torque() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, None, "the loop powered the joints on its own");
        assert_eq!(writes, 0, "torque was written {writes} times at startup");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    /// Enabling a policy that is not there must not power the joints either.
    ///
    /// `robot.enable` means "enable the policy", so bringing the robot up to run one that is disabled
    /// or would not load is work towards nothing — and on a release whose bundle is broken it would
    /// stand the robot up and then hold it there, which reads as working. A robot that should stand
    /// without a policy is what `robotd init` is for.
    #[tokio::test]
    async fn enabling_without_a_policy_leaves_the_joints_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send(io.torque).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(rx.recv().unwrap(), None, "powered up with no policy to run");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    /// **`robot.init` powers the joints and ramps, with no policy anywhere.**
    ///
    /// This is the path CI could not reach before: `enable` requires a loaded policy, and there is no
    /// ONNX Runtime here. `init` deliberately does not, because standing up is a reasonable thing to
    /// ask of a robot with no walking network — which also makes the whole bring-up testable.
    #[tokio::test]
    async fn robot_init_powers_the_joints_and_ramps_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.4;
        // `frozen`, so reported positions do not chase the targets: the ramp has to be driven by the
        // clock rather than by the robot appearing to arrive.
        let io = FakeIo::at(resting).frozen();

        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes, io.last_written))
                .unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes, written) = rx.recv().unwrap();
        assert_eq!(torque, Some(true), "init did not power the joints");
        assert_eq!(writes, 1, "torque written {writes} times, not once");

        // Mid-ramp: commanded somewhere between where it was and home, not either end. The ramp
        // being real is the point — a jump straight to home is the lurch it exists to avoid.
        let written = written.expect("the loop must command something").positions;
        let (from, to) = (resting[0], DEFAULT_POSITION[0]);
        assert!(
            written[0] < from && written[0] > to,
            "commanded {} outside the ramp {from}..{to}",
            written[0]
        );
    }

    /// **`robot.relax` cuts power and goes back to the start**, so the next bring-up ramps from
    /// wherever the robot ended up rather than assuming it is still standing at home.
    #[tokio::test]
    async fn robot_relax_cuts_power_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        // Let the init land, then let go.
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks_at_relax = s.ticks.load(Ordering::Relaxed);
        intents.request_relax();
        while s.ticks.load(Ordering::Relaxed) < ticks_at_relax + 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, Some(false), "relax left the joints powered");
        assert_eq!(writes, 2, "expected one on and one off, got {writes}");
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after relax"
        );
    }

    /// **`robot.rebootMotors` cuts torque, reboots the named servos and returns to limp.**
    #[tokio::test]
    async fn robot_reboot_motors_reboots_the_named_servos_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.reboots.clone(), io.last_gain))
                .unwrap();
        });
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let at = s.ticks.load(Ordering::Relaxed);
        intents.request_reboot_motors(vec![7]);
        while s.ticks.load(Ordering::Relaxed) < at + 4 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        let (torque, reboots, last_gain) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "the joints must be unpowered after a reboot"
        );
        assert_eq!(reboots, vec![7], "only the named servo is rebooted");
        assert_eq!(
            last_gain,
            Some(params.policy.gain),
            "the gain is written again after the reboot"
        );
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after a reboot"
        );
        assert!(
            !intents.snapshot().enabled,
            "a reboot must stop the policy asking to drive"
        );
    }

    /// Relaxing clears `enabled` too. Otherwise the very next tick sees a robot that was asked to
    /// drive, brings it back up, and the robot someone just let go of stands up again.
    #[test]
    fn relaxing_stops_the_policy_asking_to_drive() {
        let intents = Intents::new();
        intents.set_enabled(true);
        intents.request_relax();
        assert!(!intents.snapshot().enabled);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
        // Taken once: a bus transaction per joint is not something to repeat every tick.
        assert_eq!(intents.take_power_request(), None);
    }

    /// The last request wins. Asking to stand up and then to let go within one tick must not stand
    /// the robot up.
    #[test]
    fn the_later_power_request_replaces_the_earlier_one() {
        let intents = Intents::new();
        intents.request_init();
        intents.request_relax();
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
    }

    /// The shutdown's rest ramp: no step at the start, the rest pose at the end, and torque held
    /// through [`REST_HOLD`] before `done`. Tested directly for the home ramp's reason — the sit
    /// that precedes it needs a loaded policy.
    #[test]
    fn the_rest_ramp_starts_at_the_seat_and_holds_the_rest_pose() {
        let since = Instant::now();
        let rest = RestRamp {
            from: DEFAULT_POSITION,
            gain: 30,
            since,
        };

        assert_eq!(rest.target(since), DEFAULT_POSITION);
        let mid = rest.target(since + REST_RAMP / 2);
        for i in 0..NUM_JOINTS {
            let want = (DEFAULT_POSITION[i] + duck_control::REST_POSITION[i]) / 2.0;
            assert!(
                (mid[i] - want).abs() < 1e-9,
                "joint {i}: {} vs {want}",
                mid[i]
            );
        }
        assert_eq!(rest.target(since + REST_RAMP), duck_control::REST_POSITION);
        assert_eq!(
            rest.target(since + REST_RAMP + REST_HOLD / 2),
            duck_control::REST_POSITION,
            "the hold stays at rest"
        );

        assert!(!rest.done(since + REST_RAMP));
        assert!(!rest.done(since + REST_RAMP + REST_HOLD - Duration::from_millis(1)));
        assert!(rest.done(since + REST_RAMP + REST_HOLD));
    }

    /// The ramp itself, which is the part that decides whether a robot stands up or snaps.
    ///
    /// Tested directly because the loop cannot reach it in CI: bringing up requires a loaded policy,
    /// and there is no ONNX Runtime here. What runs on the board is this arithmetic plus one
    /// `set_torque`.
    #[test]
    fn the_home_ramp_starts_where_the_robot_is_and_ends_at_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.5;
        let since = Instant::now();
        let bringup = Bringup::Homing {
            from: resting,
            since,
            to: DEFAULT_POSITION,
        };

        // At the start it commands where the robot already is: no step, no lurch.
        let first = bringup.homing_target(since).expect("ramping");
        assert_eq!(first, resting);

        // Halfway is halfway, per joint.
        let mid = bringup
            .homing_target(since + HOME_RAMP / 2)
            .expect("still ramping");
        assert!(
            (mid[0] - (resting[0] + DEFAULT_POSITION[0]) / 2.0).abs() < 1e-6,
            "{}",
            mid[0]
        );

        // And it ends — `None` is what promotes the state to `Ready`, so a ramp that never
        // finished would leave the policy permanently locked out.
        assert!(bringup.homing_target(since + HOME_RAMP).is_none());
        assert!(
            bringup
                .homing_target(since + HOME_RAMP + Duration::from_secs(1))
                .is_none()
        );

        // The same ramp to the seat ends at the seat, not at home.
        let to_seat = Bringup::Homing {
            from: resting,
            since,
            to: SEAT_POSITION,
        };
        let near_end = to_seat
            .homing_target(since + HOME_RAMP - Duration::from_millis(1))
            .expect("still ramping");
        assert!(
            (near_end[3] - SEAT_POSITION[3]).abs() < 0.01,
            "{near_end:?}"
        );

        // Neither other state ramps anything.
        assert!(Bringup::Limp.homing_target(since).is_none());
        assert!(Bringup::Ready.homing_target(since).is_none());
    }

    /// A bus a test can take down and bring back, for a request that has to arrive on a blind tick.
    struct Flaky {
        inner: FakeIo,
        down: Arc<AtomicBool>,
    }
    impl RobotIo for Flaky {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            if self.down.load(Ordering::Relaxed) {
                return Err(duck_control::io::IoError::Simulated);
            }
            self.inner.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.inner.write(t)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.inner.set_gain(kp)
        }
        fn set_goal_pwm(&mut self, pwm: u16) -> duck_control::io::Result<()> {
            self.inner.set_goal_pwm(pwm)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.inner.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.inner.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.inner.slow_sensors()
        }
        fn imu_stale(&self) -> duck_control::io::ImuStale {
            self.inner.imu_stale()
        }
        fn imu_ready(&self) -> bool {
            self.inner.imu_ready()
        }
        fn census(&mut self) -> duck_control::io::Result<Option<duck_control::Census>> {
            self.inner.census()
        }
    }

    async fn until(what: impl Fn() -> bool, deadline: Duration, or: &str) {
        let started = Instant::now();
        while !what() {
            assert!(started.elapsed() < deadline, "{or}");
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    /// **A mode switch and a policy change cannot both be in flight.** The guard existed one way:
    /// a change is refused while a switch is in flight, because the switch is about to rebuild
    /// everything the change was derived from. The other way was open. A switch accepted while
    /// a load was still on its thread went home, swapped in the other mode's bundle, and then the
    /// load landed and put the old mode's params, networks and slot report back, with
    /// `robot.mode` still reporting the new one. On a robot a load is most of a second, which is
    /// a long time to be holding D-pad up in.
    ///
    /// With no runtime here the load lands within a tick, so the window is the gap between the
    /// thread starting and the loop polling it. Several tries, so that main trips it and the fix
    /// never does. The check after each is the invariant itself: `robot.mode` and the walk slot
    /// name the same mode.
    #[tokio::test]
    async fn a_mode_switch_is_not_undone_by_a_policy_load_that_lands_after_it() {
        let mut params = Params::default();
        // The load has to land for the bug to show, and there is no runtime here to load with.
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION).frozen(),
            Arc::clone(&s),
            Arc::clone(&intents),
            params,
            PathBuf::from("/test/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        let walk_slot = |s: &RobotState| {
            s.policy_slots
                .load()
                .iter()
                .find(|slot| slot.slot == "walk")
                .and_then(|slot| slot.path.clone())
                .unwrap_or_default()
        };
        for attempt in 0..5 {
            let mode = mode_of(s.mode.load(Ordering::Relaxed));
            let target = if mode == Mode::Roller {
                Mode::Walk
            } else {
                Mode::Roller
            };

            intents.request_policy_change(intents::PolicyChange::Slot {
                slot: params::Slot::KickLeft,
                path: None,
            });
            // Taken on the next tick, which starts its load. The switch lands on the tick after.
            let at = s.ticks.load(Ordering::Relaxed);
            until(
                || s.ticks.load(Ordering::Relaxed) > at,
                Duration::from_secs(2),
                "stalled",
            )
            .await;
            intents.request_mode_switch(mode_code(target));

            // A switch that was accepted starts a ramp; give it and the load time to finish.
            let at = s.ticks.load(Ordering::Relaxed);
            until(
                || s.ticks.load(Ordering::Relaxed) >= at + 10,
                Duration::from_secs(2),
                "stalled",
            )
            .await;
            if !s.homed.load(Ordering::Relaxed) {
                tokio::time::sleep(HOME_RAMP + Duration::from_millis(300)).await;
            }

            let mode = mode_of(s.mode.load(Ordering::Relaxed));
            let walk = walk_slot(&s);
            assert_eq!(
                mode == Mode::Roller,
                walk.ends_with("roller.onnx"),
                "attempt {attempt}: robot.mode says {mode:?} and the walk slot is {walk}"
            );
        }

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// The loop itself asks the bus, on a run of failed reads, and health reads what it learned:
    /// degraded naming the servo while it is out, and the names gone once a read succeeds.
    #[tokio::test]
    async fn a_running_loop_names_the_servo_that_went_quiet() {
        let down = Arc::new(AtomicBool::new(false));
        let mut inner = FakeIo::at(DEFAULT_POSITION);
        inner.census = Some(duck_control::Census {
            missing: vec![13],
            imu_answers: true,
        });
        let io = Flaky {
            inner,
            down: Arc::clone(&down),
        };
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        assert!(
            s.bus_missing.load().is_empty(),
            "a working bus is not pinged"
        );

        down.store(true, Ordering::Relaxed);
        until(
            || s.consecutive_errors.load(Ordering::Relaxed) >= s.max_consecutive_errors,
            Duration::from_secs(2),
            "the reads never failed",
        )
        .await;
        // What the loop published, not the whole verdict: a host without ONNX Runtime has a
        // policy error, which outranks the bus — the verdict tests above cover the mapping.
        until(
            || s.bus_missing.load().as_slice() == [13],
            Duration::from_secs(2),
            "the loop never pinged the bus",
        )
        .await;
        let reason = s
            .silent_hardware("after a run")
            .expect("a silent servo is named");
        assert!(
            reason.starts_with("servo 13 right_knee not answering"),
            "{reason}"
        );

        down.store(false, Ordering::Relaxed);
        until(
            || s.consecutive_errors.load(Ordering::Relaxed) == 0,
            Duration::from_secs(2),
            "the bus never came back",
        )
        .await;
        assert!(
            s.bus_missing.load().is_empty(),
            "a good read clears the census"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A switch that lands on a tick with no sample must wait for one, not vanish.
    ///
    /// It used to arm `mode_change` and do nothing else, because homing needs a pose to ramp
    /// from. Nothing ever looked at `mode_change` again until the robot next homed for some
    /// other reason, and every later `robot.setMode` was refused as "already in flight". One
    /// dropped read during a held D-pad, and the mode could not be changed again without
    /// `robot.init` or a restart.
    #[tokio::test]
    async fn a_mode_switch_that_arrives_on_a_blind_tick_is_not_lost() {
        let down = Arc::new(AtomicBool::new(false));
        let io = Flaky {
            inner: FakeIo::at(DEFAULT_POSITION),
            down: Arc::clone(&down),
        };
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });

        // Up and at home, which is the state a switch ramps from.
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        // The bus goes away for longer than the coast, so the loop is blind.
        down.store(true, Ordering::Relaxed);
        until(
            || s.consecutive_errors.load(Ordering::Relaxed) > COAST_TICKS + 1,
            Duration::from_secs(2),
            "the loop never went blind",
        )
        .await;

        // The switch arrives now, and sits through a few blind ticks.
        intents.request_mode_switch(mode_code(Mode::Roller));
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        // The bus comes back. The switch must complete from here.
        down.store(false, Ordering::Relaxed);
        until(
            || mode_of(s.mode.load(Ordering::Relaxed)) == Mode::Roller,
            HOME_RAMP + Duration::from_secs(2),
            "a switch that arrived on a blind tick was lost, and the mode never changed",
        )
        .await;

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A limp robot has no gait to protect and no home to ramp to, so the swap is immediate and
    /// the robot stays limp.
    ///
    /// It used to go `Homing` from `Limp`, which is a ramp written to servos nobody powered, and
    /// then `Ready` — the state that means "torque on, at home" — without a torque write. The
    /// next Start then found `Ready` rather than `Limp`, so the bring-up that turns torque on
    /// never ran, and the policy drove a robot that could not move.
    #[tokio::test]
    async fn a_mode_switch_on_a_limp_robot_swaps_the_policies_and_leaves_it_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let (tx, rx) = std::sync::mpsc::channel();
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
                tx.send(io.torque).unwrap();
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;

        intents.request_mode_switch(mode_code(Mode::Roller));
        until(
            || mode_of(s.mode.load(Ordering::Relaxed)) == Mode::Roller,
            HOME_RAMP + Duration::from_secs(2),
            "the mode never changed",
        )
        .await;
        // Long enough that a ramp, if one was started, has finished and promoted the state.
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(200)).await;
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "a limp robot was promoted to Ready by a mode switch, with no torque written"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        assert_eq!(
            rx.recv().unwrap(),
            None,
            "a mode switch must not touch torque"
        );
    }

    /// A robot on its way down is not switched. Homing from inside the sit would stand it back
    /// up at gain, and then the sit would cut the torque out from under it — #159 by a third door,
    /// after `robot.init` and the enable-driven bring-up.
    ///
    /// The sit itself needs the sitstand network, so this drives the sibling path CI can reach:
    /// no policy, so `robot.shutdown` powers off at once. The gate is the same one.
    #[tokio::test]
    async fn a_mode_switch_after_power_off_is_refused() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        intents.request_shutdown();
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        intents.request_mode_switch(mode_code(Mode::Roller));
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(500)).await;
        assert_eq!(
            mode_of(s.mode.load(Ordering::Relaxed)),
            Mode::Walk,
            "a mode switch went through on a robot that was powering off"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A switch that was *already waiting* when the robot went down is dropped too.
    ///
    /// The request site only sees the requests that arrive after the shutdown. This one arrives
    /// before it: the switch arms and starts its ramp, and the `robot.shutdown` that follows
    /// cannot sit — `can_sit` wants `Bringup::Ready` and the robot is mid-ramp — so it cuts
    /// torque and powers off, leaving `Limp` with `powered_off` set. The `Limp` arm then took
    /// that as "nothing is moving, swap now" and ran the blocking policy load on a robot on its
    /// way out.
    #[tokio::test]
    async fn a_mode_switch_waiting_when_the_robot_goes_down_is_dropped() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        // The switch goes first, and is still ramping a few ticks later: `HOME_RAMP` is seconds
        // and the tick is milliseconds.
        intents.request_mode_switch(mode_code(Mode::Roller));
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        // Mid-ramp, so this powers off rather than sitting.
        intents.request_shutdown();
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(500)).await;
        assert_eq!(
            mode_of(s.mode.load(Ordering::Relaxed)),
            Mode::Walk,
            "a mode switch that was waiting when the robot powered off went through anyway"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// `1e400` on the wire parses as infinity. Folded into the EMA it is permanent — nothing
    /// finite climbs back out — and with the safety layer refusing non-finite targets, one bad
    /// `robot.move` would freeze the robot on its hold pose until reboot. Dropped instead.
    #[test]
    fn a_non_finite_command_does_not_poison_the_filter() {
        let mut ema = 0.5;
        slew(&mut ema, f64::INFINITY, 0.3);
        slew(&mut ema, f64::NEG_INFINITY, 0.3);
        slew(&mut ema, f64::NAN, 0.3);
        assert_eq!(ema, 0.5, "non-finite targets are dropped, not folded in");

        // And the filter still works afterwards: the next real command slews as always.
        slew(&mut ema, 1.0, 0.3);
        assert!((ema - 0.65).abs() < 1e-12, "{}", ema);
    }
}
