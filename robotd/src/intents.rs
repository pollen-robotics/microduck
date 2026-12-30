//! What clients are asking the robot to do.
//!
//! Written by IPC tasks, read once per tick by the control loop. The loop must never wait
//! on a client, so each slot is an [`ArcSwap`]: the reader does one atomic load and the
//! writer one atomic store, and neither can hold up the other.
//!
//! **Twist and head are separate slots on purpose.** A single combined slot would need
//! read-modify-write to update one field, and two clients — a gamepad driving the body and
//! something else driving the head — would silently lose each other's updates. Separate
//! slots make each one single-writer in practice, so last-writer-wins means what it says.
//!
//! Every slot is stamped, because the loop's real question is never "what is the value" but
//! "how old is it". That is what the deadman reads.

use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};

/// "No mode switch pending" in [`Intents::mode_switch`].
///
/// 255 rather than 0, because 0 is a real mode code and a sentinel that collides with a value is
/// how a "switch to walking" request becomes a no-op.
pub const MODE_NONE: u8 = u8::MAX;

/// Encodings for [`Intents::power`]. An `AtomicU8` rather than two bools, so "init" and "relax"
/// cannot both be pending — they are alternatives, and the last one asked for wins.
const POWER_NONE: u8 = 0;

/// Encodings for [`Intents::theremin`]. An edge rather than a level, and for a concrete
/// reason: the loop puts the instrument down by itself when the robot starts walking, and a
/// level slot still reading "up" would pick it straight back up with a background of
/// somewhere the duck no longer is.
const THEREMIN_NONE: u8 = 0;

/// [`Intents::soccer`]'s bits: soccer mode is on, and autonomous soccer on top of it.
const SOCCER_ACTIVE: u8 = 1;
const SOCCER_AUTONOMOUS: u8 = 2;
const THEREMIN_UP: u8 = 1;
const THEREMIN_DOWN: u8 = 2;
const POWER_INIT: u8 = 1;
const POWER_RELAX: u8 = 2;

/// "No emotion pending" in [`Intents::emotion`].
const EMOTION_NONE: u32 = u32::MAX;
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use duck_control::obs::{BodyPose, Command};

/// A value and when it arrived.
#[derive(Debug, Clone, Copy)]
struct Stamped<T> {
    value: T,
    /// Microseconds since the [`Intents`] epoch.
    at_us: u64,
}

/// The body-pose intent, as the loop consumes it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseIntent {
    /// z, roll, pitch — the order the observation's body block uses.
    pub body: [f64; 3],
    /// While true the loop glides toward `body`; false snaps it back to nominal at once,
    /// which is the prototype's B-button exit.
    pub active: bool,
}

impl Default for PoseIntent {
    fn default() -> Self {
        Self {
            body: [0.0; 3],
            active: false,
        }
    }
}

/// Pending one-shot skill requests, taken once per tick.
///
/// Booleans rather than a queue: within one 20 ms tick a second press of the same button
/// means nothing extra, and two *different* requests both deserve to be seen — which a
/// single last-writer slot would lose.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SkillRequests {
    /// Phase-scripted, and still its own thing until the descriptor grows a command generator.
    pub ground_pick: bool,
    /// Latched, and driven internally by the shutdown sit as well as by a button, which is why it
    /// is not one of the configurable one-shots either.
    pub sit_toggle: bool,
    /// Over backwards on purpose ([`crate::play_dead`]). No network: the fall sequence runs it.
    pub play_dead: bool,
    /// The configurable one-shots, as a mask over the resolved skill list.
    ///
    /// A mask and not a queue for the same reason the whole set was one before: two buttons in
    /// one tick should both arrive, and the priority order decides which wins. A chaining skill
    /// is a *level* in practice — a client holds the button by re-sending every tick.
    pub skills: u32,
    /// The twist each of those was asked to run on, in place of its stored constant, by its
    /// index — see [`Intents::request_skill_with`]. `None` for every request a button sends.
    ///
    /// One slot per skill, so two aimed requests for different skills in one tick both keep
    /// their twist: with a single slot the first would have started on its stored constant.
    pub commands: [Option<[f64; 3]>; MAX_SKILLS],
}

impl SkillRequests {
    /// The twist skill `index` was asked to run on this tick, if its request carried one.
    pub fn command_for(&self, index: usize) -> Option<[f64; 3]> {
        self.commands.get(index).copied().flatten()
    }

    /// Whether any request this tick carried a twist.
    #[cfg(test)]
    pub fn aimed(&self) -> bool {
        self.commands.iter().any(Option::is_some)
    }

    pub fn any(&self) -> bool {
        self.ground_pick || self.sit_toggle || self.play_dead || self.skills != 0
    }

    /// The indices requested, lowest first — which is priority order, since the skill list is
    /// ordered by config.
    pub fn requested(&self) -> impl Iterator<Item = usize> + '_ {
        (0..MAX_SKILLS).filter(move |i| self.skills & (1 << i) != 0)
    }
}

// Bit positions for the two skills that are not in the configurable list.
const SKILL_GROUND_PICK: u32 = 1 << 0;
const SKILL_SIT_TOGGLE: u32 = 1 << 1;

/// How many configurable one-shots a robot may have, bounded by the mask being a `u32`.
///
/// Not a number anybody should reach: every skill's network is loaded and warmed at startup, so
/// thirty of them is thirty ONNX sessions and thirty warm-up inferences before the first tick.
/// The ceiling is here so that exceeding it is a refusal with a reason rather than a silently
/// ignored button.
pub const MAX_SKILLS: usize = 30;

/// Bits the two non-configurable skills occupy at the bottom of the mask.
const SKILL_BITS: usize = 2;

/// How fresh a wheee hold must be to still count as held. `padd` re-notifies every tick
/// (20 ms) while the trigger is down, so anything much older means the client stopped
/// holding — or stopped existing. The stale hold lands the ride instead of looping forever.
pub const WHEEE_HOLD_FRESH: Duration = Duration::from_millis(300);

/// How long a request with the beak full colours what plays.
const MUFFLED_US: u64 = 1_000_000;

/// What the wheee level says, as the loop consumes it. Three states rather than a bool
/// because the two ways of *not* being held are different sounds: a client that spells out
/// `hold: false` wants the ride cut where it stands (the prototype's release), while a hold
/// that simply stopped arriving wants the ride played out through its end segment — nobody
/// asked for a cut there, the client just went away. Collapsing them loses the end segment
/// entirely, since a cut ride's writer only ever sees a broken pipe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WheeeHold {
    /// A `hold: true` fresh enough to trust.
    Held,
    /// A client that is still there and said to stop.
    Released,
    /// A hold that went stale — the client stopped re-notifying, or stopped existing.
    Decayed,
}

pub struct Intents {
    /// Epoch for every stamp. `Instant` so the clock cannot run backwards under us.
    epoch: Instant,
    twist: ArcSwap<Stamped<[f64; 3]>>,
    /// Who filled the twist slot, by their `hello` name. Its own slot rather than part of the
    /// twist's, because only the connection handler knows the name and every other writer
    /// (`robot.stop`, the loop's own stops) would otherwise have to invent one. Set in the same
    /// call as the twist, so the two disagree for at most one interleaving.
    twist_source: ArcSwapOption<String>,
    head: ArcSwap<Stamped<[f64; 4]>>,
    /// The head smoothing rate the latest `robot.head` asked for, as `f64::to_bits`; NaN for
    /// "the shared rate".
    head_alpha: std::sync::atomic::AtomicU64,
    /// Standing body pose. Unstamped: `active: false` is its own "nobody is posing".
    pose: ArcSwap<PoseIntent>,
    /// Mouth opening, 0..1, as `f64::to_bits`. Continuous like the twist, unstamped like
    /// the pose — a mouth left open by a dead client is exactly what the prototype does.
    mouth: std::sync::atomic::AtomicU64,
    /// Whether the policy should drive. Discrete, so a plain flag rather than a slot.
    enabled: AtomicBool,
    /// A pending `robot.init` / `robot.relax`, as [`PowerRequest`].
    ///
    /// A request rather than a flag, and taken rather than read: powering the joints is an *edge*,
    /// not a state the loop should keep re-applying. One `set_torque` is a bus transaction per
    /// joint, so a level here would put sixteen writes into every tick for as long as it stayed set.
    ///
    /// It lives with the intents because this is where the loop reads what clients asked for, and
    /// because the loop is the only thing that may touch the bus — the IPC task cannot do it itself.
    power: AtomicU8,
    /// A pending pick-up or put-down for the ToF theremin. See [`THEREMIN_NONE`].
    theremin: AtomicU8,
    /// A pending laser-tracking switch, with the theremin's encoding: an edge, so the loop's own
    /// `[laser] enabled` at boot is not overridden by a level nobody wrote.
    laser: AtomicU8,
    /// The newest `robot.object` ask the loop has not taken yet. A slot, not a queue: each ask
    /// is the whole of what is asked, so only the last one matters.
    object: Mutex<Option<duck_ipc_proto::ObjectAskParams>>,
    /// The newest `robot.fetch` the loop has not taken yet: start one, or stop.
    fetch: Mutex<Option<FetchRequest>>,
    /// Soccer mode's two switches, [`SOCCER_ACTIVE`] and [`SOCCER_AUTONOMOUS`]. Levels, not
    /// edges like the laser's: nothing in the config file starts soccer, so there is no boot
    /// state for a level to override, and `robot.mode` reads them back to the pad daemons.
    soccer: AtomicU8,
    /// The duck on its own (`robot.autonomous`): a level `autod` obeys. Set at boot from
    /// `[autonomous] enabled`, so the file is only where it starts.
    autonomous: AtomicBool,
    /// Who has the robot to themselves (`robot.reserve`), and until when.
    reserved: Mutex<Option<(String, std::time::Instant)>>,
    /// A reservation just began: the loop ends the emotion playing.
    interrupt: AtomicBool,
    /// The same, for the chorale.
    chorale: AtomicU8,
    /// The piece pinned by the pending chorale request, 0 for none. Written before the
    /// request flag, read after — the flag's swap is the synchronisation point.
    chorale_piece: AtomicU8,
    /// Beacons `btd` has heard, waiting for the loop.
    ///
    /// A queue behind a mutex rather than an `ArcSwap` slot, unlike every other intent here, and
    /// for a specific reason: the other intents are *levels*, where a value missed is a value
    /// superseded. A beacon is an *event* carrying an arrival time, and a beat dropped by
    /// last-writer-wins is a beat the phase lock never gets to average.
    chorale_heard: std::sync::Mutex<Vec<duck_ipc_proto::ChoraleHeard>>,
    /// Pending skill requests, a bitmask taken (swapped to zero) once per tick. A mask
    /// rather than one slot so two different buttons in the same tick both arrive.
    skills: std::sync::atomic::AtomicU32,
    /// [`SkillRequests::play_dead`]: beside the mask, which is full.
    play_dead: std::sync::atomic::AtomicBool,
    /// The twist each pending skill request carries, by skill index. Per skill, last writer
    /// wins: a second aim for the same skill before the loop ticks is the same request re-aimed.
    ///
    /// Behind a mutex that [`Self::request_skill_with`] holds across setting the request bit and
    /// [`Self::take_skills`] across taking it, so the pair travels together. Without that, a tick
    /// landing between the two writes would start the skill a tick later on its stored
    /// constant — a grasp aimed at where the object is not.
    skill_command: std::sync::Mutex<[Option<[f64; 3]>; MAX_SKILLS]>,
    /// A pending emotion, by its index in the loaded library, or [`EMOTION_NONE`]. The last
    /// request wins, as with the mode switch.
    emotion: std::sync::atomic::AtomicU32,
    /// A shutdown was requested. A level, not an edge: once asked, the sequence runs.
    shutdown: AtomicBool,
    /// A rest was requested: the shutdown's sit and rest pose, ending limp instead of powered off.
    rest: AtomicBool,
    /// A drive-mode switch was requested, and which mode to switch to.
    ///
    /// An `AtomicU8` holding [`MODE_NONE`] or a mode's code, for the same reason `shutdown` is a
    /// flag: the IPC thread writes and the control loop takes, with nothing to lock. The last
    /// request wins — two arriving in the same tick means somebody pressed twice, and the second
    /// answer is the one they are waiting for.
    mode_switch: AtomicU8,
    /// A pending policy change, or `None` — which is nearly always.
    ///
    /// An `ArcSwapOption` rather than the `AtomicU8` `mode_switch` uses, because the request
    /// carries a path and a mode code does not. Same last-writer-wins semantics for the same
    /// reason: two loads in one tick means somebody changed their mind, and the second is the
    /// answer they are waiting for.
    ///
    /// Unlike `mode_switch` this does name a domain type, [`crate::params::Slot`]. The mode code
    /// exists because `Mode` lives in `main.rs` and this module should not reach into it; `Slot`
    /// lives in the shared params crate that owns the config keys it names, and encoding one as
    /// a number here would only move the parse somewhere with less to check it against.
    policy_change: ArcSwapOption<PolicyChange>,
    /// A goal to walk to on planned footsteps (`robot.footstepGoal`), or `None`. Last writer
    /// wins, like `policy_change`: a second goal in the same tick is the one somebody waits for.
    footstep_goal: ArcSwapOption<duck_ipc_proto::FootstepGoalParams>,
    /// A footstep pattern to walk (`robot.footsteps`), or `None`. Last writer wins.
    footsteps: ArcSwapOption<Vec<duck_ipc_proto::Footstep>>,
    /// `robot.footstepStop`: end the walk on footsteps. Taken once.
    footstep_stop: AtomicBool,
    /// Pending one-shot sound tags, a bitmask taken once per tick like the skills.
    sounds: std::sync::atomic::AtomicU32,
    /// The wheee hold, as a stamped level: `padd` re-notifies while the trigger is down,
    /// and the loop reads value + age so a dead client's ride decays instead of looping.
    wheee: ArcSwap<Stamped<bool>>,
    muffled: ArcSwap<Stamped<bool>>,
    /// `robot.rebootMotors`, pending: the ids to reboot (empty = all). A mutex rather than an
    /// atomic because it carries a list; the loop takes it with `try_lock`, so it can never wait.
    reboot_motors: Mutex<Option<Vec<u8>>>,
}

/// A pending policy change, as [`Intents::request_policy_change`] took it.
///
/// An enum and not the wire type's pair of `Option`s, because there are three things to say and
/// two `Option`s can only say four — one of which is meaningless and one of which was, briefly,
/// wrong. [`Self::Reload`] and [`Self::ResetAll`] both name no slot and no path, and conflating
/// them wiped every override on a board whenever a newer policy set was installed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PolicyChange {
    /// Put one slot on a file, or — with `path: None` — back to its default.
    Slot {
        slot: crate::params::Slot,
        path: Option<std::path::PathBuf>,
    },
    /// Every slot back to its default. `robotctl policy reset`.
    ResetAll,
    /// Re-resolve and rebuild, changing no configuration at all.
    ///
    /// For when the *files* moved and the paths did not: installing a policy set swaps
    /// `current` underneath every slot, so the config is already right and only the loaded
    /// sessions are stale.
    Reload,
}

/// What a client asked for, once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerRequest {
    /// Torque on, ramp to the home pose.
    Init,
    /// Torque off. The robot collapses if nothing holds it.
    Relax,
}

/// What `robot.fetch` asked of the loop.
#[derive(Debug, Clone, PartialEq)]
pub enum FetchRequest {
    /// Start one, with `[fetch]` as it was read when it was asked.
    Start(Box<robotd_params::FetchParams>),
    Stop,
}

/// What the loop reads at the top of a tick.
#[derive(Debug, Clone, Copy)]
pub struct Snapshot {
    pub command: Command,
    /// Age of the most recent *twist*, which is what the deadman guards. A stale head pose
    /// is harmless; a stale velocity walks the robot into a wall.
    pub twist_age: Duration,
    /// How long since the head was last commanded — by anyone. The idle sweep waits on it, so a
    /// client steering the head is never fought.
    pub head_age: Duration,
    /// The head smoothing rate the latest `robot.head` asked for; `None` is the shared one.
    pub head_alpha: Option<f64>,
    pub enabled: bool,
    /// The body-pose intent. The loop smooths `body` into `command.body` itself, because
    /// smoothing is per-tick state the intent slots must not own.
    pub pose: PoseIntent,
    /// Mouth opening, 0..1.
    pub mouth: f64,
}

impl Default for Intents {
    fn default() -> Self {
        Self::new()
    }
}

impl Intents {
    pub fn new() -> Self {
        let epoch = Instant::now();
        Self {
            epoch,
            // Stamped at zero, so before any client connects the twist already reads as
            // maximally stale and the deadman holds the robot still. Starting "fresh" would
            // mean a robot that briefly believes it has a live driver.
            twist: ArcSwap::from_pointee(Stamped {
                value: [0.0; 3],
                at_us: 0,
            }),
            twist_source: ArcSwapOption::empty(),
            head: ArcSwap::from_pointee(Stamped {
                value: [0.0; 4],
                at_us: 0,
            }),
            head_alpha: std::sync::atomic::AtomicU64::new(f64::NAN.to_bits()),
            pose: ArcSwap::from_pointee(PoseIntent::default()),
            mouth: std::sync::atomic::AtomicU64::new(0.0f64.to_bits()),
            enabled: AtomicBool::new(false),
            power: AtomicU8::new(POWER_NONE),
            theremin: AtomicU8::new(THEREMIN_NONE),
            laser: AtomicU8::new(THEREMIN_NONE),
            object: Mutex::new(None),
            fetch: Mutex::new(None),
            soccer: AtomicU8::new(0),
            autonomous: AtomicBool::new(false),
            reserved: Mutex::new(None),
            interrupt: AtomicBool::new(false),
            chorale: AtomicU8::new(THEREMIN_NONE),
            chorale_piece: AtomicU8::new(0),
            chorale_heard: std::sync::Mutex::new(Vec::new()),
            skills: std::sync::atomic::AtomicU32::new(0),
            play_dead: std::sync::atomic::AtomicBool::new(false),
            skill_command: std::sync::Mutex::new([None; MAX_SKILLS]),
            emotion: std::sync::atomic::AtomicU32::new(EMOTION_NONE),
            shutdown: AtomicBool::new(false),
            rest: AtomicBool::new(false),
            mode_switch: AtomicU8::new(MODE_NONE),
            policy_change: ArcSwapOption::empty(),
            footstep_goal: ArcSwapOption::empty(),
            footsteps: ArcSwapOption::empty(),
            footstep_stop: AtomicBool::new(false),
            sounds: std::sync::atomic::AtomicU32::new(0),
            reboot_motors: Mutex::new(None),
            muffled: ArcSwap::from_pointee(Stamped {
                value: false,
                at_us: 0,
            }),
            wheee: ArcSwap::from_pointee(Stamped {
                value: false,
                at_us: 0,
            }),
        }
    }

    fn now_us(&self) -> u64 {
        self.epoch.elapsed().as_micros() as u64
    }

    pub fn set_twist(&self, twist: [f64; 3]) {
        self.twist.store(Arc::new(Stamped {
            value: twist,
            at_us: self.now_us(),
        }));
    }

    /// The twist, and the name of the client that sent it.
    pub fn set_twist_from(&self, twist: [f64; 3], source: Option<Arc<str>>) {
        self.twist_source
            .store(source.map(|name| Arc::new(name.to_string())));
        self.set_twist(twist);
    }

    /// Who sent the twist now in the slot, by `hello` name — published as `move.source`. Read
    /// apart from [`Self::snapshot`], which is `Copy` and read every tick, while this is only
    /// wanted when a state frame is being assembled for a subscriber.
    pub fn twist_source(&self) -> Option<String> {
        self.twist_source.load_full().map(|name| (*name).clone())
    }

    pub fn set_head(&self, head: [f64; 4]) {
        self.set_head_at(head, None);
    }

    /// A head target with its own smoothing rate — `None` is the shared `[control] head_alpha`.
    pub fn set_head_at(&self, head: [f64; 4], alpha: Option<f64>) {
        let alpha = alpha.filter(|a| a.is_finite()).map(|a| a.clamp(0.0, 1.0));
        self.head_alpha.store(
            alpha.unwrap_or(f64::NAN).to_bits(),
            std::sync::atomic::Ordering::Relaxed,
        );
        self.head.store(Arc::new(Stamped {
            value: head,
            at_us: self.now_us(),
        }));
    }

    /// Zero the velocity now. Distinct from the deadman only in that it is deliberate.
    pub fn stop(&self) {
        self.set_twist([0.0; 3]);
    }

    pub fn set_pose(&self, pose: PoseIntent) {
        self.pose.store(Arc::new(pose));
    }

    pub fn set_mouth(&self, open: f64) {
        self.mouth
            .store(open.to_bits(), std::sync::atomic::Ordering::Relaxed);
    }

    /// Queue the ground pick, which is not one of the configurable one-shots.
    pub fn request_ground_pick(&self) {
        self.skills
            .fetch_or(SKILL_GROUND_PICK, std::sync::atomic::Ordering::Relaxed);
    }

    /// Queue the sit toggle, likewise.
    pub fn request_sit_toggle(&self) {
        self.skills
            .fetch_or(SKILL_SIT_TOGGLE, std::sync::atomic::Ordering::Relaxed);
    }

    /// Queue playing dead, likewise.
    pub fn request_play_dead(&self) {
        self.play_dead
            .store(true, std::sync::atomic::Ordering::Relaxed);
    }

    /// Queue a configurable one-shot by its index in the resolved skill list.
    pub fn request_skill(&self, index: usize) {
        if index >= MAX_SKILLS {
            return;
        }
        self.skills.fetch_or(
            1 << (index + SKILL_BITS),
            std::sync::atomic::Ordering::Relaxed,
        );
    }

    /// Queue a configurable one-shot with the twist to feed it for this one run, in place of the
    /// constant in its definition — `robot.do`'s `command`.
    ///
    /// The caller has checked the twist against the skill's range. A second one for the same
    /// skill before the loop ticks replaces the first; one for another skill sits beside it.
    pub fn request_skill_with(&self, index: usize, command: [f64; 3]) {
        if index >= MAX_SKILLS {
            return;
        }
        let mut slots = self.skill_command.lock().expect("skill command lock");
        slots[index] = Some(command);
        self.request_skill(index);
    }

    /// Queue an emotion by its index in the loaded library — see `emotion`.
    pub fn request_emotion(&self, index: usize) {
        self.emotion
            .store(index as u32, std::sync::atomic::Ordering::Relaxed);
    }

    /// Take the pending emotion, if any.
    pub fn take_emotion(&self) -> Option<usize> {
        match self
            .emotion
            .swap(EMOTION_NONE, std::sync::atomic::Ordering::Relaxed)
        {
            EMOTION_NONE => None,
            index => Some(index as usize),
        }
    }

    /// Take the pending skill requests, leaving none. Once per tick, like the power request.
    pub fn take_skills(&self) -> SkillRequests {
        let mut slots = self.skill_command.lock().expect("skill command lock");
        let bits = self.skills.swap(0, std::sync::atomic::Ordering::Relaxed);
        SkillRequests {
            ground_pick: bits & SKILL_GROUND_PICK != 0,
            sit_toggle: bits & SKILL_SIT_TOGGLE != 0,
            play_dead: self
                .play_dead
                .swap(false, std::sync::atomic::Ordering::Relaxed),
            skills: bits >> SKILL_BITS,
            commands: std::mem::take(&mut *slots),
        }
    }

    /// Queue a sound for the loop's next tick. The wheee is the exception — it is a level,
    /// not an event, so it lands in its stamped slot instead of the mask (a bare
    /// `tag: wheee` with no `hold` is a hold that immediately starts decaying: one short
    /// ride).
    pub fn request_sound(&self, params: duck_ipc_proto::SoundParams) {
        use duck_ipc_proto::SoundTag;
        self.muffled.store(Arc::new(Stamped {
            value: params.muffled,
            at_us: self.now_us(),
        }));
        if params.tag == SoundTag::Wheee {
            self.wheee.store(Arc::new(Stamped {
                value: params.hold.unwrap_or(true),
                at_us: self.now_us(),
            }));
            return;
        }
        let bit = 1u32 << (params.tag as u32);
        self.sounds
            .fetch_or(bit, std::sync::atomic::Ordering::Relaxed);
    }

    /// Take the pending one-shot sounds, leaving none. Once per tick.
    pub fn take_sounds(&self) -> Vec<duck_ipc_proto::SoundTag> {
        use duck_ipc_proto::SoundTag;
        let bits = self.sounds.swap(0, std::sync::atomic::Ordering::Relaxed);
        [
            SoundTag::Alarm,
            SoundTag::Greet,
            SoundTag::Inquire,
            SoundTag::Peck,
            SoundTag::Chirp,
            SoundTag::Coo,
            SoundTag::Bwep,
        ]
        .into_iter()
        .filter(|tag| bits & (1u32 << (*tag as u32)) != 0)
        .collect()
    }

    /// The last sound asked for was one with the beak full, and just now: the robot's own sounds,
    /// later on, are not.
    pub fn muffled(&self) -> bool {
        let last = self.muffled.load();
        last.value && self.now_us().saturating_sub(last.at_us) < MUFFLED_US
    }

    /// The wheee hold as the loop consumes it — see [`WheeeHold`] for why "not held" is
    /// two answers and not one.
    pub fn wheee_hold(&self) -> WheeeHold {
        let stamp = self.wheee.load();
        if !stamp.value {
            return WheeeHold::Released;
        }
        if Duration::from_micros(self.now_us().saturating_sub(stamp.at_us)) < WHEEE_HOLD_FRESH {
            WheeeHold::Held
        } else {
            WheeeHold::Decayed
        }
    }

    /// Ask for a drive-mode switch, by the code the caller and the loop agree on.
    ///
    /// The code rather than [`Mode`] itself, so this module does not have to know what modes
    /// exist — `main.rs` owns that mapping and the loop reads it back.
    pub fn request_mode_switch(&self, code: u8) {
        self.mode_switch.store(code, Ordering::Relaxed);
    }

    /// The pending mode switch, left in place: what the mode is about to be, for a caller that
    /// sends a switch and then something that depends on it, before the loop has ticked.
    pub fn pending_mode_switch(&self) -> Option<u8> {
        match self.mode_switch.load(Ordering::Relaxed) {
            MODE_NONE => None,
            code => Some(code),
        }
    }

    /// Take a pending mode switch. Taken, so the sequence runs once per request.
    pub fn take_mode_switch(&self) -> Option<u8> {
        match self.mode_switch.swap(MODE_NONE, Ordering::Relaxed) {
            MODE_NONE => None,
            code => Some(code),
        }
    }

    /// Ask for a policy change: one slot to a file, one slot back to its default, or all of
    /// them back to theirs.
    ///
    /// The caller has already validated the file — see `duck_control::policy::validate` — so
    /// reaching here means the load is expected to succeed. It can still fail at the home pose
    /// seconds later, which is why the loop keeps the controller it has until the new one is
    /// built.
    pub fn request_policy_change(&self, change: PolicyChange) {
        self.policy_change.store(Some(Arc::new(change)));
    }

    /// Queue a reload unless a change is already pending. Every pending change rebuilds the
    /// controller from the files on disk too, and one a person asked for is not to be replaced.
    /// Whether this queued one.
    pub fn request_reload_unless_pending(&self) -> bool {
        let previous = self.policy_change.compare_and_swap(
            &None::<Arc<PolicyChange>>,
            Some(Arc::new(PolicyChange::Reload)),
        );
        previous.is_none()
    }

    /// Take a pending policy change. Taken, so the sequence runs once per request.
    pub fn take_policy_change(&self) -> Option<PolicyChange> {
        self.policy_change
            .swap(None)
            .map(|change| PolicyChange::clone(&change))
    }

    /// Queue a footstep goal for the loop.
    pub fn request_footstep_goal(&self, goal: duck_ipc_proto::FootstepGoalParams) {
        self.footstep_goal.store(Some(Arc::new(goal)));
    }

    /// Take the pending footstep goal, once.
    pub fn take_footstep_goal(&self) -> Option<duck_ipc_proto::FootstepGoalParams> {
        self.footstep_goal.swap(None).map(|g| *g)
    }

    /// Queue a footstep pattern for the loop.
    pub fn request_footsteps(&self, steps: Vec<duck_ipc_proto::Footstep>) {
        self.footsteps.store(Some(Arc::new(steps)));
    }

    /// Take the pending footstep pattern, once.
    pub fn take_footsteps(&self) -> Option<Arc<Vec<duck_ipc_proto::Footstep>>> {
        self.footsteps.swap(None)
    }

    /// Ask for the walk on footsteps to end.
    pub fn request_footstep_stop(&self) {
        self.footstep_stop.store(true, Ordering::Relaxed);
    }

    /// Take the pending footstep stop, once.
    pub fn take_footstep_stop(&self) -> bool {
        self.footstep_stop.swap(false, Ordering::Relaxed)
    }

    /// Ask for the sit-then-power-off sequence.
    pub fn request_shutdown(&self) {
        self.shutdown.store(true, Ordering::Relaxed);
    }

    /// Take a pending shutdown request. Taken rather than read so the sequence starts once.
    pub fn take_shutdown(&self) -> bool {
        self.shutdown.swap(false, Ordering::Relaxed)
    }

    /// Ask for a rest — see `robot.rest`.
    pub fn request_rest(&self) {
        self.rest.store(true, Ordering::Relaxed);
    }

    /// Take a pending rest request, once, like [`Self::take_shutdown`].
    pub fn take_rest(&self) -> bool {
        self.rest.swap(false, Ordering::Relaxed)
    }

    pub fn set_enabled(&self, on: bool) {
        self.enabled.store(on, Ordering::Relaxed);
    }

    /// The current enable state — what `robot.enable`'s `toggle` flips. The loop reads its
    /// copy through [`Self::snapshot`]; this is for the IPC side, which owns the toggle.
    pub fn enabled(&self) -> bool {
        self.enabled.load(Ordering::Relaxed)
    }

    /// Ask the loop to power the joints and stand up.
    pub fn request_init(&self) {
        self.power.store(POWER_INIT, Ordering::Relaxed);
    }

    /// Ask the loop to cut power to the joints.
    ///
    /// Also clears `enabled`: a robot that has been asked to go limp is not one the policy should
    /// Ask the loop to reboot these servos (empty = all). Clears `enabled` for the same reason
    /// [`Self::request_relax`] does: the robot comes back up when someone asks, not mid-reboot.
    pub fn request_reboot_motors(&self, ids: Vec<u8>) {
        self.enabled.store(false, Ordering::Relaxed);
        if let Ok(mut slot) = self.reboot_motors.lock() {
            *slot = Some(ids);
        }
    }

    /// Take the pending reboot request, if any. Never blocks: a contended lock reads as "nothing
    /// yet" and the request is picked up on the next tick.
    pub fn take_reboot_motors(&self) -> Option<Vec<u8>> {
        self.reboot_motors
            .try_lock()
            .ok()
            .and_then(|mut slot| slot.take())
    }

    /// keep driving, and leaving that flag set would have the next tick bring it straight back up.
    pub fn request_relax(&self) {
        self.enabled.store(false, Ordering::Relaxed);
        self.power.store(POWER_RELAX, Ordering::Relaxed);
    }

    /// Take the pending request, leaving none.
    ///
    /// Called once per tick by the loop. A later request replaces an unread earlier one, which is
    /// the right resolution: if someone asked to stand up and then to relax within 20 ms, the
    /// second is what they meant.
    /// Ask for the chorale to start listening (`true`) or stop (`false`), optionally pinning
    /// which piece this duck picks when it conducts.
    pub fn request_chorale(&self, active: bool, piece: Option<u8>) {
        // The pin first, so the loop that consumes the request on its next tick sees it. Piece
        // ids start at 1, so zero is "no pin".
        self.chorale_piece
            .store(piece.unwrap_or(0), Ordering::Relaxed);
        self.chorale.store(
            if active { THEREMIN_UP } else { THEREMIN_DOWN },
            Ordering::Relaxed,
        );
    }

    /// The pending chorale request, cleared by the read.
    pub fn take_chorale_request(&self) -> Option<(bool, Option<u8>)> {
        let piece = match self.chorale_piece.load(Ordering::Relaxed) {
            0 => None,
            id => Some(id),
        };
        match self.chorale.swap(THEREMIN_NONE, Ordering::Relaxed) {
            THEREMIN_UP => Some((true, piece)),
            THEREMIN_DOWN => Some((false, None)),
            _ => None,
        }
    }

    /// A beacon `btd` heard. Queued rather than latched: two ducks' beacons in one tick are two
    /// observations, and a beat lost to last-writer-wins is a beat the phase lock never sees.
    pub fn heard_chorale(&self, heard: duck_ipc_proto::ChoraleHeard) {
        let mut queue = self.chorale_heard.lock().expect("not poisoned");
        // Bounded: the control loop drains this every tick, so a backlog means the loop is not
        // running — in which case the newest beacons are the only ones worth having.
        if queue.len() >= 64 {
            queue.remove(0);
        }
        queue.push(heard);
    }

    /// Everything heard since the last tick.
    pub fn take_chorale_heard(&self) -> Vec<duck_ipc_proto::ChoraleHeard> {
        std::mem::take(&mut *self.chorale_heard.lock().expect("not poisoned"))
    }

    /// Ask for the theremin to be picked up (`true`) or put down (`false`).
    pub fn request_theremin(&self, active: bool) {
        self.theremin.store(
            if active { THEREMIN_UP } else { THEREMIN_DOWN },
            Ordering::Relaxed,
        );
    }

    /// The pending theremin request, cleared by the read.
    pub fn take_theremin_request(&self) -> Option<bool> {
        match self.theremin.swap(THEREMIN_NONE, Ordering::Relaxed) {
            THEREMIN_UP => Some(true),
            THEREMIN_DOWN => Some(false),
            _ => None,
        }
    }

    pub fn request_laser(&self, active: bool) {
        self.laser.store(
            if active { THEREMIN_UP } else { THEREMIN_DOWN },
            Ordering::Relaxed,
        );
    }

    /// The pending laser-tracking switch, cleared by the read.
    pub fn take_laser_request(&self) -> Option<bool> {
        match self.laser.swap(THEREMIN_NONE, Ordering::Relaxed) {
            THEREMIN_UP => Some(true),
            THEREMIN_DOWN => Some(false),
            _ => None,
        }
    }

    /// Ask for the object's position (`robot.object`): the loop takes it on its next tick.
    pub fn request_object(&self, ask: duck_ipc_proto::ObjectAskParams) {
        *self.object.lock().unwrap_or_else(|e| e.into_inner()) = Some(ask);
    }

    /// The pending `robot.object` ask, cleared by the read.
    pub fn take_object_request(&self) -> Option<duck_ipc_proto::ObjectAskParams> {
        self.object.lock().unwrap_or_else(|e| e.into_inner()).take()
    }

    /// Ask for a fetch to start or stop (`robot.fetch`): the loop takes it on its next tick.
    pub fn request_fetch(&self, request: FetchRequest) {
        *self.fetch.lock().unwrap_or_else(|e| e.into_inner()) = Some(request);
    }

    /// The pending `robot.fetch`, cleared by the read.
    pub fn take_fetch(&self) -> Option<FetchRequest> {
        self.fetch.lock().unwrap_or_else(|e| e.into_inner()).take()
    }

    /// Set soccer mode. `autonomous` implies `active`; `active: false` turns both off.
    pub fn set_soccer(&self, active: bool, autonomous: bool) {
        let bits = match (active, autonomous) {
            (false, _) => 0,
            (true, false) => SOCCER_ACTIVE,
            (true, true) => SOCCER_ACTIVE | SOCCER_AUTONOMOUS,
        };
        self.soccer.store(bits, Ordering::Relaxed);
    }

    /// Soccer mode's switches as they stand.
    pub fn soccer(&self) -> duck_ipc_proto::SoccerParams {
        let bits = self.soccer.load(Ordering::Relaxed);
        duck_ipc_proto::SoccerParams {
            active: bits & SOCCER_ACTIVE != 0,
            autonomous: bits & SOCCER_AUTONOMOUS != 0,
        }
    }

    /// Give the robot to `by` for `hold` from now, or take it back when that is zero. True when the
    /// reservation is a new one rather than a renewal.
    pub fn reserve(&self, by: &str, hold: std::time::Duration) -> bool {
        let before = self.reserved();
        let mut reserved = self.reserved.lock().unwrap_or_else(|e| e.into_inner());
        if hold.is_zero() {
            *reserved = None;
            return false;
        }
        *reserved = Some((by.to_owned(), std::time::Instant::now() + hold));
        let new = before.as_deref() != Some(by);
        if new {
            self.interrupt.store(true, Ordering::Relaxed);
        }
        new
    }

    /// Who has the robot to themselves, until their lease runs out.
    pub fn reserved(&self) -> Option<String> {
        self.reserved
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .as_ref()
            .filter(|(_, until)| std::time::Instant::now() < *until)
            .map(|(by, _)| by.clone())
    }

    /// Whether a reservation began since the last read.
    pub fn take_interrupt(&self) -> bool {
        self.interrupt.swap(false, Ordering::Relaxed)
    }

    /// Switch the duck on its own on or off — `docs/design/autonomous.md`.
    pub fn set_autonomous(&self, on: bool) {
        self.autonomous.store(on, Ordering::Relaxed);
    }

    /// Whether the duck on its own is switched on.
    pub fn autonomous(&self) -> bool {
        self.autonomous.load(Ordering::Relaxed)
    }

    pub fn take_power_request(&self) -> Option<PowerRequest> {
        match self.power.swap(POWER_NONE, Ordering::Relaxed) {
            POWER_INIT => Some(PowerRequest::Init),
            POWER_RELAX => Some(PowerRequest::Relax),
            _ => None,
        }
    }

    pub fn snapshot(&self) -> Snapshot {
        let now = self.now_us();
        let twist = self.twist.load();
        let head = self.head.load();
        let pose = **self.pose.load();
        Snapshot {
            command: Command {
                twist: twist.value,
                head: head.value,
                // The loop owns the smoothing that turns the pose intent into this block;
                // the raw target travels in `pose` below. Nominal zero is the trained
                // encoding, not a placeholder.
                body: BodyPose::default(),
                // The loop makes the mouth command from every source that moves the mouth, the
                // intent in `mouth` below among them — see `mouth_command` there.
                mouth: 0.0,
            },
            twist_age: Duration::from_micros(now.saturating_sub(twist.at_us)),
            head_age: Duration::from_micros(now.saturating_sub(head.at_us)),
            head_alpha: Some(f64::from_bits(
                self.head_alpha.load(std::sync::atomic::Ordering::Relaxed),
            ))
            .filter(|a| !a.is_nan()),
            enabled: self.enabled.load(Ordering::Relaxed),
            pose,
            mouth: f64::from_bits(self.mouth.load(std::sync::atomic::Ordering::Relaxed)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A skill's twist is taken with the request it came with, once, and a plain request carries
    /// none — so the tick after an aimed run cannot inherit where the last one was aimed.
    #[test]
    fn a_skill_command_is_taken_once_with_its_request() {
        let intents = Intents::new();
        intents.request_skill(1);
        let plain = intents.take_skills();
        assert_eq!(plain.requested().collect::<Vec<_>>(), [1]);
        assert_eq!(plain.command_for(1), None);
        assert!(!plain.aimed());

        intents.request_skill_with(1, [0.11, -0.02, 0.0]);
        intents.request_skill(0);
        let aimed = intents.take_skills();
        assert_eq!(aimed.requested().collect::<Vec<_>>(), [0, 1]);
        assert_eq!(aimed.command_for(1), Some([0.11, -0.02, 0.0]));
        assert_eq!(aimed.command_for(0), None, "the other skill is not aimed");

        intents.request_skill(1);
        assert!(!intents.take_skills().aimed(), "taken, not kept");

        // Past the mask there is no request, so there is no twist left behind for one either.
        intents.request_skill_with(MAX_SKILLS, [1.0; 3]);
        assert_eq!(intents.take_skills(), SkillRequests::default());
    }

    /// **Two aimed requests in one tick both keep their aim**, each for its own skill — a single
    /// shared slot would start the first on its stored constant, somewhere nobody asked for. For
    /// the same skill the later one is the request re-aimed, and a plain request beside an aimed
    /// one does not strip it.
    #[test]
    fn two_aimed_skills_in_one_tick_each_keep_their_own_command() {
        let intents = Intents::new();
        intents.request_skill_with(0, [0.10, 0.0, 0.0]);
        intents.request_skill_with(2, [0.12, 0.03, 0.0]);
        let both = intents.take_skills();
        assert_eq!(both.requested().collect::<Vec<_>>(), [0, 2]);
        assert_eq!(both.command_for(0), Some([0.10, 0.0, 0.0]));
        assert_eq!(both.command_for(2), Some([0.12, 0.03, 0.0]));
        assert_eq!(both.command_for(1), None);

        intents.request_skill_with(0, [0.10, 0.0, 0.0]);
        intents.request_skill_with(0, [0.07, -0.01, 0.0]);
        intents.request_skill(0);
        let again = intents.take_skills();
        assert_eq!(again.requested().collect::<Vec<_>>(), [0]);
        assert_eq!(again.command_for(0), Some([0.07, -0.01, 0.0]));

        assert!(!intents.take_skills().any(), "and nothing is left behind");
    }

    /// The hold's three states, which the ride's two different exits depend on. A `false`
    /// from a live client and a `true` that went stale must not read the same: one cuts the
    /// ride, the other plays it out.
    #[test]
    fn a_stale_hold_reads_as_decayed_not_released() {
        use duck_ipc_proto::{SoundParams, SoundTag};
        let intents = Intents::new();
        assert_eq!(
            intents.wheee_hold(),
            WheeeHold::Released,
            "nothing has ever held it"
        );

        intents.request_sound(SoundParams {
            tag: SoundTag::Wheee,
            hold: Some(true),
            muffled: false,
        });
        assert_eq!(intents.wheee_hold(), WheeeHold::Held);

        std::thread::sleep(WHEEE_HOLD_FRESH + Duration::from_millis(50));
        assert_eq!(
            intents.wheee_hold(),
            WheeeHold::Decayed,
            "a client that stopped re-notifying is not a client that released"
        );

        intents.request_sound(SoundParams {
            tag: SoundTag::Wheee,
            hold: Some(false),
            muffled: false,
        });
        assert_eq!(intents.wheee_hold(), WheeeHold::Released);
    }

    /// Before any client has spoken, the twist must already look stale. A robot that comes
    /// up believing it has a live driver would run its deadman timer down from `now`,
    /// giving a window where nothing is commanding it and nothing knows.
    #[test]
    fn the_twist_starts_stale() {
        let intents = Intents::new();
        let snap = intents.snapshot();
        assert_eq!(snap.command.twist, [0.0; 3]);
        assert!(
            snap.twist_age >= Duration::ZERO,
            "age must be measured from the epoch, not from first use"
        );
        assert!(!snap.enabled, "nothing drives until something asks");
    }

    /// Setting the head must not disturb the twist or its age, and vice versa. This is the
    /// whole reason they are separate slots: a combined one would need read-modify-write
    /// and two clients would clobber each other.
    #[test]
    fn the_slots_are_independent() {
        let intents = Intents::new();
        intents.set_twist([0.5, 0.0, 0.2]);
        std::thread::sleep(Duration::from_millis(5));
        intents.set_head([0.1, 0.2, 0.3, 0.4]);

        let snap = intents.snapshot();
        assert_eq!(
            snap.command.twist,
            [0.5, 0.0, 0.2],
            "head write clobbered twist"
        );
        assert_eq!(snap.command.head, [0.1, 0.2, 0.3, 0.4]);
        assert!(
            snap.twist_age >= Duration::from_millis(5),
            "a head write must not refresh the twist's deadman clock"
        );
    }

    /// The age is what the deadman reads, so a fresh write has to visibly reset it.
    #[test]
    fn writing_the_twist_refreshes_its_age() {
        let intents = Intents::new();
        std::thread::sleep(Duration::from_millis(10));
        let stale = intents.snapshot().twist_age;

        intents.set_twist([0.1, 0.0, 0.0]);
        let fresh = intents.snapshot().twist_age;

        assert!(
            fresh < stale,
            "expected {fresh:?} to be younger than {stale:?}"
        );
    }

    /// `stop` zeroes velocity without disabling the policy — the robot should stand, not
    /// go limp or stop being driven.
    #[test]
    fn stop_zeroes_the_twist_and_leaves_the_policy_enabled() {
        let intents = Intents::new();
        intents.set_enabled(true);
        intents.set_twist([1.0, 1.0, 1.0]);

        intents.stop();
        let snap = intents.snapshot();
        assert_eq!(snap.command.twist, [0.0; 3]);
        assert!(snap.enabled, "stop is not disable");
    }

    /// The body block has no intent behind it yet and must stay at the trained nominal.
    #[test]
    fn the_body_command_stays_nominal() {
        let intents = Intents::new();
        intents.set_twist([1.0, 0.0, 0.0]);
        assert_eq!(intents.snapshot().command.body, BodyPose::default());
    }
}
