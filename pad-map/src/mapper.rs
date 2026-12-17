//! The mapping itself: one frame of pad in, the intents it means out. `padd`'s crate doc
//! describes what each control does; this is where it is done.

use std::time::Instant;

use duck_ipc_proto as proto;
use robotd_params::pad_axes::{AxisBinding, Sticks};

use crate::buttons::Buttons;
use crate::hold::{FLASHLIGHT_TAP, HOME_HOLD, HoldAction, HoldButton, REST_HOLD, SHUTDOWN_HOLD};

/// Which D-pad arrow selects which [`Mode`], in the order two arrows pressed in one frame
/// resolve: the last one wins.
const ARROWS: [(Buttons, Mode); 4] = [
    (Buttons::UP, Mode::Head),
    (Buttons::RIGHT, Mode::HeadDrive),
    (Buttons::LEFT, Mode::Drive),
    (Buttons::DOWN, Mode::BodyPose),
];

/// What the sticks drive, picked on the D-pad. Modal because two sticks cannot express nine
/// degrees of freedom.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// D-pad left. Left stick walks and strafes, right stick turns.
    Drive,
    /// D-pad up. All four axes pose the head; the body holds still.
    Head,
    /// D-pad right. Left stick walks and turns, right stick looks around — or, with
    /// `[pad_imu_head_control]` on a pad that has an IMU, the pad's tilt poses the head and the
    /// sticks keep the whole [`Mode::Drive`] mapping.
    HeadDrive,
    /// D-pad down. Body + head: the left stick crouches and leans the standing robot sideways,
    /// the right stick looks around. The body does not walk.
    BodyPose,
}

impl Mode {
    /// Whether this mode sends head poses, so leaving it has a head to put back.
    fn poses_head(self) -> bool {
        matches!(self, Self::Head | Self::HeadDrive | Self::BodyPose)
    }
}

/// What has to be sent when the sticks stop meaning `from` and start meaning `to`.
///
/// Leaving a mode puts back what it moved, because nothing else will: a body left leaning or a
/// head left turned stays that way, and the next mode does not send the joints the last one did.
/// Moving between modes that all pose the head keeps the head, since the next one goes on posing
/// it.
fn mode_exit_calls(from: Mode, to: Mode) -> Vec<proto::Call> {
    let mut calls = Vec::new();
    if from == Mode::BodyPose && to != Mode::BodyPose {
        calls.push(proto::Call::RobotPose(proto::PoseParams {
            active: false,
            ..Default::default()
        }));
    }
    if from.poses_head() && !to.poses_head() {
        calls.push(proto::Call::RobotHead(proto::HeadParams::default()));
    }
    calls
}

/// The head pose for a pad attitude relative to its reference.
///
/// `relative` is body → world of the pad now, in the frame of the reference — [`pad_imu::relative`].
/// Its pitch, roll and yaw become the head's, scaled by `gain` and clamped to each joint's
/// `[pad_head]` limit — the same travel the sticks get. The signs
/// are the ones that made the head copy the pad on the robot (2026-09-09): pad nose-up is a
/// positive `head_pitch`, pad yaw to the left a positive `head_yaw`, and the pad rolling right
/// (left side up) a negative `head_roll`. Pitch and roll came out opposite to the stick mapping's
/// guess, which is worth knowing: the sticks' signs describe "stick up looks up", not the joint
/// axes, and the pad frame is the joints'. The neck stays at zero: one pitch joint is enough to
/// follow a wrist.
fn head_from_pad(
    relative: [f32; 4],
    gain: f64,
    limits: &robotd_params::PadHeadParams,
) -> proto::HeadParams {
    let [pitch, roll, yaw] = pad_imu::euler_deg(relative);
    let angle = |degrees: f32, max: f64| (f64::from(degrees).to_radians() * gain).clamp(-max, max);
    proto::HeadParams {
        neck_pitch: 0.0,
        head_pitch: angle(pitch, limits.head_pitch_max),
        head_yaw: angle(yaw, limits.head_yaw_max),
        head_roll: -angle(roll, limits.head_roll_max),
        alpha: None,
    }
}

/// One instant of a pad, from whichever daemon read it. Sticks are raw — the deadzone is
/// applied here, so both sources get the same one — and `pressed`/`released` are the edges since
/// the previous frame, which the source is responsible for not losing.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PadFrame {
    pub left_x: f64,
    pub left_y: f64,
    pub right_x: f64,
    pub right_y: f64,
    pub lt: f64,
    pub rt: f64,
    pub held: Buttons,
    pub pressed: Buttons,
    pub released: Buttons,
    /// The pad's IMU attitude, when `[pad_imu_head_control]` is on and the pad has said
    /// something believable. Always `None` from `netpadd`.
    pub attitude: Option<[f32; 4]>,
    /// Whether the pad has an IMU at all, for the "no attitude yet" warning.
    pub has_imu: bool,
}

/// How far a trigger goes down before it sounds: RT quacks on crossing it, LT rides the wheee
/// while past it. The prototype's threshold, and `duckctl udp-pad`'s, which plays the same cues
/// on the laptop it reads the pad from.
pub const SOUND_THRESHOLD: f64 = 0.3;

/// Everything the mapping reads that is not the pad: the controller sections of `robotd.toml`,
/// read by [`Config::reload`], and the robot's drive mode, which the daemon asks for.
#[derive(Debug, Clone)]
pub struct Config {
    pub bindings: robotd_params::PadParams,
    pub imu_head: robotd_params::PadImuHeadControlParams,
    /// `[pad_drive]`: full deflection while walking.
    pub drive: robotd_params::PadDriveParams,
    /// `[pad_axes]`: the deadzone, and which stick drives which command in each mode.
    pub axes: robotd_params::PadAxesParams,
    /// `[pad_head]`: full-deflection head travel per joint.
    pub head: robotd_params::PadHeadParams,
    /// `[pad_body]`: body + head mode's height and tilt ranges.
    pub body: robotd_params::PadBodyParams,
    /// `[pad_roller]`: full deflection on wheels, in place of `drive`.
    pub roller_limits: robotd_params::PadRollerParams,
    /// `[autonomous]`: how long an untouched pad drives before it lets go — see [`crate::engage`].
    /// Whether it keeps quiet at all is `robot.mode`'s `autonomous`, not this file's `enabled`.
    pub autonomy: robotd_params::AutonomousParams,
    pub roller: bool,
}

impl Config {
    /// The buttons a roller robot leaves unbound whatever `[pad]` says: A and X. Sit ↔ stand has
    /// no meaning on wheels, and a skill held on X is not something the roller line has.
    pub const ROLLER_UNBOUND: [&'static str; 2] = ["a", "x"];

    /// The skill a button runs here, empty for none: its `[pad]` binding, except on wheels.
    pub fn skill(&self, button: &str) -> &str {
        if self.roller && Self::ROLLER_UNBOUND.contains(&button) {
            return "";
        }
        self.bindings.skill(button).unwrap_or_default()
    }
}

/// What to send, in order. A `Request` is answered — "refused, and here is why" is a real
/// outcome — and the daemon hands the answer to [`report`]; a `Notify` is not.
#[derive(Debug, Clone, PartialEq)]
pub enum Out {
    Notify(proto::Call),
    Request(proto::Call),
}

/// The mapping's memory between frames.
#[derive(Debug)]
pub struct Mapper {
    mode: Mode,
    /// The pad attitude that reads as "head centred" while head + move follows the pad's IMU.
    /// `None` whenever it is not following — another mode, the feature off, no IMU, or the pad
    /// gone: a reference taken against one pad means nothing to the next.
    imu_reference: Option<[f32; 4]>,
    start: HoldButton,
    select: HoldButton,
    home: HoldButton,
    /// Trigger levels last tick, for the sound edges: RT quacks on its rising edge, LT
    /// starts the wheee ride. The prototype's threshold.
    prev_rt: f64,
    prev_lt: f64,
    /// The mouth last sent, `None` before the first: it is sent when it changes, not every tick.
    mouth_sent: Option<f64>,
    /// Does this pad think the robot is up (torque on, at the home pose)? When not, Start sends
    /// `robot.init` (stand up and hold) instead of enabling the policy; the next Start enables it.
    /// Starts false: padd starts with the robot, and a robotd restart restarts padd too.
    up: bool,
    /// Soccer mode as this pad last knew it: from the robot's `robot.mode` answer, which the
    /// daemon hands over with [`Mapper::set_soccer`], and from this pad's own `robot.soccer`
    /// requests the moment it sends them — so the press after D-pad down already means
    /// "back to manual", not a second wait for the poll.
    soccer: proto::SoccerParams,
    /// Buttons whose press was spent taking autonomous soccer back, until they are released: their
    /// tap (Start's policy toggle, Home's flashlight) and X's held resend must not follow.
    spent: Buttons,
    /// The head pose last sent and when, for `[pad_head] max_speed`. Centred whenever no head
    /// pose is going out, because leaving a head mode re-centres the head.
    head: HeadSlew,
}

/// `robot.soccer` with soccer mode on, autonomous or by hand.
fn soccer_call(autonomous: bool) -> proto::Call {
    proto::Call::RobotSoccer(proto::SoccerParams {
        active: true,
        autonomous,
    })
}

impl Default for Mapper {
    fn default() -> Self {
        Self::new()
    }
}

impl Mapper {
    pub fn new() -> Self {
        Self {
            mode: Mode::Drive,
            imu_reference: None,
            start: HoldButton::default(),
            select: HoldButton::default(),
            home: HoldButton::default(),
            prev_rt: 0.0,
            prev_lt: 0.0,
            mouth_sent: None,
            up: false,
            soccer: proto::SoccerParams::default(),
            spent: Buttons::NONE,
            head: HeadSlew::default(),
        }
    }

    /// What the robot says soccer mode is, from its `robot.mode` answer — `None` for off, which is
    /// also what a robot too old to know soccer answers. Logged when it changes, since it changes
    /// what the bumpers and D-pad down do.
    pub fn set_soccer(&mut self, soccer: Option<proto::SoccerParams>) {
        let soccer = soccer.unwrap_or_default();
        if soccer != self.soccer {
            tracing::warn!(
                soccer = soccer.active,
                autonomous = soccer.autonomous,
                "soccer mode changed — {}",
                if soccer.active {
                    "LB/RB kick, D-pad down plays by itself, any button takes it back"
                } else {
                    "the pad is back to its own mapping"
                }
            );
            self.soccer = soccer;
        }
    }

    /// The pad went away. A hold in flight was measured against it — see [`HoldButton::reset`] —
    /// and an IMU reference means nothing to the next pad.
    pub fn pad_gone(&mut self) {
        self.spent = Buttons::NONE;
        self.start.reset();
        self.select.reset();
        self.home.reset();
        self.imu_reference = None;
        self.head = HeadSlew::default();
    }

    /// One frame: the discrete intents into `out`, in the order they must be sent, and the
    /// continuous ones into `frame` for [`crate::Continuous`]. Both are cleared first.
    pub fn tick(
        &mut self,
        pad: &PadFrame,
        cfg: &Config,
        now: Instant,
        out: &mut Vec<Out>,
        frame: &mut Vec<proto::Call>,
    ) {
        out.clear();
        frame.clear();

        // The pad's attitude this tick, when the feature is on and the pad has an IMU that has
        // said something believable. `None` is every other case, and head + move then poses the
        // head from the right stick.
        let attitude = pad.attitude;
        if attitude.is_none() && self.imu_reference.is_some() {
            // The feature went off, or the IMU went away under us. Not silent: a head that stops
            // following mid-turn wants a line in the journal saying why.
            tracing::info!("IMU head control off — the right stick poses the head");
            self.imu_reference = None;
        }

        // Autonomous soccer gives the robot back on any button, and that press does nothing
        // else: whoever presses A to take the robot back does not also want it to sit down.
        let mut fresh = pad.pressed;
        if self.soccer.autonomous && fresh.0 & Buttons::KNOWN != 0 {
            tracing::warn!("soccer: a button — back to driving by hand");
            self.soccer.autonomous = false;
            out.push(Out::Request(soccer_call(false)));
            self.spent |= fresh;
            fresh = Buttons::NONE;
        }

        // The D-pad picks what the sticks mean. Two arrows pressed inside one frame resolve in
        // [`ARROWS`]' order, the last one winning — which is what gilrs's event order did in
        // `padd` for the only case that matters, one arrow at a time.
        let mut wanted_mode = None;
        for (button, mode) in ARROWS {
            if fresh.contains(button) {
                wanted_mode = Some(mode);
            }
        }
        // In soccer mode D-pad down is autonomous soccer rather than body + head. The sticks go
        // back to plain driving, so a stick pushed while the robot plays is a stick that walks
        // it — which is what wins over the ball in `robotd`.
        if self.soccer.active && wanted_mode == Some(Mode::BodyPose) {
            tracing::warn!("soccer: D-pad down — playing by itself; any button takes it back");
            self.soccer.autonomous = true;
            out.push(Out::Request(soccer_call(true)));
            wanted_mode = Some(Mode::Drive);
        }
        // Which bindable buttons went down this frame, by their config name. A list rather than
        // a flag apiece, because what each one runs is config now and this mapping does not know.
        let pressed = Buttons::BINDABLE
            .iter()
            .filter(|(b, _)| fresh.contains(*b))
            .map(|(_, n)| *n);

        // Start: a tap stands the robot up, then toggles the policy; held, it is the way home.
        let mut go_home = false;
        match self.start.tick(
            pad.held.contains(Buttons::START),
            pad.released.contains(Buttons::START),
            now,
            &[HOME_HOLD],
        ) {
            // Start's one threshold acts when it is reached; its release says nothing more.
            HoldAction::Nothing | HoldAction::ReleasedAfter(_) => {}
            HoldAction::Reached(_) => go_home = true,
            // The press that took autonomous soccer back; its release toggles nothing.
            HoldAction::Tap if self.spent.contains(Buttons::START) => {}
            HoldAction::Tap if !self.up => {
                tracing::warn!("Start — robot.init: standing up. Press Start again to drive");
                out.push(Out::Request(proto::Call::RobotInit));
                // `padd` set this on the answer and exited on a failed send, so the next frame
                // sees the same state either way.
                self.up = true;
            }
            HoldAction::Tap => {
                // The robot owns the toggle. A local on/off belief here drifts from the
                // robot's the moment anything else moves it — robot.relax, the shutdown
                // sequence, either side restarting — and a stale belief turns Start into a
                // button that does nothing every other press. `toggle` flips the robot's own
                // state; turning OFF returns it to the home pose (the prototype's "returning
                // to default pose"), so turning on always starts the policy from home. The
                // answer is logged by [`report`].
                out.push(Out::Request(proto::Call::RobotEnable(
                    proto::EnableParams {
                        on: false,
                        toggle: true,
                    },
                )));
            }
        }

        if go_home {
            // Everything back: the sticks to plain driving, the policy off, and the robot ramped
            // to its home pose with torque on — from limp, from mid-walk or from a crouch alike.
            // The disable comes first so the policy cannot pick the robot up again the moment the
            // ramp ends, which is what `robot.init` alone does on a robot that is driving.
            tracing::warn!("Start held — home pose, motors stiff, policy off");
            for call in mode_exit_calls(self.mode, Mode::Drive) {
                out.push(Out::Notify(call));
            }
            self.mode = Mode::Drive;
            self.imu_reference = None;
            let disable = proto::Call::RobotEnable(proto::EnableParams {
                on: false,
                toggle: false,
            });
            for call in [disable, proto::Call::RobotInit] {
                out.push(Out::Request(call));
            }
            self.up = true;
        }

        if let Some(next) = wanted_mode {
            if next != self.mode {
                for call in mode_exit_calls(self.mode, next) {
                    out.push(Out::Notify(call));
                }
                self.mode = next;
                tracing::info!(mode = ?self.mode, "mode");
            }
            // Head + move follows the pad's IMU when it can, from wherever the pad is at the
            // press — and pressing it again re-centres, which is how a person beats the gyro's
            // yaw drift without a magnetometer.
            self.imu_reference = if self.mode == Mode::HeadDrive {
                attitude
            } else {
                None
            };
            if self.mode == Mode::HeadDrive {
                if self.imu_reference.is_some() {
                    tracing::info!("IMU head control: following the pad from here");
                } else if cfg.imu_head.enabled && pad.has_imu {
                    // The IMU is there and has not spoken yet — a second after connecting,
                    // typically. Saying so beats silently doing the other thing.
                    tracing::warn!(
                        "the pad's IMU has no attitude yet; the right stick has the head this once"
                    );
                }
            }
        }

        // One-shot skills. Answered, because "refused, and here is why" is a real outcome — a
        // skill this robot does not have, one mid-flight, or the policy not driving.
        //
        // The name comes from config and is sent as it was written. `padd` does not check it
        // against anything: which skills exist is the robot's to know, and it answers an unknown
        // one with the list it does have, which is a better error than this side could give.
        for button in pressed {
            // Soccer mode puts the kicks back on the bumpers, whatever they are bound to.
            let skill = match button {
                "lb" if self.soccer.active => "kick_left",
                "rb" if self.soccer.active => "kick_right",
                // An empty binding is a button switched off on purpose, not a fault.
                _ => cfg.skill(button),
            };
            if skill.is_empty() {
                tracing::debug!(button, "no skill bound");
                continue;
            }
            out.push(Out::Request(proto::Call::RobotDo(proto::DoParams {
                skill: skill.to_owned(),
                command: None,
            })));
        }

        // Home: the flashlight. Not bindable — it is not a skill, and the robot owns the toggle.
        // A request, so a board without a flashlight says so in the journal rather than not at
        // all. On a tap's release, not the press: holding Home is how a pad turns itself off,
        // and that hold must not toggle the flashlight on its way out (#557). A hold past
        // [`FLASHLIGHT_TAP`] crosses the threshold and its release is silent; a pad that drops
        // mid-hold leaves the hold spent.
        if let HoldAction::Tap = self.home.tick(
            pad.held.contains(Buttons::HOME),
            pad.released.contains(Buttons::HOME),
            now,
            &[FLASHLIGHT_TAP],
        ) && !self.spent.contains(Buttons::HOME)
        {
            out.push(Out::Request(proto::Call::RobotFlashlight(
                proto::FlashlightParams {
                    toggle: true,
                    ..Default::default()
                },
            )));
        }

        // X held: keep a chaining skill going. The robot starts another when a request lands
        // near the end of the current one, so "held" is spelled "resent every tick" — as a
        // notification, because fifty answered requests a second would spend their time waiting
        // on replies, and the press above already got the real answer.
        //
        // Whatever X is bound to, nothing by default: a skill that does not chain simply refuses
        // the resend, which costs a notification nobody reads. Only X, because it is the button
        // the prototype held the roulade on.
        let held = cfg.skill("x");
        if pad.held.contains(Buttons::X)
            && !pad.pressed.contains(Buttons::X)
            && !self.spent.contains(Buttons::X)
            && !held.is_empty()
        {
            out.push(Out::Notify(proto::Call::RobotDo(proto::DoParams {
                skill: held.to_owned(),
                command: None,
            })));
        }

        // Select: nothing on a tap. Held two seconds, a rest, at once — the robot sitting down is
        // how the person holding it knows the two seconds are up. Still held at four, a power-off:
        // `robotd` keeps it latched until the rest it interrupts has ended, then powers off the
        // limp robot. The release does nothing either way.
        match self.select.tick(
            pad.held.contains(Buttons::SELECT),
            pad.released.contains(Buttons::SELECT),
            now,
            &[REST_HOLD, SHUTDOWN_HOLD],
        ) {
            HoldAction::Reached(0) => {
                tracing::warn!(
                    "Select held 2 s — robot.rest: sit, rest pose, then torque off and servo \
                     reboot. Keep holding to power off"
                );
                // A reboot at the end rather than a bare relax: a servo that tripped its overload
                // comes back with it, so this is also the way out of a tripped servo without
                // pulling the battery. The robot ends limp, so the next Start stands it up again
                // rather than toggling the policy on a robot that is lying on the floor.
                self.up = false;
                out.push(Out::Request(proto::Call::RobotRest));
            }
            HoldAction::Reached(_) => {
                self.up = false;
                tracing::warn!("Select held 4 s — asking the robot to power off");
                out.push(Out::Request(proto::Call::RobotShutdown));
            }
            HoldAction::Tap => {
                tracing::info!("Select tapped — hold it 2 s to rest, 4 s to power off")
            }
            HoldAction::Nothing | HoldAction::ReleasedAfter(_) => {}
        }

        // Either trigger opens the mouth; the max wins, as in the prototype — where RT
        // also chirps and LT rides the wheee, which they now do here too.
        let rt = pad.rt;
        let lt = pad.lt;
        //
        // Sent when it changes, not every tick: the robot holds the mouth where it was last put,
        // and a pad at rest saying "closed" fifty times a second closed it on anything else that
        // opened it — the NFC photo sequence opens the beak for a display and waits.
        let mouth = rt.max(lt);
        if self.mouth_sent != Some(mouth) {
            self.mouth_sent = Some(mouth);
            out.push(Out::Notify(proto::Call::RobotMouth(proto::MouthParams {
                open: mouth,
            })));
        }

        // Chirp on the right trigger's rising edge; the robot cuts off a still-playing
        // sound, so rapid pulses quack rapidly. The wheee rides the left trigger: start on
        // press, then a hold notification per tick — the robot treats the hold as a level
        // that decays, so a padd that dies mid-ride leaves a ride that lands. Release cuts
        // it instantly, as the prototype does.
        if self.prev_rt < SOUND_THRESHOLD && rt >= SOUND_THRESHOLD {
            out.push(Out::Notify(proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Chirp,
                hold: None,
                muffled: false,
            })));
        }
        if lt >= SOUND_THRESHOLD {
            out.push(Out::Notify(proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Wheee,
                hold: Some(true),
                muffled: false,
            })));
        } else if self.prev_lt >= SOUND_THRESHOLD {
            out.push(Out::Notify(proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Wheee,
                hold: Some(false),
                muffled: false,
            })));
        }
        self.prev_rt = rt;
        self.prev_lt = lt;
        // A spent press is spent until its button comes back up.
        self.spent = Buttons(self.spent.0 & !pad.released.0);

        let sticks = Sticks {
            left_x: pad.left_x,
            left_y: pad.left_y,
            right_x: pad.right_x,
            right_y: pad.right_y,
        };
        let imu = match (self.mode, self.imu_reference, attitude) {
            (Mode::HeadDrive, Some(reference), Some(now)) => Some((reference, now)),
            _ => None,
        };
        // This tick's continuous intents, as one frame. Reused rather than built fresh:
        // a `Vec` per tick is an allocation fifty times a second to say what the sticks
        // were doing, which is the shape of thing this loop is meant not to do.
        stick_frame(self.mode, sticks, imu, cfg, frame);
        self.head
            .apply(frame, imu.is_none(), cfg.head.max_speed, now);
    }
}

/// The longest gap between two ticks that [`HeadSlew`] spends as travel. Ticks come every 20 ms
/// or so; one that comes a second late — a stalled client, a slow write — must not license a
/// second's worth of head movement in a single step.
const HEAD_SLEW_MAX_DT: f64 = 0.1;

/// `[pad_head] max_speed`: the stick-driven head target moves at most that fast.
///
/// After the stick has been shaped and scaled, and before `robotd`'s `head_alpha` EMA. That
/// order is the point. The EMA's speed is proportional to the distance left, so on its own a
/// full stick snap is a jump at the start and a long crawl at the end — and lowering
/// `head_alpha` to tame the jump lengthens the crawl. Capped here first, a big move becomes a
/// glide at a constant speed that the EMA only rounds off at the end, while a small one never
/// reaches the cap and feels exactly as it did.
///
/// Here rather than in `robotd`: it is how a pad should feel, and the other clients posing the
/// head — the app, a tracker — keep the response `robotd` gives everyone.
#[derive(Debug, Default)]
struct HeadSlew {
    /// The head pose last sent, `None` for centred.
    sent: Option<proto::HeadParams>,
    at: Option<Instant>,
}

impl HeadSlew {
    /// Limit the head pose in `frame`, if it has one and the sticks drive it. A pose from the
    /// pad's tilt goes out untouched but is remembered, so the sticks take over from it rather
    /// than from wherever they last were.
    fn apply(
        &mut self,
        frame: &mut [proto::Call],
        from_sticks: bool,
        max_speed: f64,
        now: Instant,
    ) {
        let dt = self.at.map_or(0.0, |at| {
            now.duration_since(at).as_secs_f64().min(HEAD_SLEW_MAX_DT)
        });
        self.at = Some(now);
        let Some(target) = frame.iter_mut().find_map(|call| match call {
            proto::Call::RobotHead(head) => Some(head),
            _ => None,
        }) else {
            // No head pose this tick: a mode that does not pose the head, which re-centred it
            // on the way in.
            self.sent = None;
            return;
        };
        if from_sticks && max_speed > 0.0 {
            let from = self.sent.unwrap_or_default();
            let step = max_speed * dt;
            let toward = |from: f64, to: f64| from + (to - from).clamp(-step, step);
            *target = proto::HeadParams {
                neck_pitch: toward(from.neck_pitch, target.neck_pitch),
                head_pitch: toward(from.head_pitch, target.head_pitch),
                head_yaw: toward(from.head_yaw, target.head_yaw),
                head_roll: toward(from.head_roll, target.head_roll),
                alpha: target.alpha,
            };
        }
        self.sent = Some(*target);
    }
}

/// What the sticks ask for in `mode`, appended to `frame`. Which stick drives what, which way
/// round and how far is all `[pad_axes]` and its limits; what each mode sends is fixed here.
fn stick_frame(
    mode: Mode,
    sticks: Sticks,
    imu: Option<([f32; 4], [f32; 4])>,
    cfg: &Config,
    frame: &mut Vec<proto::Call>,
) {
    let value = |binding: &AxisBinding| binding.evaluate(sticks, cfg.axes.deadzone);
    let scale = robotd_params::PadDriveParams::scale;
    let roller_limits = cfg.roller_limits.limits();
    let limits = if cfg.roller {
        &roller_limits
    } else {
        &cfg.drive
    };
    let walk = |vx: &AxisBinding, vy: &AxisBinding, vyaw: &AxisBinding| {
        proto::Call::RobotMove(proto::MoveParams {
            vx: scale(value(vx), limits.vx_min, limits.vx_max),
            vy: scale(value(vy), limits.vy_min, limits.vy_max),
            vyaw: scale(value(vyaw), limits.vyaw_min, limits.vyaw_max),
        })
    };
    let head = &cfg.head;
    // The head sticks go through `[pad_head] expo` first, so the travel near the centre is fine
    // control and full deflection is still the full limit. The speed cap is [`HeadSlew`]'s.
    let look = |neck: &AxisBinding, pitch: &AxisBinding, yaw: &AxisBinding, roll: &AxisBinding| {
        let shaped = |binding: &AxisBinding| head.shape(value(binding));
        proto::Call::RobotHead(proto::HeadParams {
            neck_pitch: shaped(neck) * head.neck_pitch_max,
            head_pitch: shaped(pitch) * head.head_pitch_max,
            head_yaw: shaped(yaw) * head.head_yaw_max,
            head_roll: shaped(roll) * head.head_roll_max,
            alpha: None,
        })
    };
    match mode {
        Mode::Drive => {
            let a = &cfg.axes.drive;
            frame.push(walk(&a.vx, &a.vy, &a.vyaw));
        }
        Mode::HeadDrive => match imu {
            // The pad's tilt has the head, so the sticks keep the whole drive mapping. In the
            // same frame: the pad's tilt and the sticks describe one instant.
            Some((reference, now)) => {
                let a = &cfg.axes.drive;
                frame.push(walk(&a.vx, &a.vy, &a.vyaw));
                frame.push(proto::Call::RobotHead(head_from_pad(
                    pad_imu::relative(reference, now),
                    cfg.imu_head.gain,
                    head,
                )));
            }
            None => {
                let a = &cfg.axes.head_drive;
                frame.push(walk(&a.vx, &a.vy, &a.vyaw));
                frame.push(look(
                    &a.neck_pitch,
                    &a.head_pitch,
                    &a.head_yaw,
                    &a.head_roll,
                ));
            }
        },
        Mode::Head => {
            // The body must not keep its last velocity while the sticks are posing the
            // head. The deadman would catch it eventually; a robot that keeps walking
            // because you started moving its head is a bad enough surprise to be
            // explicit about.
            //
            // In the same frame as the head rather than a notification of its own: the
            // two describe one instant, and sending them separately was two `write_all`
            // and two `flush` syscalls a tick to say so.
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
            let a = &cfg.axes.head;
            frame.push(look(
                &a.neck_pitch,
                &a.head_pitch,
                &a.head_yaw,
                &a.head_roll,
            ));
        }
        Mode::BodyPose => {
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
            let (a, body) = (&cfg.axes.body_pose, &cfg.body);
            frame.push(proto::Call::RobotPose(proto::PoseParams {
                z: scale(value(&a.z), body.z_min, body.z_max),
                pitch: value(&a.pitch) * body.pitch_max,
                roll: value(&a.roll) * body.roll_max,
                active: true,
            }));
            frame.push(look(
                &a.neck_pitch,
                &a.head_pitch,
                &a.head_yaw,
                &a.head_roll,
            ));
        }
    }
}

/// Log what the robot said to a [`Out::Request`], the way `padd` always has: a refusal or a
/// not-accepted at `warn`, and the policy toggle's outcome, because the robot owns that state and
/// its answer is the only account of it.
///
/// The policy line is written for every answer to the toggle, a refusal and an unreadable answer
/// included — it then says "toggled", as it always did.
pub fn report(call: &proto::Call, response: Option<&proto::Response>) {
    let result = response.and_then(|r| r.result_as::<proto::IntentResult>().ok());
    if let Some(reason) = refusal(response) {
        tracing::warn!(call = call.method(), %reason, "refused");
    }
    if let proto::Call::RobotEnable(proto::EnableParams { toggle: true, .. }) = call {
        // The robot names the state it ended in; that is the log, since padd no longer has a
        // belief of its own to report.
        let outcome = result
            .and_then(|r| r.reason)
            .unwrap_or_else(|| "toggled".to_owned());
        tracing::warn!(%outcome, "policy");
    }
}

/// Why the robot did not carry out a request, when it did not: a JSON-RPC error, or an intent
/// answered `accepted: false`. `None` for a request it took.
pub fn refusal(response: Option<&proto::Response>) -> Option<String> {
    let response = response?;
    if let Some(error) = &response.error {
        return Some(error.message.clone());
    }
    let result = response.result_as::<proto::IntentResult>().ok()?;
    (!result.accepted).then(|| {
        result
            .reason
            .unwrap_or_else(|| "refused, no reason given".to_owned())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> Config {
        Config::defaults(false, &Default::default())
    }

    fn press(b: Buttons) -> PadFrame {
        PadFrame {
            pressed: b,
            held: b,
            ..Default::default()
        }
    }

    fn release(b: Buttons) -> PadFrame {
        PadFrame {
            released: b,
            ..Default::default()
        }
    }

    fn skills(out: &[Out]) -> Vec<String> {
        out.iter()
            .filter_map(|o| match o {
                Out::Request(proto::Call::RobotDo(p)) => Some(p.skill.clone()),
                _ => None,
            })
            .collect()
    }

    fn soccer_asks(out: &[Out]) -> Vec<proto::SoccerParams> {
        out.iter()
            .filter_map(|o| match o {
                Out::Request(proto::Call::RobotSoccer(p)) => Some(*p),
                _ => None,
            })
            .collect()
    }

    const MANUAL: proto::SoccerParams = proto::SoccerParams {
        active: true,
        autonomous: false,
    };
    const AUTONOMOUS: proto::SoccerParams = proto::SoccerParams {
        active: true,
        autonomous: true,
    };

    /// Outside soccer mode nothing changes: D-pad down is body + head, the bumpers are bindings.
    #[test]
    fn outside_soccer_mode_the_pad_is_its_own() {
        let (mut m, cfg) = (Mapper::new(), cfg());
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        m.tick(
            &press(Buttons::DOWN),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert!(soccer_asks(&out).is_empty());
        assert_eq!(m.mode, Mode::BodyPose);
        m.tick(
            &press(Buttons::LB),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert!(
            !skills(&out).iter().any(|s| s.starts_with("kick")),
            "{out:?}"
        );
    }

    /// Soccer mode: the bumpers kick, D-pad down plays by itself and hands the sticks to driving.
    #[test]
    fn soccer_mode_kicks_on_the_bumpers_and_plays_on_down() {
        let (mut m, cfg) = (Mapper::new(), cfg());
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        m.set_soccer(Some(MANUAL));
        m.tick(
            &press(Buttons::LB),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert_eq!(skills(&out), ["kick_left"]);
        m.tick(
            &press(Buttons::RB),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert_eq!(skills(&out), ["kick_right"]);

        m.tick(
            &press(Buttons::UP),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert_eq!(m.mode, Mode::Head);
        m.tick(
            &press(Buttons::DOWN),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert_eq!(soccer_asks(&out), [AUTONOMOUS]);
        assert_eq!(m.mode, Mode::Drive, "not body + head");
        assert!(
            out.contains(&Out::Notify(proto::Call::RobotHead(Default::default()))),
            "leaving head mode puts the head back: {out:?}"
        );
    }

    /// Autonomous: any button takes the robot back, and does nothing else — A does not sit it, and
    /// Start's release does not toggle the policy. The next press is an ordinary press again.
    #[test]
    fn any_button_takes_autonomous_soccer_back_and_is_spent_on_it() {
        let (mut m, cfg) = (Mapper::new(), cfg());
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        let now = Instant::now();
        m.set_soccer(Some(AUTONOMOUS));

        m.tick(&press(Buttons::LB), &cfg, now, &mut out, &mut frame);
        assert_eq!(soccer_asks(&out), [MANUAL]);
        assert!(skills(&out).is_empty(), "the press is spent: {out:?}");
        m.tick(&release(Buttons::LB), &cfg, now, &mut out, &mut frame);
        m.tick(&press(Buttons::LB), &cfg, now, &mut out, &mut frame);
        assert_eq!(skills(&out), ["kick_left"], "manual soccer again");
        assert!(soccer_asks(&out).is_empty());

        // Start: back to manual on the press, and its tap toggles nothing on the release.
        m.tick(&press(Buttons::DOWN), &cfg, now, &mut out, &mut frame);
        assert_eq!(soccer_asks(&out), [AUTONOMOUS]);
        m.tick(&release(Buttons::DOWN), &cfg, now, &mut out, &mut frame);
        m.tick(&press(Buttons::START), &cfg, now, &mut out, &mut frame);
        assert_eq!(soccer_asks(&out), [MANUAL]);
        let later = now + std::time::Duration::from_millis(100);
        m.tick(&release(Buttons::START), &cfg, later, &mut out, &mut frame);
        assert!(
            !out.iter().any(|o| matches!(
                o,
                Out::Request(proto::Call::RobotEnable(_) | proto::Call::RobotInit)
            )),
            "{out:?}"
        );
    }

    /// The robot switching soccer off — another tag, `robotctl` — gives the pad its mapping back.
    #[test]
    fn soccer_switched_off_elsewhere_gives_the_pad_back() {
        let (mut m, cfg) = (Mapper::new(), cfg());
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        m.set_soccer(Some(MANUAL));
        m.set_soccer(None);
        m.tick(
            &press(Buttons::DOWN),
            &cfg,
            Instant::now(),
            &mut out,
            &mut frame,
        );
        assert!(soccer_asks(&out).is_empty());
        assert_eq!(m.mode, Mode::BodyPose);
    }

    /// The whole path a frame takes: a D-pad edge changes mode once, a held one does not change
    /// it again, a stick inside the deadzone walks nothing, and A's edge runs A's binding.
    /// Home toggles the flashlight on a tap's release, once — and never after a hold, which is
    /// how a pad powers itself off (#557), nor after a hold the pad dropped in the middle of.
    #[test]
    fn home_toggles_the_flashlight_on_a_tap_release_only() {
        let (mut m, cfg) = (Mapper::new(), cfg());
        let t0 = Instant::now();
        let at = |ms: u64| t0 + std::time::Duration::from_millis(ms);
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        let flashlight = |out: &[Out]| {
            out.iter()
                .filter(|o| {
                    matches!(
                        o,
                        Out::Request(proto::Call::RobotFlashlight(proto::FlashlightParams {
                            toggle: true,
                            ..
                        }))
                    )
                })
                .count()
        };
        let down = PadFrame {
            pressed: Buttons::HOME,
            held: Buttons::HOME,
            ..Default::default()
        };
        let still = PadFrame {
            held: Buttons::HOME,
            ..Default::default()
        };
        let up = PadFrame {
            released: Buttons::HOME,
            ..Default::default()
        };

        // A tap: nothing on the press, one toggle on the release.
        m.tick(&down, &cfg, at(0), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0, "the press waits for the release");
        m.tick(&still, &cfg, at(100), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0, "held is not a press");
        m.tick(&up, &cfg, at(200), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 1, "{out:?}");

        // The pad's power-off hold: nothing at any point, release included.
        m.tick(&down, &cfg, at(1_000), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0);
        m.tick(&still, &cfg, at(1_000 + 3_000), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0);
        m.tick(&up, &cfg, at(1_000 + 3_020), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0, "a hold's release is silent");

        // The pad going away mid-press: no release edge comes, and nothing toggles after.
        m.tick(&down, &cfg, at(10_000), &mut out, &mut frame);
        m.pad_gone();
        m.tick(&up, &cfg, at(10_100), &mut out, &mut frame);
        assert_eq!(flashlight(&out), 0, "a dropped press is spent");
    }

    /// Select held: the rest goes at two seconds without waiting for the release, the power-off at
    /// four, and letting go sends nothing more.
    #[test]
    fn select_rests_at_two_seconds_held_and_powers_off_at_four() {
        let (mut m, cfg, t) = (Mapper::new(), cfg(), Instant::now());
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        let ms = |n| t + std::time::Duration::from_millis(n);
        let asked = |out: &[Out]| {
            out.iter()
                .filter_map(|o| match o {
                    Out::Request(proto::Call::RobotRest) => Some("rest"),
                    Out::Request(proto::Call::RobotShutdown) => Some("shutdown"),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let held = PadFrame {
            held: Buttons::SELECT,
            ..Default::default()
        };

        let down = PadFrame {
            pressed: Buttons::SELECT,
            ..held
        };
        m.tick(&down, &cfg, ms(0), &mut out, &mut frame);
        assert!(asked(&out).is_empty());
        m.tick(&held, &cfg, ms(1_900), &mut out, &mut frame);
        assert!(asked(&out).is_empty(), "not yet two seconds");
        m.tick(&held, &cfg, ms(2_000), &mut out, &mut frame);
        assert_eq!(asked(&out), ["rest"], "two seconds, still held");
        m.tick(&held, &cfg, ms(3_000), &mut out, &mut frame);
        assert!(asked(&out).is_empty(), "the rest is sent once");
        m.tick(&held, &cfg, ms(4_000), &mut out, &mut frame);
        assert_eq!(asked(&out), ["shutdown"]);
        let up = PadFrame {
            released: Buttons::SELECT,
            ..Default::default()
        };
        m.tick(&up, &cfg, ms(4_100), &mut out, &mut frame);
        assert!(asked(&out).is_empty(), "the release asks nothing");

        // Let go between two and four: the rest already went, nothing else follows.
        m.tick(&down, &cfg, ms(10_000), &mut out, &mut frame);
        m.tick(&held, &cfg, ms(12_000), &mut out, &mut frame);
        assert_eq!(asked(&out), ["rest"]);
        m.tick(&up, &cfg, ms(13_000), &mut out, &mut frame);
        m.tick(&PadFrame::default(), &cfg, ms(15_000), &mut out, &mut frame);
        assert!(asked(&out).is_empty());
    }

    /// The mouth is sent when the triggers move it, not every tick: a pad at rest must not keep
    /// closing a beak something else opened.
    #[test]
    fn the_mouth_is_sent_when_it_changes() {
        let (mut m, cfg, t) = (Mapper::new(), cfg(), Instant::now());
        let mouths = |m: &mut Mapper, rt: f64| {
            let (mut out, mut frame) = (Vec::new(), Vec::new());
            let pad = PadFrame {
                rt,
                ..Default::default()
            };
            m.tick(&pad, &cfg, t, &mut out, &mut frame);
            out.iter()
                .filter_map(|o| match o {
                    Out::Notify(proto::Call::RobotMouth(p)) => Some(p.open),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(mouths(&mut m, 0.0), [0.0]);
        assert!(mouths(&mut m, 0.0).is_empty());
        assert_eq!(mouths(&mut m, 0.5), [0.5]);
        assert!(mouths(&mut m, 0.5).is_empty());
        assert_eq!(mouths(&mut m, 0.0), [0.0]);
    }

    #[test]
    fn a_frame_becomes_the_intents_padd_always_sent() {
        let (mut m, cfg, t) = (Mapper::new(), cfg(), Instant::now());
        let (mut out, mut frame) = (Vec::new(), Vec::new());

        let pad = PadFrame {
            left_y: 1.0,
            ..Default::default()
        };
        m.tick(&pad, &cfg, t, &mut out, &mut frame);
        assert_eq!(
            frame,
            vec![proto::Call::RobotMove(proto::MoveParams {
                vx: 0.4,
                vy: 0.0,
                vyaw: 0.0
            })]
        );

        let pad = PadFrame {
            left_y: 0.05,
            pressed: Buttons::A,
            held: Buttons::A,
            ..Default::default()
        };
        m.tick(&pad, &cfg, t, &mut out, &mut frame);
        assert_eq!(
            frame,
            vec![proto::Call::RobotMove(proto::MoveParams::default())],
            "deadzone"
        );
        let skill = cfg.bindings.skill("a").unwrap_or_default().to_owned();
        assert!(
            skill.is_empty()
                || out.contains(&Out::Request(proto::Call::RobotDo(proto::DoParams {
                    skill,
                    command: None,
                }))),
            "{out:?}"
        );

        let pad = PadFrame {
            pressed: Buttons::UP,
            held: Buttons::UP,
            ..Default::default()
        };
        m.tick(&pad, &cfg, t, &mut out, &mut frame);
        assert!(
            frame.iter().any(|c| matches!(c, proto::Call::RobotHead(_))),
            "head mode"
        );
        let pad = PadFrame {
            held: Buttons::UP,
            ..Default::default()
        };
        m.tick(&pad, &cfg, t, &mut out, &mut frame);
        assert!(
            frame.iter().any(|c| matches!(c, proto::Call::RobotHead(_))),
            "still head mode"
        );
    }

    /// Head + move with an IMU pad re-centres on every press: the reference is the pad's attitude
    /// at the press, so a re-press after a minute of drift starts the head at centre again.
    #[test]
    fn the_pad_attitude_at_the_press_reads_as_centre() {
        // Yawed 30° by the time of the press — drift, or a turn; the pad cannot tell.
        let yawed = [
            (15.0f32.to_radians()).cos(),
            0.0,
            0.0,
            (15.0f32.to_radians()).sin(),
        ];
        let head = head_from_pad(pad_imu::relative(yawed, yawed), 1.0, &cfg().head);
        assert!(
            head.head_yaw.abs() < 1e-4 && head.head_pitch.abs() < 1e-4,
            "{head:?}"
        );
    }

    /// The pad's tilt becomes the head's pose with the signs verified on the robot: nose up is a
    /// positive head_pitch, yaw left a positive head_yaw, rolled right a negative head_roll. Gain
    /// scales, the travel limit clamps, the neck stays put.
    #[test]
    fn the_head_follows_the_pad_with_the_sticks_signs_gain_and_limit() {
        let half = 15.0f32.to_radians();
        // 30° nose up: a rotation about +Y.
        let nose_up = [half.cos(), 0.0, half.sin(), 0.0];
        let head = head_from_pad(nose_up, 1.0, &cfg().head);
        assert!(
            (head.head_pitch - 30.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );
        assert!(
            head.head_yaw.abs() < 0.01 && head.head_roll.abs() < 0.01,
            "{head:?}"
        );
        assert_eq!(head.neck_pitch, 0.0);

        // 30° rolled right (left side up): about +X. The head rolls the other sign.
        let rolled = [half.cos(), half.sin(), 0.0, 0.0];
        let head = head_from_pad(rolled, 1.0, &cfg().head);
        assert!(
            (head.head_roll - (-30.0f64.to_radians())).abs() < 0.01,
            "{head:?}"
        );

        // 30° yaw left: about +Z.
        let left = [half.cos(), 0.0, 0.0, half.sin()];
        let head = head_from_pad(left, 1.0, &cfg().head);
        assert!(
            (head.head_yaw - 30.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );

        // Gain 2 doubles it; a yaw limit of 0.5 rad clamps it.
        let head = head_from_pad(left, 2.0, &cfg().head);
        assert!(
            (head.head_yaw - 60.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );
        let tight = robotd_params::PadHeadParams {
            head_yaw_max: 0.5,
            ..Default::default()
        };
        let head = head_from_pad(left, 2.0, &tight);
        assert!((head.head_yaw - 0.5).abs() < 1e-6, "{head:?}");
    }

    /// Leaving a mode puts back what it moved, and only that: body + head releases the body,
    /// leaving every head-posing mode for plain driving re-centres the head, and moving between
    /// head-posing modes keeps it.
    #[test]
    fn leaving_a_mode_puts_back_what_it_moved() {
        let is_pose_off = |c: &proto::Call| matches!(c, proto::Call::RobotPose(p) if !p.active);
        let centre = proto::HeadParams::default();
        let is_head_centre =
            |c: &proto::Call| matches!(c, proto::Call::RobotHead(h) if *h == centre);

        let calls = mode_exit_calls(Mode::BodyPose, Mode::Drive);
        assert!(
            calls.len() == 2 && is_pose_off(&calls[0]) && is_head_centre(&calls[1]),
            "{calls:?}"
        );
        for to in [Mode::Head, Mode::HeadDrive] {
            let calls = mode_exit_calls(Mode::BodyPose, to);
            assert!(
                calls.len() == 1 && is_pose_off(&calls[0]),
                "→ {to:?}: {calls:?}"
            );
        }

        for head in [Mode::Head, Mode::HeadDrive] {
            let calls = mode_exit_calls(head, Mode::Drive);
            assert!(
                calls.len() == 1 && is_head_centre(&calls[0]),
                "{head:?}: {calls:?}"
            );
            assert!(mode_exit_calls(head, Mode::BodyPose).is_empty());
        }

        assert!(mode_exit_calls(Mode::Head, Mode::HeadDrive).is_empty());
        assert!(mode_exit_calls(Mode::HeadDrive, Mode::Head).is_empty());
        assert!(mode_exit_calls(Mode::Drive, Mode::Head).is_empty());
        assert!(mode_exit_calls(Mode::Drive, Mode::BodyPose).is_empty());
        assert!(mode_exit_calls(Mode::BodyPose, Mode::BodyPose).is_empty());
    }

    fn sticks(left_x: f64, left_y: f64, right_x: f64, right_y: f64) -> Sticks {
        Sticks {
            left_x,
            left_y,
            right_x,
            right_y,
        }
    }

    fn calls(mode: Mode, cfg: &Config, sticks: Sticks) -> Vec<proto::Call> {
        let mut frame = Vec::new();
        stick_frame(mode, sticks, None, cfg, &mut frame);
        frame
    }

    /// Every command a frame carries, flattened: vx, vy, vyaw, neck_pitch, head_pitch, head_yaw,
    /// head_roll, body z, body pitch, body roll.
    fn flat(calls: &[proto::Call]) -> [f64; 10] {
        let mut out = [0.0; 10];
        for call in calls {
            match call {
                proto::Call::RobotMove(m) => out[..3].copy_from_slice(&[m.vx, m.vy, m.vyaw]),
                proto::Call::RobotHead(h) => out[3..7].copy_from_slice(&[
                    h.neck_pitch,
                    h.head_pitch,
                    h.head_yaw,
                    h.head_roll,
                ]),
                proto::Call::RobotPose(b) => {
                    assert!(b.active);
                    out[7..].copy_from_slice(&[b.z, b.pitch, b.roll]);
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        out
    }

    /// The shipped mapping, one axis at a time and both ways: with nothing in `[pad_axes]`, every
    /// stick in every mode drives what it always has, with the sign it always had. Expected values
    /// are written out, not computed with the evaluator.
    #[test]
    fn every_default_stick_axis_drives_what_it_always_has() {
        let cfg = cfg();
        let (vx, vy, vyaw, head) = (0.4, 0.3, 1.0, 2.5);
        #[rustfmt::skip]
        let cases = [
            (Mode::Drive, sticks(1.0, 0.0, 0.0, 0.0), [0.0, -vy, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::Drive, sticks(0.0, 1.0, 0.0, 0.0), [vx, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::Drive, sticks(0.0, 0.0, 1.0, 0.0), [0.0, 0.0, -vyaw, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::Drive, sticks(0.0, 0.0, 0.0, 1.0), [0.0; 10]),
            (Mode::Head, sticks(1.0, 0.0, 0.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0]),
            (Mode::Head, sticks(0.0, 1.0, 0.0, 0.0), [0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::Head, sticks(0.0, 0.0, 1.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, head, 0.0, 0.0, 0.0]),
            (Mode::Head, sticks(0.0, 0.0, 0.0, 1.0), [0.0, 0.0, 0.0, head, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::HeadDrive, sticks(1.0, 0.0, 0.0, 0.0), [0.0, 0.0, -vyaw, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::HeadDrive, sticks(0.0, 1.0, 0.0, 0.0), [vx, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::HeadDrive, sticks(0.0, 0.0, 1.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0]),
            (Mode::HeadDrive, sticks(0.0, 0.0, 0.0, 1.0), [0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (Mode::BodyPose, sticks(1.0, 0.0, 0.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2618]),
            (Mode::BodyPose, sticks(0.0, 1.0, 0.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.010, 0.0, 0.0]),
            (Mode::BodyPose, sticks(0.0, 0.0, 1.0, 0.0), [0.0, 0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0]),
            (Mode::BodyPose, sticks(0.0, 0.0, 0.0, 1.0), [0.0, 0.0, 0.0, 0.0, -head, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ];
        for (mode, positive, expected) in cases {
            for direction in [1.0, -1.0] {
                let s = sticks(
                    positive.left_x * direction,
                    positive.left_y * direction,
                    positive.right_x * direction,
                    positive.right_y * direction,
                );
                let frame = calls(mode, &cfg, s);
                let mut expected = expected.map(|v| v * direction);
                // Walking back is slower than walking forward.
                if matches!(mode, Mode::Drive | Mode::HeadDrive)
                    && direction < 0.0
                    && positive.left_y != 0.0
                {
                    expected[0] = -0.3;
                }
                // The crouch goes further down than the rise goes up.
                if mode == Mode::BodyPose && direction < 0.0 && positive.left_y != 0.0 {
                    expected[7] = -0.025;
                }
                assert_eq!(flat(&frame), expected, "{mode:?}, {s:?}");
                let sent = match mode {
                    Mode::Drive => 1,
                    Mode::BodyPose => 3,
                    _ => 2,
                };
                assert_eq!(frame.len(), sent, "{mode:?}: {frame:?}");
            }
        }
    }

    /// Head + move drives with the left stick alone — forward and turn, no strafe — and on wheels
    /// every walking mode takes `[pad_roller]`: push harder than brake, no strafe, slow turns.
    #[test]
    fn on_wheels_the_roller_limits_shape_every_walking_mode() {
        let mut cfg = cfg();
        cfg.drive.vx_min = -0.2;
        let twist = |cfg: &Config, mode, s| flat(&calls(mode, cfg, s));
        let t = twist(&cfg, Mode::HeadDrive, sticks(-1.0, 1.0, 0.0, 0.0));
        assert_eq!(
            &t[..3],
            &[0.4, 0.0, 1.0],
            "stick left turns left (positive yaw)"
        );
        assert_eq!(
            twist(&cfg, Mode::Drive, sticks(0.0, -1.0, 0.0, 0.0))[0],
            -0.2
        );

        cfg.roller = true;
        for (mode, s) in [
            (Mode::Drive, sticks(1.0, -1.0, -1.0, 0.0)),
            (Mode::HeadDrive, sticks(-1.0, -1.0, 0.0, 0.0)),
        ] {
            assert_eq!(&twist(&cfg, mode, s)[..3], &[-0.5, 0.0, 0.3], "{mode:?}");
        }
        assert_eq!(twist(&cfg, Mode::Drive, sticks(0.0, 1.0, 0.0, 0.0))[0], 0.6);
    }

    /// On wheels A and X run nothing, pressed or held, even bound — and B still runs the crouch.
    #[test]
    fn on_wheels_a_and_x_run_no_skill() {
        let t = Instant::now();
        let mut cfg = cfg();
        cfg.bindings.x = "roulade".to_owned();
        let skills = |cfg: &Config, b: Buttons, held_only: bool| {
            let (mut m, mut out, mut frame) = (Mapper::new(), Vec::new(), Vec::new());
            let pressed = if held_only { Buttons::NONE } else { b };
            let pad = PadFrame {
                pressed,
                held: b,
                ..Default::default()
            };
            m.tick(&pad, cfg, t, &mut out, &mut frame);
            let mut skills = Vec::new();
            for o in out {
                let (Out::Request(call) | Out::Notify(call)) = o;
                if let proto::Call::RobotDo(d) = call {
                    skills.push(d.skill);
                }
            }
            skills
        };
        assert_eq!(skills(&cfg, Buttons::A, false), ["sit_toggle"]);
        assert_eq!(skills(&cfg, Buttons::X, false), ["roulade"]);
        assert_eq!(skills(&cfg, Buttons::X, true), ["roulade"]);

        cfg.roller = true;
        assert!(skills(&cfg, Buttons::A, false).is_empty());
        assert!(skills(&cfg, Buttons::X, false).is_empty());
        assert!(skills(&cfg, Buttons::X, true).is_empty());
        assert_eq!(skills(&cfg, Buttons::B, false), ["ground_pick"]);
    }

    /// A binding moved, reversed, made gentler or switched off reaches the command, and so does
    /// each limit section.
    #[test]
    fn custom_bindings_and_limits_reach_the_commands() {
        use robotd_params::pad_axes::AxisSource;
        let mut cfg = cfg();
        cfg.axes.drive.vx = AxisBinding {
            source: AxisSource::RightY,
            invert: true,
            gain: 4.0,
        };
        cfg.axes.drive.vyaw.source = AxisSource::None;
        cfg.drive.vx_min = -0.2;
        let t = flat(&calls(Mode::Drive, &cfg, sticks(0.0, 0.0, 1.0, 0.5)));
        assert_eq!(
            (t[0], t[2]),
            (-0.2, 0.0),
            "gain 4 reaches the reverse cap; turn is off"
        );

        cfg.head.head_yaw_max = 0.7;
        cfg.head.expo = 0.0;
        cfg.axes.head.head_yaw.source = AxisSource::RightY;
        cfg.axes.head.head_yaw.gain = 0.5;
        let t = flat(&calls(Mode::Head, &cfg, sticks(0.0, 0.0, 0.0, 1.0)));
        assert_eq!(t[5], -0.35);

        cfg.body.pitch_max = 0.2;
        cfg.axes.body_pose.pitch.source = AxisSource::RightX;
        let t = flat(&calls(Mode::BodyPose, &cfg, sticks(0.0, 0.0, 1.0, 0.0)));
        assert_eq!(t[8], 0.2);

        cfg.roller = true;
        cfg.roller_limits.vyaw_max = 0.1;
        let t = flat(&calls(Mode::HeadDrive, &cfg, sticks(-1.0, 0.0, 0.0, 0.0)));
        assert_eq!(t[2], 0.1);
    }

    /// `[pad_head] expo`: fine near the centre, the full limit at full deflection, and the same
    /// both ways. `0` is the linear stick it used to be.
    #[test]
    fn expo_makes_the_middle_of_the_head_stick_fine() {
        let mut cfg = cfg();
        let yaw =
            |cfg: &Config, x: f64| flat(&calls(Mode::Head, cfg, sticks(-x, 0.0, 0.0, 0.0)))[5];
        assert_eq!(cfg.head.expo, 0.6, "the shipped curve");
        assert!(
            (yaw(&cfg, 0.5) - 2.5 * 0.275).abs() < 1e-9,
            "half a stick is 27.5 %"
        );
        assert!(
            (yaw(&cfg, -0.5) + 2.5 * 0.275).abs() < 1e-9,
            "and the same the other way"
        );
        assert_eq!(yaw(&cfg, 1.0), 2.5, "full stick is still the full limit");
        for x in [0.1, 0.3, 0.7, 0.9] {
            assert!(yaw(&cfg, x) < yaw(&cfg, x + 0.05), "monotonic at {x}");
        }
        cfg.head.expo = 0.0;
        assert_eq!(yaw(&cfg, 0.5), 1.25, "expo 0 is linear");
        // Not the body: only the head sticks are curved.
        let pitch = flat(&calls(Mode::BodyPose, &cfg, sticks(0.0, 0.5, 0.0, 0.0)))[7];
        cfg.head.expo = 1.0;
        assert_eq!(
            flat(&calls(Mode::BodyPose, &cfg, sticks(0.0, 0.5, 0.0, 0.0)))[7],
            pitch
        );
    }

    /// Head mode's yaw, sent for the yaw stick (the left one, pushed left) at `x`, one tick at `at` milliseconds.
    fn head_yaw_at(m: &mut Mapper, cfg: &Config, t0: Instant, at: u64, x: f64) -> Option<f64> {
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        let pad = PadFrame {
            left_x: -x,
            ..Default::default()
        };
        m.tick(
            &pad,
            cfg,
            t0 + std::time::Duration::from_millis(at),
            &mut out,
            &mut frame,
        );
        frame.iter().find_map(|c| match c {
            proto::Call::RobotHead(h) => Some(h.head_yaw),
            _ => None,
        })
    }

    /// Press the arrow for `mode`, whichever one the D-pad layout has it on.
    fn enter(m: &mut Mapper, cfg: &Config, t0: Instant, at: u64, mode: Mode) {
        let (arrow, _) = *ARROWS
            .iter()
            .find(|(_, m)| *m == mode)
            .expect("every mode has an arrow");
        let (mut out, mut frame) = (Vec::new(), Vec::new());
        let pad = PadFrame {
            pressed: arrow,
            held: arrow,
            ..Default::default()
        };
        m.tick(
            &pad,
            cfg,
            t0 + std::time::Duration::from_millis(at),
            &mut out,
            &mut frame,
        );
    }

    /// `[pad_head] max_speed`: a full stick snap glides to the limit at the cap's speed and
    /// arrives, where it used to land on the first tick; a small move is under the cap and goes
    /// out as it is.
    #[test]
    fn a_head_stick_snap_glides_at_max_speed_and_a_small_move_does_not() {
        let (mut m, mut cfg, t0) = (Mapper::new(), cfg(), Instant::now());
        cfg.head.max_speed = 2.5; // the full 2.5 rad in one second
        enter(&mut m, &cfg, t0, 0, Mode::Head);
        let mut yaw = 0.0;
        for tick in 1..=50 {
            yaw = head_yaw_at(&mut m, &cfg, t0, 20 * tick, 1.0).unwrap();
            assert!(
                (yaw - 0.05 * tick as f64).abs() < 1e-9,
                "tick {tick}: {yaw}"
            );
        }
        assert!((yaw - 2.5).abs() < 1e-9);
        assert_eq!(
            head_yaw_at(&mut m, &cfg, t0, 1_020, 1.0),
            Some(2.5),
            "and stays"
        );

        // From there, a nudge of the stick is less than one tick's travel: it goes out whole.
        let nudged = head_yaw_at(&mut m, &cfg, t0, 1_040, 0.995).unwrap();
        assert_eq!(nudged, 2.5 * cfg.head.shape(0.995));

        // A late tick does not spend its whole gap at once.
        let after = head_yaw_at(&mut m, &cfg, t0, 3_040, -1.0).unwrap();
        assert!(
            (nudged - after - 2.5 * HEAD_SLEW_MAX_DT).abs() < 1e-9,
            "{after}"
        );

        // `0` is no cap: the target goes out on the first tick, as it used to.
        cfg.head.max_speed = 0.0;
        assert_eq!(head_yaw_at(&mut m, &cfg, t0, 3_060, 1.0), Some(2.5));
    }

    /// Leaving the head modes re-centres the head, so coming back glides from the centre — not
    /// from wherever the head was before it was put back. The pad going away does the same.
    #[test]
    fn the_head_glide_starts_from_the_centre_after_a_mode_change() {
        let (mut m, mut cfg, t0) = (Mapper::new(), cfg(), Instant::now());
        cfg.head.max_speed = 2.5;
        enter(&mut m, &cfg, t0, 0, Mode::Head);
        for tick in 1..=60 {
            head_yaw_at(&mut m, &cfg, t0, 20 * tick, 1.0);
        }
        enter(&mut m, &cfg, t0, 1_220, Mode::Drive);
        head_yaw_at(&mut m, &cfg, t0, 1_240, 1.0);
        enter(&mut m, &cfg, t0, 1_260, Mode::Head);
        let yaw = head_yaw_at(&mut m, &cfg, t0, 1_280, 1.0).unwrap();
        assert!((yaw - 0.05).abs() < 1e-9, "from the centre: {yaw}");

        m.pad_gone();
        let yaw = head_yaw_at(&mut m, &cfg, t0, 5_000, 1.0).unwrap();
        assert_eq!(yaw, 0.0, "a new pad's first tick has no gap to spend");
    }

    /// The speed cap is the sticks': a head that follows the pad's tilt follows it at once.
    #[test]
    fn the_imu_head_is_not_speed_capped() {
        let mut slew = HeadSlew::default();
        let t0 = Instant::now();
        let pose = proto::HeadParams {
            head_yaw: 1.0,
            ..Default::default()
        };
        let mut frame = vec![proto::Call::RobotHead(pose)];
        slew.apply(&mut frame, false, 0.1, t0);
        slew.apply(
            &mut frame,
            false,
            0.1,
            t0 + std::time::Duration::from_millis(20),
        );
        assert_eq!(frame, vec![proto::Call::RobotHead(pose)]);
        // And the sticks take over from where the tilt left the head.
        let mut frame = vec![proto::Call::RobotHead(proto::HeadParams::default())];
        slew.apply(
            &mut frame,
            true,
            1.0,
            t0 + std::time::Duration::from_millis(40),
        );
        let proto::Call::RobotHead(h) = frame[0] else {
            unreachable!()
        };
        assert!((h.head_yaw - 0.98).abs() < 1e-9, "{h:?}");
    }

    /// With the pad's IMU on the head, head + move takes the *drive* bindings for the sticks —
    /// not head + move's own — and the head stays inside its per-joint `[pad_head]` limits.
    #[test]
    fn the_imu_head_uses_the_drive_bindings_and_the_head_limits() {
        use robotd_params::pad_axes::AxisSource;
        let mut cfg = cfg();
        cfg.axes.drive.vx.source = AxisSource::RightY;
        cfg.axes.head_drive.vx.source = AxisSource::None;
        cfg.head.head_pitch_max = 0.1;
        let half = 0.25_f32;
        let nose_up = [half.cos(), 0.0, half.sin(), 0.0];
        let mut frame = Vec::new();
        stick_frame(
            Mode::HeadDrive,
            sticks(0.0, 0.0, 0.0, 1.0),
            Some(([1.0, 0.0, 0.0, 0.0], nose_up)),
            &cfg,
            &mut frame,
        );
        let t = flat(&frame);
        assert_eq!(t[0], 0.4);
        assert!((t[4] - 0.1).abs() < 1e-6, "{t:?}");
    }
}
