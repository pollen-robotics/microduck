//! The observation vector the policy sees.
//!
//! **This is the highest-risk code in the crate.** It is a flat array of floats whose every
//! index must match what the policy was trained against. A wrong offset does not fail loudly —
//! it produces a plausible-looking robot that falls over, and the symptom looks like a tuning or
//! timing problem rather than an indexing one.
//!
//! There are two layouts, one per [`Family`], and a network's family is read off its own shape
//! at load: no flag to set, and nothing to get out of step with the file. The robot hot-swaps
//! networks, so the two can be loaded side by side — a legacy walk under a mouth-family trick —
//! and every tick builds the layout of the network about to run.
//!
//! **Legacy** — every policy on robots before 2026-12 — is `obs[1,61] → actions[1,14]`,
//! verified across walking, standing, ground pick, ball kick and sit. The mouth is not in it
//! on either side; the runtime drives the mouth servo directly.
//!
//! ```text
//! index   width  contents
//! 0..3        3  gyro, trunk frame, rad/s
//! 3..6        3  projected gravity, trunk frame, unit vector
//! 6..20      14  joint position minus home pose, mouth excluded
//! 20..34     14  joint velocity, mouth excluded
//! 34..48     14  previous action, mouth excluded
//! 48..61     13  command (below)
//! ```
//!
//! **Mouth** (2026-12) is `obs[1,65] → actions[1,15]`: the same blocks with no joint skipped,
//! in [`crate::model::JOINT_NAMES`] order (the mouth at joint 9), and one more command slot.
//!
//! ```text
//! index   width  contents
//! 0..3        3  gyro
//! 3..6        3  projected gravity
//! 6..21      15  joint position minus home pose, all 15 (mouth at 15)
//! 21..36     15  joint velocity, all 15 (mouth at 30)
//! 36..51     15  previous action, all 15 (mouth at 45)
//! 51..64     13  command (below), at 51 instead of 48
//! 64          1  mouth command: target, rad from home, MOUTH_CLOSED..MOUTH_OPEN
//! ```
//!
//! The command block, the part with no second source of truth, is the same in both, offset by
//! where it starts (48 legacy, 51 mouth):
//!
//! ```text
//! +0..3       3  vx, vy, vyaw
//! +3..7       4  neck_pitch, head_pitch, head_yaw, head_roll
//! +7..9       2  body x, y      — always zero, unbound in training
//! +9          1  body z
//! +10         1  body roll
//! +11         1  body pitch
//! +12         1  body yaw       — always zero, unbound in training
//! ```
//!
//! Two things about that block are easy to get wrong and were confirmed against
//! `microduck_runtime`'s `control_step` rather than assumed:
//!
//!  1. **Body x, y and yaw are hardcoded zero.** They are unbound in the training
//!     environment, so an all-zero body command is the *nominal* encoding, not a
//!     placeholder standing in for something better.
//!  2. **Head targets ride in the command, and are not added on top of the policy output.**
//!     The prototype does both, in different modes, and gates the post-hoc addition behind
//!     `if !new_cmd_obs` with the note "head_offsets are a COMMAND fed via the obs vector
//!     instead — don't double-add it here". Doing both would bend the head twice.
//!
//! Note also the order inside the body block: `z, roll, pitch`, not `z, pitch, roll`.

use crate::imu::ImuData;
use crate::model::{MOUTH_INDEX, NUM_JOINTS};

/// Width of the legacy observation.
pub const OBS_LEN: usize = 61;

/// Actions a legacy policy returns — the 15 joints minus the mouth.
pub const ACTION_LEN: usize = 14;

/// Width of the mouth family's observation.
pub const MOUTH_OBS_LEN: usize = 65;

/// Actions a mouth-family policy returns: every joint.
pub const MOUTH_ACTION_LEN: usize = NUM_JOINTS;

/// The widest observation either family builds, which is what an [`Observation`] holds.
pub const MAX_OBS_LEN: usize = MOUTH_OBS_LEN;

/// These are also a published contract, in `duck_ipc_proto` — a policy manifest declares them,
/// and `updaterd` refuses a mismatched policy on them before it downloads 800 KB. Two copies of a
/// number that decides whether a robot walks is exactly the drift this repository keeps writing
/// tests about, so here is the test.
const _: () = {
    assert!(OBS_LEN == duck_ipc_proto::POLICY_OBS_LEN);
    assert!(ACTION_LEN == duck_ipc_proto::POLICY_ACTION_LEN);
    assert!(MOUTH_OBS_LEN == duck_ipc_proto::POLICY_MOUTH_OBS_LEN);
    assert!(MOUTH_ACTION_LEN == duck_ipc_proto::POLICY_MOUTH_ACTION_LEN);
    assert!(duck_ipc_proto::POLICY_SHAPES.len() == Family::ALL.len());
    assert!(duck_ipc_proto::POLICY_SHAPES[0].0 == Family::ALL[0].obs_len());
    assert!(duck_ipc_proto::POLICY_SHAPES[0].1 == Family::ALL[0].action_len());
    assert!(duck_ipc_proto::POLICY_SHAPES[1].0 == Family::ALL[1].obs_len());
    assert!(duck_ipc_proto::POLICY_SHAPES[1].1 == Family::ALL[1].action_len());
};

/// Joints that appear in a legacy observation: all but the mouth.
pub const OBS_JOINTS: usize = NUM_JOINTS - 1;

/// Width of the command block shared by both families (the mouth command is not in it).
pub const COMMAND_LEN: usize = 13;

/// Which observation and action layout a network was exported against.
///
/// Told apart by the network's input and output widths, and by nothing else — see
/// [`Family::from_shape`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// `obs[1,61] → actions[1,14]`. The mouth is skipped on both sides and the runtime drives it.
    Legacy,
    /// `obs[1,65] → actions[1,15]`. The mouth is a policy joint, commanded through `obs[64]`.
    Mouth,
}

impl Family {
    /// Both, in the order `duck_ipc_proto::POLICY_SHAPES` lists them.
    pub const ALL: [Family; 2] = [Family::Legacy, Family::Mouth];

    pub const fn obs_len(self) -> usize {
        match self {
            Family::Legacy => OBS_LEN,
            Family::Mouth => MOUTH_OBS_LEN,
        }
    }

    pub const fn action_len(self) -> usize {
        match self {
            Family::Legacy => ACTION_LEN,
            Family::Mouth => MOUTH_ACTION_LEN,
        }
    }

    /// The family a network of this shape belongs to, or `None` for a shape that is neither.
    ///
    /// Both widths together: a 65-wide input with 14 outputs (or 61 with 15) is not "mostly" one
    /// family, it is a network whose mouth slot means something this robot cannot tell, and it
    /// is refused like any other wrong shape.
    pub fn from_shape(obs_len: usize, action_len: usize) -> Option<Family> {
        Family::ALL
            .into_iter()
            .find(|f| f.obs_len() == obs_len && f.action_len() == action_len)
    }

    /// The observation layout's name, as a training export writes it into the ONNX metadata
    /// (`layout`). The width only says how many inputs a network takes; the name says what they
    /// mean, so a same-width change on the training side (joint order, mouth range or home, a
    /// zero-padded input put to use) gets a new name and is refused here instead of running
    /// silently wrong. Legacy exports carry no name — a network without one is judged by its
    /// width alone.
    pub const fn layout(self) -> &'static str {
        match self {
            Family::Legacy => "legacy",
            Family::Mouth => "mouth-v1",
        }
    }

    /// Whether a network of this family *can* drive the mouth servo: it has an output for it.
    /// Whether one *does* is a claim of its own, [`MouthOwner`] — a mouth-family network leaves
    /// the servo to the robot unless its export says otherwise.
    pub const fn has_mouth(self) -> bool {
        matches!(self, Family::Mouth)
    }
}

/// Who writes the mouth servo while a network drives.
///
/// **Declared, never inferred from the shape.** A mouth-family network observes the mouth and has
/// an action for it whoever owns it: the shape says what the network reads and writes, and this
/// says whether the robot uses that one output. Absent — every export to date, `velstand_prod`
/// included — is [`MouthOwner::Robot`]: the loop writes the mouth target to the servo directly,
/// exactly as it does under a legacy network, so a quack opens the beak on the sound rather than
/// one tracking lag later. A training export opts in by writing `mouth = "policy"` into the ONNX
/// metadata ([`MouthOwner::METADATA_KEY`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MouthOwner {
    /// The loop writes the servo; a mouth-family network's action 9 is discarded.
    #[default]
    Robot,
    /// The network's action 9 is the servo target. Only a mouth-family network can claim it.
    Policy,
}

impl MouthOwner {
    /// The ONNX metadata key a training export declares the owner under.
    pub const METADATA_KEY: &'static str = "mouth";

    /// The owner a metadata value names. Empty — `ort`'s answer for a missing key — is the
    /// default; an unrecognised value is `None`, for the loader to refuse rather than guess.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "" | "robot" => Some(MouthOwner::Robot),
            "policy" => Some(MouthOwner::Policy),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            MouthOwner::Robot => "robot",
            MouthOwner::Policy => "policy",
        }
    }
}

impl std::fmt::Display for Family {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "obs[1,{}] -> actions[1,{}]",
            self.obs_len(),
            self.action_len()
        )
    }
}

/// What a client is asking the robot to do, in the form the policy consumes.
///
/// Held as physical units in the trunk frame — the conversion to the flat command block
/// happens in [`Observation::build`] and nowhere else.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    /// Forward, left, yaw-rate.
    pub twist: [f64; 3],
    /// neck_pitch, head_pitch, head_yaw, head_roll.
    pub head: [f64; 4],
    /// Standing body pose: z, roll, pitch. Zero is the nominal stance.
    pub body: BodyPose,
    /// Mouth target, radians from the home pose — [`crate::model::mouth_command`] makes one.
    /// The default is closed, −5°: nobody asking, as for a legacy mouth. Only the mouth family
    /// observes it; a legacy network never sees the mouth, and the runtime drives the servo
    /// itself.
    pub mouth: f64,
}

/// Standing still, looking ahead, nominal stance, mouth closed — the idle command.
impl Default for Command {
    fn default() -> Self {
        Self {
            twist: [0.0; 3],
            head: [0.0; 4],
            body: BodyPose::default(),
            mouth: crate::model::mouth_command(crate::model::mouth_target(0.0)),
        }
    }
}

impl Command {
    /// Magnitude of the velocity command, which is what selects walking versus standing.
    pub fn twist_magnitude(&self) -> f64 {
        self.twist.iter().map(|v| v * v).sum::<f64>().sqrt()
    }
}

/// Standing body pose offsets. Not commandable in slice 2 — carried so the layout is
/// complete and so the field exists when a `pose` intent lands.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BodyPose {
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
}

/// The joints a legacy policy sees, in order, with the mouth skipped.
///
/// One definition, used for positions, velocities, the home pose and the previous action alike
/// — so those blocks cannot disagree about which joints they cover or what order they are in.
///
/// Returns an array rather than an iterator so its width is part of its type. A filtered
/// iterator is not `ExactSizeIterator` — `Filter` cannot know how many elements pass — and
/// that is what would force [`fill`] to count at runtime instead of being checked here.
pub(crate) fn policy_joints<T: Copy>(values: &[T; NUM_JOINTS]) -> [T; OBS_JOINTS] {
    // Skipping one valid index leaves exactly one fewer. Stated as a compile-time check so
    // the reasoning is enforced rather than merely believed.
    const { assert!(OBS_JOINTS == NUM_JOINTS - 1) };
    std::array::from_fn(|slot| values[joint_of(slot)])
}

/// The joint a legacy policy slot refers to.
///
/// Slots below the mouth map straight through; at and above, everything shifts up by one.
/// Written once and used in both directions — [`policy_joints`] reads through it,
/// [`Observation::scatter_action`] writes through it — so the two cannot disagree about
/// where the policy's n-th value belongs.
#[inline]
const fn joint_of(slot: usize) -> usize {
    if slot < MOUTH_INDEX { slot } else { slot + 1 }
}

/// Write one block, narrowing to `f32` on the way in.
///
/// Both sides are fixed-size arrays of the same `N`, so a block and its source cannot
/// disagree about width — the compiler rejects it. That matters more than it sounds: `zip`
/// stops at the shorter side, so a mismatch would otherwise leave the tail silently at
/// zero, and a zero in the observation is a joint sitting at its home pose. The policy
/// would act on a plausible robot that does not exist.
fn fill<const N: usize>(block: &mut [f32; N], values: [f64; N]) {
    *block = values.map(|value| value as f32);
}

/// The 13-wide command block, in the order of the table in the module docs. Shared by both
/// families, so the two cannot come to disagree about it.
fn command_block(command: &Command) -> [f64; COMMAND_LEN] {
    [
        command.twist[0],
        command.twist[1],
        command.twist[2],
        command.head[0],
        command.head[1],
        command.head[2],
        command.head[3],
        0.0, // body x — unbound in training
        0.0, // body y — unbound
        command.body.z,
        command.body.roll,
        command.body.pitch,
        0.0, // body yaw — unbound
    ]
}

/// A built observation, ready to hand to the policy.
///
/// A fixed array rather than a `Vec`: it is rebuilt 50 times a second on a thread that
/// should not be visiting the allocator. Sized for the widest family; [`Self::as_slice`] is
/// exactly as wide as its own family's input.
#[derive(Debug, Clone, Copy)]
pub struct Observation {
    data: [f32; MAX_OBS_LEN],
    family: Family,
}

/// Replay an already assembled legacy observation (for offline policy rehearsal).
impl From<[f32; OBS_LEN]> for Observation {
    fn from(values: [f32; OBS_LEN]) -> Self {
        let mut data = [0.0; MAX_OBS_LEN];
        data[..OBS_LEN].copy_from_slice(&values);
        Self {
            data,
            family: Family::Legacy,
        }
    }
}

/// Replay an already assembled mouth-family observation.
impl From<[f32; MOUTH_OBS_LEN]> for Observation {
    fn from(data: [f32; MOUTH_OBS_LEN]) -> Self {
        Self {
            data,
            family: Family::Mouth,
        }
    }
}

/// Replay an observation of either width, whose width says which family it is.
impl TryFrom<&[f32]> for Observation {
    type Error = String;

    fn try_from(values: &[f32]) -> Result<Self, String> {
        let family = Family::ALL
            .into_iter()
            .find(|f| f.obs_len() == values.len())
            .ok_or_else(|| {
                format!(
                    "an observation is {OBS_LEN} or {MOUTH_OBS_LEN} numbers, not {}",
                    values.len()
                )
            })?;
        let mut data = [0.0; MAX_OBS_LEN];
        data[..values.len()].copy_from_slice(values);
        Ok(Self { data, family })
    }
}

impl Observation {
    /// The observation, exactly as wide as its family's network input.
    pub fn as_slice(&self) -> &[f32] {
        &self.data[..self.family.obs_len()]
    }

    /// The layout this observation was built in.
    pub fn family(&self) -> Family {
        self.family
    }

    /// An all-zero observation, for warming a session up before the control loop starts.
    ///
    /// Not a valid robot state — it is only ever fed to an inference whose output is
    /// discarded, to pay the first-call cost off the hot path.
    pub fn zeroed(family: Family) -> Self {
        Self {
            data: [0.0; MAX_OBS_LEN],
            family,
        }
    }

    /// Assemble the observation in `family`'s layout.
    ///
    /// `joint_positions` are absolute; the policy sees them relative to the home pose,
    /// because that is what it was trained on. `last_action` is the previous *policy
    /// output* — raw, before action scaling — in joint order, all 15: the legacy layout leaves
    /// the mouth's out, the mouth family reads every one.
    pub fn build(
        family: Family,
        imu: &ImuData,
        joint_positions: &[f64; NUM_JOINTS],
        joint_velocities: &[f64; NUM_JOINTS],
        home_pose: &[f64; NUM_JOINTS],
        last_action: &[f32; NUM_JOINTS],
        command: &Command,
    ) -> Self {
        let mut data = [0.0f32; MAX_OBS_LEN];
        let relative: [f64; NUM_JOINTS] =
            std::array::from_fn(|j| joint_positions[j] - home_pose[j]);
        match family {
            Family::Legacy => layout::<OBS_JOINTS, 0>(
                &mut data[..OBS_LEN],
                imu,
                policy_joints(&relative),
                policy_joints(joint_velocities),
                policy_joints(last_action),
                command,
                [],
            ),
            Family::Mouth => layout::<NUM_JOINTS, 1>(
                &mut data,
                imu,
                relative,
                *joint_velocities,
                *last_action,
                command,
                // Clamped again here, so a caller that set the field by hand still cannot hand
                // the network a mouth outside the travel it was trained on.
                [crate::model::mouth_command(
                    command.mouth + crate::model::DEFAULT_POSITION[MOUTH_INDEX],
                )],
            ),
        }
        Self { data, family }
    }

    /// Map a legacy policy's 14 outputs onto the 15 joints, leaving the mouth untouched.
    ///
    /// The mouth is absent from every legacy policy, so its slot stays at whatever the
    /// caller had. Getting this wrong shifts every joint after index 9 by one, which is
    /// both catastrophic and completely silent.
    pub fn scatter_action(action: &[f32; ACTION_LEN]) -> [f64; NUM_JOINTS] {
        let mut out = [0.0f64; NUM_JOINTS];
        // The mirror of `policy_joints`, through the same `joint_of` mapping: that one
        // reads the mouth out, this writes around it.
        for (slot, value) in action.iter().enumerate() {
            out[joint_of(slot)] = *value as f64;
        }
        out
    }

    /// The inverse of [`Self::scatter_action`]: the 14 policy slots of a 15-joint vector, the
    /// mouth left out.
    pub fn gather_action(values: &[f64; NUM_JOINTS]) -> [f32; ACTION_LEN] {
        const { assert!(ACTION_LEN == OBS_JOINTS) };
        policy_joints(values).map(|v| v as f32)
    }
}

/// Carve `data` into the blocks of the layout tables above, by name — as *arrays*, so each
/// block's width is in its type and [`fill`] can only be handed a source of matching length. One
/// function for both families, which differ only in how many joints (`J`) and how many trailing
/// slots (`T`, the mouth command) they carry, so the order of the blocks cannot differ.
///
/// `expect` cannot fire: the widths are constants that sum to the family's width, which
/// `the_layout_widths_sum_to_the_declared_input` pins.
fn layout<const J: usize, const T: usize>(
    data: &mut [f32],
    imu: &ImuData,
    positions: [f64; J],
    velocities: [f64; J],
    previous: [f32; J],
    command: &Command,
    trailing: [f64; T],
) {
    const LAYOUT: &str = "block widths must sum to the family's width";
    let (gyro, rest) = data.split_first_chunk_mut::<3>().expect(LAYOUT);
    let (gravity, rest) = rest.split_first_chunk_mut::<3>().expect(LAYOUT);
    let (position_block, rest) = rest.split_first_chunk_mut::<J>().expect(LAYOUT);
    let (velocity_block, rest) = rest.split_first_chunk_mut::<J>().expect(LAYOUT);
    let (previous_block, rest) = rest.split_first_chunk_mut::<J>().expect(LAYOUT);
    let (commands, rest) = rest.split_first_chunk_mut::<COMMAND_LEN>().expect(LAYOUT);
    let (trailing_block, rest) = rest.split_first_chunk_mut::<T>().expect(LAYOUT);
    debug_assert!(rest.is_empty(), "{LAYOUT}");

    fill(gyro, imu.gyro);
    fill(gravity, imu.gravity);
    fill(position_block, positions);
    fill(velocity_block, velocities);
    // Already `f32`, and the same width, so this is a plain copy rather than a
    // conversion — the previous action is the policy's own output fed back.
    *previous_block = previous;
    // Reads in the same order as the table, which is the point: this block is the one
    // with no second source of truth, so it should be checkable against the docs by eye.
    fill(commands, command_block(command));
    fill(trailing_block, trailing);
}

/// One policy output, raw — before action scaling — and tagged with the family that produced
/// it and who owns the mouth, so whoever applies it knows whether the mouth output is to be used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Action {
    data: [f32; MOUTH_ACTION_LEN],
    family: Family,
    mouth: MouthOwner,
}

/// A legacy network's 14 outputs.
impl From<[f32; ACTION_LEN]> for Action {
    fn from(values: [f32; ACTION_LEN]) -> Self {
        let mut data = [0.0; MOUTH_ACTION_LEN];
        data[..ACTION_LEN].copy_from_slice(&values);
        Self {
            data,
            family: Family::Legacy,
            mouth: MouthOwner::Robot,
        }
    }
}

/// A mouth-family network's 15 outputs, the mouth's left to the robot — see
/// [`Action::with_mouth_owner`] for a network that declares it.
impl From<[f32; MOUTH_ACTION_LEN]> for Action {
    fn from(data: [f32; MOUTH_ACTION_LEN]) -> Self {
        Self {
            data,
            family: Family::Mouth,
            mouth: MouthOwner::Robot,
        }
    }
}

impl Action {
    /// The same outputs with the mouth's owner as the network declared it. A legacy action has
    /// no mouth output, so it stays the robot's whatever is asked.
    pub fn with_mouth_owner(mut self, owner: MouthOwner) -> Self {
        if self.family.has_mouth() {
            self.mouth = owner;
        }
        self
    }

    /// The outputs in the network's own order, exactly as many as it has.
    pub fn as_slice(&self) -> &[f32] {
        &self.data[..self.family.action_len()]
    }

    pub fn family(&self) -> Family {
        self.family
    }

    /// The outputs in joint order, 15 wide, and whether the mouth's slot is to reach the servo.
    ///
    /// The mouth family maps one to one, and drives the mouth only when the network declared it
    /// ([`MouthOwner::Policy`]); otherwise its action 9 is there but not the servo's. A legacy
    /// action skips the mouth — every joint after index 9 moves up one, through the same mapping
    /// its observation reads through — and reports the mouth as not driven: its slot is 0.0.
    pub fn joints(&self) -> ([f32; NUM_JOINTS], bool) {
        match self.family {
            Family::Legacy => {
                let mut legacy = [0.0f32; ACTION_LEN];
                legacy.copy_from_slice(&self.data[..ACTION_LEN]);
                (
                    Observation::scatter_action(&legacy).map(|v| v as f32),
                    false,
                )
            }
            Family::Mouth => (self.data, self.mouth == MouthOwner::Policy),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{DEFAULT_POSITION, MOUTH_CLOSED, MOUTH_OPEN, mouth_target};

    /// Gathering undoes scattering, slot for slot, and the mouth is the one joint left out.
    #[test]
    fn gather_is_the_inverse_of_scatter() {
        let action: [f32; ACTION_LEN] = std::array::from_fn(|i| i as f32 + 1.0);
        let joints = Observation::scatter_action(&action);
        assert_eq!(joints[crate::model::MOUTH_INDEX], 0.0);
        assert_eq!(Observation::gather_action(&joints), action);
    }

    fn imu() -> ImuData {
        ImuData {
            gyro: [1.0, 2.0, 3.0],
            gravity: [4.0, 5.0, 6.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }

    fn command() -> Command {
        Command {
            twist: [0.1, 0.2, 0.3],
            head: [0.4, 0.5, 0.6, 0.7],
            body: BodyPose {
                z: 0.8,
                roll: 0.9,
                pitch: 1.0,
            },
            mouth: 0.25,
        }
    }

    /// A legacy observation from 14 policy-order previous actions, as the tests below were
    /// written against.
    fn build_with(positions: [f64; NUM_JOINTS], last_action: [f32; ACTION_LEN]) -> Observation {
        let joints = Observation::scatter_action(&last_action).map(|v| v as f32);
        Observation::build(
            Family::Legacy,
            &imu(),
            &positions,
            &[0.0; NUM_JOINTS],
            &DEFAULT_POSITION,
            &joints,
            &command(),
        )
    }

    /// The widths must sum to exactly what the ONNX graph declares. A mismatch is rejected by
    /// the runtime rather than misread — but it is far better to fail here than at session run
    /// time on a robot.
    #[test]
    fn the_layout_widths_sum_to_the_declared_input() {
        assert_eq!(3 + 3 + OBS_JOINTS * 3 + COMMAND_LEN, OBS_LEN);
        assert_eq!(OBS_JOINTS, ACTION_LEN);
        assert_eq!(3 + 3 + NUM_JOINTS * 3 + COMMAND_LEN + 1, MOUTH_OBS_LEN);
        assert_eq!(MOUTH_ACTION_LEN, NUM_JOINTS);
        for family in Family::ALL {
            assert_eq!(
                Observation::zeroed(family).as_slice().len(),
                family.obs_len()
            );
        }
    }

    /// **Detection is by both widths, and only these two pairs.** Anything else — including the
    /// mixed pairs, which would put a mouth slot where the robot cannot tell what it means — is
    /// no family, and `Policy` refuses it at load.
    #[test]
    fn a_family_is_told_apart_by_its_shape_alone() {
        assert_eq!(Family::from_shape(61, 14), Some(Family::Legacy));
        assert_eq!(Family::from_shape(65, 15), Some(Family::Mouth));
        for (obs, actions) in [(65, 14), (61, 15), (51, 14), (61, 13), (66, 15), (0, 0)] {
            assert_eq!(Family::from_shape(obs, actions), None, "{obs} -> {actions}");
        }
        assert!(Family::Mouth.has_mouth());
        assert!(!Family::Legacy.has_mouth());
    }

    /// The metadata value names the owner; nothing named is the robot, and a value this daemon
    /// does not know is no answer at all — the loader refuses it rather than guess.
    #[test]
    fn the_mouth_owner_is_read_off_its_metadata_value() {
        assert_eq!(MouthOwner::parse(""), Some(MouthOwner::Robot));
        assert_eq!(MouthOwner::parse("robot"), Some(MouthOwner::Robot));
        assert_eq!(MouthOwner::parse("policy"), Some(MouthOwner::Policy));
        assert_eq!(MouthOwner::parse("Policy"), None);
        assert_eq!(MouthOwner::parse("daemon"), None);
        assert_eq!(MouthOwner::default(), MouthOwner::Robot);
        for owner in [MouthOwner::Robot, MouthOwner::Policy] {
            assert_eq!(MouthOwner::parse(owner.as_str()), Some(owner));
        }
    }

    /// Each block must land at the offset the policy expects. This pins all six boundaries
    /// with distinguishable values, so a block that moves shows up as a specific index
    /// rather than as a robot that walks badly.
    #[test]
    fn every_block_lands_at_its_documented_offset() {
        let mut positions = DEFAULT_POSITION;
        positions[0] += 0.25; // first non-mouth joint
        let mut last_action = [0.0f32; ACTION_LEN];
        last_action[0] = -0.5;
        last_action[ACTION_LEN - 1] = 0.75;

        let obs = build_with(positions, last_action);
        let d = obs.as_slice();

        assert_eq!(d.len(), 61);
        assert_eq!(&d[0..3], &[1.0, 2.0, 3.0], "gyro");
        assert_eq!(&d[3..6], &[4.0, 5.0, 6.0], "gravity");
        assert!((d[6] - 0.25).abs() < 1e-6, "joint_pos relative to home");
        assert_eq!(d[20], 0.0, "joint_vel");
        assert_eq!(d[34], -0.5, "last_action first");
        assert_eq!(d[47], 0.75, "last_action last");
        assert_eq!(&d[48..51], &[0.1, 0.2, 0.3], "twist");
        assert_eq!(&d[51..55], &[0.4, 0.5, 0.6, 0.7], "head");
    }

    /// **The 65-D layout, index by index**, against the training repo's table: every joint block
    /// 15 wide in joint order with the mouth at 9 inside it (15, 30, 45), the command block
    /// moved to 51, and the mouth command alone at 64. Every input is a distinct value, so any
    /// index that moves shows up as the one that moved.
    #[test]
    fn the_mouth_layout_is_the_training_repos_index_for_index() {
        let positions: [f64; NUM_JOINTS] =
            std::array::from_fn(|j| DEFAULT_POSITION[j] + 0.01 * (j as f64 + 1.0));
        let velocities: [f64; NUM_JOINTS] = std::array::from_fn(|j| 1.0 + j as f64);
        let last_action: [f32; NUM_JOINTS] = std::array::from_fn(|j| -(1.0 + j as f32));
        let obs = Observation::build(
            Family::Mouth,
            &imu(),
            &positions,
            &velocities,
            &DEFAULT_POSITION,
            &last_action,
            &command(),
        );
        let d = obs.as_slice();
        assert_eq!(obs.family(), Family::Mouth);
        assert_eq!(d.len(), 65);

        let mut want: Vec<f32> = Vec::new();
        want.extend([1.0, 2.0, 3.0]); // 0..3 gyro
        want.extend([4.0, 5.0, 6.0]); // 3..6 gravity
        want.extend((0..15).map(|j| 0.01 * (j as f32 + 1.0))); // 6..21 positions
        want.extend((0..15).map(|j| 1.0 + j as f32)); // 21..36 velocities
        want.extend((0..15).map(|j| -(1.0 + j as f32))); // 36..51 previous action
        want.extend([0.1, 0.2, 0.3]); // 51..54 twist
        want.extend([0.4, 0.5, 0.6, 0.7]); // 54..58 head
        want.extend([0.0, 0.0, 0.8, 0.9, 1.0, 0.0]); // 58..64 body x y z roll pitch yaw
        want.push(0.25); // 64 mouth command
        assert_eq!(want.len(), 65);
        for (i, (got, want)) in d.iter().zip(&want).enumerate() {
            assert!((got - want).abs() < 1e-6, "obs[{i}] is {got}, want {want}");
        }

        // The mouth's own slots, named, since they are the new ones.
        assert_eq!(6 + MOUTH_INDEX, 15);
        assert!((d[15] - 0.10).abs() < 1e-6, "mouth position");
        assert_eq!(
            (d[30], d[45]),
            (10.0, -10.0),
            "mouth velocity and last action"
        );
        assert_eq!(d[64], 0.25, "mouth command");
    }

    /// The mouth command is clamped to the travel the policy was trained on, and the default
    /// command is closed (−5°), as a legacy mouth is when nobody asks for it.
    #[test]
    fn the_mouth_command_slot_is_clamped_and_closed_by_default() {
        let build = |mouth: f64| {
            Observation::build(
                Family::Mouth,
                &imu(),
                &DEFAULT_POSITION,
                &[0.0; NUM_JOINTS],
                &DEFAULT_POSITION,
                &[0.0; NUM_JOINTS],
                &Command {
                    mouth,
                    ..Command::default()
                },
            )
            .as_slice()[64]
        };
        assert_eq!(
            Observation::build(
                Family::Mouth,
                &imu(),
                &DEFAULT_POSITION,
                &[0.0; NUM_JOINTS],
                &DEFAULT_POSITION,
                &[0.0; NUM_JOINTS],
                &Command::default(),
            )
            .as_slice()[64],
            MOUTH_CLOSED as f32,
            "nobody asking is closed"
        );
        assert_eq!(build(3.0), MOUTH_OPEN as f32);
        assert_eq!(build(-3.0), MOUTH_CLOSED as f32);
        assert_eq!(build(mouth_target(1.0)), MOUTH_OPEN as f32);
        assert_eq!(build(mouth_target(0.0)), MOUTH_CLOSED as f32);
        assert_eq!(
            build(f64::NAN),
            MOUTH_CLOSED as f32,
            "a NaN never reaches the network"
        );
    }

    /// The legacy layout is unchanged by the mouth family's arrival: the mouth command, the
    /// mouth's position, velocity and previous action reach none of its 61 slots.
    #[test]
    fn the_legacy_layout_ignores_everything_about_the_mouth() {
        let mut positions = DEFAULT_POSITION;
        positions[MOUTH_INDEX] += 0.3;
        let mut velocities = [0.0; NUM_JOINTS];
        velocities[MOUTH_INDEX] = 9.0;
        let mut last_action = [0.0f32; NUM_JOINTS];
        last_action[MOUTH_INDEX] = 7.0;
        let quiet = Observation::build(
            Family::Legacy,
            &imu(),
            &DEFAULT_POSITION,
            &[0.0; NUM_JOINTS],
            &DEFAULT_POSITION,
            &[0.0; NUM_JOINTS],
            &Command {
                mouth: 0.0,
                ..command()
            },
        );
        let busy = Observation::build(
            Family::Legacy,
            &imu(),
            &positions,
            &velocities,
            &DEFAULT_POSITION,
            &last_action,
            &command(),
        );
        assert_eq!(busy.family(), Family::Legacy);
        assert_eq!(busy.as_slice().len(), 61);
        assert_eq!(quiet.as_slice(), busy.as_slice());
    }

    /// Body x, y and yaw are unbound in training. They must be zero regardless of what the
    /// caller supplies, or the policy sees a signal it was never trained on.
    #[test]
    fn unbound_body_axes_are_always_zero() {
        let obs = build_with(DEFAULT_POSITION, [0.0; ACTION_LEN]);
        let d = obs.as_slice();
        assert_eq!(d[55], 0.0, "body x");
        assert_eq!(d[56], 0.0, "body y");
        assert_eq!(d[60], 0.0, "body yaw");
    }

    /// The body block is ordered z, roll, pitch — *not* z, pitch, roll. The prototype maps
    /// its 3-wide body command into the 6-wide slot in exactly this order, and swapping the
    /// last two would tilt the robot sideways when asked to lean forward.
    #[test]
    fn the_body_block_is_z_roll_pitch() {
        let obs = build_with(DEFAULT_POSITION, [0.0; ACTION_LEN]);
        let d = obs.as_slice();
        assert_eq!(d[57], 0.8, "body z");
        assert_eq!(d[58], 0.9, "body roll");
        assert_eq!(d[59], 1.0, "body pitch");
    }

    /// Joint positions are observed relative to the home pose. Feeding absolute angles
    /// would offset fourteen inputs by a constant the policy never saw in training.
    #[test]
    fn joint_positions_are_relative_to_the_home_pose() {
        let obs = build_with(DEFAULT_POSITION, [0.0; ACTION_LEN]);
        for (i, value) in obs.as_slice()[6..20].iter().enumerate() {
            assert!(
                value.abs() < 1e-9,
                "joint {i} should read zero at the home pose, got {value}"
            );
        }
    }

    /// The mouth is absent from the legacy policy on both sides. If the observation included
    /// it, every joint after index 9 would shift by one — silently.
    #[test]
    fn the_mouth_is_excluded_from_the_observation() {
        let mut positions = DEFAULT_POSITION;
        positions[MOUTH_INDEX] += 1.0; // a large, unmistakable deviation

        let obs = build_with(positions, [0.0; ACTION_LEN]);
        for (i, value) in obs.as_slice()[6..20].iter().enumerate() {
            assert!(
                value.abs() < 1e-9,
                "moving the mouth changed joint slot {i} to {value}"
            );
        }
    }

    /// Scattering 14 actions back over 15 joints must skip the mouth, not shift past it.
    #[test]
    fn scattering_an_action_skips_the_mouth() {
        let mut action = [0.0f32; ACTION_LEN];
        // Distinct values so a shift is visible rather than merely nonzero.
        for (i, a) in action.iter_mut().enumerate() {
            *a = (i + 1) as f32;
        }
        let scattered = Observation::scatter_action(&action);

        assert_eq!(scattered[MOUTH_INDEX], 0.0, "mouth must be left alone");
        // Joints before the mouth line up one-to-one...
        assert_eq!(scattered[0], 1.0);
        assert_eq!(scattered[8], 9.0);
        // ...and those after it are offset by exactly one policy slot.
        assert_eq!(scattered[10], 10.0);
        assert_eq!(scattered[NUM_JOINTS - 1], ACTION_LEN as f64);
    }

    /// An action knows its family: 15 outputs map one to one, and drive the mouth only when the
    /// network declared it; 14 skip the mouth and say it is not driven, so nothing applies a 0.0
    /// to the servo — and a legacy action cannot be made to claim it.
    #[test]
    fn an_action_maps_to_joints_by_its_family() {
        let mouth: [f32; MOUTH_ACTION_LEN] = std::array::from_fn(|i| i as f32 + 1.0);
        let (joints, drives_mouth) = Action::from(mouth).joints();
        assert!(!drives_mouth, "undeclared: the robot's");
        assert_eq!(joints, mouth);
        assert_eq!(Action::from(mouth).as_slice().len(), 15);
        let (joints, drives_mouth) = Action::from(mouth)
            .with_mouth_owner(MouthOwner::Policy)
            .joints();
        assert!(drives_mouth, "declared: the network's");
        assert_eq!(joints, mouth);

        let legacy: [f32; ACTION_LEN] = std::array::from_fn(|i| i as f32 + 1.0);
        let (_, drives_mouth) = Action::from(legacy)
            .with_mouth_owner(MouthOwner::Policy)
            .joints();
        assert!(!drives_mouth, "no output to drive it with");
        let (joints, drives_mouth) = Action::from(legacy).joints();
        assert!(!drives_mouth);
        assert_eq!(joints[MOUTH_INDEX], 0.0);
        assert_eq!((joints[8], joints[10], joints[14]), (9.0, 10.0, 14.0));
        assert_eq!(Action::from(legacy).as_slice(), &legacy);
    }

    /// Walking versus standing is chosen on command magnitude, so the magnitude has to be
    /// the twist alone — head, body and mouth must not make the robot think it is walking.
    #[test]
    fn twist_magnitude_ignores_head_and_body() {
        let mut c = Command::default();
        assert_eq!(c.twist_magnitude(), 0.0);

        c.head = [1.0, 1.0, 1.0, 1.0];
        c.body = BodyPose {
            z: 1.0,
            roll: 1.0,
            pitch: 1.0,
        };
        c.mouth = 0.5;
        assert_eq!(c.twist_magnitude(), 0.0, "only the twist counts");

        c.twist = [3.0, 4.0, 0.0];
        assert!((c.twist_magnitude() - 5.0).abs() < 1e-12);
    }
}
