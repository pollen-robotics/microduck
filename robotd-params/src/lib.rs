//! `robotd`'s startup parameters: the schema, the defaults, and the validation.
//!
//! A file rather than a wall of CLI flags — the prototype grew 142 of them and most were
//! variants, dead skills and dead sensors, all of which are gone. **Read once at startup,
//! not watched**; live reload is deferred (`docs/design/robotd-design.md` §4.2). That fact
//! is load-bearing for tooling: *any* change to the file requires a `robotd` restart, so an
//! editor never has to ask which keys are live.
//!
//! It lives outside `releases/<ver>/` so it survives an update *and* a rollback: this is
//! per-robot configuration, not shipped defaults (`architecture.md` §3).
//!
//! **Two layers.** [`DEFAULT_PATH`] is what the image or installer wrote; [`USER_PATH`] holds the
//! keys someone changed on this robot, and wins key by key. Only the user layer is on the
//! partition an OS update leaves alone, so the image can move its own values forward while the
//! owner's stay put. [`Params::load`] merges them; [`edit`] only ever writes the user layer.
//!
//! A crate of its own rather than a module of `robotd`, for one consumer: `robotctl
//! configure` edits the file interactively, and doing that against a copied schema is how a
//! copied schema drifts. [`registry`] is the machine-readable index of every key — what it
//! is, what it defaults to, what values it takes — and its completeness is enforced by a
//! test that walks [`Params`]'s own serialization, so a new section cannot be added without
//! the registry (and therefore the editor) learning about it.

pub mod board;
pub mod edit;
pub mod label;
pub mod registry;
pub mod serial;

pub mod pad_axes;
pub use pad_axes::{PadAxesParams, PadBodyParams, PadHeadParams, PadRollerParams};

use std::f64::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Where a release is mounted.
pub const RELEASE_DIR: &str = "/opt/robot/daemon/current";

/// Where the official policy set lives — **outside the release directory**, on purpose.
///
/// A gait retrain should not need a daemon release, and a daemon fix should not re-download six
/// megabytes of unchanged weights. So the two version independently, and the daemon reads its
/// policies from one place regardless of what put them there.
///
/// Today what puts them there is the daemon's own postinstall hook, which seeds this directory
/// from the copies the release still carries. That is a bootstrap, not the destination: it stops
/// the moment anything installs a real set here and repoints `current`, and `current` being a
/// symlink beside a `releases/` directory is exactly the shape the updater already swaps
/// atomically. See `docs/design/policy-channel-design.md` §9.
pub const POLICY_DIR: &str = "/opt/robot/policies/current";

/// Where the detectors live — outside the release, the way [`POLICY_DIR`] is, and for the same
/// reason: a model is trained and published elsewhere (`pollen-robotics/duck_detector`), a
/// retrain is a tag on the Hub rather than a daemon release, and a daemon fix should not re-ship
/// megabytes of unchanged weights.
///
/// One directory per detector, `<root>/<name>/`, each holding `current` as a symlink beside a
/// `releases/` directory — the layout the policies use and the updater swaps atomically. See
/// [`DetectorKind`].
pub const DETECTOR_ROOT: &str = "/opt/robot/detector";

/// One neural detector a robot can run: what it finds, and where it is published.
///
/// **The table, [`DETECTORS`], is the whole of "which detectors exist".** Everything else derives
/// from a row: the install directory, the file names, the Hub repo `robotctl detector update`
/// fetches from, the `[<name>_detector]` section `mediad` reads, the label on what it finds. A new
/// detector is a row here, a field on [`Params`] for its section, and that section's registry
/// entries — the completeness tests name whichever of the last two is missing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectorKind {
    /// What it finds, and the label on every box: `duck`, `person`, `object`.
    pub name: &'static str,
    /// The Hub model repo its sets come from. It holds `<name>_detect.rknn` and `.onnx` under
    /// version tags (`v1`, …); `pollen-robotics/duck_detector`'s `model push` writes them.
    pub repo: &'static str,
    /// The confidence a detection needs when its section leaves `threshold` unset — a property
    /// of the model, so it lives with the model.
    pub threshold: f32,
    /// Fetched only when somebody asks (`robotctl detector update <name>`), never by `updaterd`'s
    /// unattended refresh while it is not installed. For a model not every robot can or should
    /// have: a robot that cannot read the repo would otherwise fail its refresh at every start,
    /// and a failed refresh does not restart `mediad` onto the detectors that did move. Once
    /// installed it follows its repo like the others.
    pub on_demand: bool,
    /// Repos this row's model used to come from. A set installed from one of them is still ours:
    /// the refresh moves it to [`Self::repo`] rather than leaving it as somebody's fork, so a
    /// model moved to another repo reaches robots with no command typed.
    pub superseded: &'static [&'static str],
}

impl DetectorKind {
    /// `<DETECTOR_ROOT>/<name>` — what holds `current` and `releases/`.
    pub fn root(&self) -> PathBuf {
        PathBuf::from(DETECTOR_ROOT).join(self.name)
    }

    /// The installed set `mediad` loads from.
    pub fn dir(&self) -> PathBuf {
        self.root().join("current")
    }

    /// The two files a set holds, NPU first. The `.rknn` is why the detector is cheap; the `.onnx`
    /// is the CPU fallback for a board whose NPU is switched off in its device tree, which is how
    /// Armbian ships the Radxa Zero 3. A revision missing either is not ready for robots.
    pub fn files(&self) -> [String; 2] {
        [
            format!("{}_detect.rknn", self.name),
            format!("{}_detect.onnx", self.name),
        ]
    }
}

/// Every detector this build knows. The first is the one an unnamed `detector.*` call means.
///
/// **Only the duck is seeded at install** (`scripts/seed-detector.sh`, pinned by
/// `[workspace.metadata.detector]`), as a floor for a board that has never been online: the
/// postinstall hook runs under a timeout the policies already spend most of. Every row is then
/// kept on its repo's newest version by `updaterd` at each start (`Engine::refresh_detectors`),
/// which is how the person's and the object's arrive at all. An [`DetectorKind::on_demand`] row
/// would arrive only when asked for, and be refreshed from then on.
pub const DETECTORS: &[DetectorKind] = &[
    DetectorKind {
        name: "duck",
        repo: "pollen-robotics/microduck-duck-detector",
        // From v3 the .rknn carries its boxes as fractions of the input and its scores keep
        // their 0..1 range (`docs/project/npu-bringup.md`).
        threshold: 0.35,
        on_demand: false,
        superseded: &[],
    },
    DetectorKind {
        name: "person",
        repo: "pollen-robotics/microduck-person-detector",
        // Higher than the duck's: COCO's person class calls a distant Microduck a person at up
        // to ~0.66, and real people from a duck's height score 0.6–0.9.
        threshold: 0.45,
        on_demand: false,
        superseded: &[],
    },
    DetectorKind {
        // One class: a small thing on the floor the duck could pick up — a bottle cap, a pen, a
        // lighter. What `robot.object` and `robot.fetch` look for (`docs/robot/fetch.md`).
        name: "object",
        // Private in the org while the model is a first try (v1, trained in one room): a robot
        // reads it through the account it is signed in to (`robotctl account login`), like every
        // private model it follows. Fetched by default, so a fetch needs no setup.
        repo: "pollen-robotics/microduck-object-detector",
        // From the float .onnx on a held-out session (P 95 %, R 88 %); not yet tuned on a board
        // against the quantised .rknn.
        threshold: 0.6,
        on_demand: false,
        // Where v1 was first published; a robot that installed it from there moves to the org's.
        superseded: &["apirrone/microduck-object-detector"],
    },
];

/// The detector a name means, or `None` for one this build does not know. `None` names the duck,
/// the meaning of every `detector.*` call made before there was a second one.
pub fn detector_kind(name: Option<&str>) -> Option<&'static DetectorKind> {
    match name {
        None => DETECTORS.first(),
        Some(name) => DETECTORS.iter().find(|kind| kind.name == name),
    }
}

/// Where policies fetched from the Hub one at a time live — `robotctl policy load <slot> <repo>`.
///
/// Outside every release directory, per `updater-design.md` §5.7: a policy somebody chose has to
/// survive an update and a rollback. The layout mirrors the repo — `<org>/<name>/<revision>/` —
/// which is what makes the path in `robotd.toml` say where a policy came from without anything
/// having to look it up. `updater::policy::LIBRARY_ROOT` is the same string on the writing side.
pub const POLICY_LIBRARY: &str = "/var/lib/robot/policies";

/// The Hub repo `[policy] footstep_control` runs from by default: the footstep policy and its
/// FootstepNet planner, kept in the library by `updaterd` ([`FOLLOWED_MODELS`],
/// `docs/robot/footsteps.md`).
pub const FOOTSTEPS_REPO: &str = "pollen-robotics/microduck-footsteps-v2";
/// The two files in [`FOOTSTEPS_REPO`]: footstep policy, FootstepNet planner.
pub const FOOTSTEPS_FILES: [&str; 2] = ["footsteps.onnx", "footstepnet.onnx"];

/// **Integration branch only: not for `main` yet** (Antoine, 2026-12-15). Revert the commit that added
/// these before `autonomous-object-grasping` is merged there.
///
/// The production gait, which walks and stands, and the production sit↔stand: the walking mode's
/// defaults once `updaterd` has them in the library, with the set's own (`velstand.onnx`,
/// `alpha_sitstand.onnx`) until then and on a robot that cannot read the private repos.
pub const WALK_REPO: &str = "pollen-robotics/velstand_prod";
pub const SITSTAND_REPO: &str = "pollen-robotics/sitstand_prod";
/// The network's name in [`WALK_REPO`] and [`SITSTAND_REPO`].
pub const GAIT_FILE: &str = "policy.onnx";

/// The revision a followed model is kept at: the repo's branch, so a push to it reaches robots at
/// their next update or boot. Also the directory under `<repo>/` it lands in, `policy.fetch`'s
/// layout, so `robotctl policy fetch <repo>:<file>` writes the same place.
pub const FOLLOWED_REVISION: &str = "main";

/// Where [`FOOTSTEPS_REPO`]'s `file` lands in the library — `policy.fetch`'s
/// `<org>/<name>/<revision>/` layout.
pub fn footsteps_library_path(file: &str) -> PathBuf {
    library_path(FOOTSTEPS_REPO, file)
}

/// `<POLICY_LIBRARY>/<repo>/<FOLLOWED_REVISION>/<file>`.
pub fn library_path(repo: &str, file: &str) -> PathBuf {
    library_path_in(Path::new(POLICY_LIBRARY), repo, file)
}

fn library_path_in(library: &Path, repo: &str, file: &str) -> PathBuf {
    library.join(repo).join(FOLLOWED_REVISION).join(file)
}

/// A model this build keeps current in the library, from a Hub repo's [`FOLLOWED_REVISION`].
///
/// **The library's other half.** `robotctl policy fetch` puts what somebody asks for there; these
/// are what this build itself needs and nobody should have to ask for. `updaterd` brings each to
/// its repo's newest commit at every start — after each install of a release and each boot — the
/// way the detectors follow their repos (`Engine::refresh_library_models`), and tells `robotd` to
/// reload when one moved. Private org repos are read through the account the robot is signed in
/// to, like everything `updaterd` fetches from the Hub.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowedModel {
    /// What the journal calls it.
    pub name: &'static str,
    pub repo: &'static str,
    /// Every file of it this build uses. The repo's `manifest.json` comes too when it has one.
    pub files: &'static [&'static str],
    /// Repos it used to come from. Their copies in the library are removed once this one is in
    /// place and `robotd` is not running them, and a skill entry pointing into one gives way to
    /// the followed copy ([`PolicyParams::resolved_skills_with`]).
    pub superseded: &'static [&'static str],
}

impl FollowedModel {
    /// The directory it is kept in.
    pub fn dir(&self) -> PathBuf {
        PathBuf::from(POLICY_LIBRARY)
            .join(self.repo)
            .join(FOLLOWED_REVISION)
    }
}

/// Every model in [`FollowedModel`]'s sense: the footstep pair, the gait, the sit↔stand and the
/// object grasps, which is what `robotctl robot fetch` runs on besides the `object` detector
/// ([`DETECTORS`]).
pub const FOLLOWED_MODELS: &[FollowedModel] = &[
    FollowedModel {
        name: "footsteps",
        repo: FOOTSTEPS_REPO,
        files: &FOOTSTEPS_FILES,
        superseded: &["apirrone/microduck-footsteps-v2"],
    },
    FollowedModel {
        name: "walk",
        repo: WALK_REPO,
        files: &[GAIT_FILE],
        superseded: &[],
    },
    FollowedModel {
        name: "sitstand",
        repo: SITSTAND_REPO,
        files: &[GAIT_FILE],
        superseded: &[],
    },
    FollowedModel {
        name: GRASP_SKILL.name,
        repo: GRASP_SKILL.repo,
        files: &[GRASP_SKILL.file],
        superseded: GRASP_SKILL.superseded,
    },
    FollowedModel {
        name: GRASP_SKILL_V3.name,
        repo: GRASP_SKILL_V3.repo,
        files: &[GRASP_SKILL_V3.file],
        superseded: GRASP_SKILL_V3.superseded,
    },
];

/// A skill this build has whenever its followed model is in the library — no `policy add`.
///
/// What it is fed and the range a `robot.do` command may take are a property of the network's
/// training, so they come from the repo's `manifest.json` when it says (`command.default`,
/// `command.min`, `command.max`, all `[x, y, z]`), and from here when it does not. The rest —
/// length, entry pose, chain, idle, action scale — is read from the manifest as `policy add`
/// reads it, with [`Self::duration`] the fallback length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HubSkill {
    pub name: &'static str,
    pub repo: &'static str,
    pub file: &'static str,
    pub command: [f64; 3],
    pub command_min: [f64; 3],
    pub command_max: [f64; 3],
    pub duration: f64,
    /// Repos an older copy came from: a configured skill of this name whose file is in one of
    /// their library directories was the manual setup, and gives way to this one.
    pub superseded: &'static [&'static str],
}

/// The object grasp `robot.fetch` triggers (`[fetch] skill`): `[x, y, 0]` is where the object lies,
/// in metres from the trunk origin in the heading frame. The range is the one it was trained on.
pub const GRASP_SKILL: HubSkill = HubSkill {
    name: "object-grasp-v2",
    repo: "pollen-robotics/microduck-object-grasp-v2",
    file: "policy.onnx",
    command: [0.10, 0.0, 0.0],
    command_min: [0.07, -0.06, 0.0],
    command_max: [0.13, 0.04, 0.0],
    duration: 3.0,
    superseded: &[
        "apirrone/microduck-object-grasp-v2",
        "apirrone/microduck-object-grasp",
    ],
};

/// The grasp that is also told how a long object lies: `[x, y, angle]`, the angle of its long axis
/// in radians from the robot's lateral axis, 0 across the beak. Better than [`GRASP_SKILL`] in
/// simulation and not on the robot (2026-12-15: 8 held of 26, against 20 of 34), so it is followed
/// for testing, behind `[fetch] skill = "object-grasp-v3"`, and is not the default.
pub const GRASP_SKILL_V3: HubSkill = HubSkill {
    name: "object-grasp-v3",
    repo: "pollen-robotics/microduck-object-grasp-v3",
    file: "policy.onnx",
    command: [0.10, 0.0, 0.0],
    command_min: [0.07, -0.05, -FRAC_PI_2],
    command_max: [0.13, 0.05, FRAC_PI_2],
    duration: 3.0,
    superseded: &[],
};

/// Every [`HubSkill`].
pub const HUB_SKILLS: &[HubSkill] = &[GRASP_SKILL, GRASP_SKILL_V3];

/// What a followed skill's `manifest.json` may say, beyond what `policy add` reads.
#[derive(Debug, Default, serde::Deserialize)]
#[serde(default)]
struct HubSkillManifest {
    duration_s: Option<f64>,
    chain: bool,
    entry_pose: Option<String>,
    unwind_s: Option<f64>,
    action_scale: Option<f64>,
    command: Option<HubSkillCommand>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default)]
struct HubSkillCommand {
    idle: Option<[f64; 3]>,
    default: Option<[f64; 3]>,
    min: Option<[f64; 3]>,
    max: Option<[f64; 3]>,
}

impl HubSkill {
    /// The skill, if its file is in `library` — `None` until `updaterd` has fetched it, so a
    /// robot never builds a controller around a network that is not there.
    pub fn definition_in(&self, library: &Path) -> Option<SkillDef> {
        let path = library_path_in(library, self.repo, self.file);
        if !path.is_file() {
            return None;
        }
        let manifest: HubSkillManifest =
            std::fs::read_to_string(library_path_in(library, self.repo, "manifest.json"))
                .ok()
                .and_then(|text| serde_json::from_str(&text).ok())
                .unwrap_or_default();
        let command = manifest.command.unwrap_or_default();
        // A range comes whole or not at all: a manifest giving one bound keeps both of ours.
        let (min, max) = match (command.min, command.max) {
            (Some(min), Some(max)) => (min, max),
            _ => (self.command_min, self.command_max),
        };
        Some(SkillDef {
            name: self.name.to_owned(),
            path: Some(path),
            duration: manifest
                .duration_s
                .filter(|d| d.is_finite() && *d > 0.0)
                .unwrap_or(self.duration),
            chain: manifest.chain,
            entry_pose: manifest
                .entry_pose
                .as_deref()
                .and_then(EntryPose::from_manifest)
                .unwrap_or_default(),
            command: command.default.unwrap_or(self.command),
            command_min: Some(min),
            command_max: Some(max),
            unwind: command.idle.unwrap_or_default(),
            unwind_s: manifest.unwind_s.unwrap_or(0.0),
            params: SkillOverrides {
                action_scale: manifest.action_scale,
                ..Default::default()
            },
        })
    }

    /// Whether `path` is a copy from a repo this one replaced.
    fn supersedes(&self, library: &Path, path: &Path) -> bool {
        self.superseded
            .iter()
            .any(|repo| path.starts_with(library.join(repo)))
    }
}

/// Where a provisioned robot keeps it, alongside the updater's own config.
///
/// The *base* layer: what the image or the installer put there. On a robot that updates its OS
/// by A/B slots this file is on the root filesystem, so every OS update replaces it — which is
/// right for what the image decides (the board, the bus port) and wrong for anything an owner
/// changed. Those go to [`USER_PATH`] instead. See [`user_layer_for`].
pub const DEFAULT_PATH: &str = "/etc/robot/robotd.toml";

/// The owner's layer over [`DEFAULT_PATH`]: only the keys somebody changed on this robot.
///
/// Under `/var/lib/robot` because that is the one tree that survives an OS update and a slot
/// switch — a setting changed with `robotctl configure` or from the phone must not quietly
/// revert the next time the robot takes a new image. Every writer goes here ([`edit`]); nothing
/// writes the base any more.
pub const USER_PATH: &str = "/var/lib/robot/robotd.toml";

/// The user layer that goes with the file at `path`, if it has one.
///
/// Only the provisioned location is layered. A file named on the command line — a simulated
/// duck's, a test's, a bench override — is read on its own, exactly as before layering existed,
/// so it means what it says and nothing under `/var/lib/robot` can change it.
pub fn user_layer_for(path: &Path) -> Option<PathBuf> {
    (path == Path::new(DEFAULT_PATH)).then(|| PathBuf::from(USER_PATH))
}

/// When the config at `path` last changed, across both layers — for a reader that polls.
///
/// `padd` and `netpadd` re-read the file when this moves. Watching the base alone would miss
/// every edit, since edits land in the user layer. A pair rather than the later of the two
/// mtimes, so that deleting the user layer — a reset — is a change too.
pub fn config_stamp(path: &Path) -> ConfigStamp {
    let mtime = |p: &Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    ConfigStamp {
        base: mtime(path),
        user: user_layer_for(path).and_then(|user| mtime(&user)),
    }
}

/// See [`config_stamp`]. Compare two; the value means nothing on its own.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ConfigStamp {
    base: Option<std::time::SystemTime>,
    user: Option<std::time::SystemTime>,
}

/// The config at `path` as one TOML document, both layers merged — for a reader that wants a
/// few keys without the whole schema's validation (`Board::declared`, `edit::pad_bindings`).
///
/// A user layer that does not parse is left out, as [`Params::load`] leaves it out. `Ok("")`
/// when neither file exists.
pub fn layered_text(path: &Path) -> Result<String, String> {
    let read = |p: &Path| read_optional(p).map_err(|e| format!("cannot read {}: {e}", p.display()));
    let base = read(path)?.unwrap_or_default();
    let Some(user) = user_layer_for(path)
        .map(|u| read(&u))
        .transpose()?
        .flatten()
    else {
        return Ok(base);
    };
    let base_table: toml::Table = base
        .parse()
        .map_err(|e| format!("{}: {e}", path.display()))?;
    match user.parse::<toml::Table>() {
        Ok(user_table) => Ok(merge_layers(base_table, user_table).to_string()),
        Err(_) => Ok(base),
    }
}

/// A file's text, or `None` when there is no file — a real state for either layer.
fn read_optional(path: &Path) -> std::io::Result<Option<String>> {
    match std::fs::read_to_string(path) {
        Ok(text) => Ok(Some(text)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e),
    }
}

/// `user` over `base`: tables merge key by key, recursively; anything else — a value, an array,
/// an array of tables — replaces the base's whole.
///
/// Replacing arrays whole is the only reading that lets a user layer *remove* an entry: a
/// `[[policy.skill]]` list merged element-wise could only ever grow. The editor copies the base's
/// list into the user layer before it first changes one ([`edit`]), so nothing is lost by it.
///
/// Renamed sections are normalised first, in both layers, so a base under the old name and a
/// user layer under the new one merge into one table instead of tripping the loader's duplicate
/// check.
pub fn merge_layers(mut base: toml::Table, mut user: toml::Table) -> toml::Table {
    normalise_renamed(&mut base);
    normalise_renamed(&mut user);
    merge_into(&mut base, user);
    base
}

fn normalise_renamed(table: &mut toml::Table) {
    for (old, new) in registry::RENAMED_SECTIONS {
        if !table.contains_key(*new)
            && let Some(value) = table.remove(*old)
        {
            table.insert((*new).to_owned(), value);
        }
    }
}

fn merge_into(base: &mut toml::Table, user: toml::Table) {
    for (key, value) in user {
        match (base.get_mut(&key), value) {
            (Some(toml::Value::Table(below)), toml::Value::Table(above)) => {
                merge_into(below, above);
            }
            (_, value) => {
                base.insert(key, value);
            }
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Params {
    /// Which electronic board this robot is built on. [`board`] says who reads it.
    pub board: board::BoardParams,
    pub bus: Bus,
    pub control: Control,
    pub update_gate: UpdateGate,
    pub policy: PolicyParams,
    pub safety: SafetyParams,
    pub audio: AudioParams,
    pub emotions: EmotionsParams,
    pub theremin: ThereminParams,
    /// Following a laser dot with the head and the legs. `robotd` reads it, and re-reads it while
    /// tracking is on — see [`LaserParams`].
    pub laser: LaserParams,
    /// Soccer mode's autonomous half: finding the purple ball, walking to it, kicking it. Re-read
    /// live while autonomous soccer is on — see [`SoccerParams`].
    pub soccer: SoccerParams,
    /// Following another duck or a person: the head on it, and walking after it to a distance.
    /// Re-read live while it is on — see [`FollowParams`].
    pub follow: FollowParams,
    /// Where the small object on the floor is, for the grasp. Read by `robotd` while somebody is
    /// asking (`robot.object`), and re-read live — see [`ObjectParams`].
    pub object: ObjectParams,
    /// The fetch: find the object, walk to it on footsteps, pick it up. Read by `robotd` each
    /// time a fetch starts (`robot.fetch`) — see [`FetchParams`].
    pub fetch: FetchParams,
    /// Docking: find the charging dock by its tag, back onto it, sit. Read by `robotd` each time
    /// one starts (`robot.dock`) — see [`DockParams`].
    pub dock: DockParams,
    pub pickup: PickupParams,
    pub head_imu: HeadImuParams,
    /// The onboard map. `mapd` reads this, not `robotd`.
    pub map: MapParams,
    pub chorale: ChoraleParams,
    pub idle: IdleParams,
    pub media: MediaParams,
    ///
    /// `[detect]` until 2026-09: in `robotctl configure` that read as "detect what?", one line
    /// from `chorale.accept`. Named for what it detects. The alias keeps a file written under the
    /// old name loading; the editor renames the section the next time it saves that file.
    #[serde(alias = "detect")]
    pub duck_detector: DetectorParams,
    /// `[person_detector]` — the same switches, for people. See [`DETECTORS`].
    pub person_detector: DetectorParams,
    /// `[object_detector]` — the same switches, for small things on the floor. See [`DETECTORS`].
    pub object_detector: DetectorParams,
    /// Which pad button runs which skill. `padd` reads this, not `robotd`.
    pub pad: PadParams,
    /// Posing the head from the pad's own IMU. `padd` reads this too.
    ///
    /// Named for what it is, in full, because `[head_imu]` is two sections up and is the IMU *in*
    /// the robot's head: the two were `imu_head` and `head_imu` for a while, and that is a name
    /// apart, not a difference. The alias keeps a file written under the old name loading; the
    /// editor renames the section the next time it saves that file.
    #[serde(alias = "imu_head")]
    pub pad_imu_head_control: PadImuHeadControlParams,
    /// How fast full stick deflection drives the robot. `padd` reads this as well.
    pub pad_drive: PadDriveParams,
    /// Which stick drives which command, per D-pad mode. `padd` and `netpadd` read this, and
    /// the three sections after it, through `pad-map`.
    pub pad_axes: PadAxesParams,
    /// Full-deflection head travel per joint.
    pub pad_head: PadHeadParams,
    /// Body + head mode's height and tilt ranges.
    pub pad_body: PadBodyParams,
    /// `[pad_drive]` on wheels.
    pub pad_roller: PadRollerParams,
    /// The pad over UDP: `netpadd` reads this, and so does `padd`, to know whether to stand down.
    pub netpad: NetpadParams,
    /// The autonomous brain. `autod` reads it, and so does `padd` — the pad stays silent until
    /// touched while it is on.
    pub autonomous: AutonomousParams,
    /// Why the user layer ([`USER_PATH`]) was set aside, when it was — not a key in any file.
    ///
    /// A broken user layer does not stop the robot: it runs on the base alone, and `robotd`
    /// reports *degraded* with this reason. Refusing to start would leave a robot that one bad
    /// hand edit had taken off its own update path, since an update of either kind now keeps the
    /// file.
    #[serde(skip)]
    pub user_layer_rejected: Option<String>,
}

/// The pad's walking speed limits: what full stick deflection asks for, per axis and per
/// direction.
///
/// Each axis has a bound per direction, signed in the robot's own frame — `vx` forward, `vy` to
/// the left, `vyaw` counter-clockwise seen from above — so a `_min` is the bound in the negative
/// direction and is itself negative (or zero, to forbid that direction). The stick is linear
/// between centre and either bound. Walk mode only: on wheels it is `[pad_roller]`.
///
/// This is what the *pad* asks for, not a limit on the robot. A `robot.move` from anywhere else
/// is not bounded by it, and the policy only follows commands inside the range it was trained
/// on — asking for more than that is asking, not getting.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PadDriveParams {
    /// Full stick forward, m/s.
    pub vx_max: f64,
    /// Full stick back, m/s — negative.
    pub vx_min: f64,
    /// Full stick left, m/s.
    pub vy_max: f64,
    /// Full stick right, m/s — negative.
    pub vy_min: f64,
    /// Full right stick left (turn left), rad/s.
    pub vyaw_max: f64,
    /// Full right stick right (turn right), rad/s — negative.
    pub vyaw_min: f64,
}

impl Default for PadDriveParams {
    /// Started as the prototype's alpha defaults (`padd`'s old command-line defaults). Forward is
    /// 0.4 m/s and turning 1.0 rad/s since the v8 velstand; the v9 set went back to the v7
    /// velstand, and these still feel right on the robot. Back is 0.3 m/s.
    fn default() -> Self {
        Self {
            vx_max: 0.4,
            vx_min: -0.3,
            vy_max: 0.3,
            vy_min: -0.3,
            vyaw_max: 1.0,
            vyaw_min: -1.0,
        }
    }
}

impl PadDriveParams {
    /// Each axis as `(name, min, max)`, for validation and logging.
    pub fn axes(&self) -> [(&'static str, f64, f64); 3] {
        [
            ("vx", self.vx_min, self.vx_max),
            ("vy", self.vy_min, self.vy_max),
            ("vyaw", self.vyaw_min, self.vyaw_max),
        ]
    }

    /// A stick deflection in `[-1, 1]` scaled onto `[min, max]`: positive deflection towards
    /// `max`, negative towards `min`, linear on each side of centre.
    pub fn scale(deflection: f64, min: f64, max: f64) -> f64 {
        if deflection >= 0.0 {
            deflection * max
        } else {
            -deflection * min
        }
    }
}

/// A gamepad over UDP, from a program on the LAN — `netpadd`. `docs/robot/udp-pad.md` owns it.
///
/// `enabled` is the switch between the two pad daemons, not a feature flag on one: both units ask
/// it in `ExecCondition=`, so exactly one of `padd` and `netpadd` runs, and an update's restart of
/// every shipped unit reaches the same answer as a boot does.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct NetpadParams {
    /// UDP is the pad source; `padd` stands down.
    pub enabled: bool,
    /// The UDP port, bound on IPv4 0.0.0.0.
    pub port: u16,
    /// At most this many intent frames a second reach robotd. A change is sent at once when the
    /// last send is at least one interval old, otherwise at the next slot — never queued.
    pub max_hz: u32,
    /// Nothing new for this long and the robot is stopped where it stands, the client kept: a blip
    /// on Wi-Fi costs a stop, not the session. Also how late a datagram may be delivered and still
    /// drive. Below `[safety] deadman_ms`, or a stalled client's last stick would keep the deadman
    /// fed.
    pub stale_ms: u64,
    /// Silence after which the client counts as gone: the lock released, holds reset, and a second
    /// later the robot sits.
    pub timeout_ms: u64,
}

impl Default for NetpadParams {
    fn default() -> Self {
        Self {
            enabled: false,
            port: 4210,
            max_hz: 30,
            stale_ms: 300,
            timeout_ms: 1000,
        }
    }
}

/// `[autonomous]` — the duck on its own. `docs/design/autonomous.md` is the design.
///
/// **Off by default.** A duck that wanders, naps and quacks by itself is a lovely thing to have
/// chosen and an alarming thing to unbox, and it also boots straight into a standing walk with no
/// pad — so it is a decision somebody makes for a robot, never one a release makes for them.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct AutonomousParams {
    /// Run the brain. With this on, `autod` stands the robot up at boot with no pad connected,
    /// and the pad takes over only while somebody is touching it.
    pub enabled: bool,
    /// Seconds of an untouched pad before `padd` goes quiet and the brain takes back over.
    pub pad_idle_s: f64,
}

impl Default for AutonomousParams {
    fn default() -> Self {
        Self {
            enabled: false,
            pad_idle_s: 30.0,
        }
    }
}

/// Controller-IMU head control: pose the head by tilting the pad.
///
/// Some pads carry an inertial unit — the "Pro Controller" Switch clones do; an Xbox pad does not.
/// With this on and such a pad connected, head + move mode (**D-pad right**) stops meaning "the
/// right stick poses the head" and means "the pad's tilt poses the head": the sticks keep the
/// whole drive mapping, and turning the pad in your hands turns the robot's head. Press D-pad
/// right again and the pad drives the head **from where the pad is now** — the pad's yaw comes
/// from a gyro and drifts, and re-centring on every press is how a person beats the drift
/// without a magnetometer.
///
/// Off, or on a pad with no IMU, the right stick poses the head in that mode. Nothing else about
/// the pad changes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PadImuHeadControlParams {
    /// Whether head + move mode follows the pad's IMU on a pad that has one.
    pub enabled: bool,
    /// Head radians per pad radian. One is "the head turns as far as the pad did"; more makes a
    /// small wrist movement a large head movement. The head's own travel limit still applies.
    pub gain: f64,
}

impl Default for PadImuHeadControlParams {
    fn default() -> Self {
        Self {
            enabled: false,
            gain: 1.0,
        }
    }
}

/// Which pad button runs which skill.
///
/// **The six one-shot buttons, and only those:** the four face buttons and the two bumpers.
/// `Start` stands the robot up and toggles the policy, the D-pad picks what the sticks mean, and
/// held `Select` cuts torque and then powers the robot off — none of those is a `robot.do`, and
/// turning them into a general button-to-action vocabulary is a larger thing than binding a skill
/// needs. It would also put "the button that stops the robot" behind a config key, which is the
/// one binding worth not being able to lose.
///
/// The defaults: A sits or stands, B picks up, the bumpers nod yes and shake no, Y is excited —
/// three emotions (`robotd/src/emotion.rs`) — and X does nothing until somebody puts a skill there
/// (the kicks are still in the set, unbound). An emotion whose files are missing is a skill the
/// robot does not have, so its button does nothing. A named button is rebound; the rest stay as
/// they were.
///
/// A name here is not checked against anything at parse time: which skills exist is a property of
/// the robot, and `padd` learns it from `robot.subscribe`. An unknown name is refused by `robotd`
/// with the list it does know, which is a better error than a config file could give.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PadParams {
    /// A (South). Sit ↔ stand, by default. Unused on a roller robot, as is X.
    pub a: String,
    /// B (East). The ground pick, by default.
    pub b: String,
    /// X (West). Free by default. Held, it is re-sent every tick, so a chaining skill such as
    /// the roulade keeps going for as long as it is held.
    pub x: String,
    /// Y (North). The excited emotion, by default.
    pub y: String,
    /// The left bumper — `LeftTrigger` in gilrs, which names the *analog* trigger
    /// `LeftTrigger2`. Getting that backwards binds a skill to a control nobody presses. The yes
    /// emotion, by default.
    pub lb: String,
    /// The right bumper, likewise. The no emotion, by default.
    pub rb: String,
}

impl Default for PadParams {
    fn default() -> Self {
        Self {
            a: "sit_toggle".to_owned(),
            b: "ground_pick".to_owned(),
            x: String::new(),
            y: "excited".to_owned(),
            lb: "yes".to_owned(),
            rb: "no".to_owned(),
        }
    }
}

impl PadParams {
    /// The bindable buttons, in the order a listing should print them.
    pub const BUTTONS: [&'static str; 6] = ["a", "b", "x", "y", "lb", "rb"];

    /// What a button runs, or `None` for a name this build has no button for.
    pub fn skill(&self, button: &str) -> Option<&str> {
        Some(match button {
            "a" => &self.a,
            "b" => &self.b,
            "x" => &self.x,
            "y" => &self.y,
            "lb" => &self.lb,
            "rb" => &self.rb,
            _ => return None,
        })
    }

    /// Bind a button to a skill. `false` for a button this build does not have.
    pub fn bind(&mut self, button: &str, skill: &str) -> bool {
        let slot = match button {
            "a" => &mut self.a,
            "b" => &mut self.b,
            "x" => &mut self.x,
            "y" => &mut self.y,
            "lb" => &mut self.lb,
            "rb" => &mut self.rb,
            _ => return false,
        };
        *slot = skill.to_owned();
        true
    }

    /// Every button name, for the "expected one of" half of a refusal.
    pub fn names() -> String {
        Self::BUTTONS.join(", ")
    }
}

/// The one video mode a robot streams in, as a name rather than four numbers.
///
/// **Frame size, rate and a matching bitrate move together or not at all.** They are not
/// independent settings: 1080p at the 2 Mb/s that suits 720p is a smear, and 720p at 6 Mb/s
/// spends a link's headroom on nothing. Offering `width`, `height`, `fps` and `bitrate` as four
/// keys would make every wrong combination of them expressible — including the ones the capture
/// path cannot produce at all, and a pipeline that will not start costs the WebRTC *control*
/// channel along with the video, because the two are bundled (`remote-webrtc.md`).
///
/// So the ladder is fixed, and every rung is 16:9 — the sensor's own aspect. A mode that changed
/// the shape of the picture would be cropping or squashing rather than lowering quality, which is
/// not what anybody picking "smaller" is asking for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Quality {
    /// The sensor's full frame. The most detail, and the rung least likely to hold 30 fps on
    /// this ISP path — [`MediaParams`] says what is measured and what is not.
    #[serde(rename = "1080p30")]
    Q1080p30,
    /// What every measurement in `mediad` was taken at, and the default.
    #[default]
    #[serde(rename = "720p30")]
    Q720p30,
    /// Same picture, half the frames: the rung for a link that cannot carry 30.
    #[serde(rename = "720p15")]
    Q720p15,
    /// Small and cheap, for a bad link or a busy CPU.
    #[serde(rename = "360p30")]
    Q360p30,
}

/// Every mode, in the order an editor cycles them — and the strings the file uses.
///
/// One list, so the registry's choices, the file's values and [`Quality`] itself cannot disagree;
/// [`tests::every_quality_label_round_trips`] pins it to the enum in both directions.
pub const QUALITY_LABELS: &[&str] = &["1080p30", "720p30", "720p15", "360p30"];

impl Quality {
    /// The modes, in [`QUALITY_LABELS`] order.
    pub const ALL: [Quality; 4] = [
        Quality::Q1080p30,
        Quality::Q720p30,
        Quality::Q720p15,
        Quality::Q360p30,
    ];

    /// The name this mode has in the file.
    pub fn label(self) -> &'static str {
        match self {
            Quality::Q1080p30 => "1080p30",
            Quality::Q720p30 => "720p30",
            Quality::Q720p15 => "720p15",
            Quality::Q360p30 => "360p30",
        }
    }

    /// Frame size in pixels. Every rung is 16:9 and every dimension is a multiple of 8, which
    /// is what the ISP's scaler and the encoder's macroblocks both want.
    pub fn size(self) -> (u32, u32) {
        match self {
            Quality::Q1080p30 => (1920, 1080),
            Quality::Q720p30 | Quality::Q720p15 => (1280, 720),
            Quality::Q360p30 => (640, 360),
        }
    }

    pub fn width(self) -> u32 {
        self.size().0
    }

    pub fn height(self) -> u32 {
        self.size().1
    }

    pub fn fps(self) -> u32 {
        match self {
            Quality::Q720p15 => 15,
            _ => 30,
        }
    }

    /// What this mode streams at when `[media] bitrate` is unset — bits per second.
    ///
    /// Scaled with the pixel rate rather than picked per rung: 720p30 is the measured 2 Mb/s
    /// `mediad` has always used, and the others are that number times their share of the pixels
    /// per second, rounded to something a human can read. Congestion control moves from here, so
    /// this is a starting point rather than a cap.
    pub fn default_bitrate(self) -> u32 {
        match self {
            Quality::Q1080p30 => 4_000_000,
            Quality::Q720p30 => 2_000_000,
            Quality::Q720p15 => 1_000_000,
            Quality::Q360p30 => 800_000,
        }
    }
}

/// How `mediad` decides what bitrate to actually send at.
///
/// **This is a CPU setting as much as a network one.** The estimator is not free: on the board,
/// with one peer connected, `rtpgccbwe` is the single largest consumer in the process — 7.6% of a
/// core against `v4l2src`'s 0.3% — because it works per packet while capture works per DMABuf
/// handle. Turning it off deletes that thread.
///
/// What it costs is adaptivity, and that is not a small thing: adapting the rate to the link is
/// the whole reason `webrtcsink` is handed raw video rather than pre-encoded H.264
/// (`mediad::pipeline`). On a link that stays good — a robot one hop away on its own LAN — the
/// estimator spends CPU discovering a ceiling it will never hit. On a link that degrades, it is
/// what keeps a picture rather than a stall.
///
/// **It also decides what `bitrate` means.** With an estimator running, `bitrate` is a starting
/// point it ramps away from within seconds. Disabled, nothing moves it, and `bitrate` is the rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CongestionControl {
    /// Nothing adapts. `bitrate` is exactly what is sent, and a link that degrades degrades the
    /// picture rather than the rate.
    Disabled,
    /// `webrtcsink`'s own sender-side heuristic. Cheaper than the estimator, blunter than it.
    Homegrown,
    /// Google Congestion Control, and `webrtcsink`'s own default — so this is what every robot has
    /// been running, and naming it here changes nothing.
    #[default]
    Gcc,
}

/// Every mode, in the order an editor cycles them.
///
/// These are `webrtcsink`'s own property nicknames rather than names of ours: they are what gets
/// set on the element, and a second vocabulary in between would be one more thing to get wrong.
/// Note `gcc`, not `googcc` — [`tests::every_congestion_label_round_trips`] pins the spelling.
pub const CONGESTION_LABELS: &[&str] = &["disabled", "homegrown", "gcc"];

impl CongestionControl {
    pub const ALL: [CongestionControl; 3] = [
        CongestionControl::Disabled,
        CongestionControl::Homegrown,
        CongestionControl::Gcc,
    ];

    /// The `congestion-control` nickname `webrtcsink` knows this by.
    pub fn nick(self) -> &'static str {
        match self {
            CongestionControl::Disabled => "disabled",
            CongestionControl::Homegrown => "homegrown",
            CongestionControl::Gcc => "gcc",
        }
    }
}

/// Where `mediad`'s video comes from.
///
/// **This was `camera: bool`, and the boolean was the problem.** `camera = false` does not mean
/// "no video" — the WebRTC control channel rides the video track, so a pipeline that never starts
/// costs a robot its control surface along with its picture (`remote-webrtc.md`). What it means is
/// "a test pattern instead", and nothing in the key said so: a board set up with no camera streamed
/// 720p30 of synthetic video, which is how the pattern came to cost five times what the camera it
/// stands in for does. A name that says what you get is the fix for the next person reading it.
///
/// `--sim-camera` is not a value here. It carries an address, so it is a flag, and it overrides
/// this the way it always has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MediaSource {
    /// The head camera, at [`Quality`]. What every robot with a camera wants, and the default.
    #[default]
    Camera,
    /// A test pattern at [`TEST_PATTERN_GEOMETRY`], for a board with no camera: the session
    /// exists, so signalling, negotiation, the datachannel and the control API are all reachable.
    Test,
}

/// Every source, in the order an editor cycles them — and the strings the file uses.
///
/// One list, for [`QUALITY_LABELS`]'s reason; [`tests::every_media_source_label_round_trips`]
/// pins it to the enum in both directions.
pub const MEDIA_SOURCE_LABELS: &[&str] = &["camera", "test"];

impl MediaSource {
    /// The sources, in [`MEDIA_SOURCE_LABELS`] order.
    pub const ALL: [MediaSource; 2] = [MediaSource::Camera, MediaSource::Test];

    /// The name this source has in the file.
    pub fn label(self) -> &'static str {
        match self {
            MediaSource::Camera => "camera",
            MediaSource::Test => "test",
        }
    }
}

/// A head camera sensor this project builds robots with — the substring its driver puts in the
/// media graph's entity name (`m00_b_gc2093 2-0037`).
///
/// Which one a robot has is its board's ([`board::Board::camera_sensor`]), unless `[media] sensor`
/// forces another. `mediad` keeps one profile per variant, matched exhaustively, so a sensor added
/// here does not build until it has one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CameraSensor {
    /// Sony's, on the Zero 3W robots.
    Imx219,
    /// GalaxyCore's, on the beta board.
    Gc2093,
}

impl CameraSensor {
    /// The name this sensor has in the file and in the media graph.
    pub fn label(self) -> &'static str {
        match self {
            CameraSensor::Imx219 => "imx219",
            CameraSensor::Gc2093 => "gc2093",
        }
    }
}

/// Which sensor the head camera must be: the board's, or one forced by name.
///
/// **`board` is the default and the normal case.** A camera and its board go together, so a
/// robot whose media graph holds another sensor is refused — that is a robot assembled with the
/// wrong module, or one declaring the wrong board. Naming a sensor here is for the exception: a
/// board fitted with another camera on purpose, on a bench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MediaSensor {
    #[default]
    Board,
    Imx219,
    Gc2093,
}

/// Every choice, in the order an editor cycles them — and the strings the file uses.
/// [`tests::every_media_sensor_label_round_trips`] pins it to the enum in both directions.
pub const MEDIA_SENSOR_LABELS: &[&str] = &["board", "imx219", "gc2093"];

impl MediaSensor {
    /// The choices, in [`MEDIA_SENSOR_LABELS`] order.
    pub const ALL: [MediaSensor; 3] =
        [MediaSensor::Board, MediaSensor::Imx219, MediaSensor::Gc2093];

    /// The name this choice has in the file.
    pub fn label(self) -> &'static str {
        match self {
            MediaSensor::Board => "board",
            MediaSensor::Imx219 => "imx219",
            MediaSensor::Gc2093 => "gc2093",
        }
    }

    /// The sensor a forced choice names, or `None` for `board`.
    pub fn forced(self) -> Option<CameraSensor> {
        match self {
            MediaSensor::Board => None,
            MediaSensor::Imx219 => Some(CameraSensor::Imx219),
            MediaSensor::Gc2093 => Some(CameraSensor::Gc2093),
        }
    }

    /// The sensor the head camera must be on `board`.
    pub fn resolve(self, board: board::Board) -> CameraSensor {
        self.forced().unwrap_or_else(|| board.camera_sensor())
    }
}

/// What a test pattern runs at, whatever `[media] quality` says — width, height, frames a second.
///
/// **A test pattern is not video anybody watches.** It exists so a board with no camera still has
/// a whole session — signalling, negotiation, the datachannel, the control API — and none of that
/// needs the rung a camera streams at. Running it at the configured rung instead is what an idle
/// radxa-zero3 was measured doing: **29.4% of a core against the real camera's 6.1%** on the same
/// board, with nothing connected. A camera's frames arrive off the ISP in hardware, while a test
/// pattern is drawn by the CPU — at 720p30, 1.84 MB of packed UYVY thirty times a second, every
/// frame discarded unread. This is 73 KB five times a second: 0.7% of that pixel rate.
///
/// 16:9 with both axes a multiple of 8, for [`Quality::size`]'s reason. Five frames a second is
/// still a live stream — enough to prove the path end to end, which is all it is for.
pub const TEST_PATTERN_GEOMETRY: (u32, u32, u32) = (256, 144, 5);

/// `[media]` — what `mediad` streams.
///
/// **These were command-line flags in `mediad.service`, and that is why this section exists.**
/// The release installer rewrites that unit file, so the only supported way to change a flag was
/// a systemd drop-in — a mechanism nobody reaches for to answer "why is the video soft?". Here
/// they are three keys in the file `robotctl configure` already edits.
///
/// `mediad` reads this file at startup and nothing else does anything to it, so a change needs
/// `systemctl restart mediad` — not `robotd`. The editor offers the right one.
///
/// **What is measured and what is not.** 720p30 is the rung every number in `mediad::pipeline`
/// comes from: 29.3 fps off the ISP main path, with the capture format and buffer depth that took
/// three bench sessions to find. The sensor is pinned to a 1920x1080 mode that runs at 30 and the
/// ISP scales down from it, so 1080p30 asks for no scaling at all — what is unmeasured there is
/// whether the capture path and the encoder hold 30 fps at 2.25x the pixels. A rung that does not
/// hold runs slower; it is not a pipeline that fails to start.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct MediaParams {
    /// Where the video comes from: the head camera, or a test pattern for a board without one.
    /// [`MediaSource`] says why this is a name rather than a boolean.
    pub source: MediaSource,
    /// Frame size and rate, as one name. [`Quality`] says why it is one key and not four.
    pub quality: Quality,
    /// Starting video bitrate, bits per second. Unset follows the quality —
    /// [`Quality::default_bitrate`] — which is what almost every robot wants.
    ///
    /// A *starting* point unless `congestion_control` is `disabled`, which is the one setting that
    /// makes this the rate.
    pub bitrate: Option<u32>,
    /// Whether the send rate adapts to the link, and by what. [`CongestionControl`] has the
    /// trade — it is the largest single CPU consumer in this process.
    pub congestion_control: CongestionControl,
    /// This robot's own measured camera geometry, when somebody has written a `[media.intrinsics]`
    /// table for it — and only then.
    ///
    /// Absent is the common case and not a gap: `mediad` falls back to the hardware family's
    /// calibration ([`CameraIntrinsics::alpha`] — the camera and lens are one part across a
    /// revision, so it is a real solve of the same optics) and publishes it tagged `source:
    /// "family"`, with the module's design figures (`source: "nominal"`) below that for a camera
    /// nobody has solved at all. So this stays `Some` only for a per-robot solve, which is exactly
    /// what lets `media.video` distinguish *this* robot's calibration from the family's. See
    /// [`CameraIntrinsics`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub intrinsics: Option<CameraIntrinsics>,
    /// Which sensor the head camera must be. `board`, the default, is the declared board's — see
    /// [`MediaSensor`] for why anything else is the exception.
    pub sensor: MediaSensor,
}

/// How far left of the head model the camera looks on the production robots (beta family,
/// `face-board-v1`), degrees: `[object] camera_yaw_deg`'s default.
///
/// Measured 2026-12-15 on a 36h11 tag sheet the robot stood on, the tag's AprilTag pose against
/// head and leg FK in the frame of the feet, 7 head poses per placement: 2.6° (one robot), 2.0°
/// (another), and 5.5, 3.7 and 5.6° over three placements of a third (4.9°). Placing a robot by
/// hand repeats within about a degree. The mean is about 3.2°; 3.0 leaves every unit measured
/// within about 2° of it, 6 mm at grasp distance, where 0 left 6 to 15 mm. The pitch had no
/// consistent error, so `camera_pitch_deg` stays 0.
pub const FLEET_CAMERA_YAW_DEG: f64 = 3.0;

/// A camera calibration, as OpenCV's `calibrateCamera` produces one.
///
/// **The resolution it was measured at is part of the record**, because intrinsics are in pixels:
/// the same camera calibrated at 1280×720 and at 640×360 yields numbers that differ by a factor of
/// two and describe the same optics. `mediad` scales them to whatever is being streamed, and
/// refuses to when the aspect ratio differs — a frame of another shape is not a resize of this
/// one, and which part was cropped is not recoverable from its size.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CameraIntrinsics {
    /// The frame size these were measured at, in pixels.
    pub width: u32,
    pub height: u32,
    /// Focal length in pixels, per axis. Equal for square pixels, which these are.
    pub fx: f64,
    pub fy: f64,
    /// Where the optical axis crosses the image, in pixels from the top-left of the **delivered,
    /// unrotated** frame. A few pixels off centre on a real module.
    pub cx: f64,
    pub cy: f64,
    /// `k1 k2 p1 p2 k3`, OpenCV's order. Empty for a calibration that did not model distortion.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub distortion: Vec<f64>,
}

impl CameraIntrinsics {
    /// Where the direction `[x, y]` (of `[x, y, 1]`, cv2 axes) lands, in pixels of the frame
    /// these were measured at: the distortion model applied forwards, which is exact — the
    /// inverse of what `mediad` does to turn a pixel into a ray.
    pub fn pixel_of(&self, [x, y]: [f64; 2]) -> [f64; 2] {
        let d = &self.distortion;
        let (xd, yd) = if d.len() < 4 {
            (x, y)
        } else {
            let (k1, k2, p1, p2) = (d[0], d[1], d[2], d[3]);
            let k3 = d.get(4).copied().unwrap_or(0.0);
            let r2 = x * x + y * y;
            let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
            (
                x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
                y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
            )
        };
        [self.fx * xd + self.cx, self.fy * yd + self.cy]
    }

    /// How far from the optical axis the model can be turned back into a direction, as the
    /// radius of `[x, y]`: the distorted radius stops growing there, so past it two directions
    /// share a pixel. Infinite with no distortion model. On the beta solve this is ~58° off
    /// axis, which is *inside the picture's corners* — the polynomial was fitted on views that
    /// did not reach them, and a pixel out there has no trustworthy direction.
    pub fn invertible_radius(&self) -> f64 {
        let d = &self.distortion;
        if d.len() < 4 {
            return f64::INFINITY;
        }
        let (k1, k2) = (d[0], d[1]);
        let k3 = d.get(4).copied().unwrap_or(0.0);
        let radius = |r: f64| {
            let r2 = r * r;
            r * (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3)))
        };
        let mut r = 0.0;
        while r < 10.0 {
            if radius(r + 0.01) <= radius(r) {
                return r;
            }
            r += 0.01;
        }
        f64::INFINITY
    }

    /// The beta family's camera calibration: the GC2093 on Seeed's main board and its lens, one part across
    /// the family like the alpha's, so one solve is every unit's.
    ///
    /// Solved on unit *sky-gtc*, 2026-10-28 — a printed 11×8 ChArUco (`DICT_4X4_1000`, legacy pattern, 20.75 mm
    /// squares), 80 views, 1.28 px RMS (per view: median 1.1, max 2.7 — spread evenly, not a few outliers, and
    /// every-frame and every-third-frame solves agree within 3 px on the principal point; a slower recording on a
    /// rigid board should bring it under 1), on the 1280×720 frame as `mediad` sends it: a scaled readout of the
    /// sensor's only 1920×1080 mode, so the same field at any size `mediad` streams. Mounted upright
    /// (`rotate` 0), ~85° horizontal and ~55° vertical field — wider than the alpha's 62°.
    /// Re-solve with `duckslam calib intrinsics`; `duckslam calib export-toml` prints this shape.
    pub fn beta() -> Self {
        Self {
            width: 1280,
            height: 720,
            fx: 695.6216231288809,
            fy: 696.0209167299262,
            cx: 627.4740538073111,
            cy: 363.60566030048255,
            distortion: vec![
                -0.368607360841971,
                0.13550162561831905,
                0.00012682873881955374,
                0.0008719998338708391,
                -0.022368269599378002,
            ],
        }
    }

    /// The alpha family's camera calibration: the head camera module and M12 lens every alpha unit
    /// carries — one part across the family, so one solve is every unit's calibration.
    ///
    /// Solved on unit *graphite*, 2026-09-08 — ChArUco board on a screen (caliper-measured), 80
    /// views, 0.79 px RMS, on the 1280×720 frame as `mediad` sends it (unrotated). This is the
    /// **~62° full field of view** of the production `1920×1080@30` sensor mode: on this board's
    /// IMX219 driver that mode is a scaled full-frame readout, not the native 1920×1080 crop the
    /// datasheet describes — validated on hardware, the solved HFOV is 62°, not 39°. (`SensorMode`
    /// and [`super`]'s nominal model still assume the crop; they are only the fallback this
    /// overrides, but they are wrong for this hardware and should be corrected when touched.)
    /// Re-solve with `duckslam calib intrinsics`; `duckslam calib export-toml` prints this shape.
    pub fn alpha() -> Self {
        Self {
            width: 1280,
            height: 720,
            fx: 1061.8060025020175,
            fy: 1062.193713957031,
            cx: 596.7776848217006,
            cy: 474.52348043048636,
            distortion: vec![
                -0.34695388691888,
                0.14615866153945595,
                -0.0007449157712424215,
                -0.0022167170528743837,
                -0.016437266141048814,
            ],
        }
    }
}

// Derivable since `camera: bool` became `source: MediaSource`, and still written out: every line
// of it is a decision with a reason beside it, and `#[derive(Default)]` would delete the reasons
// while keeping the values. The next field added here should have to say what its default is for.
#[allow(clippy::derivable_impls)]
impl Default for MediaParams {
    fn default() -> Self {
        Self {
            // The camera, because a robot with a camera is the case. A board without one shows a
            // test pattern instead, and only if somebody names it.
            source: MediaSource::Camera,
            quality: Quality::default(),
            bitrate: None,
            // Only a per-robot solve goes here; the family calibration is `mediad`'s fallback.
            intrinsics: None,
            // `webrtcsink`'s own default, named rather than inherited: what the element defaults
            // to is a fact about a plugin we ship from a pinned release, and the day it changes
            // should not be the day every robot's send rate changes with it.
            congestion_control: CongestionControl::default(),
            // The board's camera: a sensor named here is a deliberate exception.
            sensor: MediaSensor::Board,
        }
    }
}

impl MediaParams {
    /// The bitrate the daemon will actually start at.
    pub fn bitrate_resolved(&self) -> u32 {
        self.bitrate
            .unwrap_or_else(|| self.quality.default_bitrate())
    }

    /// Frame size and rate the pipeline will actually run at — width, height, frames a second.
    ///
    /// [`Quality`], except for the test pattern, which gets [`TEST_PATTERN_GEOMETRY`] instead.
    /// A simulated camera is a camera: `--sim-camera` renders the configured rung, and `mediad`
    /// applies that precedence where it picks the source.
    pub fn geometry(&self) -> (u32, u32, u32) {
        match self.source {
            MediaSource::Camera => (
                self.quality.width(),
                self.quality.height(),
                self.quality.fps(),
            ),
            MediaSource::Test => TEST_PATTERN_GEOMETRY,
        }
    }
}

/// `[duck_detector]`, `[person_detector]`, `[object_detector]` — one neural detector each, running on the camera all
/// the time so the console can draw what it finds.
///
/// **Read by `mediad`, not by `robotd`**, which is a first for this file: the frames are on
/// `mediad`'s tee and perception belongs next to the sensor. It lives here anyway, because this is
/// the file `robotctl configure` edits and a robot has one place where its switches are — a second
/// config file for the second daemon that wants one is how a fleet ends up with settings nobody can
/// find.
///
/// `enabled` is the always-on overlay only. A consumer that needs boxes — `robotd`'s follower —
/// subscribes to `media.detect` and the detectors run for as long as it is subscribed, enabled
/// here or not, at its own rate. `threshold` and `model` apply to both.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct DetectorParams {
    /// Off by default. A detector costs ~25 ms of NPU and ~10 ms of CPU per look and some heat;
    /// a robot nothing asks to look should not be paying for it.
    pub enabled: bool,
    /// Where to look, and therefore *what runs it*: a `.rknn` goes to the NPU, an `.onnx` runs on
    /// the CPU. Absent means the installed set, NPU first — see [`DetectorParams::models`].
    pub model: Option<PathBuf>,
    /// Looks per second for the always-on overlay. Absent is 2.
    ///
    /// **2 Hz is a thermal number, not a taste.** Flat out on a Radxa Zero 3 a detector reaches
    /// 95 °C and the CPU throttles to 408 MHz, which is a robot that walks badly to see well.
    pub hz: Option<f64>,
    /// Confidence a detection needs, against **this** model. Absent is the model's own
    /// ([`DetectorKind::threshold`]). Tuned on the board, not inherited from training: a quantised
    /// model's scores are on their own scale.
    pub threshold: Option<f32>,
}

/// The overlay's rate when `hz` is unset.
pub const DETECTOR_HZ: f64 = 2.0;

impl DetectorParams {
    /// The models to try, best first, ignoring `enabled` — a subscriber asks for a detector
    /// whether or not the overlay is on.
    ///
    /// **A list, not a choice**, because whether the NPU works is not something this file can know.
    /// The `.rknn` is preferred — it is why the detector is cheap — but a board whose NPU is
    /// disabled in its device tree (which is how Armbian ships the Radxa Zero 3) or which never ran
    /// `setup-npu.sh` has no runtime to load it with. Falling through to the `.onnx` means such a
    /// board still sees, on the CPU, instead of logging one warning and doing nothing for ever.
    ///
    /// An explicit `model` is the operator being specific, so it is tried alone; the `"none"`
    /// sentinel is no model at all.
    ///
    /// **Not filtered on existence.** A board whose set was never installed has neither file, and
    /// letting the loader fail on the path names the directory and what fills it.
    pub fn models_for(&self, kind: &DetectorKind) -> Vec<PathBuf> {
        if let Some(path) = &self.model {
            if is_none_sentinel(path) {
                return Vec::new();
            }
            return vec![path.clone()];
        }
        let set = kind.dir();
        kind.files().iter().map(|name| set.join(name)).collect()
    }

    /// The overlay's models: [`DetectorParams::models_for`], or none while `enabled` is off.
    pub fn models(&self, kind: &DetectorKind) -> Vec<PathBuf> {
        if !self.enabled {
            return Vec::new();
        }
        self.models_for(kind)
    }

    pub fn hz(&self) -> f64 {
        self.hz.unwrap_or(DETECTOR_HZ)
    }

    pub fn threshold(&self, kind: &DetectorKind) -> f32 {
        self.threshold.unwrap_or(kind.threshold)
    }
}

impl Params {
    /// A detector's section, by its name in [`DETECTORS`]. `None` for a name with no section —
    /// a row added to the table without its field, which a test refuses.
    pub fn detector(&self, name: &str) -> Option<&DetectorParams> {
        match name {
            "duck" => Some(&self.duck_detector),
            "person" => Some(&self.person_detector),
            "object" => Some(&self.object_detector),
            _ => None,
        }
    }
}

/// `[chorale]` — several ducks singing one piece.
///
/// `accept` is **false by default, and that is the whole section.** A chorale is not only a sound:
/// it moves the mouth and it moves the head. A robot that began animating because another robot
/// walked into the room would be doing motion nobody asked for, in someone's living room, and two
/// people's ducks in a café have no business pairing up. Off also means *invisible* rather than
/// visibly declining — a duck that has not opted in puts nothing on the air at all.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ChoraleParams {
    /// Whether this robot may sing with others at all. `false` — and it is derived rather than
    /// written out, so that the default cannot be changed by editing one word.
    pub accept: bool,
    /// Where downloaded pieces are read from (`robotctl chorale download`). Absent is the board's
    /// `/var/lib/robot/chorale`; it must match `chorale_library` in `updater.toml`, which writes
    /// it. Set only by the simulator, whose ducks cannot write there.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub library: Option<std::path::PathBuf>,
}

/// `[idle]` — the robot looking around while nothing is happening (`robotd/src/idle_head.rs`).
///
/// After `after_s` with no motion asked for and nobody steering the head, it glances somewhere,
/// holds the look while shifting its gaze a little around it, and picks somewhere new; a slow
/// drift and a breath ride on top, and the longer it is left alone the calmer it gets. Every
/// number here is a tuning knob for how alive that reads, nothing more: none of them can move
/// the head further than `glance_yaw` + `nudge_yaw` + `drift` from where it was asked to be, or
/// pitch it further than `yawn_pitch` beyond that.
///
/// Angles are radians, durations seconds. Read once at startup.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct IdleParams {
    /// Master switch. Absent resolves per mode ([`Self::enabled_in`]): on walking, off on the
    /// roller.
    pub enabled: Option<bool>,
    /// Still for this long before it starts.
    pub after_s: f64,
    /// How long it takes to fade in, and out.
    pub fade_s: f64,
    /// How far a glance turns the head left or right at most.
    pub glance_yaw: f64,
    /// How far a glance tips it up or down at most.
    pub glance_pitch: f64,
    /// How far a glance leans the neck forward or back at most — posture under the look, so
    /// the whole head shifts rather than only the face turning.
    pub glance_neck: f64,
    /// How far a look opens the beak at most, 0..1 — eased with the glance, so the mouth moves
    /// a little as the robot looks about; each look opens it between half and all of this.
    /// Below about 0.15 it does not visibly open: closed is held a few degrees past shut.
    /// Zero keeps it shut but for the yawns.
    pub glance_mouth: f64,
    /// The curious sideways tilt a glance sometimes comes with.
    pub tilt_roll: f64,
    /// How often a glance comes with the tilt, 0..1.
    pub tilt_chance: f64,
    /// How often a glance goes back to the middle rather than somewhere new, 0..1.
    pub centre_chance: f64,
    /// How far a new look is from the last one at least, yaw and pitch together — so a glance
    /// never lands where the head already is and reads as dithering.
    pub glance_min: f64,
    /// How long one look lasts before it picks somewhere new, at full energy; dozing stretches
    /// it.
    pub hold_min_s: f64,
    pub hold_max_s: f64,
    /// How long a move takes: this much, plus `move_s_per_rad` for every radian it travels.
    pub move_min_s: f64,
    pub move_s_per_rad: f64,
    /// While holding a look, the gaze shifts this far around it, yaw and pitch — the small
    /// re-fixations that keep a held look from reading as frozen. Zero turns them off.
    pub nudge_yaw: f64,
    pub nudge_pitch: f64,
    /// How long between those shifts.
    pub nudge_every_min_s: f64,
    pub nudge_every_max_s: f64,
    /// The slow drift on every head axis, radians, and its frequency in Hz.
    pub drift: f64,
    pub drift_hz: f64,
    /// The breath: metres of body height, and seconds per breath. Standing network only.
    pub breath_m: f64,
    pub breath_period_s: f64,
    /// Dozing: seconds until it is mostly calmed down, and how calm it gets, 0..1 — 1 never
    /// dozes.
    pub doze_tau_s: f64,
    pub doze_floor: f64,
    /// Yawning, once it has been idle `yawn_after_s`: about every `yawn_every_s` (0 never), for
    /// `yawn_s`, the mouth opens to `yawn_open` (0..1) and the head tips by `yawn_pitch`.
    /// `yawn_pitch` is signed; negative is up, as far as `robot.look` says.
    pub yawn_after_s: f64,
    pub yawn_every_s: f64,
    pub yawn_s: f64,
    pub yawn_open: f64,
    pub yawn_pitch: f64,
}

impl Default for IdleParams {
    fn default() -> Self {
        Self {
            enabled: None,
            after_s: 2.0,
            fade_s: 1.5,
            glance_yaw: 0.6,
            glance_pitch: 0.2,
            glance_neck: 0.15,
            glance_mouth: 0.4,
            tilt_roll: 0.3,
            tilt_chance: 0.25,
            centre_chance: 0.25,
            glance_min: 0.2,
            hold_min_s: 1.0,
            hold_max_s: 3.0,
            move_min_s: 0.3,
            move_s_per_rad: 1.0,
            nudge_yaw: 0.08,
            nudge_pitch: 0.05,
            nudge_every_min_s: 0.4,
            nudge_every_max_s: 1.2,
            drift: 0.04,
            drift_hz: 0.15,
            breath_m: 0.001,
            breath_period_s: 3.6,
            doze_tau_s: 90.0,
            doze_floor: 0.5,
            yawn_after_s: 45.0,
            yawn_every_s: 90.0,
            yawn_s: 3.0,
            yawn_open: 0.6,
            yawn_pitch: -0.15,
        }
    }
}

impl IdleParams {
    /// Whether the look-around runs in `mode`.
    ///
    /// Off for the roller unless asked for, because what it moves is the head *command*, and the
    /// head command is an observation input (`duck_control::obs`, 51..55), not a target added on
    /// top. `roller.onnx` was not trained with one moving, and folds under it: the robot collapsed
    /// about three seconds after the stick was let go — the 2 s delay plus the fade-in. Walking
    /// keeps it on, as it always had it.
    pub fn enabled_in(&self, mode: Mode) -> bool {
        self.enabled.unwrap_or(mode == Mode::Walk)
    }

    /// What is wrong with these values, if anything, as (key, reason).
    fn invalid(&self) -> Option<(&'static str, &'static str)> {
        let finite = [
            ("after_s", self.after_s),
            ("fade_s", self.fade_s),
            ("glance_yaw", self.glance_yaw),
            ("glance_pitch", self.glance_pitch),
            ("glance_neck", self.glance_neck),
            ("glance_mouth", self.glance_mouth),
            ("tilt_roll", self.tilt_roll),
            ("tilt_chance", self.tilt_chance),
            ("centre_chance", self.centre_chance),
            ("glance_min", self.glance_min),
            ("hold_min_s", self.hold_min_s),
            ("hold_max_s", self.hold_max_s),
            ("move_min_s", self.move_min_s),
            ("move_s_per_rad", self.move_s_per_rad),
            ("nudge_yaw", self.nudge_yaw),
            ("nudge_pitch", self.nudge_pitch),
            ("nudge_every_min_s", self.nudge_every_min_s),
            ("nudge_every_max_s", self.nudge_every_max_s),
            ("drift", self.drift),
            ("drift_hz", self.drift_hz),
            ("breath_m", self.breath_m),
            ("breath_period_s", self.breath_period_s),
            ("doze_tau_s", self.doze_tau_s),
            ("doze_floor", self.doze_floor),
            ("yawn_after_s", self.yawn_after_s),
            ("yawn_every_s", self.yawn_every_s),
            ("yawn_s", self.yawn_s),
            ("yawn_open", self.yawn_open),
        ];
        if let Some((key, _)) = finite.iter().find(|(_, v)| !(v.is_finite() && *v >= 0.0)) {
            return Some((key, "must be finite and nonnegative"));
        }
        if !self.yawn_pitch.is_finite() {
            return Some(("yawn_pitch", "must be finite"));
        }
        // Each of these is divided by, or is what keeps a tick's motion from being a jump.
        for (key, value) in [
            ("fade_s", self.fade_s),
            ("move_min_s", self.move_min_s),
            ("breath_period_s", self.breath_period_s),
            ("doze_tau_s", self.doze_tau_s),
            ("doze_floor", self.doze_floor),
            ("yawn_s", self.yawn_s),
        ] {
            if value == 0.0 {
                return Some((key, "must be above zero"));
            }
        }
        if self.tilt_chance > 1.0 {
            return Some(("tilt_chance", "is a probability, 0 to 1"));
        }
        if self.centre_chance > 1.0 {
            return Some(("centre_chance", "is a probability, 0 to 1"));
        }
        if self.doze_floor > 1.0 {
            return Some(("doze_floor", "must be at most 1 — 1 never dozes"));
        }
        if self.glance_mouth > 1.0 {
            return Some(("glance_mouth", "is a mouth opening, 0 to 1"));
        }
        if self.yawn_open > 1.0 {
            return Some(("yawn_open", "is a mouth opening, 0 to 1"));
        }
        if self.hold_min_s > self.hold_max_s {
            return Some(("hold_min_s", "must not be above idle.hold_max_s"));
        }
        if self.nudge_every_min_s > self.nudge_every_max_s {
            return Some((
                "nudge_every_min_s",
                "must not be above idle.nudge_every_max_s",
            ));
        }
        None
    }
}

/// `[theremin]` — the ToF theremin: what counts as a hand, and where the depth frames come
/// from.
///
/// The interesting field is `statuses`, and it is the reason this section exists at all. ST
/// documents 5 and 9 as "range valid", and a build that believes only those stops seeing a
/// hand at about 30 cm on this sensor — past that a moving hand comes back as 4 or 13,
/// *consistency failed*, carrying a distance that is fine for a pitch. That took a bench
/// session to find, so the set is configurable: a duck whose theremin has a short reach wants
/// more codes in, and one that plays phantom notes at nothing wants fewer.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ThereminParams {
    /// Master switch. **Off by default**: the theremin is a party trick, and a duck that
    /// nobody asked to play one should not be reaching for the depth stream at all. Turning
    /// it on grants the *ability* to pick the instrument up — that still takes
    /// `robot.theremin` — on a duck where somebody wants it and the ToF is known good.
    pub enabled: bool,
    /// `tofd`'s depth stream.
    pub socket: PathBuf,
    /// Nearest playable range, metres.
    pub near_m: f64,
    /// Farthest playable range, metres.
    pub far_m: f64,
    /// Fewest zones that make a hand.
    pub min_zones: usize,
    /// ST status bytes whose distance is believed. See the section docs — this is the one
    /// that decides how far the instrument reaches.
    pub statuses: Vec<u8>,
    /// How long a note is held through a sensor dropout, milliseconds. This is what keeps a
    /// flickering zone from chopping a note into gravel.
    pub hold_ms: u64,
}

impl Default for ThereminParams {
    fn default() -> Self {
        let hand = kinematics::hand::Config::default();
        Self {
            enabled: false,
            socket: PathBuf::from(duck_ipc_proto::socket::TOF),
            near_m: hand.near_m,
            far_m: hand.far_m,
            min_zones: hand.min_zones,
            statuses: hand.statuses,
            hold_ms: hand.hold.as_millis() as u64,
        }
    }
}

/// `[laser]` — laser tracking: a red laser dot on the floor is followed with the head and walked to.
///
/// Switched with `robotctl laser-track on|off` (`robot.laserTrack`), which does not write this
/// file; `enabled` is whether it starts switched on. **Every key here applies live** — `robotd`
/// re-reads this section within a second of the file changing, switches tracking if `enabled`
/// moved, and hands the detection half to `mediad` by resubscribing — because tuning it means
/// pointing a laser, reading `robotctl laser-track`, and changing a number, many times over, and a
/// restart each time would drop the robot.
///
/// The camera keeps streaming exactly as it does without this: `mediad` scans the frames the tee
/// already has at the stream's own auto-exposure, and nothing about the sensor changes. That is
/// why the thresholds are here. A dot at normal exposure is a white core with a red rim, and the
/// right numbers depend on the room and the laser.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct LaserParams {
    /// Tracking is on from boot, and editing it switches tracking live. Off by default: the camera
    /// is scanned for as long as tracking is on.
    pub enabled: bool,
    /// `mediad`'s local socket, where `media.laser` is served.
    pub socket: PathBuf,
    /// Luma a dot's core must reach, 0–255: saturated, or nearly.
    pub core_y: u8,
    /// Fewest sampled pixels in a dot's core — fewer is a glint.
    pub core_min: u32,
    /// Most sampled pixels in a dot's core — more is a lamp or a window.
    pub core_max: u32,
    /// Red chroma (V / Cr) a halo pixel must reach to count as red, 0–255; 128 is grey.
    pub v_min: u8,
    /// Blue chroma (U / Cb) a halo pixel must stay at or under to count as red, 0–255.
    pub u_max: u8,
    /// Share of the halo around the core that must be red, 0–1.
    pub min_red: f64,
    /// How much redder (median V) the halo must be than the ring beyond it.
    pub min_contrast: u8,
    /// Looks per second while nothing is in sight.
    pub search_hz: f64,
    /// Looks per second while following a dot.
    pub track_hz: f64,
    /// Point the head at the dot.
    pub head: bool,
    /// Walk to the dot.
    pub walk: bool,
    /// How long a dot that went out of sight is still followed, milliseconds.
    pub memory_ms: u64,
    /// Stop walking this close to the dot, metres — measured from the trunk, so this is about
    /// where the beak ends up over it.
    pub stop_m: f64,
    /// Ignore a dot projected farther than this, metres. Far along a shallow ray, a pixel of
    /// error is a lot of floor.
    pub max_range_m: f64,
    /// Forward speed per metre of distance left, 1/s.
    pub k_dist: f64,
    /// Turn rate per radian of bearing to the dot, 1/s.
    pub k_yaw: f64,
    /// Fastest forward speed, m/s.
    pub vx_max: f64,
    /// Fastest turn, rad/s.
    pub vyaw_max: f64,
    /// Added to the floor's height under the trunk, metres. Positive raises the floor, so dots
    /// project nearer. For when `robotctl laser-track` reports a distance that is consistently off.
    pub floor_offset_m: f64,
}

impl Default for LaserParams {
    fn default() -> Self {
        let detect = duck_ipc_proto::LaserDetectParams::default();
        Self {
            enabled: false,
            socket: PathBuf::from(duck_ipc_proto::socket::MEDIA),
            core_y: detect.core_y,
            core_min: detect.core_min,
            core_max: detect.core_max,
            v_min: detect.v_min,
            u_max: detect.u_max,
            min_red: detect.min_red,
            min_contrast: detect.min_contrast,
            search_hz: detect.search_hz,
            track_hz: detect.track_hz,
            head: true,
            walk: true,
            memory_ms: 1000,
            stop_m: 0.25,
            max_range_m: 2.5,
            k_dist: 1.0,
            k_yaw: 1.5,
            vx_max: 0.25,
            vyaw_max: 0.8,
            floor_offset_m: 0.0,
        }
    }
}

impl LaserParams {
    /// The half of this section `mediad` needs, as the wire carries it.
    pub fn detect(&self) -> duck_ipc_proto::LaserDetectParams {
        duck_ipc_proto::LaserDetectParams {
            core_y: self.core_y,
            core_min: self.core_min,
            core_max: self.core_max,
            v_min: self.v_min,
            u_max: self.u_max,
            min_red: self.min_red,
            min_contrast: self.min_contrast,
            search_hz: self.search_hz,
            track_hz: self.track_hz,
        }
    }

    fn check(&self) -> Option<(&'static str, &'static str)> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(self.search_hz) || self.search_hz > 30.0 {
            return Some(("search_hz", "must be above 0 and at most 30"));
        }
        if !positive(self.track_hz) || self.track_hz > 30.0 {
            return Some(("track_hz", "must be above 0 and at most 30"));
        }
        if self.core_min == 0 || self.core_max < self.core_min {
            return Some((
                "core_max",
                "must be at least core_min, and core_min at least 1",
            ));
        }
        if !(0.0..=1.0).contains(&self.min_red) {
            return Some(("min_red", "must be between 0 and 1"));
        }
        for (key, v) in [
            ("stop_m", self.stop_m),
            ("max_range_m", self.max_range_m),
            ("k_dist", self.k_dist),
            ("k_yaw", self.k_yaw),
            ("vx_max", self.vx_max),
            ("vyaw_max", self.vyaw_max),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Some((key, "must be zero or positive"));
            }
        }
        if !self.floor_offset_m.is_finite() || self.floor_offset_m.abs() > 0.2 {
            return Some(("floor_offset_m", "must be within ±0.2 m"));
        }
        None
    }
}

/// What the follower follows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FollowTarget {
    /// Whichever it finds first, duck or person — and then that one, until it is gone.
    #[default]
    Any,
    /// Other ducks only: with several ducks doing it, a line of them.
    Duck,
    /// People only.
    Person,
}

/// Every target, in the order an editor cycles them — and the strings the file uses.
pub const FOLLOW_TARGET_LABELS: &[&str] = &["any", "duck", "person"];

impl FollowTarget {
    /// The detectors this target needs `mediad` to run. **A person target runs the duck's too**:
    /// COCO's person class calls a distant duck a person, and the duck detector is what says
    /// which "people" are ducks (`[follow] duck_veto`).
    pub fn detectors(self) -> Vec<String> {
        match self {
            Self::Duck => vec!["duck".to_owned()],
            Self::Any | Self::Person => vec!["duck".to_owned(), "person".to_owned()],
        }
    }

    /// Whether a box with this label may be followed.
    pub fn accepts(self, label: &str) -> bool {
        match self {
            Self::Any => label == "duck" || label == "person",
            Self::Duck => label == "duck",
            Self::Person => label == "person",
        }
    }
}

/// `[follow]` — following another duck or a person (`robotd/src/follow.rs`).
///
/// Off by default, like every camera consumer: while it is on, `mediad` runs the detectors it
/// needs (`media.detect`) at `search_hz`, and at `track_hz` while something is in sight.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct FollowParams {
    /// Following is on from boot, and editing it switches following live.
    pub enabled: bool,
    /// `mediad`'s local socket, where `media.detect` is served.
    pub socket: PathBuf,
    /// What to follow: `any`, `duck` or `person`.
    pub target: FollowTarget,
    /// Point the head at it — the whole of following while the robot is not walking.
    pub head: bool,
    /// Walk after it.
    pub walk: bool,
    /// Looks per second while nothing is in sight.
    pub search_hz: f64,
    /// Looks per second while following.
    pub track_hz: f64,
    /// How long a target out of sight is still followed — and how long the follower stays locked
    /// on it rather than taking another — milliseconds.
    pub memory_ms: u64,
    /// How far a target may have moved between two looks and still be the same one, metres.
    /// Another duck or person farther than this from where the target was is somebody else.
    pub gate_m: f64,
    /// Distance kept from a duck, metres, trunk to its foot.
    pub duck_stop_m: f64,
    /// Distance kept from a person, metres, trunk to their feet.
    pub person_stop_m: f64,
    /// Ignore anything whose foot projects farther than this, metres.
    pub max_range_m: f64,
    /// A person box this much covered by a duck box is the duck, 0–1.
    pub duck_veto: f64,
    /// Forward speed per metre of distance left, 1/s.
    pub k_dist: f64,
    /// Turn rate per radian of bearing, 1/s.
    pub k_yaw: f64,
    /// Fastest forward speed, m/s.
    pub vx_max: f64,
    /// Fastest turn, rad/s.
    pub vyaw_max: f64,
    /// Added to the floor's height under the trunk, metres, as `[laser] floor_offset_m`.
    pub floor_offset_m: f64,
}

impl Default for FollowParams {
    fn default() -> Self {
        let detect = duck_ipc_proto::DetectParams::default();
        Self {
            enabled: false,
            socket: PathBuf::from(duck_ipc_proto::socket::MEDIA),
            target: FollowTarget::Any,
            head: true,
            walk: true,
            search_hz: detect.search_hz,
            track_hz: detect.track_hz,
            memory_ms: 1500,
            gate_m: 0.5,
            duck_stop_m: 0.20,
            person_stop_m: 0.30,
            max_range_m: 3.0,
            duck_veto: 0.5,
            k_dist: 1.0,
            k_yaw: 1.5,
            vx_max: 0.2,
            vyaw_max: 0.8,
            floor_offset_m: 0.0,
        }
    }
}

impl FollowParams {
    /// The half of this section `mediad` needs, as the wire carries it.
    pub fn detect(&self) -> duck_ipc_proto::DetectParams {
        duck_ipc_proto::DetectParams {
            detectors: self.target.detectors(),
            search_hz: self.search_hz,
            track_hz: self.track_hz,
        }
    }

    /// The distance to keep from a target with this label.
    pub fn stop_for(&self, label: &str) -> f64 {
        if label == "person" {
            self.person_stop_m
        } else {
            self.duck_stop_m
        }
    }

    fn check(&self) -> Option<(&'static str, &'static str)> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(self.search_hz) || self.search_hz > 15.0 {
            return Some(("search_hz", "must be above 0 and at most 15"));
        }
        if !positive(self.track_hz) || self.track_hz > 15.0 {
            return Some(("track_hz", "must be above 0 and at most 15"));
        }
        for (key, v) in [
            ("gate_m", self.gate_m),
            ("duck_stop_m", self.duck_stop_m),
            ("person_stop_m", self.person_stop_m),
            ("max_range_m", self.max_range_m),
            ("k_dist", self.k_dist),
            ("k_yaw", self.k_yaw),
            ("vx_max", self.vx_max),
            ("vyaw_max", self.vyaw_max),
        ] {
            if !positive(v) {
                return Some((key, "must be above 0"));
            }
        }
        if !(0.0..=1.0).contains(&self.duck_veto) {
            return Some(("duck_veto", "must be between 0 and 1"));
        }
        if !self.floor_offset_m.is_finite() {
            return Some(("floor_offset_m", "must be a number"));
        }
        None
    }
}

/// `[object]` — where the small object on the floor is (`robotd/src/object.rs`).
///
/// Nothing here switches it on: it runs while somebody asks (`robot.object`, `robotctl robot
/// object`) and stops by itself. While it runs, `mediad` runs the `object` detector for it
/// (`media.detect`) at `search_hz`, and at `track_hz` while one is in sight. Everything applies
/// live. `docs/design/object-position.md` says what each number is for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ObjectParams {
    /// `mediad`'s local socket, where `media.detect` is served.
    pub socket: PathBuf,
    /// Looks per second while nothing is in sight.
    pub search_hz: f64,
    /// Looks per second while an object is in sight.
    pub track_hz: f64,
    /// How tall the object is taken to be, metres. The box's bottom edge is projected onto the
    /// floor, its top edge onto the plane at this height, its sides at half of it.
    pub height_m: f64,
    /// The real camera looks this far to the LEFT of where the head model puts it, degrees.
    ///
    /// The default, [`FLEET_CAMERA_YAW_DEG`], is the family's: measured on production robots,
    /// not per unit. A value in the user layer overrides it for one robot
    /// (`docs/design/object-position.md` §6).
    pub camera_yaw_deg: f64,
    /// The real camera looks this far further DOWN than the head model puts it, degrees.
    pub camera_pitch_deg: f64,
    /// How old a frame already is when the detector starts on it, milliseconds: exposure,
    /// readout and the pipeline. The head and trunk pose used for a look are the ones from this
    /// long, plus the inference time, before the look arrived.
    pub latency_ms: u64,
    /// One standard deviation of what is not known about where the camera points, degrees —
    /// mount, neck backlash, calibration. What `sigma_m` is mostly made of.
    pub angle_sigma_deg: f64,
    /// How far from the estimate a box may land and still be the same object, metres (widened by
    /// the estimate's own uncertainty).
    pub gate_m: f64,
    /// How long an object out of sight is remembered, milliseconds.
    pub memory_ms: u64,
    /// The same within `close_m` of the trunk, where it goes under the beak and out of the
    /// picture exactly when the grasp needs it.
    pub close_memory_ms: u64,
    /// See `close_memory_ms`, metres.
    pub close_m: f64,
    /// Ignore a box that lands farther than this from the trunk, metres.
    pub max_range_m: f64,
    /// Added to the floor's height under the trunk, metres, as `[laser] floor_offset_m`.
    pub floor_offset_m: f64,
    /// Head mode `down`: the point of the floor looked at, metres ahead of the trunk.
    pub down_m: f64,
    /// Head mode `track` with nothing in sight: the point of the floor looked at, metres ahead.
    pub search_m: f64,
    /// An object at least this many times longer than wide, on the floor, is a long one: it
    /// has a direction (`robot.state.object.angle`), and the fetch stands so that it lies
    /// across the beak.
    pub long_min: f64,
}

impl Default for ObjectParams {
    fn default() -> Self {
        let detect = duck_ipc_proto::DetectParams::default();
        Self {
            socket: PathBuf::from(duck_ipc_proto::socket::MEDIA),
            search_hz: detect.search_hz,
            track_hz: detect.track_hz,
            height_m: 0.02,
            camera_yaw_deg: FLEET_CAMERA_YAW_DEG,
            camera_pitch_deg: 0.0,
            latency_ms: 60,
            angle_sigma_deg: 2.0,
            gate_m: 0.08,
            memory_ms: 2000,
            close_memory_ms: 30_000,
            close_m: 0.30,
            max_range_m: 1.0,
            floor_offset_m: 0.0,
            down_m: 0.10,
            search_m: 0.35,
            long_min: 2.0,
        }
    }
}

impl ObjectParams {
    /// The half of this section `mediad` needs, as the wire carries it.
    pub fn detect(&self) -> duck_ipc_proto::DetectParams {
        duck_ipc_proto::DetectParams {
            detectors: vec!["object".to_owned()],
            search_hz: self.search_hz,
            track_hz: self.track_hz,
        }
    }

    fn check(&self) -> Option<(&'static str, &'static str)> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(self.search_hz) || self.search_hz > 15.0 {
            return Some(("search_hz", "must be above 0 and at most 15"));
        }
        if !positive(self.track_hz) || self.track_hz > 15.0 {
            return Some(("track_hz", "must be above 0 and at most 15"));
        }
        for (key, v) in [
            ("angle_sigma_deg", self.angle_sigma_deg),
            ("gate_m", self.gate_m),
            ("close_m", self.close_m),
            ("max_range_m", self.max_range_m),
            ("down_m", self.down_m),
            ("search_m", self.search_m),
        ] {
            if !positive(v) {
                return Some((key, "must be above 0"));
            }
        }
        if !(0.0..=0.2).contains(&self.height_m) {
            return Some(("height_m", "must be between 0 and 0.2"));
        }
        for (key, v) in [
            ("camera_yaw_deg", self.camera_yaw_deg),
            ("camera_pitch_deg", self.camera_pitch_deg),
        ] {
            if !(-20.0..=20.0).contains(&v) {
                return Some((key, "must be between -20 and 20"));
            }
        }
        if self.latency_ms > 500 {
            return Some(("latency_ms", "must be at most 500"));
        }
        if !self.floor_offset_m.is_finite() {
            return Some(("floor_offset_m", "must be a number"));
        }
        None
    }
}

/// `[fetch]` — find the small object on the floor, walk to it on footsteps, pick it up
/// (`robotd/src/fetch.rs`, `docs/robot/fetch.md`).
///
/// Nothing here starts it: `robot.fetch` does (`robotctl robot fetch`). The section is read each
/// time one starts, so an edit applies to the next fetch without a restart.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct FetchParams {
    /// The grasp skill it triggers — a `[[policy.skill]]` entry that declares a command range.
    pub skill: String,
    /// Where the object should be when the grasp is triggered: metres ahead of the trunk origin
    /// and metres to its left. The middle of what the grasp reaches.
    pub aim_x_m: f64,
    pub aim_y_m: f64,
    /// How far from the aim the object may be, along x and along y, and the grasp still be
    /// triggered, metres. The box is cut to the range the skill declares besides.
    pub accept_x_m: f64,
    pub accept_y_m: f64,
    /// How many times it tries — find, walk, grasp, check — before giving up.
    pub max_tries: u32,
    /// How many corrective walks one try may take when the last look finds the object outside
    /// the box.
    pub max_corrections: u32,
    /// The longest single footstep goal of the approach, metres. FootstepNet plans up to 1 m.
    pub leg_m: f64,
    /// How long it looks for an object before giving up, milliseconds — head sweep and turns
    /// included.
    pub find_timeout_ms: u64,
    /// How far it turns in place when the head sweep found nothing, degrees. 0 never turns.
    pub turn_deg: f64,
    /// How long it stands after a walk before believing a look, milliseconds.
    pub settle_ms: u64,
    /// How long the last look waits for fresh sightings, milliseconds: the first half with the
    /// head tracking, the second with the head down.
    pub look_ms: u64,
    /// How many fresh sightings the last look needs.
    pub looks_min: u32,
    /// The estimate's uncertainty above which no grasp is triggered, metres.
    pub sigma_max_m: f64,
    /// With no fresh sighting at the last look, the remembered estimate is used when it was
    /// last seen less than this long ago, milliseconds (and is under `sigma_max_m`).
    pub remembered_max_ms: u64,
    /// While walking, a new footstep goal is sent when the object's estimate has moved the goal
    /// by more than this, metres.
    pub reaim_m: f64,
    /// How long the head is given to come inside the poses the grasp was trained to start from,
    /// milliseconds.
    pub ready_ms: u64,
    /// The longest a grasp may take before it is given up on, milliseconds.
    pub grasp_timeout_ms: u64,
    /// After the grasp, how long the beak and the floor are watched to decide, milliseconds.
    pub check_ms: u64,
    /// The beak's opening, degrees, at or above which it is holding something. An empty beak
    /// closes to about zero; this has to be checked on the robot.
    pub held_mouth_deg: f64,
    /// How far the robot steps back before another try, metres, after a grasp that missed:
    /// the grasp leaves it standing over where the object was, which the camera cannot see.
    /// 0 for no step back.
    pub retry_back_m: f64,
    /// How far from where it will stand the walk is handed from the walking policy to the
    /// footstep walk, metres. Farther than this the robot walks on its ordinary gait, steered
    /// by a twist read off the footstep plan; from here one short footstep goal places the
    /// feet. 0 walks the whole way on footsteps, in legs of `leg_m`.
    pub handover_m: f64,
    /// How many planned footsteps ahead the twist looks: the stance's displacement over that
    /// many steps of the plan, divided by their duration.
    pub lookahead_steps: u32,
    /// The duration of one planned step, seconds, that turns a planned displacement into a
    /// speed: the footstep policy's nominal step time.
    pub step_period_s: f64,
    /// The most the approach asks of the walking policy: forward and back (m/s), sideways
    /// (m/s) and turning (rad/s). Inside what it was trained on (0.4, 0.3, 1.0).
    pub drive_vx_max: f64,
    pub drive_vy_max: f64,
    pub drive_wz_max: f64,
    /// How fast that twist may change, m/s² (and four times that in rad/s² for the turn).
    pub drive_accel: f64,
    /// The object this far off the robot's heading, degrees, and it turns on the spot to face
    /// it before it walks.
    pub turn_first_deg: f64,
    /// A long object ([object] long_min) is stood at so that it lies across the beak, from
    /// whichever of its two sides is nearer. Off: every object is walked straight at.
    pub across: bool,
    /// At the last look, a long object lying more than this far from across the beak, degrees,
    /// is worth a corrective walk before the grasp.
    pub across_max_deg: f64,
    /// How far the soles stay from the object's footprint, metres: the standing place, the
    /// footsteps planned to it and the way the walking policy is steered there.
    pub clear_m: f64,
    /// The longest a whole fetch may take, milliseconds.
    pub timeout_ms: u64,
}

impl Default for FetchParams {
    fn default() -> Self {
        Self {
            skill: GRASP_SKILL.name.to_owned(),
            aim_x_m: 0.10,
            aim_y_m: 0.0,
            accept_x_m: 0.015,
            accept_y_m: 0.03,
            max_tries: 3,
            max_corrections: 3,
            leg_m: 0.6,
            find_timeout_ms: 30_000,
            turn_deg: 60.0,
            settle_ms: 700,
            look_ms: 2500,
            looks_min: 3,
            sigma_max_m: 0.015,
            remembered_max_ms: 6000,
            reaim_m: 0.03,
            ready_ms: 600,
            grasp_timeout_ms: 10_000,
            check_ms: 1500,
            held_mouth_deg: 6.0,
            retry_back_m: 0.10,
            handover_m: 0.28,
            lookahead_steps: 4,
            step_period_s: 0.25,
            drive_vx_max: 0.25,
            drive_vy_max: 0.10,
            drive_wz_max: 0.8,
            drive_accel: 0.5,
            turn_first_deg: 35.0,
            across: true,
            across_max_deg: 35.0,
            clear_m: 0.015,
            timeout_ms: 120_000,
        }
    }
}

impl FetchParams {
    fn check(&self) -> Option<(&'static str, &'static str)> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if self.skill.trim().is_empty() {
            return Some(("skill", "must name a skill"));
        }
        if !(self.aim_x_m.is_finite() && self.aim_y_m.is_finite()) {
            return Some(("aim_x_m", "and aim_y_m must be numbers"));
        }
        if !(0.02..=0.3).contains(&self.aim_x_m) || self.aim_y_m.abs() > 0.15 {
            return Some((
                "aim_x_m",
                "must be 0.02 to 0.3 and aim_y_m within 0.15: the beak reaches no farther",
            ));
        }
        for (key, v) in [
            ("accept_x_m", self.accept_x_m),
            ("accept_y_m", self.accept_y_m),
            ("sigma_max_m", self.sigma_max_m),
            ("reaim_m", self.reaim_m),
            ("held_mouth_deg", self.held_mouth_deg),
        ] {
            if !positive(v) {
                return Some((key, "must be above 0"));
            }
        }
        if !(0.0..=0.3).contains(&self.retry_back_m) {
            return Some(("retry_back_m", "must be between 0 and 0.3"));
        }
        if self.handover_m != 0.0 && !(0.15..=0.6).contains(&self.handover_m) {
            return Some(("handover_m", "must be 0, or between 0.15 and 0.6"));
        }
        if !(1..=10).contains(&self.lookahead_steps) {
            return Some(("lookahead_steps", "must be between 1 and 10"));
        }
        if !(0.15..=0.6).contains(&self.step_period_s) {
            return Some(("step_period_s", "must be between 0.15 and 0.6"));
        }
        if !(0.05..=0.4).contains(&self.drive_vx_max) {
            return Some(("drive_vx_max", "must be between 0.05 and 0.4"));
        }
        if !(0.0..=0.3).contains(&self.drive_vy_max) {
            return Some(("drive_vy_max", "must be between 0 and 0.3"));
        }
        if !(0.2..=1.0).contains(&self.drive_wz_max) {
            return Some(("drive_wz_max", "must be between 0.2 and 1.0"));
        }
        if !(0.1..=5.0).contains(&self.drive_accel) {
            return Some(("drive_accel", "must be between 0.1 and 5"));
        }
        if !(10.0..=90.0).contains(&self.turn_first_deg) {
            return Some(("turn_first_deg", "must be between 10 and 90"));
        }
        if !(5.0..=90.0).contains(&self.across_max_deg) {
            return Some(("across_max_deg", "must be between 5 and 90"));
        }
        if !(0.0..=0.05).contains(&self.clear_m) {
            return Some(("clear_m", "must be between 0 and 0.05"));
        }
        if !(0.1..=1.0).contains(&self.leg_m) {
            return Some(("leg_m", "must be 0.1 to 1: FootstepNet plans up to 1 m"));
        }
        if !self.turn_deg.is_finite() || self.turn_deg.abs() > 180.0 {
            return Some(("turn_deg", "must be within 180"));
        }
        if !(1..=10).contains(&self.max_tries) {
            return Some(("max_tries", "must be 1 to 10"));
        }
        if self.max_corrections > 10 {
            return Some(("max_corrections", "must be at most 10"));
        }
        if self.looks_min == 0 {
            return Some(("looks_min", "must be at least 1"));
        }
        for (key, v) in [
            ("find_timeout_ms", self.find_timeout_ms),
            ("look_ms", self.look_ms),
            ("grasp_timeout_ms", self.grasp_timeout_ms),
            ("check_ms", self.check_ms),
            ("timeout_ms", self.timeout_ms),
        ] {
            if v == 0 {
                return Some((key, "must be above 0"));
            }
        }
        None
    }
}

/// `[dock]` — find the charging dock by the tag on its deck, back up onto it, sit down
/// (`robotd/src/dock.rs`, `docs/robot/dock.md`).
///
/// Nothing here starts it: `robot.dock` does (`robotctl robot dock`). The section is read each
/// time one starts, so an edit applies to the next docking without a restart. Where the camera
/// really points and how late a frame is are the robot's, not the dock's: `[object]
/// camera_yaw_deg`, `camera_pitch_deg` and `latency_ms`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct DockParams {
    /// The tag's number in the AprilTag 36h11 family (OpenCV's `DICT_APRILTAG_36h11`).
    pub tag_id: u32,
    /// The side of the tag's black square, metres — measured on the print, which a printer scales.
    pub tag_size_m: f64,
    /// The tag's middle, metres ahead of where a docked robot's trunk is, the way that robot faces.
    /// The tag's printed top points the same way: towards the ramps.
    pub tag_ahead_m: f64,
    /// The small tag behind it, between the robot's feet as it backs up: what it knows its place
    /// by when its feet hide the big one. Its number, its side and how far ahead its middle is,
    /// the same way. A side of 0 is no small tag.
    pub near_tag_id: u32,
    pub near_tag_size_m: f64,
    pub near_tag_ahead_m: f64,
    /// How high the deck the tag lies on is above the floor, metres.
    pub deck_m: f64,
    /// Where the robot stands facing the dock to measure it, metres ahead of the docked trunk.
    pub stage_m: f64,
    /// Where it stands once turned round, before it backs up, metres ahead of the docked trunk.
    pub turn_m: f64,
    /// Where the middle of the feet goes before it sits, metres ahead of the docked trunk: sitting
    /// carries the trunk back by this much.
    pub stand_m: f64,
    /// And how far to the left of the docked trunk's middle line, metres; less than 0 is to the
    /// right. The sitting down leans to one side, and slides off the seat when the feet start
    /// from the middle: in simulation from 5 to 12 mm to the right ends up in the seat, and from
    /// the middle or the left does not.
    pub stand_left_m: f64,
    /// Where backing up the ramps stops to look, metres ahead of the docked trunk: just onto the
    /// deck. A foot that slips on a ramp's edge is a step the odometry does not see, so the last
    /// centimetres are walked by the tags.
    pub land_m: f64,
    /// How far from there the feet may be, along the dock and across it, and the robot still sit,
    /// metres.
    pub accept_x_m: f64,
    pub accept_y_m: f64,
    /// And how far its heading may be off, degrees.
    pub accept_yaw_deg: f64,
    /// How far from its place the trunk may end up after sitting, along the dock and across it,
    /// metres, before the robot stands up and tries again.
    pub seat_x_m: f64,
    pub seat_y_m: f64,
    /// How fast it backs up the ramps on its ordinary walking gait, m/s. 0 backs up on footsteps,
    /// which is also what takes over when the walking gait gets nowhere.
    pub back_speed: f64,
    /// How many times it may correct where it stands on the deck, per try.
    pub max_corrections: u32,
    /// How many times it tries — find, back up, sit — before giving up.
    pub max_tries: u32,
    /// How far it turns in place when looking round with the head found no tag, degrees. 0 never
    /// turns.
    pub turn_deg: f64,
    /// How long it looks for the tag before giving up, milliseconds.
    pub find_timeout_ms: u64,
    /// How long it stands after a walk before believing a look, milliseconds.
    pub settle_ms: u64,
    /// How long one measurement waits for its looks, milliseconds.
    pub look_ms: u64,
    /// How many looks one measurement is the middle of.
    pub looks_min: u32,
    /// How long sitting down is given, milliseconds.
    pub sit_ms: u64,
    /// The longest a whole docking may take, milliseconds.
    pub timeout_ms: u64,
}

impl Default for DockParams {
    fn default() -> Self {
        Self {
            tag_id: 42,
            tag_size_m: 0.056,
            tag_ahead_m: 0.122,
            near_tag_id: 43,
            near_tag_size_m: 0.020,
            near_tag_ahead_m: 0.068,
            deck_m: 0.0062,
            stage_m: 0.32,
            turn_m: 0.23,
            stand_m: 0.066,
            stand_left_m: -0.010,
            land_m: 0.125,
            accept_x_m: 0.012,
            accept_y_m: 0.005,
            accept_yaw_deg: 6.0,
            seat_x_m: 0.025,
            seat_y_m: 0.015,
            back_speed: 0.15,
            max_corrections: 6,
            max_tries: 5,
            turn_deg: 60.0,
            find_timeout_ms: 45_000,
            settle_ms: 700,
            look_ms: 4000,
            looks_min: 5,
            sit_ms: 4000,
            timeout_ms: 400_000,
        }
    }
}

impl DockParams {
    fn check(&self) -> Option<(&'static str, &'static str)> {
        let ranges: &[(&'static str, f64, f64, f64, &'static str)] = &[
            (
                "tag_size_m",
                self.tag_size_m,
                0.02,
                0.2,
                "must be between 0.02 and 0.2",
            ),
            (
                "tag_ahead_m",
                self.tag_ahead_m,
                0.0,
                0.5,
                "must be between 0 and 0.5",
            ),
            (
                "near_tag_size_m",
                self.near_tag_size_m,
                0.0,
                0.2,
                "must be between 0 and 0.2",
            ),
            (
                "near_tag_ahead_m",
                self.near_tag_ahead_m,
                0.0,
                0.5,
                "must be between 0 and 0.5",
            ),
            (
                "deck_m",
                self.deck_m,
                0.0,
                0.05,
                "must be between 0 and 0.05",
            ),
            (
                "stage_m",
                self.stage_m,
                0.25,
                0.6,
                "must be between 0.25 and 0.6",
            ),
            (
                "turn_m",
                self.turn_m,
                0.2,
                0.5,
                "must be between 0.2 and 0.5",
            ),
            (
                "stand_m",
                self.stand_m,
                0.0,
                0.15,
                "must be between 0 and 0.15",
            ),
            (
                "stand_left_m",
                self.stand_left_m,
                -0.03,
                0.03,
                "must be between -0.03 and 0.03",
            ),
            (
                "land_m",
                self.land_m,
                0.0,
                0.25,
                "must be between 0 and 0.25",
            ),
            (
                "accept_x_m",
                self.accept_x_m,
                0.002,
                0.05,
                "must be between 0.002 and 0.05",
            ),
            (
                "accept_y_m",
                self.accept_y_m,
                0.002,
                0.05,
                "must be between 0.002 and 0.05",
            ),
            (
                "accept_yaw_deg",
                self.accept_yaw_deg,
                1.0,
                30.0,
                "must be between 1 and 30",
            ),
            (
                "seat_x_m",
                self.seat_x_m,
                0.005,
                0.1,
                "must be between 0.005 and 0.1",
            ),
            (
                "seat_y_m",
                self.seat_y_m,
                0.005,
                0.1,
                "must be between 0.005 and 0.1",
            ),
            (
                "back_speed",
                self.back_speed,
                0.0,
                0.3,
                "must be between 0 and 0.3",
            ),
            (
                "max_corrections",
                f64::from(self.max_corrections),
                0.0,
                20.0,
                "must be between 0 and 20",
            ),
            (
                "max_tries",
                f64::from(self.max_tries),
                1.0,
                10.0,
                "must be between 1 and 10",
            ),
            (
                "turn_deg",
                self.turn_deg,
                -180.0,
                180.0,
                "must be between -180 and 180",
            ),
            (
                "find_timeout_ms",
                self.find_timeout_ms as f64,
                1000.0,
                600_000.0,
                "must be between 1000 and 600000",
            ),
            (
                "settle_ms",
                self.settle_ms as f64,
                0.0,
                5000.0,
                "must be between 0 and 5000",
            ),
            (
                "look_ms",
                self.look_ms as f64,
                500.0,
                30_000.0,
                "must be between 500 and 30000",
            ),
            (
                "looks_min",
                f64::from(self.looks_min),
                1.0,
                50.0,
                "must be between 1 and 50",
            ),
            (
                "sit_ms",
                self.sit_ms as f64,
                1000.0,
                20_000.0,
                "must be between 1000 and 20000",
            ),
            (
                "timeout_ms",
                self.timeout_ms as f64,
                10_000.0,
                3_600_000.0,
                "must be between 10000 and 3600000",
            ),
        ];
        for &(key, value, low, high, why) in ranges {
            if !(low..=high).contains(&value) {
                return Some((key, why));
            }
        }
        if self.turn_m > self.stage_m {
            return Some(("turn_m", "must not be farther out than stage_m"));
        }
        if self.land_m < self.stand_m || self.land_m > self.turn_m {
            return Some(("land_m", "must be between stand_m and turn_m"));
        }
        if self.stand_m >= self.tag_ahead_m {
            return Some((
                "stand_m",
                "must be less than tag_ahead_m: the robot stands behind the tag, or its feet \
                 hide it",
            ));
        }
        None
    }
}

/// `[soccer]` — autonomous soccer: find the purple ball, walk to it, kick it.
///
/// Soccer mode itself is switched with `robot.soccer` (an NFC `soccer_mode` tag, `robotctl
/// soccer`), never from here: it is a game somebody starts, not a boot state, so this section
/// holds only how autonomous soccer sees and moves. **Every key applies live**, for the laser's
/// reason — tuning it is many small edits with a robot on the floor.
///
/// What it does, in order: no ball known, it turns in place at `search_vyaw` (0 to stand still)
/// with the head on the idle look-around; a ball farther than `approach_m` is turned to in place
/// until within `align_rad`, then walked at; nearer, it picks the foot on the ball's side, turns to
/// aim that foot at it, and steps until the ball sits at (`kick_x_m`, ±`kick_y_m`) in front of
/// the trunk, within `tol_x_m`/`tol_y_m`, for `settle_ms`; then it kicks, waits `cooldown_ms`, and
/// looks again.
/// The ball's side: +y is left, and `kick_left` is the kick lined up with the ball at
/// +`kick_y_m` — a robot whose kicks are mirrored wants `kick_y_m` negative.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SoccerParams {
    /// `mediad`'s local socket, where `media.ball` is served.
    pub socket: PathBuf,
    /// Blue chroma (U / Cb) a ball pixel must reach, 0–255; 128 is grey.
    pub u_min: u8,
    /// Red chroma (V / Cr) a ball pixel must reach, 0–255; 128 is grey.
    pub v_min: u8,
    /// Luma a ball pixel must reach, 0–255.
    pub y_min: u8,
    /// Fewest 4×4-pixel grid cells that make a ball.
    pub min_cells: u32,
    /// How much of its bounding box the blob must fill, 0–1; a disc fills 0.79.
    pub min_fill: f64,
    /// Longest over shortest side of the blob's box, for a blob clear of the frame's edge.
    pub max_aspect: f64,
    /// Looks per second while nothing is in sight.
    pub search_hz: f64,
    /// Looks per second while following the ball.
    pub track_hz: f64,
    /// Point the head at the ball.
    pub head: bool,
    /// Walk to the ball. Off, the robot only looks — for tuning the detector on a robot that
    /// stays put.
    pub walk: bool,
    /// Kick once lined up. Off, it lines up and waits.
    pub kick: bool,
    /// The ball's radius, metres. Its centre is this far above the floor.
    pub ball_radius_m: f64,
    /// How long a ball out of sight is still walked to, milliseconds — long, because the last
    /// steps to it are taken with the ball under the beak, where the camera may not see it.
    pub memory_ms: u64,
    /// The same within `approach_m`, where the ball is under the beak and out of the picture for
    /// the last steps: long enough to line up and kick by odometry alone, milliseconds.
    pub close_memory_ms: u64,
    /// Ignore a ball projected farther than this, metres.
    pub max_range_m: f64,
    /// Added to the floor's height under the trunk, metres, as `[laser] floor_offset_m`.
    pub floor_offset_m: f64,
    /// Turn rate while no ball is known, rad/s; positive is left. 0 stands still.
    pub search_vyaw: f64,
    /// Nearer than this, metres, the robot stops walking at the ball and lines its foot up.
    pub approach_m: f64,
    /// How far off straight ahead the ball may be for the robot to walk, radians; past it the
    /// robot turns in place first. Walking stops again past twice this.
    pub align_rad: f64,
    /// Where the ball's centre should be for a kick: this far ahead of the trunk, metres.
    pub kick_x_m: f64,
    /// And this far to the side of it, metres — +y for `kick_left`, −y for `kick_right`.
    pub kick_y_m: f64,
    /// How far off `kick_x_m` still kicks, metres.
    pub tol_x_m: f64,
    /// How far off `kick_y_m` still kicks, metres.
    pub tol_y_m: f64,
    /// How long the ball must sit in the kick spot before the kick, milliseconds. Once in, it is
    /// left only past twice the tolerances.
    pub settle_ms: u64,
    /// Within twice the tolerances this long without getting into the spot, the robot has
    /// stalled short of it — the last centimetres ask for less speed than the gait walks — and
    /// kicks from there, milliseconds.
    pub stall_ms: u64,
    /// Lined up, how long to stand still with the head neutral before the kick, milliseconds.
    /// The kick network was trained from a robot standing still and looking ahead; started
    /// mid-step with the head pitched down at the ball, it barely moves.
    pub ready_ms: u64,
    /// After a kick, how long before looking for the ball again, milliseconds — the kick, and
    /// the ball rolling away.
    pub cooldown_ms: u64,
    /// Forward speed per metre to go, 1/s.
    pub k_x: f64,
    /// Sideways speed per metre to go while lining up, 1/s.
    pub k_y: f64,
    /// Turn rate per radian of bearing, 1/s.
    pub k_yaw: f64,
    /// Fastest forward speed, m/s.
    pub vx_max: f64,
    /// Fastest sideways speed while lining up, m/s.
    pub vy_max: f64,
    /// Fastest turn, rad/s.
    pub vyaw_max: f64,
}

impl Default for SoccerParams {
    fn default() -> Self {
        let detect = duck_ipc_proto::BallDetectParams::default();
        Self {
            socket: PathBuf::from(duck_ipc_proto::socket::MEDIA),
            u_min: detect.u_min,
            v_min: detect.v_min,
            y_min: detect.y_min,
            min_cells: detect.min_cells,
            min_fill: detect.min_fill,
            max_aspect: detect.max_aspect,
            search_hz: detect.search_hz,
            track_hz: detect.track_hz,
            head: true,
            walk: true,
            kick: true,
            ball_radius_m: 0.035,
            memory_ms: 3000,
            close_memory_ms: 10000,
            max_range_m: 3.0,
            floor_offset_m: 0.0,
            search_vyaw: 0.5,
            approach_m: 0.45,
            align_rad: 0.25,
            kick_x_m: 0.15,
            kick_y_m: 0.05,
            tol_x_m: 0.04,
            tol_y_m: 0.025,
            settle_ms: 300,
            stall_ms: 1500,
            ready_ms: 600,
            cooldown_ms: 2500,
            k_x: 1.2,
            k_y: 1.5,
            k_yaw: 1.5,
            vx_max: 0.2,
            vy_max: 0.1,
            vyaw_max: 0.8,
        }
    }
}

impl SoccerParams {
    /// The half of this section `mediad` needs, as the wire carries it.
    pub fn detect(&self) -> duck_ipc_proto::BallDetectParams {
        duck_ipc_proto::BallDetectParams {
            u_min: self.u_min,
            v_min: self.v_min,
            y_min: self.y_min,
            min_cells: self.min_cells,
            min_fill: self.min_fill,
            max_aspect: self.max_aspect,
            search_hz: self.search_hz,
            track_hz: self.track_hz,
        }
    }

    fn check(&self) -> Option<(&'static str, &'static str)> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !positive(self.search_hz) || self.search_hz > 30.0 {
            return Some(("search_hz", "must be above 0 and at most 30"));
        }
        if !positive(self.track_hz) || self.track_hz > 30.0 {
            return Some(("track_hz", "must be above 0 and at most 30"));
        }
        if self.min_cells == 0 {
            return Some(("min_cells", "must be at least 1"));
        }
        if !(self.min_fill.is_finite() && (0.0..=1.0).contains(&self.min_fill)) {
            return Some(("min_fill", "must be between 0 and 1"));
        }
        if !(self.max_aspect.is_finite() && self.max_aspect >= 1.0) {
            return Some(("max_aspect", "must be at least 1"));
        }
        if !positive(self.ball_radius_m) || self.ball_radius_m > 0.2 {
            return Some(("ball_radius_m", "must be above 0 and at most 0.2 m"));
        }
        for (key, v) in [
            ("max_range_m", self.max_range_m),
            ("approach_m", self.approach_m),
            ("align_rad", self.align_rad),
            ("kick_x_m", self.kick_x_m),
            ("tol_x_m", self.tol_x_m),
            ("tol_y_m", self.tol_y_m),
            ("k_x", self.k_x),
            ("k_y", self.k_y),
            ("k_yaw", self.k_yaw),
            ("vx_max", self.vx_max),
            ("vy_max", self.vy_max),
            ("vyaw_max", self.vyaw_max),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Some((key, "must be zero or positive"));
            }
        }
        if !self.kick_y_m.is_finite() || self.kick_y_m.abs() > 0.3 {
            return Some(("kick_y_m", "must be within ±0.3 m"));
        }
        if !self.search_vyaw.is_finite() || self.search_vyaw.abs() > 2.0 {
            return Some(("search_vyaw", "must be within ±2 rad/s"));
        }
        if !self.floor_offset_m.is_finite() || self.floor_offset_m.abs() > 0.2 {
            return Some(("floor_offset_m", "must be within ±0.2 m"));
        }
        None
    }
}

/// `[pickup]`: pause the policy while somebody holds the robot, resume when it is put down.
///
/// A classifier over the last second of what the loop already reads (`duck_control::pickup`,
/// `docs/design/robotd-design.md` §2.4.2). **On by default** since the v2 model held up on the
/// robot in every way it was handled (lifted by the body or the head, turned upside down, spun).
/// Turned off, nothing is loaded and nothing runs — the loop is exactly what it was.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PickupParams {
    /// Master switch.
    pub enabled: bool,
    /// The classifier. Absent means the release's copy; the literal `"none"` disables it.
    pub model: Option<PathBuf>,
    /// Pause once p(held) has stayed above this for 100 ms.
    pub pause_threshold: f32,
    /// Resume once p(held) has stayed below this for 80 ms (and the pause is 300 ms old).
    /// Higher resumes sooner after a put-down — which is what keeps a paused robot, holding a
    /// fixed pose, from tipping before the policy has it back — at the price of more false
    /// resumes in the hand.
    pub resume_threshold: f32,
}

impl Default for PickupParams {
    fn default() -> Self {
        Self {
            enabled: true,
            model: None,
            pause_threshold: 0.8,
            resume_threshold: 0.35,
        }
    }
}

impl PickupParams {
    /// The classifier path, or `None` when disabled with the `"none"` sentinel.
    pub fn model_resolved(&self) -> Option<PathBuf> {
        match &self.model {
            Some(p) if is_none_sentinel(p) => None,
            Some(p) => Some(p.clone()),
            None => Some(PathBuf::from(RELEASE_DIR).join("models/pickup_detector.onnx")),
        }
    }
}

impl ThereminParams {
    /// The hand-detection config these params describe.
    pub fn hand(&self) -> kinematics::hand::Config {
        kinematics::hand::Config {
            near_m: self.near_m,
            far_m: self.far_m,
            min_zones: self.min_zones,
            statuses: self.statuses.clone(),
            hold: std::time::Duration::from_millis(self.hold_ms),
            pick: kinematics::hand::Pick::LowPercentile,
        }
    }
}

/// `[head_imu]` — the IMU in the robot's head, served as `head_imu.stream`. Which chip, and
/// which daemon reads it, is the board's:
///
/// - **`zero3`**: the BMI088 on the HAT, read by `tofd` (it shares the HAT's I²C bus with the
///   ToF) with a Madgwick fusion on the CPU. Reading it at 100 Hz costs ~3.5–4.5% of a core on
///   an RK3566, and a bench that isolates the parts says none of it is fixable in the loop:
///   being woken a hundred times a second is 0.7 points of it, the fusion 0.3, and the rest is
///   the two I²C transactions a sample takes. So it is **off** unless asked for —
///   `docs/project/tof-on-demand.md` is the measurement and the reasoning.
/// - **`beta`**: an LSM6DSV16X on the face board's own bus, read by `robotd`. The chip fuses
///   orientation itself (SFLP) and batches gyro, accelerometer and quaternion into its FIFO,
///   so a burst of several samples is one transaction and there is no fusion on the CPU. That
///   removes what made the BMI088 expensive, so it is **on** unless switched off.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct HeadImuParams {
    /// Read the head IMU at all. Absent means the board's default ([`Self::enabled_on`]):
    /// off on `zero3`, on on `beta`. `tofd --imu` overrides it for a session on `zero3`.
    pub enabled: Option<bool>,
}

impl HeadImuParams {
    /// Whether the head IMU is read on `board`: the file's word if it has one, otherwise the
    /// board's default — off for the BMI088 a `zero3` reads on the CPU, on for the `beta`'s
    /// self-fusing LSM6DSV16X.
    pub fn enabled_on(&self, board: board::Board) -> bool {
        self.enabled.unwrap_or(board.is_beta_main_board())
    }

    /// The daemon that reads the head IMU on `board`, and so the one to restart when this
    /// section changes.
    pub fn reader(board: board::Board) -> &'static str {
        if board.is_beta_main_board() {
            "robotd"
        } else {
            "tofd"
        }
    }
}

/// `[map]` — `mapd`, the onboard map and where the robot is in it.
///
/// `mapd` builds the map from the same two streams any client can subscribe to — `robot.state`
/// and `tof.frame` — and keeps it across reboots. It maps only where the robot **stops**: a stop
/// is a few seconds of frames from one place, voted into one rigid view, and the views are what
/// the map is made of. A robot that never stops never maps, and that is by design.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct MapParams {
    /// Build the map at all. Off, `mapd` answers `map.status` with why and subscribes to nothing.
    ///
    /// **Off by default** until it has been measured on a board: its standing cost is parsing the
    /// state stream at `state_hz`, and nobody has watched that on an A55 yet.
    pub enabled: bool,
    /// Where the map is kept, across updates and reboots.
    pub path: PathBuf,
    /// Seconds between saves while the map is changing. It is also saved on shutdown; this
    /// bounds what a power cut loses.
    pub autosave_s: u64,
    /// The state stream's rate, Hz. Poses are interpolated between samples, so this is a trade of
    /// CPU for nothing much below 25: the mapper's own work is a few milliseconds per stop.
    pub state_hz: u32,
    /// How long before its stamp a depth frame's light was collected, milliseconds — the stamp is
    /// taken when the frame is read. A wrong value smears walls while the head turns.
    pub tof_latency_ms: f64,
}

impl Default for MapParams {
    fn default() -> Self {
        Self {
            enabled: false,
            path: PathBuf::from("/var/lib/mapd/map.json"),
            autosave_s: 60,
            state_hz: 25,
            tof_latency_ms: 60.0,
        }
    }
}

#[cfg(test)]
mod head_imu_tests {
    use super::*;
    use board::Board;

    /// Off on `zero3`, where reading the BMI088 costs ~4% of a core on the CPU; on on `beta`,
    /// where the chip fuses and batches itself. An explicit word in the file wins on both.
    #[test]
    fn the_default_is_the_boards_and_the_file_wins() {
        let unset = HeadImuParams::default();
        assert!(!unset.enabled_on(Board::Zero3));
        assert!(unset.enabled_on(Board::Beta));
        assert!(unset.enabled_on(Board::FaceBoardV1));
        let off = HeadImuParams {
            enabled: Some(false),
        };
        assert!(!off.enabled_on(Board::Beta));
        let on = HeadImuParams {
            enabled: Some(true),
        };
        assert!(on.enabled_on(Board::Zero3));
    }

    #[test]
    fn each_board_names_the_daemon_that_reads_it() {
        assert_eq!(HeadImuParams::reader(Board::Zero3), "tofd");
        assert_eq!(HeadImuParams::reader(Board::Beta), "robotd");
        assert_eq!(HeadImuParams::reader(Board::FaceBoardV1), "robotd");
    }
}

/// `[audio]` — the voice and the microphone. All optional equipment: a robot without a
/// codec (or a bank) walks identically and stays quiet, so nothing here reaches a health
/// verdict.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct AudioParams {
    /// Master switch: no sounds, no mic worker.
    pub enabled: bool,
    /// ALSA playback device — the TLV320AIC3104 codec. When it names a card this board does
    /// not have, [`AudioParams::resolve_devices`] falls back to ALSA's `default`.
    pub device: String,
    /// Where the per-robot voice bank lives. The release's postinstall renders it there
    /// (`sounds ensure-bank`), seeded from the SoC serial.
    pub bank: PathBuf,
    /// Quack once as the control loop comes up. On by default because on a headless board
    /// it is the audible "robotd is running"; off for anyone who restarts the daemon all
    /// day and would rather it did so quietly.
    pub greet: bool,
    /// Listen for petting on the onboard mic and coo about it. Absent means **off**: the
    /// per-mode resolution the prototype shipped (on for walking) cooed at every incidental
    /// head scratch, which wore thin fast. Set `true` to opt in.
    pub pet_detect: Option<bool>,
    /// The petting classifier. Absent means the release's copy; the literal `"none"`
    /// disables it outright.
    pub pet_model: Option<PathBuf>,
    /// Probability above which petting starts, and below which it ends (hysteresis).
    pub pet_enter_threshold: f32,
    pub pet_exit_threshold: f32,
    /// Speaker level, percent: 100 is the codec's full digital level, 0 mutes the speaker.
    /// `robotd` writes it to the mixer at startup, and `robotctl configure` writes it as its
    /// slider moves ([`set_speaker_volume`]), on the AIC3104 or the RK809 ([`SpeakerCodec`]).
    pub volume: u8,
}

impl Default for AudioParams {
    fn default() -> Self {
        Self {
            enabled: true,
            device: "plughw:aic3104".to_owned(),
            bank: PathBuf::from("/var/lib/robot/sounds"),
            greet: true,
            pet_detect: None,
            pet_model: None,
            pet_enter_threshold: 0.95,
            pet_exit_threshold: 0.85,
            volume: 100,
        }
    }
}

impl AudioParams {
    /// Whether the mic worker runs, resolved against the drive mode.
    pub fn pet_detect_resolved(&self, _mode: Mode) -> bool {
        // Off unless asked for, in either mode. It used to resolve per mode as the prototype's
        // launcher did (on for walking, off for the roller) — and cooing at every incidental
        // head scratch turned out to be more annoying than charming in daily use. The mode is
        // still passed so flipping this back is a one-line change, not a signature change.
        self.pet_detect.unwrap_or(false)
    }

    /// The capture PCM for the mic worker: the playback device with subdevice 0. Only
    /// appended when the operator has not already spelled a subdevice out — `plughw:aic3104`
    /// in `robotd.toml` is the default and needs it, but the equally natural full spec
    /// `plughw:aic3104,0` would otherwise become `plughw:aic3104,0,0`, which no card
    /// answers to. That lands the worker in its restart loop for the life of the daemon.
    pub fn capture_device(&self) -> String {
        if self.device.contains(',') {
            self.device.clone()
        } else {
            format!("{},0", self.device)
        }
    }

    /// The playback and capture devices to use on a board whose ALSA cards are `cards` (the
    /// ids in `/proc/asound/cards`, see [`alsa_card_ids`]).
    ///
    /// The configured device, unless it names a card that is not there — then ALSA's
    /// `default` for both. The default device names the Zero 3W's HAT codec (`aic3104`), and a
    /// board without it used to be silent and deaf with nothing in the journal above debug,
    /// even when it has a perfectly good codec of its own. With the fallback, a board routes
    /// `default` through its own ALSA configuration — the beta board's image points it at its
    /// RK809 for playback and its face-board microphone for capture, two different cards,
    /// which is why capture falls back to `default` too rather than to `default,0`.
    ///
    /// A device that names no card (`default`, a PCM from an asound.conf, a numeric card) is
    /// used as written: there is nothing to check it against.
    pub fn resolve_devices(&self, cards: &[String]) -> ResolvedAudio {
        match named_card(&self.device) {
            Some(card) if !cards.iter().any(|c| c == card) => ResolvedAudio {
                playback: "default".to_owned(),
                capture: "default".to_owned(),
                missing_card: Some(card.to_owned()),
            },
            _ => ResolvedAudio {
                playback: self.device.clone(),
                capture: self.capture_device(),
                missing_card: None,
            },
        }
    }

    /// Where [`Self::volume`] is written on a board whose ALSA cards are `cards`: the card the
    /// configured device names when the board has it, and otherwise — the same fallback
    /// [`Self::resolve_devices`] takes to ALSA's `default` — the board's own codec, the first
    /// card that is one [`SpeakerCodec`] knows. `None` for a codec it does not know.
    pub fn speaker_mixer(&self, cards: &[String]) -> Option<SpeakerMixer> {
        let mixer = |card: &str| {
            SpeakerCodec::of_card(card).map(|codec| SpeakerMixer {
                card: card.to_owned(),
                codec,
            })
        };
        match named_card(&self.device) {
            Some(card) if cards.iter().any(|c| c == card) => mixer(card),
            _ => cards.iter().find_map(|card| mixer(card)),
        }
    }

    /// The classifier path, or `None` when disabled with the `"none"` sentinel.
    pub fn pet_model_resolved(&self) -> Option<PathBuf> {
        match &self.pet_model {
            Some(p) if is_none_sentinel(p) => None,
            Some(p) => Some(p.clone()),
            None => Some(PathBuf::from(RELEASE_DIR).join("models/pet_detect.onnx")),
        }
    }
}

/// `[emotions]` — the robot's own emotions, `<name>.json` keyframes and `<name>.wav` beside them,
/// read once at startup on top of the set the release ships (`emotions/` in [`RELEASE_DIR`]): a
/// file here adds one or replaces the shipped one of the same name. A directory that is not there
/// is a robot with only the shipped set.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct EmotionsParams {
    pub dir: PathBuf,
}

impl Default for EmotionsParams {
    fn default() -> Self {
        Self {
            dir: PathBuf::from("/var/lib/robot/emotions"),
        }
    }
}

/// Which drive configuration this robot runs. One robot, two personalities: legs, or the
/// roller. They differ in policies *and* tuning, so the mode is one switch here rather than
/// six paths an operator has to keep consistent — the prototype's launcher kept two whole
/// command lines for the same reason. Switching is an edit plus `systemctl restart robotd`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    #[default]
    Walk,
    Roller,
}

impl Mode {
    pub fn as_str(self) -> &'static str {
        match self {
            Mode::Walk => "walk",
            Mode::Roller => "roller",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PolicyParams {
    /// Whether to load a policy at all.
    ///
    /// False means slice 1's behaviour: run the loop, hold the pose, stay healthy. That is a
    /// legitimate configuration — it is the safest thing to be doing while hammering
    /// install/rollback cycles at a bench — and it is distinct from a policy that was wanted
    /// and could not be loaded, which is unhealthy.
    pub enabled: bool,
    /// `walk` (default) or `roller`. Changes which policies load *and* the tuning defaults
    /// below — every unset field resolves per mode, so a roller robot needs one line.
    pub mode: Mode,
    /// Policy paths. Absent means the mode's default inside the release directory, so a
    /// normal update ships them; point one elsewhere to try a build without cutting a
    /// release. The literal `"none"` disables a slot outright — the prototype's convention.
    pub walk: Option<PathBuf>,
    /// Standing policy. Without one the walking policy runs at every velocity.
    pub stand: Option<PathBuf>,
    /// Commanded sit↔stand (posture flag in the twist `vx` slot). Sit toggle and the shutdown
    /// sit both need it.
    pub sitstand: Option<PathBuf>,
    /// Phase-scripted ground pick. In roller mode this slot holds the crouch.
    pub ground_pick: Option<PathBuf>,
    pub kick_left: Option<PathBuf>,
    pub kick_right: Option<PathBuf>,
    /// Episodic forward roll. Ships by default in both modes, as the prototype now does.
    pub roulade: Option<PathBuf>,
    /// Scales raw policy output into a joint offset. Absent resolves per mode: 0.9 walking
    /// (the prototype's alpha default), 0.8 roller.
    pub action_scale: Option<f64>,
    pub standing_action_scale: f64,
    /// Standing runs softer, at this fraction of `gain`.
    pub standing_gain_ratio: f64,
    /// Position P gain while running.
    pub gain: u16,
    /// First-order low-pass on the head joint targets, `1.0` = pass-through. Default 0.5
    /// in both modes — the value the alpha policies are *trained* with, so it must match
    /// or transfer degrades. (The roller preset used to ship it off; the prototype rebased
    /// its roller line on the alpha defaults, and this follows.)
    pub head_lowpass: Option<f64>,
    /// Same, for the ten leg joints. Walking default 0.7.
    pub legs_lowpass: Option<f64>,
    /// Walk on planned footsteps: `robot.footstepGoal` (`robotctl robot goto`) and
    /// `robot.footsteps`. On by default. On, `robotd` loads the footstep policy and its planner —
    /// [`FOOTSTEPS_REPO`]'s two files in the library, which `updaterd` keeps there, unless
    /// `footsteps` / `footstep_planner` name others — and walks without them, saying so, when they
    /// are not there yet; it loads them when they arrive. Walk mode only.
    pub footstep_control: bool,
    /// The footstep policy file. Unset is [`FOOTSTEPS_REPO`]'s, in the library.
    pub footsteps: Option<PathBuf>,
    /// The FootstepNet planner file. Unset is [`FOOTSTEPS_REPO`]'s, in the library.
    pub footstep_planner: Option<PathBuf>,
    /// The footstep policy's output scale. Unset is 1.0, whatever `action_scale` says: the
    /// policy is trained to be applied whole, and scaled down it lands every step short.
    pub footsteps_action_scale: Option<f64>,
    /// Low-pass on the leg targets while the footstep policy drives, `1.0` = pass-through. Unset
    /// is pass-through, whatever `legs_lowpass` says: the policy is trained on unfiltered actions.
    pub footsteps_legs_lowpass: Option<f64>,
    /// Choose the support foot of a footstep walk against the floor, as the robot last stood on
    /// it, instead of the IMU's vertical: an IMU mounted a few degrees off otherwise hides the
    /// first steps. `false` is the plain rule. No other policy is concerned.
    pub footsteps_level_feet: bool,
    /// One ground-pick cycle, seconds. The move ends at the set's `end_phase` (70% of the
    /// cycle, as the prototype does). Absent resolves from the installed set's phase-encoded
    /// entry for this mode, else 4.0 walking, 3.0 roller (the crouch).
    pub ground_pick_period: Option<f64>,
    /// Action scale while the ground pick runs. Absent: the set's entry, else 1.0 walking,
    /// 0.8 roller.
    pub ground_pick_action_scale: Option<f64>,
    /// Gain multiplier while the ground pick runs.
    pub ground_pick_gain_ratio: f64,
    /// How fast the smoothed twist may change, per axis: m/s² forward/back and sideways, rad/s²
    /// in yaw. Applied after `[control] cmd_alpha`, so a small stick move is the EMA it always
    /// was and only a large one — full forward to full back — becomes a ramp at this slope. An
    /// EMA alone moves fastest exactly then, its rate being proportional to the jump.
    ///
    /// Absent resolves per mode: no limit walking; the roller limits `vx` to 1.0 and leaves
    /// `vy` and `vyaw` free. `0` is no limit.
    pub accel_vx: Option<f64>,
    pub accel_vy: Option<f64>,
    pub accel_vyaw: Option<f64>,
    /// The one-shot skills this robot has, in priority order.
    ///
    /// Empty means the built-in three — kicks and roulade, with the numbers they have always
    /// had — so a board that updates onto this keeps working with nothing written. An entry
    /// merges by name: naming `roulade` changes that one, naming anything else adds a skill.
    /// The file stays a list of decisions rather than a copy of the defaults, which is what
    /// `robotctl configure` promises about every other key here.
    #[serde(default, rename = "skill", skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<SkillDef>,
    /// Scale actions with battery voltage: effective scale × (nominal / measured). The
    /// servos' effective kP tracks their supply, so this holds the robot's response steady
    /// as the pack sags. On by default since 2026-09-14 (the prototype ran without it).
    pub voltage_adapt: bool,
    /// Reference voltage for `voltage_adapt` — the supply the gains were identified at.
    pub nominal_voltage: f64,
    /// Whether `policy.fetch` may download a policy from a Hub repo outside `pollen-robotics`.
    ///
    /// Off by default: a robot out of the box only fetches networks we published. It gates the
    /// download and nothing else — a slot already pointing at a community policy keeps running
    /// when this is turned off, so flipping it can never change what a robot does at its next
    /// start. `robotd` does not read it; `updaterd` does, before every fetch
    /// ([`Self::community_allowed`]). `docs/design/policy-channel-design.md` §9.2.
    pub allow_community: bool,
}

/// The literal that disables an optional policy slot, per the prototype's `--x-policy None`.
///
/// Public because three places need to agree on it: this crate resolving config, `robotctl`
/// accepting `policy load <slot> none`, and `robotd` recognising it on the wire. A second spelling
/// of it somewhere would be a slot that looks disabled in a file and is not.
pub fn is_none_sentinel(path: &std::path::Path) -> bool {
    path.as_os_str().eq_ignore_ascii_case("none")
}

/// A one-shot skill: a network, how long it drives, and what it changes while it does.
///
/// **The thing this replaces was three hardcoded arms that differed in four numbers.** Kicks and
/// roulade wrote the same all-zero command into the same kind of window; they differed in
/// duration, action scale, gain ratio, and whether holding the button chained another. A
/// community policy like `polite-bow` — zero command, four seconds, selecting it is the trigger —
/// is a fifth set of the same four numbers, and could not be added without a daemon release.
///
/// Deliberately *only* the zero-command family. `walk` and `stand` are the fallback pair chosen
/// by command magnitude, `sitstand` is latched and driven internally by the shutdown sit, and `ground_pick` writes a scripted phase rather than a constant. Those stay
/// where they are until something needs them not to; see `docs/ideas/policy-moves.md`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SkillDef {
    /// What a client asks for — `robot.do {skill: "roulade"}` — and what a pad button binds to.
    pub name: String,

    /// The `.onnx`. Absent means this robot's own copy, by convention `<name>.onnx` in the
    /// policy directory, so a built-in needs no path and a fetched one carries the path
    /// `robotctl policy load` wrote.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<PathBuf>,

    /// Seconds the network drives before handing back to walk or stand — or, when `unwind_s`
    /// is set, before it starts coming back.
    pub duration: f64,

    /// The twist this skill's network is fed while it runs.
    ///
    /// Zeros for most of them, which is what a policy trained with `zero_command_padding`
    /// expects and what made kicks, roulade and `polite-bow` the same arm. A non-zero constant
    /// is how a policy with its own command encoding becomes a one-shot: the published flamingo
    /// reads `[flag, side, 0]`, so `[1, 1, 0]` is "lift the left leg".
    ///
    /// Head and body stay zeroed either way. Every one-shot published so far declares them
    /// unused, and a skill that wanted them live would be a different shape than this.
    ///
    /// **The default, not the only value**: `robot.do` may carry a `command` that replaces this
    /// for one run, which is how a policy reading its twist as a place is aimed. A pad button
    /// never does, so this is always what a press runs on.
    #[serde(default)]
    pub command: [f64; 3],

    /// The least a `robot.do` `command` may be on each axis, with `command_max` the most. Both
    /// or neither.
    ///
    /// **Absent — every skill before these existed — is a skill that takes no `robot.do`
    /// command at all.** A kick or the roulade was trained on one constant, and a twist it never
    /// saw is not something to find out about on the robot; a skill says what it can be asked by
    /// saying its range, and until it does it runs on `command` above and nothing else.
    ///
    /// **A request outside the range is refused, not clamped.** The twist of a policy that reads
    /// it as a place is where the thing is, and a detector that is 40 cm off should not produce
    /// a grasp at the edge of what the policy can reach; the object grasp falls over on a place
    /// a metre ahead. An axis the policy never saw anything on but one value — its third — has
    /// that value as both bounds.
    ///
    /// Only what a request gives is checked. `command` above is this file's own choice and runs
    /// as written, though one outside its own range is named in the journal at startup. See
    /// [`Self::command_range`] for what a malformed pair does.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub command_min: Option<[f64; 3]>,

    /// See `command_min`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub command_max: Option<[f64; 3]>,

    /// The twist fed for `unwind_s` after the window, before handing back.
    ///
    /// **This is what lets a policy with no ending of its own be a one-shot.** An episodic
    /// policy returns itself to a safe pose — `polite-bow` is standing again after its four
    /// seconds — so handing straight back to walk is fine. A perpetual one does not: it holds
    /// until told otherwise, and handing back mid-hold gives walk a robot balanced on one foot.
    /// Driving the idle command for a moment first is the daemon supplying the ending the policy
    /// does not have, which is exactly what the sit toggle already does on its way up.
    #[serde(default)]
    pub unwind: [f64; 3],

    /// Seconds spent on `unwind` before handing back. Zero — the default — means the policy ends
    /// itself and the window simply expires.
    #[serde(default)]
    pub unwind_s: f64,

    /// Whether a request arriving while it runs starts another when this one finishes — how a
    /// client maps "the button is held" onto a one-shot. Roulade does; a kick does not.
    #[serde(default)]
    pub chain: bool,

    /// The pose it starts from, and so the only pose it may be started in. **Standing unless
    /// said otherwise** — every skill before this field existed was one, and is still.
    ///
    /// See [`EntryPose`]. Written only when seated, so a table of standing skills reads as it
    /// always did.
    #[serde(default, skip_serializing_if = "EntryPose::is_standing")]
    pub entry_pose: EntryPose,

    /// What this skill changes about the robot while it runs, and only while it runs.
    #[serde(default)]
    pub params: SkillOverrides,
}

/// The pose a skill starts from — what its network was trained from — and so the only pose the
/// robot will start it in.
///
/// **A network handed a pose it was never trained from is the failure this guards against**, in
/// both directions. A kick or a roll from the seat throws the robot over, and a pad button pressed
/// by accident while the duck sits is how that used to happen. A policy trained *from* the seat —
/// the MicroDock's scoot, which shuffles on its seat from the pose `alpha_sitstand` sits in — has
/// the mirror problem: on a standing robot it is the one with no idea where it is.
///
/// A seated skill hands back to the seat: when its window ends the sitstand network holds the
/// seat again, and standing up is still the sit toggle's. A standing one hands back to the gait,
/// as every skill always has.
///
/// The manifest's `entry_pose` says which ([`EntryPose::from_manifest`]); absent is standing, so
/// nothing published before the field existed changes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum EntryPose {
    #[default]
    Standing,
    Seated,
}

impl EntryPose {
    pub fn is_standing(&self) -> bool {
        *self == EntryPose::Standing
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            EntryPose::Standing => "standing",
            EntryPose::Seated => "seated",
        }
    }

    /// A manifest's `entry_pose`, or `None` when it is not one of the two words.
    ///
    /// `"sitting"` is taken for seated because it is what people write. Anything else — prose
    /// such as "standing, feet together" included — is not a claim this can act on, and the
    /// caller treats it as absent and says so; a sentence is for a person, and the guard it
    /// would switch off is not something to infer from one.
    pub fn from_manifest(value: &str) -> Option<EntryPose> {
        match value.trim().to_ascii_lowercase().as_str() {
            "standing" => Some(EntryPose::Standing),
            "seated" | "sitting" => Some(EntryPose::Seated),
            _ => None,
        }
    }
}

/// Lenient, because this is read from `robotd.toml` and an official set's manifest: a value this
/// build does not know is standing — the default, and the pose every skill had before the field —
/// never a file refused over it.
impl<'de> Deserialize<'de> for EntryPose {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let value = String::deserialize(d)?;
        Ok(EntryPose::from_manifest(&value).unwrap_or_else(|| {
            tracing::warn!(entry_pose = %value, "unknown entry_pose; taken as standing");
            EntryPose::Standing
        }))
    }
}

/// Parameters a skill changes for its duration, restored when it ends.
///
/// **Raw parameter names, not a vocabulary of our own.** `cmd_alpha` rather than an invented
/// `smoothing = "off"`: one set of names for a person to learn, and `robotctl configure` already
/// documents every one of them.
///
/// **No fall-gate override here either, and for a sharper reason: a running skill already has
/// the fall reflex switched off.** The limp-fall predictor is only consulted while the
/// controller is not `busy()`, and any active skill makes it busy — so a move that leans past
/// the gate cannot trip it, and a field to raise the gate would have been decoration. What that
/// *does* mean is that the reflex is off for the whole of a skill, which was uncontroversial for
/// a half-second kick and is worth a second look for anything long.
///
/// **No `cmd_alpha` here, and its absence is the point.** Smoothing is applied to the *client's*
/// command on its way in, and a skill never reads that: the loop builds a fresh command block
/// from `command` or `unwind` and feeds it straight to the network. So a skill's twist is
/// unsmoothed by construction — which is exactly what a policy reading a flag rather than a
/// velocity needs, and the reason driving one through `robot.move` into the walk slot needed
/// `cmd_alpha = 1.0` set globally and remembered afterwards.
///
/// **A named set rather than "any key".** A skill that could widen a joint limit or lengthen the
/// deadman would be reaching past the layer that makes a stranger's policy safe to try at all —
/// which is the entire argument for allowing one on the robot. Everything here is tuning or a
/// threshold that a *move* legitimately owns for its own duration.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SkillOverrides {
    /// Scales raw policy output into a joint offset, as `[policy] action_scale` does.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub action_scale: Option<f64>,

    /// Multiplier on the running gain, so a move can be softer or stiffer than the gait.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gain_ratio: Option<f64>,
}

/// The range a skill's trigger-time command must lie in, inclusive on every axis — a
/// [`SkillDef`]'s `command_min` and `command_max`, checked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommandRange {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl CommandRange {
    /// The names a refusal gives the three slots: what they are in the twist, since what they
    /// mean is the policy's own business.
    pub const AXES: [&'static str; 3] = ["x", "y", "z"];

    /// A range from its two ends, or why they are not one: finite, and `min <= max` on every
    /// axis.
    pub fn new(min: [f64; 3], max: [f64; 3]) -> Result<Self, String> {
        for axis in 0..3 {
            let (lo, hi) = (min[axis], max[axis]);
            if !(lo.is_finite() && hi.is_finite()) {
                return Err(format!(
                    "the command range is not finite on {}: {lo} to {hi}",
                    Self::AXES[axis]
                ));
            }
            if lo > hi {
                return Err(format!(
                    "the command range is empty on {}: min {lo} is above max {hi}",
                    Self::AXES[axis]
                ));
            }
        }
        Ok(Self { min, max })
    }

    /// Why `command` is outside the range, naming the first axis that is, its value and what it
    /// may be — or `None` when it is inside. The bounds themselves are inside.
    pub fn refusal(&self, command: [f64; 3]) -> Option<String> {
        (0..3).find_map(|axis| {
            let (value, lo, hi) = (command[axis], self.min[axis], self.max[axis]);
            // Written so that a NaN is outside, whatever the caller checked first.
            (!(value >= lo && value <= hi)).then(|| {
                if lo == hi {
                    format!(
                        "command {} is {value}, and must be exactly {lo}",
                        Self::AXES[axis]
                    )
                } else {
                    format!(
                        "command {} is {value}, outside the allowed {lo} to {hi}",
                        Self::AXES[axis]
                    )
                }
            })
        })
    }
}

/// [`SkillDef::command_refusal`] for a range already read from the definition — what a caller
/// holding only [`SkillDef::command_range`]'s answer asks.
///
/// Refused when the numbers are not finite, when the skill gives no range (it then takes no
/// command), when its range is malformed, and when the command is outside it.
pub fn command_refusal(
    range: &Result<Option<CommandRange>, String>,
    command: [f64; 3],
) -> Option<String> {
    if !command.iter().all(|v| v.is_finite()) {
        return Some(format!("command {command:?} is not three finite numbers"));
    }
    match range {
        Ok(Some(range)) => range.refusal(command),
        Ok(None) => Some(
            "it declares no command range, so it takes no command: give it one with \
             `robotctl policy add ... --command-min X,Y,Z --command-max X,Y,Z`"
                .to_owned(),
        ),
        Err(reason) => Some(format!(
            "it takes no command until its config entry is fixed: {reason}"
        )),
    }
}

impl SkillDef {
    /// The range a `robot.do` `command` must lie in: `Ok(None)` when the entry gives none.
    ///
    /// `Ok(None)` is not "anything goes": a skill with no range takes no command, see
    /// [`Self::command_refusal`].
    ///
    /// `Err` is an entry that gives half a range or an impossible one, with why. **That is not a
    /// reason to refuse the file** — a `robotd` that will not start over a skill nobody pressed
    /// is the worse failure — so it fails closed where it matters instead: the caller refuses
    /// every trigger-time command for this skill until the entry is fixed, and the skill still
    /// runs on its stored constant.
    pub fn command_range(&self) -> Result<Option<CommandRange>, String> {
        match (self.command_min, self.command_max) {
            (None, None) => Ok(None),
            (Some(min), Some(max)) => CommandRange::new(min, max).map(Some),
            (Some(_), None) => Err("it has a command_min and no command_max".to_owned()),
            (None, Some(_)) => Err("it has a command_max and no command_min".to_owned()),
        }
    }

    /// Why a `robot.do` `command` cannot be this skill's twist for a run, or `None` when it can.
    ///
    /// **The one rule, asked twice**: by `robot.do` at the door, so the caller hears why, and by
    /// the control loop when the skill actually starts, against the definition the controller
    /// then holds — which is the one that counts, since a reload can land between the two.
    pub fn command_refusal(&self, command: [f64; 3]) -> Option<String> {
        command_refusal(&self.command_range(), command)
    }

    /// What is wrong with this entry's command range, for the journal at startup: a malformed
    /// pair, or a stored `command` that its own range would refuse from a client.
    pub fn command_range_problem(&self) -> Option<String> {
        match self.command_range() {
            Err(reason) => Some(format!(
                "{reason}; robot.do will refuse a command for it until that is fixed"
            )),
            Ok(Some(range)) => range
                .refusal(self.command)
                .map(|reason| format!("its stored {reason}; it runs on it all the same")),
            Ok(None) => None,
        }
    }

    /// The file this skill runs, resolved the way every other policy path resolves.
    pub fn resolved_path(&self) -> Option<PathBuf> {
        match &self.path {
            Some(p) if is_none_sentinel(p) => None,
            Some(p) => Some(p.clone()),
            None => Some(PathBuf::from(POLICY_DIR).join(format!("{}.onnx", self.name))),
        }
    }
}

/// What the official policy set says about itself, installed beside the `.onnx` files.
///
/// The set is fetched from the Hub and versioned there, so what it contains — and how long each
/// one-shot runs — is a property of the set rather than of this build. Without this, adding a
/// tenth policy to the set meant a daemon release: one edit to the seeder's download list so it
/// arrives, and another here so it is a skill. That is the same coupling this whole exercise
/// removed for a stranger's policy, still in place for our own.
///
/// Absent is normal and not an error: a board seeded before the set carried one, or one where
/// the fetch has not happened yet. The three built-ins below are the fallback.
#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct SetManifest {
    pub policies: Vec<SetPolicy>,
}

/// One policy in the official set.
///
/// **The same field names a single-policy repo uses**, plus `file` to say which `.onnx` it
/// describes. That is deliberate: the community convention is one repo per policy with a flat
/// manifest, and the official set is nine policies in one repo. Sharing the vocabulary means
/// asking a publisher to *add fields*, not to adopt a second format, and it means one reader
/// understands both.
#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct SetPolicy {
    /// The `.onnx`, as it is named in the repo and on disk. The only field a standalone manifest
    /// has no use for, since a repo with one policy has nothing to disambiguate.
    pub file: String,
    /// What a client asks for, when this is a one-shot. Absent means the file's stem, so
    /// `roulade.onnx` needs no name while `ball_kick_left.onnx` says `kick_left` — the names are
    /// roles and the files are training runs, an indirection worth keeping.
    pub name: Option<String>,
    /// `"episodic"`, `"perpetual"` or `"scripted"`, and the difference is who supplies the
    /// ending.
    ///
    /// An episodic policy runs for `duration_s` and returns itself to a safe pose. On a constant
    /// command it is a skill on its own; on a phase command (`command.encoding = "phase"`) it is
    /// the ground pick — the daemon writes the phase, and the numbers here are how fast. A
    /// perpetual one has no length of its own — how long to hold a foot up is a person's choice,
    /// so it takes a config entry rather than appearing. A scripted one is episodic but
    /// interruptible: the daemon drives it through a command it can change mid-flight, which is
    /// what the sit↔stand posture flag is.
    pub kind: Option<String>,
    /// Seconds it runs, for a policy that ends itself. For a phase policy this is
    /// `period_s × end_phase`, recorded so a reader need not multiply.
    pub duration_s: Option<f64>,
    /// Whether a request arriving while it runs starts another when this one finishes — how a
    /// client maps "the button is held" onto a one-shot.
    pub chain: bool,
    /// Scales raw output into a joint offset, when this policy wants its own.
    pub action_scale: Option<f64>,
    /// Seconds a perpetual policy needs to get back to its idle command — or, for the sit↔stand,
    /// how long the rise on posture flag 0 gets before the gait takes over.
    pub unwind_s: Option<f64>,
    /// Seconds the network takes to reach its commanded posture after the flag flips. The
    /// sit↔stand is trained on a 2 s slewed target, so the seat is a ~2 s glide; the shutdown sit
    /// waits twice that before cutting torque.
    pub ramp_s: Option<f64>,
    /// Which drive mode this policy belongs to. Absent means walking. The roller crouch is the
    /// ground pick of `"roller"` mode, and the two must not be confused with each other.
    pub mode: Option<Mode>,
    /// The command block: how the daemon is meant to drive this network.
    pub command: Option<SetCommand>,
    /// The pose it starts from. Absent, and any value but the two [`EntryPose`] words, is
    /// standing — what every set entry has been.
    pub entry_pose: Option<String>,
}

/// The machine-readable half of a manifest's command block.
///
/// Three encodings exist in the set, and `encoding` names which one this is:
///
/// - absent or `"constant"`: the skill family — a fixed twist for the window, `idle` on the way
///   back. Every kick, the roulade, and every community one-shot so far.
/// - `"phase"`: `[cos 2πφ, sin 2πφ, 0]` with φ advancing from 0 over `period_s` seconds and the
///   move handing back at `end_phase`. The ground pick, and the roller crouch.
/// - `"posture_flag"`: one slot carries `sit` or `stand`. The sit↔stand.
#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct SetCommand {
    pub encoding: Option<String>,
    /// The twist that means "stop doing the thing".
    pub idle: Option<[f64; 3]>,
    /// Phase encoding: seconds per full cycle.
    pub period_s: Option<f64>,
    /// Phase encoding: the fraction of the cycle at which the move hands back. The pick's rise
    /// is over well before 1.0, and running to 1.0 replays the reach on the way out.
    pub end_phase: Option<f64>,
    /// Posture flag: the value that means "sit".
    pub sit: Option<f64>,
    /// Posture flag: the value that means "stand".
    pub stand: Option<f64>,
}

/// The ground pick's cycle: what a phase-encoded set entry declares.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PhaseTiming {
    /// Seconds per full cycle.
    pub period_s: f64,
    /// Fraction of the cycle at which the move hands back.
    pub end_phase: f64,
    /// Action scale while it runs, if the entry says.
    pub action_scale: Option<f64>,
}

/// The sit↔stand's timing: what the scripted set entry declares.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SitStandTiming {
    /// Seconds the rise runs on the sitstand network before the gait takes over.
    pub rise_s: f64,
    /// Seconds the seat takes to settle after the flag flips.
    pub ramp_s: f64,
}

impl SetPolicy {
    pub fn skill_name(&self) -> String {
        self.name.clone().unwrap_or_else(|| {
            std::path::Path::new(&self.file)
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| self.file.clone())
        })
    }

    pub fn is_episodic(&self) -> bool {
        self.kind.as_deref() == Some("episodic")
    }

    pub fn is_scripted(&self) -> bool {
        self.kind.as_deref() == Some("scripted")
    }

    fn encoding(&self) -> Option<&str> {
        self.command.as_ref().and_then(|c| c.encoding.as_deref())
    }

    /// The daemon writes this policy's command as a phase. A `period_s` with no `encoding` is
    /// taken the same way — the field has no other meaning.
    pub fn is_phase(&self) -> bool {
        self.encoding() == Some("phase")
            || self.command.as_ref().is_some_and(|c| c.period_s.is_some())
    }

    /// The daemon writes this policy's command as a posture flag.
    pub fn is_posture_flag(&self) -> bool {
        self.encoding() == Some("posture_flag")
    }

    /// The mode this policy belongs to; absent means walking.
    pub fn mode(&self) -> Mode {
        self.mode.unwrap_or_default()
    }

    /// **An episodic policy on a constant command**: what becomes a skill on its own.
    ///
    /// A phase-encoded one does not — it is the ground pick, whose command the daemon generates,
    /// and loading it as a generic one-shot would feed it all-zeros: a robot moving plausibly and
    /// wrongly, which `duck_control::obs`'s header calls the hardest failure to see.
    pub fn is_zero_command_skill(&self) -> bool {
        self.is_episodic() && !self.is_phase() && !self.is_posture_flag()
    }

    /// The phase timing, for an episodic policy the daemon drives through a phase.
    pub fn phase_timing(&self) -> Option<PhaseTiming> {
        if !self.is_episodic() || !self.is_phase() {
            return None;
        }
        let command = self.command.as_ref()?;
        Some(PhaseTiming {
            period_s: command.period_s?,
            end_phase: command.end_phase.unwrap_or(DEFAULT_GROUND_PICK_END_PHASE),
            action_scale: self.action_scale,
        })
    }

    /// The sit↔stand timing, for the scripted posture-flag policy.
    pub fn sitstand_timing(&self) -> Option<SitStandTiming> {
        if !self.is_scripted() || !self.is_posture_flag() {
            return None;
        }
        Some(SitStandTiming {
            rise_s: self.unwind_s.unwrap_or(DEFAULT_SITSTAND_RISE_S),
            ramp_s: self.ramp_s.unwrap_or(DEFAULT_SITSTAND_RAMP_S),
        })
    }
}

impl SetManifest {
    /// The ground pick of one mode, if the set declares it: the phase-encoded episodic entry
    /// tagged with that mode (walking when untagged). The first one wins, and a set that lists
    /// two for the same mode has made a mistake this cannot see.
    pub fn ground_pick(&self, mode: Mode) -> Option<PhaseTiming> {
        self.policies
            .iter()
            .filter(|p| p.mode() == mode)
            .find_map(|p| p.phase_timing())
    }

    /// The sit↔stand's timing, if the set declares it. The sitstand is mode-independent — both
    /// presets load the same network — so the first scripted posture-flag entry is it.
    pub fn sitstand(&self) -> Option<SitStandTiming> {
        self.policies.iter().find_map(|p| p.sitstand_timing())
    }

    /// The entries that are skills on their own: episodic, constant-command, and not named as
    /// something the daemon drives itself.
    ///
    /// **A set cannot claim a name the daemon drives itself.** The ground pick and the sit toggle
    /// live in their own arm of the cascade, and a second entry answering to the same name would
    /// shadow one with a network fed an all-zero command it was never trained on. The manifest
    /// lives on the Hub and cannot be checked from here, so the guard belongs on the board.
    ///
    /// It guards the *name* and the *encoding*, not the file. A set that marks
    /// `alpha_ground_pick.onnx` episodic with neither a name nor a phase command still produces a
    /// skill — called `alpha_ground_pick`, running a phase-scripted network on zeros. That is a
    /// publisher's mistake rather than a trap: it shadows nothing, it is plainly visible in
    /// `robotctl policy list`, and nothing invokes it unless somebody asks for it by that name.
    /// Catching it would mean a hardcoded list of our own filenames, which is the coupling this
    /// whole manifest exists to remove.
    pub fn skills(&self) -> impl Iterator<Item = &SetPolicy> {
        self.policies
            .iter()
            .filter(|p| p.is_zero_command_skill())
            .filter(|p| !DAEMON_OWNED_SKILLS.contains(&p.skill_name().as_str()))
    }
}

/// Skill names the daemon implements itself, which nothing else may take over.
///
/// Public because there are three ways to add a skill — a set's manifest, `robotctl policy add`
/// and `robot.setSkill` — and a list only one of them checks is a guard for one of them. Each
/// has its own arm of the control cascade, so a table entry answering to either name is
/// unreachable: `robot.do` matches the built-in first, and the entry sits in the list being
/// offered and never run.
pub const DAEMON_OWNED_SKILLS: [&str; 2] = ["ground_pick", "sit_toggle"];

/// The ground pick hands back at this fraction of its cycle when the set does not say — the
/// prototype's cutoff. Ending at 100% replays the reach on the way out.
pub const DEFAULT_GROUND_PICK_END_PHASE: f64 = 0.7;
/// How long the sitstand network rises (posture flag 0) before the gait takes over, when the
/// set does not say. 1 s is enough on the robot — velstand owns the tail of the rise fine.
pub const DEFAULT_SITSTAND_RISE_S: f64 = 1.0;
/// How long the seat takes after the flag flips, when the set does not say: the ~2 s glide the
/// sit↔stand is trained on (`POSTURE_RAMP_S`).
pub const DEFAULT_SITSTAND_RAMP_S: f64 = 2.0;

/// Read the installed set's manifest, if it has one.
pub fn set_manifest() -> Option<SetManifest> {
    let text = std::fs::read_to_string(PathBuf::from(POLICY_DIR).join("manifest.json")).ok()?;
    serde_json::from_str(&text).ok()
}

/// The skills a robot has when its config says nothing.
///
/// From the installed set where it says, and from the three below where it does not.
///
/// A board whose set predates the manifest keeps its kicks and its roulade with no config
/// written and no migration run, which is the whole reason absence resolves to something rather
/// than nothing. This goes when every tagged set carries one.
fn builtin_skills(manifest: Option<&SetManifest>) -> Vec<SkillDef> {
    // What the set itself declares. A policy is a skill only if it says it is episodic, drives on
    // a constant command, and how long it runs — a gait is not something to ask for by name, a
    // perpetual one needs a hold length that only a person can choose, and a phase-encoded one
    // is the ground pick.
    if let Some(manifest) = manifest {
        let from_set: Vec<SkillDef> = manifest
            .skills()
            .filter_map(|p| {
                Some(SkillDef {
                    name: p.skill_name(),
                    path: Some(PathBuf::from(POLICY_DIR).join(&p.file)),
                    duration: p.duration_s?,
                    chain: p.chain,
                    entry_pose: p
                        .entry_pose
                        .as_deref()
                        .and_then(EntryPose::from_manifest)
                        .unwrap_or_default(),
                    unwind: p.command.as_ref().and_then(|c| c.idle).unwrap_or_default(),
                    unwind_s: p.unwind_s.unwrap_or(0.0),
                    params: SkillOverrides {
                        action_scale: p.action_scale,
                        ..Default::default()
                    },
                    ..Default::default()
                })
            })
            .collect();
        if !from_set.is_empty() {
            return from_set;
        }
    }

    fallback_skills()
}

/// The three skills every robot has had since the prototype, for a board whose set says nothing
/// about itself — and the timing a skill slot borrows when it names one the set left out.
fn fallback_skills() -> Vec<SkillDef> {
    let kick = |name: &str, file: &str| SkillDef {
        name: name.to_owned(),
        // The kick files are `ball_kick_*.onnx`, which is not `<name>.onnx` — the names are the
        // roles and the files are the training runs. The set's manifest keeps that indirection
        // in its own `name` field; this is the same thing for a set that predates it.
        path: Some(PathBuf::from(POLICY_DIR).join(file)),
        duration: 0.5,
        chain: false,
        entry_pose: EntryPose::Standing,
        command: [0.0; 3],
        command_min: None,
        command_max: None,
        unwind: [0.0; 3],
        unwind_s: 0.0,
        params: SkillOverrides::default(),
    };
    vec![
        // Order is priority, replacing the hardcoded `roulade > kick` precedence.
        SkillDef {
            name: "roulade".to_owned(),
            path: None,
            duration: 1.0,
            // Holding the button chains rolls, which is how the prototype maps a held trigger
            // onto a one-shot.
            chain: true,
            entry_pose: EntryPose::Standing,
            command: [0.0; 3],
            command_min: None,
            command_max: None,
            unwind: [0.0; 3],
            unwind_s: 0.0,
            params: SkillOverrides::default(),
        },
        kick("kick_left", "ball_kick_left.onnx"),
        kick("kick_right", "ball_kick_right.onnx"),
    ]
}

fn fallback_skill(name: &str) -> Option<SkillDef> {
    fallback_skills().into_iter().find(|s| s.name == name)
}

/// One policy slot, named — the seven `[policy]` path keys as a value rather than a field name.
///
/// It exists because three places now need to turn the string `"ground_pick"` into *that
/// particular key*: `robot.loadPolicy` on the wire, the `toml_edit` write `robotctl policy load`
/// performs, and the per-slot report `robot.policies` answers with. Spelling the mapping out in
/// each of them is how one of them ends up writing `policy.groundpick` to a file nobody reads
/// back until the robot will not walk.
///
/// [`Slot::as_str`] is the serde key, not a display name, and
/// [`tests::every_slot_is_a_registry_key`] is what keeps that true.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Slot {
    Walk,
    Stand,
    SitStand,
    GroundPick,
    KickLeft,
    KickRight,
    Roulade,
}

impl Slot {
    /// Every slot, in the order `[policy]` lists them and the order a report should print them.
    pub const ALL: [Slot; 7] = [
        Slot::Walk,
        Slot::Stand,
        Slot::SitStand,
        Slot::GroundPick,
        Slot::KickLeft,
        Slot::KickRight,
        Slot::Roulade,
    ];

    /// The slots that are one-shot skills: each names the `[[policy.skill]]` entry of the same
    /// name, and its path is what that skill runs. See `PolicyParams::resolved_skills`.
    pub const SKILLS: [Slot; 3] = [Slot::KickLeft, Slot::KickRight, Slot::Roulade];

    /// The serde key, exactly as `[policy]` spells it.
    pub fn as_str(self) -> &'static str {
        match self {
            Slot::Walk => "walk",
            Slot::Stand => "stand",
            Slot::SitStand => "sitstand",
            Slot::GroundPick => "ground_pick",
            Slot::KickLeft => "kick_left",
            Slot::KickRight => "kick_right",
            Slot::Roulade => "roulade",
        }
    }

    /// `section.key`, which is what the registry and `toml_edit` want.
    pub fn config_key(self) -> String {
        format!("policy.{}", self.as_str())
    }

    /// Parse a slot name off the wire. `None` for anything else, so a caller can refuse with
    /// the list of names it does know rather than failing to deserialize.
    pub fn parse(name: &str) -> Option<Slot> {
        Slot::ALL.into_iter().find(|s| s.as_str() == name)
    }

    /// Every slot name, for the "expected one of" half of a refusal.
    pub fn names() -> String {
        Slot::ALL
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    }
}

impl std::fmt::Display for Slot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// `[policy]` with every absent field resolved against the mode's defaults.
///
/// This is what the rest of `robotd` consumes — nothing downstream should ever have to ask
/// "walk or roller?" to know the action scale.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedPolicy {
    pub enabled: bool,
    pub mode: Mode,
    pub walk: PathBuf,
    pub stand: Option<PathBuf>,
    pub sitstand: Option<PathBuf>,
    pub ground_pick: Option<PathBuf>,
    pub kick_left: Option<PathBuf>,
    pub kick_right: Option<PathBuf>,
    pub roulade: Option<PathBuf>,
    pub action_scale: f64,
    pub standing_action_scale: f64,
    pub standing_gain_ratio: f64,
    pub gain: u16,
    pub head_lowpass: Option<f64>,
    pub legs_lowpass: Option<f64>,
    pub footsteps: Option<PathBuf>,
    pub footstep_planner: Option<PathBuf>,
    pub footsteps_action_scale: f64,
    pub footsteps_legs_lowpass: Option<f64>,
    pub footsteps_level_feet: bool,
    pub ground_pick_period: f64,
    /// Fraction of the cycle at which the ground pick hands back.
    pub ground_pick_end_phase: f64,
    pub ground_pick_action_scale: f64,
    pub ground_pick_gain_ratio: f64,
    /// The twist's acceleration limit per axis, `[vx, vy, vyaw]`; `None` is no limit.
    pub twist_accel: [Option<f64>; 3],
    /// Seconds the sitstand network rises before the gait takes over.
    pub sitstand_rise_s: f64,
    /// Seconds the seat takes to settle after the flag flips.
    pub sitstand_ramp_s: f64,
    /// The one-shot skills, config merged over the built-ins, in priority order.
    pub skills: Vec<SkillDef>,
    pub voltage_adapt: bool,
    pub nominal_voltage: f64,
}

impl ResolvedPolicy {
    /// The file that will actually be loaded into one slot, after mode defaults are applied.
    /// `None` means the slot is empty — a capability this robot does not have.
    pub fn slot(&self, slot: Slot) -> Option<&std::path::Path> {
        match slot {
            Slot::Walk => Some(self.walk.as_path()),
            Slot::Stand => self.stand.as_deref(),
            Slot::SitStand => self.sitstand.as_deref(),
            Slot::GroundPick => self.ground_pick.as_deref(),
            Slot::KickLeft => self.kick_left.as_deref(),
            Slot::KickRight => self.kick_right.as_deref(),
            Slot::Roulade => self.roulade.as_deref(),
        }
    }
}

impl PolicyParams {
    /// Whether `robotd.toml` at `path` allows community policies, read on its own.
    ///
    /// For `updaterd`, before every fetch, the way it reads the board
    /// ([`board::Board::declared`]): so `robotctl configure` applies without a restart, and a file
    /// that is invalid somewhere else still answers. Both layers, the user's winning — that is
    /// where `robotctl configure` writes it. Missing, unreadable or not a bool is `false` — the
    /// default, and the answer that downloads nothing.
    pub fn community_allowed(path: &Path) -> bool {
        let Ok(text) = layered_text(path) else {
            return false;
        };
        Self::community_allowed_in(&text)
    }

    fn community_allowed_in(text: &str) -> bool {
        let Ok(table) = toml::from_str::<toml::Table>(text) else {
            return false;
        };
        table
            .get("policy")
            .and_then(|policy| policy.get("allow_community"))
            .and_then(toml::Value::as_bool)
            .unwrap_or(false)
    }

    /// The built-in skills with config merged over them, by name.
    ///
    /// Merge rather than replace, for the reason every other key in this file resolves the way it
    /// does: the file is a list of decisions, not a copy of the defaults. Adding `polite-bow` is
    /// one entry and does not mean re-declaring the three that were already there — and forgetting
    /// to re-declare one cannot silently remove it, which is the failure mode of the other rule.
    ///
    /// A named skill keeps the built-in's position in the priority order; a new one goes last.
    ///
    /// **The three skill slots are applied last and win.** `kick_left`, `kick_right` and `roulade`
    /// are `[policy]` keys like `walk`, and `robotctl policy load roulade <file>` writes that key —
    /// so the file it names has to be the one the `roulade` skill runs, or the load reports a
    /// file the robot never touches, which is what it did. A slot naming a skill the set does not
    /// declare adds it with the built-in's timing; `"none"` switches it off, as it does for a
    /// `[[policy.skill]]` entry.
    pub fn resolved_skills(&self) -> Vec<SkillDef> {
        self.resolved_skills_with(set_manifest().as_ref())
    }

    /// [`Self::resolved_skills`] against a manifest already read — or none, which is the
    /// fallback three.
    pub fn resolved_skills_with(&self, manifest: Option<&SetManifest>) -> Vec<SkillDef> {
        self.resolved_skills_in(manifest, Path::new(POLICY_LIBRARY))
    }

    /// [`Self::resolved_skills_with`] against a library somewhere else than the robot's.
    ///
    /// Three layers, each over the last: the set's skills, the [`HUB_SKILLS`] whose followed
    /// file is in `library`, and the config's entries. One exception: a configured skill named
    /// like a followed one whose file is in a repo it replaced — `policy add object-grasp-v2
    /// apirrone/…`, the setup before this existed — gives way to the followed copy once that is
    /// installed, so a robot moves off the old copy with nobody editing its config.
    pub fn resolved_skills_in(
        &self,
        manifest: Option<&SetManifest>,
        library: &Path,
    ) -> Vec<SkillDef> {
        let mut resolved = builtin_skills(manifest);
        for hub in HUB_SKILLS {
            let Some(skill) = hub.definition_in(library) else {
                continue;
            };
            match resolved.iter_mut().find(|s| s.name == skill.name) {
                Some(existing) => *existing = skill,
                None => resolved.push(skill),
            }
        }
        for configured in &self.skills {
            let superseded = HUB_SKILLS.iter().any(|hub| {
                hub.name == configured.name
                    && configured
                        .path
                        .as_deref()
                        .is_some_and(|path| hub.supersedes(library, path))
                    && resolved.iter().any(|s| s.name == hub.name)
            });
            if superseded {
                continue;
            }
            match resolved.iter_mut().find(|s| s.name == configured.name) {
                Some(builtin) => *builtin = configured.clone(),
                None => resolved.push(configured.clone()),
            }
        }
        for slot in Slot::SKILLS {
            let Some(path) = self.slot(slot) else {
                continue;
            };
            match resolved.iter_mut().find(|s| s.name == slot.as_str()) {
                Some(skill) => skill.path = Some(path.clone()),
                None => {
                    if let Some(mut skill) = fallback_skill(slot.as_str()) {
                        skill.path = Some(path.clone());
                        resolved.push(skill);
                    }
                }
            }
        }
        // A skill whose path is the `"none"` sentinel is switched off, which is how a built-in is
        // removed without a second mechanism for it.
        resolved.retain(|s| s.resolved_path().is_some());
        resolved
    }

    /// What config says about one slot: `None` unset (resolve the mode's default), `Some("none")`
    /// disabled outright, `Some(path)` an override.
    pub fn slot(&self, slot: Slot) -> &Option<PathBuf> {
        match slot {
            Slot::Walk => &self.walk,
            Slot::Stand => &self.stand,
            Slot::SitStand => &self.sitstand,
            Slot::GroundPick => &self.ground_pick,
            Slot::KickLeft => &self.kick_left,
            Slot::KickRight => &self.kick_right,
            Slot::Roulade => &self.roulade,
        }
    }

    /// Set or clear one slot's override. Clearing is what `robotctl policy reset` does, and it
    /// is why this takes an `Option` rather than having a second method for it.
    pub fn set_slot(&mut self, slot: Slot, path: Option<PathBuf>) {
        let field = match slot {
            Slot::Walk => &mut self.walk,
            Slot::Stand => &mut self.stand,
            Slot::SitStand => &mut self.sitstand,
            Slot::GroundPick => &mut self.ground_pick,
            Slot::KickLeft => &mut self.kick_left,
            Slot::KickRight => &mut self.kick_right,
            Slot::Roulade => &mut self.roulade,
        };
        *field = path;
    }

    pub fn resolved(&self) -> ResolvedPolicy {
        self.resolved_with(set_manifest().as_ref())
    }

    /// [`Self::resolved`] against a manifest already read — or none, which is what a board whose
    /// set predates the manifest has, and resolves to the prototype's numbers.
    ///
    /// **The set says how its own policies run.** The ground pick's cycle and the sit↔stand's rise
    /// used to be literals here, per mode, which meant a retrained pick with a longer cycle was a
    /// daemon release. They come from the set's phase-encoded and posture-flag entries now; the
    /// literals stay as the fallback, and a `[policy]` key still overrides either, because the
    /// file is the list of a person's decisions.
    pub fn resolved_with(&self, manifest: Option<&SetManifest>) -> ResolvedPolicy {
        self.resolved_in(manifest, Path::new(POLICY_LIBRARY))
    }

    /// [`Self::resolved_with`], the followed gait and sit↔stand looked up in `library`.
    fn resolved_in(&self, manifest: Option<&SetManifest>, library: &Path) -> ResolvedPolicy {
        let release = |name: &str| PathBuf::from(POLICY_DIR).join(name);
        let path = |field: &Option<PathBuf>, default: Option<&str>| -> Option<PathBuf> {
            match field {
                Some(p) if is_none_sentinel(p) => None,
                Some(p) => Some(p.clone()),
                None => default.map(release),
            }
        };
        // The walking mode's followed copy of a slot nobody set, when it is installed.
        let followed = |field: &Option<PathBuf>, repo: &str| -> Option<PathBuf> {
            let file = library_path_in(library, repo, GAIT_FILE);
            (field.is_none() && self.mode == Mode::Walk && file.is_file()).then_some(file)
        };

        let (walk_default, stand, sitstand, ground_pick) = match self.mode {
            // The velstand gait (set v5) walks on a twist and stands still at zero command,
            // so no standing network is loaded by default: with `stand` unset the walking
            // policy runs at every velocity. `alpha_walking.onnx` + `alpha_stand.onnx` stay
            // in the set for a board that loads them back by hand.
            Mode::Walk => (
                "velstand.onnx",
                None,
                Some("alpha_sitstand.onnx"),
                Some("alpha_ground_pick.onnx"),
            ),
            // The prototype's roller preset, since rebased on the alpha defaults: roller
            // policy, crouch on the ground-pick trigger, and everything else — sit/stand,
            // kicks, the trained low-pass — as the walking mode has it. `stand` stays
            // unloaded, deliberately: the prototype loads the standing network in roller
            // mode and then skips every standing transition while `roller_mode` is set, so
            // it never runs — not loading it is the same robot without the dead session.
            Mode::Roller => (
                "roller.onnx",
                None,
                Some("alpha_sitstand.onnx"),
                Some("roller_crouch.onnx"),
            ),
        };

        let footstep_path = |field: &Option<PathBuf>, file: &str| -> Option<PathBuf> {
            if !self.footstep_control || self.mode != Mode::Walk {
                return None;
            }
            match field {
                Some(p) if is_none_sentinel(p) => None,
                Some(p) => Some(p.clone()),
                None => Some(footsteps_library_path(file)),
            }
        };

        // What each skill slot reports is what the skill of that name will run — derived from the
        // list rather than resolved beside it, so `robot.policies` cannot name a file the robot is
        // not running.
        let skills = self.resolved_skills_with(manifest);
        let skill_file = |name: &str| {
            skills
                .iter()
                .find(|s| s.name == name)
                .and_then(|s| s.resolved_path())
        };

        // The set's own timing for the two networks the daemon drives itself, for this mode.
        let pick = manifest.and_then(|m| m.ground_pick(self.mode));
        let seat = manifest.and_then(|m| m.sitstand());

        ResolvedPolicy {
            enabled: self.enabled,
            mode: self.mode,
            // `walk` is the one slot that cannot be empty — a robot with no walking network has
            // nothing to run — so the `"none"` sentinel does not apply to it and falls back to
            // the mode's default instead.
            //
            // This used to be `.expect("walk always has a default")`, and a config saying
            // `walk = "none"` panicked whichever thread resolved it. That thread is the control
            // loop, so one line in a file killed the robot's control until somebody edited it
            // back — the exact "a bad config line must not brick the board" failure the degraded
            // health rule exists to prevent. `robot.loadPolicy` refuses to write it and
            // `drop_unloadable_overrides` clears it at startup and reports degraded; this is the
            // floor under both.
            walk: followed(&self.walk, WALK_REPO)
                .or_else(|| path(&self.walk, Some(walk_default)))
                .unwrap_or_else(|| PathBuf::from(POLICY_DIR).join(walk_default)),
            stand: path(&self.stand, stand),
            sitstand: followed(&self.sitstand, SITSTAND_REPO)
                .or_else(|| path(&self.sitstand, sitstand)),
            ground_pick: path(&self.ground_pick, ground_pick),
            kick_left: skill_file("kick_left"),
            kick_right: skill_file("kick_right"),
            roulade: skill_file("roulade"),
            action_scale: self.action_scale.unwrap_or(match self.mode {
                Mode::Walk => 0.9,
                Mode::Roller => 0.8,
            }),
            standing_action_scale: self.standing_action_scale,
            standing_gain_ratio: self.standing_gain_ratio,
            gain: self.gain,
            head_lowpass: Some(self.head_lowpass.unwrap_or(0.5)).filter(|a| *a < 1.0),
            legs_lowpass: Some(self.legs_lowpass.unwrap_or(0.7)).filter(|a| *a < 1.0),
            // Opt-in, and the roller has no feet to place. Default files: the Hub repo's, in
            // the library.
            footsteps: footstep_path(&self.footsteps, FOOTSTEPS_FILES[0]),
            footstep_planner: footstep_path(&self.footstep_planner, FOOTSTEPS_FILES[1]),
            footsteps_action_scale: self.footsteps_action_scale.unwrap_or(1.0),
            footsteps_legs_lowpass: self.footsteps_legs_lowpass.filter(|a| *a < 1.0),
            footsteps_level_feet: self.footsteps_level_feet,
            ground_pick_period: self
                .ground_pick_period
                .or(pick.map(|t| t.period_s))
                .unwrap_or(match self.mode {
                    Mode::Walk => 4.0,
                    Mode::Roller => 3.0,
                }),
            ground_pick_end_phase: pick
                .map(|t| t.end_phase)
                .unwrap_or(DEFAULT_GROUND_PICK_END_PHASE),
            ground_pick_action_scale: self
                .ground_pick_action_scale
                .or(pick.and_then(|t| t.action_scale))
                .unwrap_or(match self.mode {
                    Mode::Walk => 1.0,
                    Mode::Roller => 0.8,
                }),
            ground_pick_gain_ratio: self.ground_pick_gain_ratio,
            // Only the roller's forward/back. A roller reversing from full forward to full back
            // in the EMA's ~0.25 s fell over; walking never asked for a limit, and the roller's
            // yaw has to stay quick enough to steer.
            twist_accel: {
                let roller_vx = (self.mode == Mode::Roller).then_some(1.0);
                [self.accel_vx.or(roller_vx), self.accel_vy, self.accel_vyaw]
                    .map(|a| a.filter(|a| *a > 0.0))
            },
            sitstand_rise_s: seat.map_or(DEFAULT_SITSTAND_RISE_S, |t| t.rise_s),
            sitstand_ramp_s: seat.map_or(DEFAULT_SITSTAND_RAMP_S, |t| t.ramp_s),
            skills,
            voltage_adapt: self.voltage_adapt,
            nominal_voltage: self.nominal_voltage,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SafetyParams {
    /// Projected-gravity z above which the robot counts as going down. Upright is about
    /// -1.0; on its side is near 0.
    pub fall_gravity_z: f64,
    /// How long that has to hold. Debounced so a firm footfall is not a fall.
    pub fall_debounce_ms: u64,
    /// Intent age past which the velocity is zeroed. Stop, not limp.
    pub deadman_ms: u64,
    /// The gain limp-fall yields at — low enough to give way rather than fight the floor.
    pub gain_limp: u16,
    /// Sit down and power the machine off when the battery EMA reaches the empty floor
    /// (6.6 V — `duck_control::model::BATTERY_EMPTY_V`). The EMA moves over ~10 s, so a
    /// load sag cannot trip it.
    pub battery_empty_shutdown: bool,

    /// Go limp *while falling*, to land soft instead of fighting the floor all the way
    /// down. **On by default.** With the default velstand gait (set v5) no standing network
    /// is loaded, so the hand-back is to velstand at zero command, which stands still.
    ///
    /// The only thing the daemon does about a fall. Drop to `gain_limp`, let the robot
    /// collapse, pose it back to standing once it has landed, then hand it to the standing
    /// policy — which stands up far more cleanly from a still robot than from one that has
    /// been thrashing since the fall began. With it off, a fall changes nothing: the policy
    /// keeps driving and the humans stay in charge.
    pub limp_fall: bool,
    /// Projected-gravity z the robot must already be past before a fall prediction counts
    /// — about 26° of tilt, which ordinary walking does not reach.
    pub limp_fall_tilt_z: f64,
    /// Where the extrapolation must reach to count as falling. Same sense as
    /// `fall_gravity_z`, and by default the same number.
    pub limp_fall_predict_z: f64,
    /// How far ahead the tilt rate is extrapolated.
    pub limp_fall_lookahead_ms: u64,
    /// How long the fall verdict must hold before the gains drop. Three ticks at 50 Hz —
    /// longer than a footfall impulse, short enough to leave most of the fall to limp
    /// through.
    pub limp_fall_debounce_ms: u64,
    /// How long the robot must have stood (inside `limp_fall_tilt_z`) before a fall can
    /// fire, again after every limp. A fall happens to a robot that was up: without this, a
    /// robot the limp pose leaves lying on its front at ~58° — not `fallen` — sagging as the
    /// policy takes it reads as a fall, and limps, poses and limps again.
    pub limp_fall_arm_ms: u64,
    /// Angular-rate magnitude below which the robot counts as having landed, rad/s.
    pub limp_fall_still_rate: f64,
    /// How long it has to stay that still before the limp ends.
    pub limp_fall_still_ms: u64,
    /// Hard cap on the limp, however the landing reads. A robot that never goes still —
    /// held in someone's hands, or resting against something that keeps nudging it —
    /// must not stay limp forever.
    pub limp_fall_max_ms: u64,
    /// How long the ramp back to the standing pose takes, once the robot has landed.
    /// 0.6 s — settled on at the robot. The joints travel across the floor unloaded rather
    /// than lifting anything, so a full second was mostly dead time before the stand-up;
    /// 0.6 keeps some margin over the 0.3 that also worked.
    pub limp_fall_pose_ms: u64,
    /// Gain for that ramp. The joints have to actually travel across the floor, so it is
    /// not the limp gain; it is the softened standing gain rather than the walking one.
    pub limp_fall_pose_gain: u16,
    /// How long the policy gets to stand a fallen robot up before it counts as stuck. A
    /// stand-up from the back sometimes stalls half-way, the policy holding a pose it never
    /// gets out of; the cure is the one a human applies with Start twice — back to the
    /// standing pose, hand it over again. "Up" is the arming test: inside `limp_fall_tilt_z`
    /// for `limp_fall_arm_ms`. The clock starts each time the policy takes the robot.
    pub limp_fall_standup_ms: u64,
    /// How many times in a row a stuck stand-up is re-posed and handed back before the
    /// daemon stops trying. 0 turns the retry off. Out of retries, the robot is parked stiff
    /// at the home pose with the policy off until it is stood on its feet.
    pub limp_fall_standup_retries: u32,
    /// How long a parked robot must be upright and still — stood on its feet and let go —
    /// before the policy gets it back.
    pub limp_fall_standup_resume_ms: u64,
}

impl Default for PolicyParams {
    fn default() -> Self {
        Self {
            enabled: true,
            mode: Mode::Walk,
            walk: None,
            stand: None,
            sitstand: None,
            ground_pick: None,
            kick_left: None,
            kick_right: None,
            roulade: None,
            action_scale: None,
            standing_action_scale: 1.0,
            // The prototype's `--standing-kp-ratio`.
            standing_gain_ratio: 0.8,
            gain: 200,
            head_lowpass: None,
            legs_lowpass: None,
            footstep_control: true,
            footsteps: None,
            footstep_planner: None,
            footsteps_action_scale: None,
            footsteps_legs_lowpass: None,
            footsteps_level_feet: true,
            ground_pick_period: None,
            ground_pick_action_scale: None,
            ground_pick_gain_ratio: 1.0,
            accel_vx: None,
            accel_vy: None,
            accel_vyaw: None,
            skills: Vec::new(),
            voltage_adapt: true,
            nominal_voltage: 7.4,
            allow_community: false,
        }
    }
}

impl Default for SafetyParams {
    fn default() -> Self {
        Self {
            fall_gravity_z: -0.5,
            fall_debounce_ms: 200,
            deadman_ms: 500,
            gain_limp: 50,
            battery_empty_shutdown: true,
            limp_fall: true,
            limp_fall_tilt_z: -0.90,
            limp_fall_predict_z: -0.5,
            limp_fall_lookahead_ms: 300,
            limp_fall_debounce_ms: 60,
            limp_fall_arm_ms: 200,
            limp_fall_still_rate: 1.0,
            limp_fall_still_ms: 200,
            limp_fall_max_ms: 1500,
            limp_fall_pose_ms: 600,
            limp_fall_pose_gain: 160,
            limp_fall_standup_ms: 3000,
            limp_fall_standup_retries: 3,
            limp_fall_standup_resume_ms: 1000,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Bus {
    /// Serial port the servos and the IMU board share. The Radxa Zero 3W wires them to
    /// `/dev/ttyS2`.
    pub port: String,
    /// Read the bus with fast sync read (protocol 2.0 instruction 0x8A) rather than a plain
    /// sync read: the sixteen devices append their blocks to one status packet instead of
    /// each sending its own, which is fifteen packet headers and fifteen bus turnarounds off
    /// every tick.
    ///
    /// On by default, because that is what this robot's hardware does and a setting nobody
    /// has to find is worth more than a saving nobody gets. It is a setting rather than a
    /// constant because the instruction is a property of *firmware* — XL330 v46 or newer, and
    /// the `imu_to_dxl` board has to implement it too — so a board built before either is the
    /// one case this code cannot talk its way out of. Turning it off is the whole remedy.
    ///
    /// The symptom of getting it wrong is unambiguous, which is why the default can be the
    /// brave one: a device that does not implement 0x8A does not answer at all, so *every*
    /// read times out rather than some of them returning something plausible. The loop reports
    /// the bus drops, `update_gate` sees an unhealthy robot, and a release that turned this on
    /// against firmware that cannot do it is rolled back on its own.
    pub fast_sync_read: bool,
    /// The impact guard on servos running ROBOTIS's impact guard firmwares (V3, V4): a servo that
    /// hits something brakes, then holds softly, and its PWM limit falls with speed — the fix for
    /// broken gear teeth. **Off by default** until it is understood why a stress test robot on it
    /// fell on its own far more often than any other (2026-11-09); an update that turns this on is
    /// how robots get it. Off leaves the factory firmware with only Current Limit: settings that
    /// never fire on V3, the switch on V4, which keeps the settings it has. On writes the six
    /// `impact_guard_*` settings below to every V3 and V4 servo at startup with torque off, and
    /// V4's Impact Guard Enable follows this with every torque on; servos on any other firmware
    /// have no guard to set. Their defaults are what a microduck walks with:
    /// a short brake on fast arrivals only, no hold, and a stronger speed taper. ROBOTIS's factory
    /// values, the gear-breakage bench's, made a walking robot fall. Changing them is how a robot
    /// test looks for a guard that keeps the gears whole and still lets the policy walk.
    pub impact_guard: bool,
    /// Cap Goal PWM at `6 V / battery` so the motors see at most ~6 V whatever the charge: 73 %
    /// on a full 8.2 V pack, nearly 100 % on a flat one. Follows the battery EMA every ten
    /// seconds; written to Goal PWM (RAM) rather than PWM Limit (EEPROM), which would need a
    /// reboot per servo. **Off by default**, and off writes Goal PWM back to 100 % once at
    /// startup, so a cap left by an earlier run does not outlive the setting.
    pub battery_voltage_based_pwm_limit: bool,
    /// V Min, rad/s: an impact counts only while the servo moves toward its goal faster.
    pub impact_guard_v_min: u8,
    /// Brake Time, ms: how long the H-bridge is shorted after an impact.
    pub impact_guard_brake_ms: u8,
    /// Deceleration, rad/s²: what counts as an impact.
    pub impact_guard_decel: u16,
    /// i Hold, mA: the current allowed after the brake, until the goal comes back past the
    /// position.
    pub impact_guard_i_hold_ma: u16,
    /// V Fast, rad/s: where the PWM limit has fallen to `impact_guard_pwm_fast`. Not 0: the
    /// firmware divides by it.
    pub impact_guard_v_fast: u8,
    /// PWM Fast, % of PWM Limit, at `impact_guard_v_fast` and above.
    pub impact_guard_pwm_fast: u8,
}

impl Bus {
    /// The first impact guard setting the firmware cannot take, and why.
    fn invalid(&self) -> Option<(&'static str, &'static str)> {
        if self.impact_guard_v_fast == 0 {
            return Some((
                "impact_guard_v_fast",
                "must be above 0: the firmware divides by it",
            ));
        }
        if !(1..=100).contains(&self.impact_guard_pwm_fast) {
            return Some((
                "impact_guard_pwm_fast",
                "must be 1 to 100, a percentage of PWM Limit",
            ));
        }
        None
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Control {
    /// Control loop rate. 50 Hz is inherited from the prototype, where it was chosen on a
    /// Pi Zero 2W — re-derive it on the Radxa rather than trusting it.
    pub hz: u32,
    /// Per-tick EMA on the velocity command: `cmd += α × (target − cmd)`. The prototype's
    /// `--cmd-alpha` — what turns a stick snap into a ramp the gait can follow. `1.0` is
    /// pass-through.
    pub cmd_alpha: f64,
    /// Same, for head targets and the body pose.
    pub head_alpha: f64,
    /// Whether the state stream carries measured joint velocity and load
    /// (`RobotState::velocities`, `RobotState::currents_ma`).
    ///
    /// On. The servos report both in the same twelve-byte read as position, so the robot pays
    /// nothing on the bus for them, and present current is its only measure of external force —
    /// a foot taking weight, a hand on the beak, a servo on its way to an overload shutdown.
    ///
    /// Here, on the control loop, because the control loop is what assembles the frame. What it
    /// costs is frame size: about 10–12 % of a full frame, which is +15 to +19 KB/s at 50 Hz to
    /// each subscriber that asked for every tick. Off is the way out if that turns out to matter
    /// on a particular robot, or if a consumer turns out to mishandle the fields — and off means
    /// *absent*, the same thing an older daemon sends, not zeros. Nothing in this daemon reads
    /// them back, so turning it off costs the robot nothing but the information.
    pub publish_velocity_and_load: bool,
}

/// Thresholds that decide `healthy` — and therefore whether an update is kept.
///
/// **Not** the thresholds for everything `robot.health` reports. That answer also describes the
/// battery, the motor temperatures and the loop counters, and none of those may reach a verdict
/// (`docs/design/robotd-design.md` §3.4) — so none of them has a setting here. Naming this section
/// `[health]` invited exactly that mistake: it reads like "how the robot is doing", when what it
/// configures is the one question auto-rollback turns on.
///
/// Everything here is a property of the *software*. A future `[thermal]` section for a motor
/// temperature that should throttle the robot would be a different thing, and belongs under a
/// different name.
///
/// The section was called `[health]`. Renamed outright rather than aliased: a board carrying
/// the old name gets a parse error naming the section, which is a better outcome than a robot
/// quietly running on default thresholds nobody chose.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct UpdateGate {
    /// Below this achieved rate the robot reports unhealthy, which is what makes the
    /// updater's auto-rollback mean something. A loop running at 60% of target is alive,
    /// answers every request, and is badly broken.
    pub min_achieved_hz: f64,
    /// How many periods may pass with no tick before the loop counts as **wedged**.
    ///
    /// This detects a dead loop, not a slow one — `min_achieved_hz` owns degradation. Keep
    /// the two apart: set this near the period and it fires on ordinary scheduler jitter,
    /// which on a loaded board would report a perfectly good release unhealthy and roll it
    /// back. A loop that has not ticked in half a second is genuinely gone; one that
    /// ticked 80 ms late is just late.
    pub stall_periods: u32,
    /// Consecutive bus read failures tolerated before reporting unhealthy. One dropped
    /// transaction is ordinary; a run of them means the bus is gone.
    pub max_consecutive_errors: u32,
    /// Seconds after boot by which `robot-boot-check` stops waiting and decides whether the
    /// release came up. Not robotd's: the script reads it, once per boot.
    ///
    /// Not a wait. A healthy boot is decided as soon as every daemon has run steadily for 10 s,
    /// well before this. It is what a boot that never settles is judged at, by restart counts —
    /// and `updaterd`, restarting every 10 s, needs about 45 s to show a crash loop, which is why
    /// the default is 60. Below that, a release whose `updaterd` cannot start passes.
    ///
    /// Clamped to [`BOOT_DEADLINE_MIN_S`]–[`BOOT_DEADLINE_MAX_S`] by the script rather than
    /// refused here: every daemon reading this file exits on a value [`Params::load`] refuses,
    /// and a robotd that will not start is exactly what the check rolls a release back for.
    pub boot_deadline_s: u32,
    /// Whether anything may put this robot back on another release without being asked: the
    /// health gate reverting a failed `update apply` / `select` / `rollback`, the boot counter
    /// reverting an unconfirmed trial, and `robot-boot-check` handing over to `robot-rescue`.
    ///
    /// Off by default. A release that fails is left live and reported `Stuck`, and the operator
    /// reverts by hand (`robotctl update rollback`). Not robotd's: `updaterd` reads it at the
    /// moment it would revert ([`UpdateGate::auto_rollback_enabled`]), and the boot check reads
    /// it once per boot.
    pub auto_rollback: bool,
}

/// The bounds `robot-boot-check` clamps `[update_gate] boot_deadline_s` to. The script repeats
/// them; `xtask/tests/rescue.rs` keeps the two equal.
pub const BOOT_DEADLINE_MIN_S: u32 = 20;
/// Below the script's 600 s uptime guard, past which it declines to act at all.
pub const BOOT_DEADLINE_MAX_S: u32 = 300;

impl Default for Bus {
    fn default() -> Self {
        Self {
            port: "/dev/ttyS2".into(),
            fast_sync_read: true,
            impact_guard: false,
            battery_voltage_based_pwm_limit: false,
            impact_guard_v_min: 6,
            impact_guard_brake_ms: 20,
            impact_guard_decel: 400,
            impact_guard_i_hold_ma: 32767,
            impact_guard_v_fast: 7,
            impact_guard_pwm_fast: 40,
        }
    }
}

impl Default for Control {
    fn default() -> Self {
        Self {
            hz: 50,
            cmd_alpha: 0.2,
            head_alpha: 0.2,
            publish_velocity_and_load: true,
        }
    }
}

impl Default for UpdateGate {
    fn default() -> Self {
        Self {
            // 90% of the default rate. Generous enough not to trip on a slow tick, tight
            // enough that a loop losing every tenth cycle is not called healthy.
            min_achieved_hz: 45.0,
            // 500 ms at the default rate. Deliberately far from the period: three periods
            // is 60 ms, which ordinary scheduler jitter exceeds on a busy machine, and a
            // health check that trips on jitter rolls back good releases.
            stall_periods: 25,
            max_consecutive_errors: 10,
            boot_deadline_s: 60,
            auto_rollback: false,
        }
    }
}

impl UpdateGate {
    /// Whether `[update_gate] auto_rollback` is on in `robotd.toml` at `path`, read on its own.
    ///
    /// For `updaterd`, at the moment it would revert, the way it reads the board
    /// ([`board::Board::declared`]): so `robotctl configure` applies without a restart, and a
    /// file that is invalid somewhere else still answers. Both layers, the user's winning.
    /// Missing, unreadable or not a bool is `false` — the default, and the answer that leaves the
    /// release alone.
    pub fn auto_rollback_enabled(path: &Path) -> bool {
        let Ok(text) = layered_text(path) else {
            return false;
        };
        let Ok(table) = toml::from_str::<toml::Table>(&text) else {
            return false;
        };
        table
            .get("update_gate")
            .and_then(|gate| gate.get("auto_rollback"))
            .and_then(toml::Value::as_bool)
            .unwrap_or(false)
    }
}

#[derive(Debug, thiserror::Error)]
pub enum ParamsError {
    #[error("reading {path}: {source}")]
    Read {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("parsing {path}: {source}")]
    Parse {
        path: String,
        #[source]
        source: toml::de::Error,
    },
    #[error("{path}: control.hz must be between 1 and 1000, got {got}")]
    Rate { path: String, got: u32 },
    #[error("{path}: invalid controller setting {key}: {reason}")]
    PadSetting {
        path: String,
        key: String,
        reason: &'static str,
    },
    #[error(
        "{path}: media.bitrate must be between {min} and {max} bits per second, got {got} — \
         the unit is bits, so 2 Mb/s is 2000000"
    )]
    Bitrate {
        path: String,
        got: u32,
        min: u32,
        max: u32,
    },
    #[error("{path}: {reason}")]
    Netpad { path: String, reason: String },
    #[error("{path}: {reason}")]
    Audio { path: String, reason: String },
    #[error(
        "{path}: pad_drive.{axis}_min must be zero or negative and pad_drive.{axis}_max zero or \
         positive, got {min} and {max} — the bounds are signed, so full stick back at 0.2 m/s is \
         vx_min = -0.2"
    )]
    PadDrive {
        path: String,
        axis: &'static str,
        min: f64,
        max: f64,
    },
    #[error("{path}: bus.{key} {reason}")]
    Bus {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: policy.{key} {reason}")]
    Policy {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: laser.{key} {reason}")]
    Laser {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: soccer.{key} {reason}")]
    Soccer {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: follow.{key} {reason}")]
    Follow {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: object.{key} {reason}")]
    Object {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: fetch.{key} {reason}")]
    Fetch {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: dock.{key} {reason}")]
    Dock {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error("{path}: idle.{key} {reason}")]
    Idle {
        path: String,
        key: &'static str,
        reason: &'static str,
    },
    #[error(
        "{path}: pickup.resume_threshold ({resume}) must be below pickup.pause_threshold \
         ({pause}), and both between 0 and 1 — they are a hysteresis band on a probability"
    )]
    Pickup {
        path: String,
        pause: f32,
        resume: f32,
    },
    #[error("{path}: autonomous.pad_idle_s must be a positive number of seconds, got {got}")]
    PadIdle { path: String, got: f64 },
}

/// The band `media.bitrate` is accepted in, bits per second.
///
/// The floor is not taste: it is where a typo lands. `bitrate = 2000` is somebody who meant
/// kilobits, and 2 kb/s is a stream that never produces a picture — far better refused at the
/// editor than debugged off a board. The ceiling is what the link and the VPU are for; above it
/// the encoder is being asked for something no robot's wifi will carry.
pub const BITRATE_MIN: u32 = 100_000;
pub const BITRATE_MAX: u32 = 20_000_000;

impl Params {
    /// Load from `path`. A missing file at the *default* location is not an error — an
    /// unprovisioned board should still come up on defaults rather than refuse to start,
    /// and a daemon that will not start is much harder to diagnose remotely than one
    /// running on known defaults. A file explicitly named on the command line must exist.
    ///
    /// At [`DEFAULT_PATH`] this is both layers, merged ([`user_layer_for`]). The base's errors
    /// are fatal, as they always were; the user layer's are not — see
    /// [`Params::user_layer_rejected`].
    pub fn load(path: &Path, explicit: bool) -> Result<Self, ParamsError> {
        match user_layer_for(path) {
            Some(user) => Self::load_layered(path, &user, explicit),
            None => Self::load_one(path, explicit),
        }
    }

    /// The base at `base` with the user layer at `user` over it.
    ///
    /// [`Params::load`] calls this for the provisioned path; it is public so a test can point it
    /// at two temporary files.
    pub fn load_layered(base: &Path, user: &Path, explicit: bool) -> Result<Self, ParamsError> {
        let alone = Self::load_one(base, explicit)?;
        match Self::with_user_layer(base, user) {
            Ok(Some(merged)) => Ok(merged),
            Ok(None) => Ok(alone),
            Err(e) => {
                tracing::error!(
                    error = %e,
                    "the user config is invalid; running on the base config alone until it is fixed"
                );
                Ok(Self {
                    user_layer_rejected: Some(e.to_string()),
                    ..alone
                })
            }
        }
    }

    /// Both layers merged and validated, `Ok(None)` when there is no user layer, or the reason
    /// the user layer cannot be used.
    ///
    /// The editor's gate as well as the loader's: [`edit`] validates a staged user layer through
    /// this before renaming it into place, so nothing it writes is a layer the daemon would set
    /// aside.
    pub fn with_user_layer(base: &Path, user: &Path) -> Result<Option<Self>, ParamsError> {
        let read = |path: &Path| {
            read_optional(path).map_err(|source| ParamsError::Read {
                path: path.display().to_string(),
                source,
            })
        };
        let Some(user_text) = read(user)? else {
            return Ok(None);
        };
        // The user layer on its own first, so a syntax error or a wrong type is reported against
        // the file somebody edited, with its own line and column — not against a merged document
        // nobody has ever seen. Not validated alone: a partial file is not a robot, and the
        // cross-key checks need the base's values.
        Self::parse_file(&user_text, user, false)?;
        let base_text = read(base)?.unwrap_or_default();
        let table = |text: &str, path: &Path| {
            text.parse::<toml::Table>()
                .map_err(|source| ParamsError::Parse {
                    path: path.display().to_string(),
                    source,
                })
        };
        let merged = merge_layers(table(&base_text, base)?, table(&user_text, user)?).to_string();
        // Errors from here on are named after the user layer: the base passed alone, so whatever
        // fails now is something the user layer brought.
        let params = Self::parse_file(&merged, user, true)?;
        params.validate(user)?;
        Ok(Some(params))
    }

    /// One file, as `load` read it before there were layers.
    fn load_one(path: &Path, explicit: bool) -> Result<Self, ParamsError> {
        let text = match std::fs::read_to_string(path) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound && !explicit => {
                tracing::warn!(path = %path.display(), "no params file; using defaults");
                return Ok(Self::default());
            }
            Err(source) => {
                return Err(ParamsError::Read {
                    path: path.display().to_string(),
                    source,
                });
            }
        };
        let params = Self::parse_file(&text, path, true)?;
        params.validate(path)?;
        Ok(params)
    }

    /// Text into `Params` for a file at `path`, as [`Params::parse`] does it, the error naming
    /// `path`. `warn` is false for a pass whose unknown keys the next pass will report anyway.
    fn parse_file(text: &str, path: &Path, warn: bool) -> Result<Self, ParamsError> {
        let (params, ignored) = Self::parse(text).map_err(|source| ParamsError::Parse {
            path: path.display().to_string(),
            source,
        })?;
        if warn && !ignored.is_empty() {
            tracing::warn!(
                path = %path.display(),
                ignored = %ignored.join(", "),
                "this build has no such keys; they are ignored and their values do nothing"
            );
        }
        Ok(params)
    }

    /// Parse the text of a `robotd.toml` the way the daemon does, unknown keys dropped (see
    /// [`without_unknown_keys`]), and name the ones that were. No range checks — that is
    /// [`Params::load`]'s second half.
    ///
    /// **Everything that reads this file goes through here**, not through `toml::from_str`. The
    /// editor and the pad bindings once parsed strictly, so a key left behind by another branch
    /// meant a robot that walked fine and a `robotctl configure` that would not open — and a
    /// `pad.bind` that showed the phone the default bindings rather than the real ones.
    pub fn parse(text: &str) -> Result<(Self, Vec<String>), toml::de::Error> {
        // Strict first. A file this build fully understands parses exactly as it always has —
        // one pass, serde's own spans, no second guess — and that is the overwhelmingly common
        // case. The lenient path below only ever runs on a file that has already failed.
        match toml::from_str::<Params>(text) {
            Ok(params) => Ok((params, Vec::new())),
            // Not an unknown-key problem: a syntax error, or a value of the wrong type. The
            // strict error is what gets reported, because it is the one carrying a line and a
            // column.
            Err(source) => {
                let Some((reparsed, ignored)) = without_unknown_keys(text) else {
                    return Err(source);
                };
                // Pruned, and what is left still does not parse — a real error sharing a file
                // with an inert one. This reports the real one, which costs the position: serde
                // is now looking at a table rather than at the text. The alternative was worse.
                // Returning the strict error here would name the key this release just declared
                // harmless as the reason the daemon will not start, and send whoever reads it to
                // delete a section that was never the problem.
                Ok((reparsed?, ignored))
            }
        }
    }

    /// Reject values that would produce a loop that cannot work, at startup rather than as
    /// a division by zero three seconds later.
    fn validate(&self, path: &Path) -> Result<(), ParamsError> {
        if self.control.hz == 0 || self.control.hz > 1000 {
            return Err(ParamsError::Rate {
                path: path.display().to_string(),
                got: self.control.hz,
            });
        }
        if let Some((key, reason)) = self.laser.check() {
            return Err(ParamsError::Laser {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        if let Some((key, reason)) = self.soccer.check() {
            return Err(ParamsError::Soccer {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        if let Some((key, reason)) = self.follow.check() {
            return Err(ParamsError::Follow {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        if let Some((key, reason)) = self.object.check() {
            return Err(ParamsError::Object {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        if let Some((key, reason)) = self.fetch.check() {
            return Err(ParamsError::Fetch {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        if let Some((key, reason)) = self.dock.check() {
            return Err(ParamsError::Dock {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        // Checked here rather than in `mediad`, so `robotctl configure` refuses to write it:
        // the daemon that would choke on this one is not the daemon whose gate the editor runs.
        if let Some(bitrate) = self.media.bitrate
            && !(BITRATE_MIN..=BITRATE_MAX).contains(&bitrate)
        {
            return Err(ParamsError::Bitrate {
                path: path.display().to_string(),
                got: bitrate,
                min: BITRATE_MIN,
                max: BITRATE_MAX,
            });
        }
        // Signed bounds, so a positive `_min` is somebody who wrote a magnitude: full stick
        // back would then walk the robot *forward*. Refused rather than taken as its absolute
        // value, because the editor should say which of the two readings it was not going to
        // guess.
        for (axis, min, max) in self.pad_drive.axes() {
            if !(min.is_finite() && max.is_finite() && min <= 0.0 && max >= 0.0) {
                return Err(ParamsError::PadDrive {
                    path: path.display().to_string(),
                    axis,
                    min,
                    max,
                });
            }
        }
        if let Some((key, reason)) = self.bus.invalid() {
            return Err(ParamsError::Bus {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        for (key, accel) in [
            ("accel_vx", self.policy.accel_vx),
            ("accel_vy", self.policy.accel_vy),
            ("accel_vyaw", self.policy.accel_vyaw),
        ] {
            if accel.is_some_and(|a| !(a.is_finite() && a >= 0.0)) {
                return Err(ParamsError::Policy {
                    path: path.display().to_string(),
                    key,
                    reason: "must be finite and nonnegative (0 is no limit)",
                });
            }
        }
        if let Some((key, reason)) = self.idle.invalid() {
            return Err(ParamsError::Idle {
                path: path.display().to_string(),
                key,
                reason,
            });
        }
        // Refused rather than clamped, like `control.hz`: the editor should say which value it
        // was not going to guess at. The floor is 10 because netpadd's 100 ms fallback tick must
        // not be faster than the cap, and below a few Hz a held stick would outrun robotd's deadman.
        if self.audio.volume > 100 {
            return Err(ParamsError::Audio {
                path: path.display().to_string(),
                reason: format!("audio.volume ({}) must be 0–100", self.audio.volume),
            });
        }
        if !(10..=100).contains(&self.netpad.max_hz) {
            return Err(ParamsError::Netpad {
                path: path.display().to_string(),
                reason: format!("netpad.max_hz ({}) must be 10–100", self.netpad.max_hz),
            });
        }
        // Gated on `enabled` because robotd loads this file too: a board not using netpad must
        // never fail to load over a section it does not read.
        if self.netpad.enabled {
            let n = &self.netpad;
            let reason = if n.stale_ms == 0 || n.stale_ms >= self.safety.deadman_ms {
                Some(format!(
                    "netpad.stale_ms ({}) must be above 0 and below safety.deadman_ms ({}) — \
                     past the deadman it would keep a stalled client's last stick going",
                    n.stale_ms, self.safety.deadman_ms
                ))
            } else if n.timeout_ms < n.stale_ms {
                Some(format!(
                    "netpad.timeout_ms ({}) must be at least netpad.stale_ms ({}) — the client is \
                     stopped before it counts as gone",
                    n.timeout_ms, n.stale_ms
                ))
            } else {
                None
            };
            if let Some(reason) = reason {
                return Err(ParamsError::Netpad {
                    path: path.display().to_string(),
                    reason,
                });
            }
        }
        let invalid = |key: &str, reason| ParamsError::PadSetting {
            path: path.display().to_string(),
            key: key.to_owned(),
            reason,
        };
        if !(self.pad_axes.deadzone.is_finite() && (0.0..1.0).contains(&self.pad_axes.deadzone)) {
            return Err(invalid("pad_axes.deadzone", "must be finite and in [0, 1)"));
        }
        for (key, binding) in self.pad_axes.bindings() {
            if !(binding.gain.is_finite() && binding.gain >= 0.0) {
                return Err(invalid(
                    &format!("{key}.gain"),
                    "must be finite and nonnegative",
                ));
            }
        }
        for (key, value) in [
            ("pad_head.neck_pitch_max", self.pad_head.neck_pitch_max),
            ("pad_head.head_pitch_max", self.pad_head.head_pitch_max),
            ("pad_head.head_yaw_max", self.pad_head.head_yaw_max),
            ("pad_head.head_roll_max", self.pad_head.head_roll_max),
            ("pad_head.max_speed", self.pad_head.max_speed),
            ("pad_body.pitch_max", self.pad_body.pitch_max),
            ("pad_body.roll_max", self.pad_body.roll_max),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(invalid(key, "must be finite and nonnegative"));
            }
        }
        if !(self.pad_head.expo.is_finite() && (0.0..=1.0).contains(&self.pad_head.expo)) {
            return Err(invalid("pad_head.expo", "must be finite and in [0, 1]"));
        }
        for (key, min, max) in std::iter::once((
            "pad_body.z".to_owned(),
            self.pad_body.z_min,
            self.pad_body.z_max,
        ))
        .chain(
            self.pad_roller
                .limits()
                .axes()
                .into_iter()
                .map(|(axis, min, max)| (format!("pad_roller.{axis}"), min, max)),
        ) {
            if !(min.is_finite() && max.is_finite() && min <= 0.0 && max >= 0.0) {
                return Err(invalid(
                    &key,
                    "min must be finite and nonpositive; max finite and nonnegative",
                ));
            }
        }
        // An inverted band would pause and resume on the same probability, every tick.
        let (pause, resume) = (self.pickup.pause_threshold, self.pickup.resume_threshold);
        if !(0.0 < resume && resume < pause && pause < 1.0) {
            return Err(ParamsError::Pickup {
                path: path.display().to_string(),
                pause,
                resume,
            });
        }
        // Zero would mean a pad that hands control back the instant it is let go of — in practice
        // between two stick reports — so the two drivers would alternate every tick.
        let idle = self.autonomous.pad_idle_s;
        if !idle.is_finite() || idle <= 0.0 {
            return Err(ParamsError::PadIdle {
                path: path.display().to_string(),
                got: idle,
            });
        }
        Ok(())
    }

    pub fn period(&self) -> std::time::Duration {
        std::time::Duration::from_secs_f64(1.0 / self.control.hz as f64)
    }
}

/// Drops every key under `prefix` the registry does not know, recursing into tables that hold
/// registry keys — `[pad_axes.drive.vyaw]` is three levels down — and naming each one dropped.
fn prune_fields(prefix: &str, fields: &mut toml::Table, ignored: &mut Vec<String>) {
    fields.retain(|key, value| {
        let path = format!("{prefix}.{key}");
        if path == "policy.skill" {
            prune_skills(value, ignored);
            return true;
        }
        if registry::entry_for(&path).is_some() {
            return true;
        }
        if registry::REGISTRY
            .iter()
            .any(|entry| entry.key.starts_with(&format!("{path}.")))
        {
            if let Some(children) = value.as_table_mut() {
                prune_fields(&path, children, ignored);
            }
            return true;
        }
        ignored.push(path);
        false
    });
}

/// Every key a `[[policy.skill]]` entry may carry, and its `params` table's — [`SkillDef`] and
/// [`SkillOverrides`] as serde names them. Pinned to the structs by
/// `skill_keys_are_every_skill_field`.
const SKILL_KEYS: &[&str] = &[
    "name",
    "path",
    "duration",
    "command",
    "command_min",
    "command_max",
    "unwind",
    "unwind_s",
    "chain",
    "entry_pose",
    "params",
];
const SKILL_PARAMS_KEYS: &[&str] = &["action_scale", "gain_ratio"];

/// [`prune_fields`] for the skill table, which the registry knows only as one entry.
///
/// **A skill entry is where a newer build's key is likeliest to land**, because `robotctl policy
/// add` writes it there: `entry_pose`, written by a build that has it, used to make an older build
/// refuse the whole file — and a `robotd` that will not start, over a skill nobody pressed.
/// Dropped and named instead, the skill still loads with what this build understands of it.
fn prune_skills(value: &mut toml::Value, ignored: &mut Vec<String>) {
    let Some(entries) = value.as_array_mut() else {
        return;
    };
    for entry in entries {
        let Some(fields) = entry.as_table_mut() else {
            continue;
        };
        let name = fields
            .get("name")
            .and_then(|n| n.as_str())
            .unwrap_or("?")
            .to_owned();
        fields.retain(|key, value| {
            if key == "params"
                && let Some(params) = value.as_table_mut()
            {
                params.retain(|k, _| {
                    let known = SKILL_PARAMS_KEYS.contains(&k);
                    if !known {
                        ignored.push(format!("policy.skill[{name}].params.{k}"));
                    }
                    known
                });
            }
            let known = SKILL_KEYS.contains(&key);
            if !known {
                ignored.push(format!("policy.skill[{name}].{key}"));
            }
            known
        });
    }
}

/// Re-parse a file that `deny_unknown_fields` rejected, dropping the keys this build has no
/// place for, and say which they were. `None` when nothing was dropped — the parse failed for
/// some other reason and the caller should report that instead.
///
/// **Why unknown keys are no longer fatal.** They were, and the reasoning was sound as far as it
/// went: a silently ignored `min_acheived_hz` leaves an operator believing they moved a threshold
/// they did not. What that argument missed is the other way a key becomes unknown — the build
/// changed underneath a file nobody typed into. A robot running a branch had `[chorale]` in its
/// `robotd.toml`; updating it to a `main` without that feature produced a `robotd` that would not
/// start, four consecutive rollbacks, and a bench session spent on a robot that was fine. The
/// section was inert. Refusing to run over it is a far larger penalty than the mistake it guards
/// against, and it lands on exactly the transitions — a downgrade, a branch, a release that
/// dropped a feature — where the operator did nothing wrong at all.
///
/// So the value is kept and the enforcement moved: every dropped key is named at `warn`, and
/// `robotctl configure` writes only keys the registry knows. What is gone is a robot that will
/// not walk because of a line in a config file that does nothing.
///
/// **The registry is the authority on what a key is**, not serde. It has to be: serde's answer
/// arrives as prose inside an error, and this needs the question asked per key. That is safe
/// because it is not a second copy of the schema —
/// [`registry::tests::the_registry_covers_every_key_exactly`] pins it to [`Params`] in both
/// directions, so a key the registry does not know is a key `Params` does not have.
///
/// `deny_unknown_fields` stays on the structs. It is what makes that test possible, and it is
/// the backstop here: if the registry ever did drift, the pruned table would still be rejected
/// rather than quietly deserialised into something else.
#[allow(clippy::type_complexity)]
fn without_unknown_keys(text: &str) -> Option<(Result<Params, toml::de::Error>, Vec<String>)> {
    let mut table: toml::Table = text.parse().ok()?;
    let mut ignored: Vec<String> = Vec::new();

    table.retain(|section, value| {
        let Some(fields) = value.as_table_mut() else {
            // A bare value at the top level — `hz = 50` written outside any section, which is
            // the shape a hand-edit takes when someone forgets the header. No registry key can
            // name it, and reporting it by its bare name is what tells them why.
            ignored.push(section.to_string());
            return false;
        };
        if !registry::has_section(section) {
            // Reported as the section rather than as each of its keys: `[chorale]` is one
            // decision someone made, not four mistakes.
            ignored.push(format!("[{section}]"));
            return false;
        }
        prune_fields(section, fields, &mut ignored);
        true
    });

    if ignored.is_empty() {
        // Nothing here was an unknown key, so the strict parse failed for a reason this cannot
        // help with. `None` says exactly that, and keeps the caller's two cases apart.
        return None;
    }
    ignored.sort();
    Some((toml::Value::Table(table).try_into::<Params>(), ignored))
}

/// What [`AudioParams::resolve_devices`] decided.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedAudio {
    pub playback: String,
    pub capture: String,
    /// The card the configured device named and this board lacks, when the fallback was taken.
    pub missing_card: Option<String>,
}

/// A speaker codec this crate knows how to set the level of, and the controls it does it with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpeakerCodec {
    /// The Zero 3W HAT's TLV320AIC3104 (card `aic3104`): `PCM Playback Volume`, 0–127, 0.5 dB
    /// a step with 127 at 0 dB, and `Line Playback Switch` on the output stage.
    Aic3104,
    /// The RK809 on the beta and face boards (card `rockchiprk809`): `DAC Playback Volume`,
    /// about 0.37 dB a step. It advertises 0–255 (−95 to −1.1 dB), but the 6.1 Rockchip kernel
    /// refuses anything above 252 with `Invalid argument` — and one refused write leaves the
    /// board's own level in place, so full volume has to be 252.
    Rk809,
}

impl SpeakerCodec {
    /// The codec behind an ALSA card id, if it is one of these.
    pub fn of_card(card: &str) -> Option<Self> {
        match card {
            "aic3104" => Some(Self::Aic3104),
            "rockchiprk809" => Some(Self::Rk809),
            _ => None,
        }
    }

    /// The `amixer cset` writes that put the speaker at `percent`.
    ///
    /// Both scales span the codec's top 45 dB rather than its whole range: a linear walk over
    /// all of it puts half the slider below anything audible across a room, and 1 % at −45 dB
    /// is quiet and still there. 0 % is a real mute — the output stage off on the AIC3104, the
    /// DAC at its floor (−95 dB) on the RK809, which has no mute of its own on this path.
    pub fn writes(self, percent: u8) -> Vec<(&'static str, String)> {
        let percent = u32::from(percent.min(100));
        // (register at full, register steps in 45 dB)
        let (top, span) = match self {
            Self::Aic3104 => (127, 90),
            // 252, not the advertised 255: see `Rk809`.
            Self::Rk809 => (252, 122),
        };
        let register = if percent == 0 {
            0
        } else {
            top - ((100 - percent) * span + 50) / 100
        };
        let pair = format!("{register},{register}");
        match self {
            Self::Aic3104 => vec![
                ("PCM Playback Volume", pair),
                (
                    "Line Playback Switch",
                    if percent == 0 { "off,off" } else { "on,on" }.to_owned(),
                ),
            ],
            Self::Rk809 => vec![("DAC Playback Volume", pair)],
        }
    }
}

/// Where the speaker level is written: a card, and which codec it is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpeakerMixer {
    pub card: String,
    pub codec: SpeakerCodec,
}

/// Write `percent` to the speaker's mixer, through `amixer` as `aic3104-init.sh` does.
/// Effective immediately, on whatever is playing.
pub fn set_speaker_volume(mixer: &SpeakerMixer, percent: u8) -> Result<(), String> {
    let card = &mixer.card;
    for (control, value) in mixer.codec.writes(percent) {
        let output = std::process::Command::new("amixer")
            .args(["-q", "-c", card, "cset", &format!("name={control}"), &value])
            .output()
            .map_err(|e| format!("cannot run amixer: {e}"))?;
        if !output.status.success() {
            return Err(format!(
                "amixer -c {card} {control}: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
    }
    Ok(())
}

/// The card id an ALSA device string names, when it names one by id: `plughw:aic3104`,
/// `hw:aic3104,0`, `plughw:CARD=aic3104,DEV=0`. `None` for anything else.
fn named_card(device: &str) -> Option<&str> {
    let (plugin, args) = device.split_once(':')?;
    if plugin != "hw" && plugin != "plughw" {
        return None;
    }
    let first = args.split(',').next()?;
    let card = first.strip_prefix("CARD=").unwrap_or(first);
    // A numeric card is an index, not an id: nothing to match against /proc/asound/cards.
    (!card.is_empty() && !card.bytes().all(|b| b.is_ascii_digit())).then_some(card)
}

/// The card ids in the text of `/proc/asound/cards`, whose card lines read
/// ` 0 [rockchiprk809  ]: simple-card - rockchip-rk809` (each followed by a description line).
pub fn alsa_card_ids(proc_asound_cards: &str) -> Vec<String> {
    proc_asound_cards
        .lines()
        .filter_map(|line| {
            let (index, rest) = line.trim_start().split_once(' ')?;
            if index.is_empty() || !index.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            let id = rest
                .trim_start()
                .strip_prefix('[')?
                .split(']')
                .next()?
                .trim();
            (!id.is_empty()).then(|| id.to_owned())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    /// The camera's yaw ships as the fleet's measured value, and pitch as none: changing either
    /// is a new fleet measurement, recorded with [`FLEET_CAMERA_YAW_DEG`].
    #[test]
    fn the_camera_correction_defaults_to_the_fleet_calibration() {
        let object = ObjectParams::default();
        assert_eq!(FLEET_CAMERA_YAW_DEG, 3.0);
        assert_eq!(object.camera_yaw_deg, 3.0);
        assert_eq!(object.camera_pitch_deg, 0.0);
    }

    /// `footstep_control` is the one switch: off is a robot without footsteps whatever the paths
    /// say; on (the default, so a fetch needs no `configure`) resolves both files to the org
    /// repo's place in the library, where `updaterd` keeps them; a path overrides; the roller
    /// never footsteps. And the footstep policy's scale and filter are its own — 1.0 and none —
    /// not the gait's 0.9 and 0.7, which is what October ran it with.
    fn followed_grasp(library: &std::path::Path, manifest: Option<&str>) -> PathBuf {
        followed(&GRASP_SKILL_V3, library, manifest)
    }

    fn followed(hub: &HubSkill, library: &std::path::Path, manifest: Option<&str>) -> PathBuf {
        let dir = library.join(hub.repo).join(FOLLOWED_REVISION);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(hub.file), b"onnx").unwrap();
        match manifest {
            Some(text) => std::fs::write(dir.join("manifest.json"), text).unwrap(),
            None => {
                let _ = std::fs::remove_file(dir.join("manifest.json"));
            }
        }
        dir.join(hub.file)
    }

    /// **The grasp is a skill as soon as `updaterd` has put its file in the library** — no
    /// `policy add`, and with the range it was trained on. Before that it is not one at all, so a
    /// controller is never built around a network that is not there. Its manifest's own numbers
    /// win when it gives them, a range only when it gives both bounds.
    #[test]
    fn the_followed_grasp_is_a_skill_once_its_file_is_there() {
        let library = tempfile::tempdir().unwrap();
        let p = PolicyParams::default();
        let grasp = |p: &PolicyParams| {
            p.resolved_skills_in(None, library.path())
                .into_iter()
                .find(|s| s.name == GRASP_SKILL_V3.name)
        };
        assert!(grasp(&p).is_none());

        let path = followed_grasp(library.path(), None);
        let skill = grasp(&p).expect("installed, so a skill");
        assert_eq!(skill.path.as_deref(), Some(path.as_path()));
        assert_eq!(skill.command, [0.10, 0.0, 0.0]);
        assert_eq!(skill.command_min, Some([0.07, -0.05, -FRAC_PI_2]));
        assert_eq!(skill.command_max, Some([0.13, 0.05, FRAC_PI_2]));
        assert_eq!(skill.duration, 3.0);
        assert_eq!(skill.entry_pose, EntryPose::Standing);
        assert!(skill.command_range().is_ok());

        // A manifest with no machine-readable range: ours.
        followed_grasp(
            library.path(),
            Some(
                r#"{"name":"object-grasp-v3","kind":"episodic","entry_pose":"standing",
                    "duration_s":2.5,"action_scale":1.0,"mouth":"policy",
                    "command":{"encoding":"constant","idle":[0,0,0],"twist":"prose"}}"#,
            ),
        );
        let skill = grasp(&p).unwrap();
        assert_eq!(skill.duration, 2.5);
        assert_eq!(skill.params.action_scale, Some(1.0));
        assert_eq!(skill.command_min, Some([0.07, -0.05, -FRAC_PI_2]));

        // A retrain that declares its range moves the robot's with it.
        followed_grasp(
            library.path(),
            Some(r#"{"command":{"default":[0.11,0,0],"min":[0.08,-0.05,0],"max":[0.14,0.05,0]}}"#),
        );
        let skill = grasp(&p).unwrap();
        assert_eq!(skill.command, [0.11, 0.0, 0.0]);
        assert_eq!(skill.command_min, Some([0.08, -0.05, 0.0]));
        assert_eq!(skill.command_max, Some([0.14, 0.05, 0.0]));
        assert_eq!(skill.duration, GRASP_SKILL_V3.duration);

        // Half a range is not one.
        followed_grasp(library.path(), Some(r#"{"command":{"min":[0.0,0.0,0.0]}}"#));
        assert_eq!(
            grasp(&p).unwrap().command_min,
            Some([0.07, -0.05, -FRAC_PI_2])
        );

        // A manifest that does not parse is no manifest, not no skill.
        followed_grasp(library.path(), Some("{not json"));
        assert_eq!(grasp(&p).unwrap().duration, GRASP_SKILL_V3.duration);
    }

    /// **A robot set up by hand moves to the followed grasp with nobody editing its config.** The
    /// entry `policy add object-grasp-v2 apirrone/…` wrote points into a repo the org's copy
    /// replaced: it gives way once the org's copy is installed, and runs until then. A file loaded
    /// from anywhere else is somebody's choice and stays.
    #[test]
    fn a_grasp_added_from_the_old_repo_gives_way_to_the_followed_one() {
        let library = tempfile::tempdir().unwrap();
        let old = library
            .path()
            .join("apirrone/microduck-object-grasp-v2/main/policy.onnx");
        let configured = |path: PathBuf| PolicyParams {
            skills: vec![SkillDef {
                name: GRASP_SKILL.name.to_owned(),
                path: Some(path),
                duration: 3.0,
                command: [0.10, 0.0, 0.0],
                command_min: Some([0.07, -0.06, 0.0]),
                command_max: Some([0.13, 0.04, 0.0]),
                ..Default::default()
            }],
            ..Default::default()
        };
        let path_of = |p: &PolicyParams| {
            p.resolved_skills_in(None, library.path())
                .into_iter()
                .filter(|s| s.name == GRASP_SKILL.name)
                .map(|s| s.path.unwrap())
                .collect::<Vec<_>>()
        };

        let by_hand = configured(old.clone());
        assert_eq!(
            path_of(&by_hand),
            std::slice::from_ref(&old),
            "nothing to give way to yet"
        );

        let followed = followed(&GRASP_SKILL, library.path(), None);
        assert_eq!(path_of(&by_hand), std::slice::from_ref(&followed));

        let own = PathBuf::from("/home/duck/grasp_og9.onnx");
        assert_eq!(path_of(&configured(own.clone())), [own]);
        // The org's copy added by hand is the same file, and stays an entry of its own.
        assert_eq!(path_of(&configured(followed.clone())), [followed]);
    }

    /// **A fresh robot walks and sits on the production networks once they are installed**, on the
    /// set's until then, and a slot somebody set or emptied is theirs. The roller keeps its own.
    #[test]
    fn the_followed_gaits_are_the_walking_modes_defaults_once_installed() {
        let library = tempfile::tempdir().unwrap();
        let set = |name: &str| PathBuf::from(POLICY_DIR).join(name);
        let mut p = PolicyParams::default();
        let before = p.resolved_in(None, library.path());
        assert_eq!(before.walk, set("velstand.onnx"));
        assert_eq!(before.sitstand, Some(set("alpha_sitstand.onnx")));

        let install = |repo: &str| {
            let file = library_path_in(library.path(), repo, GAIT_FILE);
            std::fs::create_dir_all(file.parent().unwrap()).unwrap();
            std::fs::write(&file, b"onnx").unwrap();
            file
        };
        let (walk, seat) = (install(WALK_REPO), install(SITSTAND_REPO));
        let after = p.resolved_in(None, library.path());
        assert_eq!(after.walk, walk);
        assert_eq!(after.sitstand, Some(seat));
        assert_eq!(after.action_scale, before.action_scale);
        assert_eq!(after.legs_lowpass, before.legs_lowpass);

        p.mode = Mode::Roller;
        let roller = p.resolved_in(None, library.path());
        assert_eq!(roller.walk, set("roller.onnx"));
        assert_eq!(roller.sitstand, Some(set("alpha_sitstand.onnx")));

        p.mode = Mode::Walk;
        p.walk = Some(PathBuf::from("/home/duck/mine.onnx"));
        p.sitstand = Some(PathBuf::from("none"));
        let own = p.resolved_in(None, library.path());
        assert_eq!(own.walk, PathBuf::from("/home/duck/mine.onnx"));
        assert_eq!(own.sitstand, None);
    }

    /// **A fresh robot fetches with a grasp it has.** The default `[fetch] skill` is one `updaterd`
    /// installs, told no angle; the one that takes the angle is installed too, for `[fetch] skill`.
    #[test]
    fn the_default_fetch_skill_is_followed_and_so_is_the_one_told_the_angle() {
        let skill = FetchParams::default().skill;
        assert_eq!(skill, GRASP_SKILL.name);
        assert!(HUB_SKILLS.iter().any(|hub| hub.name == skill));
        let library = tempfile::tempdir().unwrap();
        for hub in HUB_SKILLS {
            followed(hub, library.path(), None);
        }
        let skills = PolicyParams::default().resolved_skills_in(None, library.path());
        let third = |name: &str| {
            let skill = skills.iter().find(|s| s.name == name).unwrap();
            [skill.command_min.unwrap()[2], skill.command_max.unwrap()[2]]
        };
        assert_eq!(third(GRASP_SKILL_V3.name), [-FRAC_PI_2, FRAC_PI_2]);
        assert_eq!(third(GRASP_SKILL.name), [0.0, 0.0]);
    }

    /// Every followed model is the org's, and moves off every repo it names as replaced.
    #[test]
    fn every_followed_model_comes_from_the_org() {
        for model in FOLLOWED_MODELS {
            assert!(model.repo.starts_with("pollen-robotics/"), "{}", model.repo);
            assert!(!model.superseded.contains(&model.repo), "{}", model.name);
            assert!(model.dir().ends_with("main"), "{}", model.dir().display());
        }
        for file in FOOTSTEPS_FILES {
            assert_eq!(
                footsteps_library_path(file),
                FOLLOWED_MODELS[0].dir().join(file)
            );
        }
        for hub in HUB_SKILLS {
            assert!(
                FOLLOWED_MODELS
                    .iter()
                    .any(|m| m.repo == hub.repo && m.files == [hub.file]),
                "{}",
                hub.name
            );
        }
    }

    #[test]
    fn footstep_control_resolves_to_the_library_files() {
        assert!(PolicyParams::default().footstep_control);
        assert!(
            Params::parse("")
                .expect("an empty file loads")
                .0
                .policy
                .footstep_control,
            "an empty robotd.toml must leave footstep control on"
        );
        let mut p = PolicyParams {
            footsteps: Some(PathBuf::from("/tmp/f.onnx")),
            footstep_control: false,
            ..Default::default()
        };
        let off = p.resolved_with(None);
        assert_eq!((off.footsteps, off.footstep_planner), (None, None));

        p.footstep_control = true;
        p.footsteps = None;
        let on = p.resolved_with(None);
        assert_eq!(
            on.footsteps.as_deref(),
            Some(std::path::Path::new(
                "/var/lib/robot/policies/pollen-robotics/microduck-footsteps-v2/main/footsteps.onnx"
            ))
        );
        assert_eq!(
            on.footstep_planner,
            Some(footsteps_library_path("footstepnet.onnx"))
        );
        assert_eq!(on.action_scale, 0.9);
        assert_eq!(on.legs_lowpass, Some(0.7));
        assert_eq!(on.footsteps_action_scale, 1.0);
        assert_eq!(on.footsteps_legs_lowpass, None);
        assert!(on.footsteps_level_feet, "on by default");

        p.footsteps = Some(PathBuf::from("/tmp/f.onnx"));
        p.footsteps_legs_lowpass = Some(0.7);
        let overridden = p.resolved_with(None);
        assert_eq!(overridden.footsteps, Some(PathBuf::from("/tmp/f.onnx")));
        assert_eq!(overridden.footsteps_legs_lowpass, Some(0.7));

        p.mode = Mode::Roller;
        assert_eq!(p.resolved_with(None).footsteps, None);
    }

    /// [`Slot::as_str`] must be the *serde key*, because `robotctl policy load` writes
    /// `policy.<slot>` into `robotd.toml` with it. A display name that merely reads well —
    /// `sit_stand`, `groundPick` — would write a key `Params` then ignores as unknown, and the
    /// symptom is a load that reports success and changes nothing until the next reboot proves
    /// it never stuck.
    ///
    /// The registry is the right thing to check against rather than `PolicyParams`'s fields,
    /// because it is itself pinned complete against serde's own field list.
    #[test]
    fn every_slot_is_a_registry_key() {
        for slot in super::Slot::ALL {
            let key = slot.config_key();
            let entry = crate::registry::REGISTRY
                .iter()
                .find(|e| e.key == key)
                .unwrap_or_else(|| panic!("{key} is not a key of robotd.toml"));
            assert_eq!(
                entry.kind,
                crate::registry::Kind::OptionalPath,
                "{key} must be a path slot"
            );
        }
    }

    /// A partial binding keeps the rest of its mode's default, an unknown nested key is dropped
    /// rather than taking the bindings with it, and every out-of-range value is refused.
    #[test]
    fn controller_partial_overrides_and_invalid_values() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, "[pad_axes.drive.vyaw]\ngain = 0.5\n").unwrap();
        let params = Params::load(&path, true).unwrap();
        assert_eq!(params.pad_axes.drive.vyaw.gain, 0.5);
        assert!(params.pad_axes.drive.vyaw.invert);
        assert_eq!(
            params.pad_axes.drive.vyaw.source,
            pad_axes::AxisSource::RightX
        );
        // An unrelated future setting must not erase the recognized nested bindings.
        std::fs::write(
            &path,
            "[pad_axes.drive.vyaw]\ngain = 0.5\nfuture_setting = true\n",
        )
        .unwrap();
        assert_eq!(
            Params::load(&path, true).unwrap().pad_axes.drive.vyaw.gain,
            0.5
        );
        for text in [
            "[pad_axes]\ndeadzone = 1.0",
            "[pad_axes]\ndeadzone = nan",
            "[pad_axes.drive.vx]\ngain = -1.0",
            "[pad_axes.drive.vx]\ngain = inf",
            "[pad_axes.drive.vx]\nsource = 'typo'",
            "[pad_head]\nhead_yaw_max = -1.0",
            "[pad_head]\nexpo = 1.5",
            "[pad_head]\nmax_speed = -1.0",
            "[pad_body]\nz_min = 0.01",
            "[pad_roller]\nvx_max = -0.2",
        ] {
            std::fs::write(&path, text).unwrap();
            assert!(Params::load(&path, true).is_err(), "accepted {text}");
        }
    }

    /// **The set says what skills a robot has.** Adding a tenth policy used to mean two edits
    /// in this repository and a daemon release to carry them; it is a tag on the Hub now.
    #[test]
    fn a_set_manifest_decides_which_policies_are_skills() {
        let manifest: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                // A gait: perpetual, so not something to ask for by name.
                { "file": "alpha_walking.onnx", "kind": "perpetual" },
                // A perpetual one-shot: no length of its own, so it takes a config entry rather
                // than appearing.
                { "file": "flamingo.onnx", "kind": "perpetual",
                  "unwind_s": 1.5, "command": { "idle": [0, 0, 0] } },
                { "file": "roulade.onnx", "kind": "episodic", "duration_s": 1.0, "chain": true },
                { "file": "ball_kick_left.onnx", "name": "kick_left",
                  "kind": "episodic", "duration_s": 0.5 },
                { "file": "new_trick.onnx", "kind": "episodic", "duration_s": 2.0,
                  "action_scale": 0.8 }
            ]
        }))
        .unwrap();

        let skills: Vec<(&str, f64)> = manifest
            .skills()
            .map(|p| (p.file.as_str(), p.duration_s.unwrap()))
            .collect();
        assert_eq!(
            skills,
            vec![
                ("roulade.onnx", 1.0),
                ("ball_kick_left.onnx", 0.5),
                ("new_trick.onnx", 2.0)
            ],
            "gaits and perpetual one-shots are not skills on their own"
        );
    }

    /// An official set entry says its pose the way a single-policy repo does, and the skill
    /// carries it; an entry that says nothing, or prose, is standing.
    #[test]
    fn a_set_entry_says_whether_it_starts_seated() {
        let manifest: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                { "file": "scoot.onnx", "kind": "episodic", "duration_s": 2.0,
                  "entry_pose": "seated" },
                { "file": "roulade.onnx", "kind": "episodic", "duration_s": 1.0 },
                { "file": "bow.onnx", "kind": "episodic", "duration_s": 4.0,
                  "entry_pose": "standing, feet together" }
            ]
        }))
        .unwrap();
        let poses: Vec<(String, EntryPose)> = builtin_skills(Some(&manifest))
            .into_iter()
            .map(|s| (s.name, s.entry_pose))
            .collect();
        assert_eq!(
            poses,
            vec![
                ("scoot".to_owned(), EntryPose::Seated),
                ("roulade".to_owned(), EntryPose::Standing),
                ("bow".to_owned(), EntryPose::Standing),
            ]
        );
    }

    /// **A set cannot shadow a skill the daemon drives itself.**
    ///
    /// The manifest lives on the Hub, so nothing in this repository can check it before a board
    /// downloads it — the guard has to be on the board. `ground_pick` and `sit_toggle` have their
    /// own arm of the cascade, and a set entry answering to either name would put a second
    /// network behind it, fed an all-zero command it was never trained on.
    ///
    /// The guard is on the name, and this pins what that does and does not cover: a set that
    /// mislabels a scripted policy without renaming it produces a junk skill under its own file
    /// stem. That shadows nothing and is visible in `robotctl policy list`; catching it would
    /// take a hardcoded list of our filenames, which is what this manifest exists to remove.
    #[test]
    fn a_set_cannot_shadow_a_skill_the_daemon_drives() {
        let manifest: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                // Named as the daemon's own: shadowing, and refused.
                { "file": "alpha_sitstand.onnx", "name": "sit_toggle",
                  "kind": "episodic", "duration_s": 2.0 },
                // Mislabelled but not renamed: a junk skill, and it is allowed through.
                { "file": "alpha_ground_pick.onnx", "kind": "episodic", "duration_s": 4.0 },
                // Labelled correctly: episodic on a phase command is the ground pick, and the
                // encoding keeps it out of the skill list whatever it is called.
                { "file": "roller_crouch.onnx", "name": "crouch", "kind": "episodic",
                  "duration_s": 3.5, "mode": "roller",
                  "command": { "encoding": "phase", "period_s": 5.0, "end_phase": 0.7 } },
                { "file": "roulade.onnx", "kind": "episodic", "duration_s": 1.0 }
            ]
        }))
        .unwrap();

        let claimed: Vec<String> = manifest.skills().map(|p| p.skill_name()).collect();
        assert_eq!(
            claimed,
            vec!["alpha_ground_pick".to_string(), "roulade".to_string()],
            "sit_toggle is refused, the phase-encoded crouch is the ground pick; the mislabelled \
             one is a visible mistake, not a trap"
        );
    }

    /// A name is the role and a file is the training run, so `ball_kick_left.onnx` answers to
    /// `kick_left` while `roulade.onnx` needs no name at all.
    #[test]
    fn a_set_policy_names_itself_after_its_file_unless_it_says_otherwise() {
        let manifest: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                { "file": "roulade.onnx" },
                { "file": "ball_kick_left.onnx", "name": "kick_left" }
            ]
        }))
        .unwrap();
        let names: Vec<String> = manifest.policies.iter().map(|p| p.skill_name()).collect();
        assert_eq!(names, ["roulade", "kick_left"]);
    }

    /// A manifest that says nothing this build understands must not empty the robot. An older
    /// set, or one written by a newer publisher, falls back rather than removing every skill.
    #[test]
    fn a_set_manifest_with_no_skills_falls_back() {
        let manifest: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [{ "file": "alpha_walking.onnx", "kind": "perpetual" }]
        }))
        .unwrap();
        assert!(
            manifest
                .policies
                .iter()
                .all(|p| p.kind.as_deref() != Some("episodic")),
            "nothing here is a skill, so builtin_skills keeps the three it knows"
        );
    }

    /// The manifest the set actually publishes, as this build reads it. One place to see the
    /// whole shape; the tests below take it apart.
    fn published_set() -> super::SetManifest {
        serde_json::from_value(serde_json::json!({
            "schema_version": 1,
            "policies": [
                { "file": "alpha_walking.onnx", "kind": "perpetual" },
                { "file": "alpha_stand.onnx",   "kind": "perpetual" },
                { "file": "roller.onnx",        "kind": "perpetual", "mode": "roller",
                  "action_scale": 0.8 },
                { "file": "alpha_sitstand.onnx", "name": "sitstand", "kind": "scripted",
                  "command": { "encoding": "posture_flag", "slot": "twist.vx",
                               "sit": 1.0, "stand": 0.0, "idle": [0.0, 0.0, 0.0] },
                  "ramp_s": 2.5, "unwind_s": 1.5 },
                { "file": "alpha_ground_pick.onnx", "name": "ground_pick", "kind": "episodic",
                  "duration_s": 2.8,
                  "command": { "encoding": "phase", "slots": "twist.vx,twist.vy",
                               "period_s": 4.0, "end_phase": 0.7 } },
                { "file": "roller_crouch.onnx", "name": "crouch", "kind": "episodic",
                  "duration_s": 3.5, "mode": "roller", "action_scale": 0.8,
                  "command": { "encoding": "phase", "slots": "twist.vx,twist.vy",
                               "period_s": 5.0, "end_phase": 0.7 } },
                { "file": "roulade.onnx",         "kind": "episodic", "duration_s": 1.0,
                  "chain": true },
                { "file": "ball_kick_left.onnx",  "name": "kick_left",  "kind": "episodic",
                  "duration_s": 0.5 },
                { "file": "ball_kick_right.onnx", "name": "kick_right", "kind": "episodic",
                  "duration_s": 0.5 }
            ]
        }))
        .unwrap()
    }

    /// **The set says how fast its own ground pick runs, per mode.** The pick's cycle and the
    /// crouch's were literals here — 4.0 and 3.0 — and the crouch is trained on a 5 s cycle, so
    /// a board ran it at 3 s until somebody noticed. A phase-encoded episodic entry tagged with
    /// a mode is that mode's ground pick, and its numbers are the defaults.
    #[test]
    fn the_set_declares_each_modes_ground_pick() {
        let set = published_set();

        let walk = super::PolicyParams::default().resolved_with(Some(&set));
        assert_eq!(walk.ground_pick_period, 4.0);
        assert_eq!(walk.ground_pick_end_phase, 0.7);
        assert_eq!(
            walk.ground_pick_action_scale, 1.0,
            "the pick says nothing, mode default"
        );

        let roller = super::PolicyParams {
            mode: super::Mode::Roller,
            ..Default::default()
        }
        .resolved_with(Some(&set));
        assert_eq!(
            roller.ground_pick_period, 5.0,
            "the crouch's own cycle, not the literal"
        );
        assert_eq!(roller.ground_pick_action_scale, 0.8);
        assert!(
            roller.ground_pick.unwrap().ends_with("roller_crouch.onnx"),
            "and the slot still loads the crouch"
        );
    }

    /// The file is a list of decisions: a `[policy]` key still beats the set.
    #[test]
    fn a_config_key_overrides_the_sets_ground_pick_timing() {
        let set = published_set();
        let tuned = super::PolicyParams {
            mode: super::Mode::Roller,
            ground_pick_period: Some(6.0),
            ground_pick_action_scale: Some(0.7),
            ..Default::default()
        }
        .resolved_with(Some(&set));
        assert_eq!(tuned.ground_pick_period, 6.0);
        assert_eq!(tuned.ground_pick_action_scale, 0.7);
        assert_eq!(
            tuned.ground_pick_end_phase, 0.7,
            "there is no key for the cutoff"
        );
    }

    /// **The set says how the sit↔stand is timed.** The rise was a literal second and the
    /// shutdown sit a literal four; the scripted posture-flag entry carries both.
    #[test]
    fn the_set_declares_the_sitstands_timing() {
        let set = published_set();
        let resolved = super::PolicyParams::default().resolved_with(Some(&set));
        assert_eq!(resolved.sitstand_rise_s, 1.5);
        assert_eq!(resolved.sitstand_ramp_s, 2.5);
        assert!(
            resolved.sitstand.unwrap().ends_with("alpha_sitstand.onnx"),
            "scripted is recorded, not turned into a skill"
        );
    }

    /// **A phase-encoded or posture-flag policy is never a zero-command skill.** Both are driven
    /// by the daemon through commands it generates; loading either as a generic one-shot would
    /// run it on all-zeros. The published set's skills are exactly the three the prototype had.
    #[test]
    fn the_published_set_yields_the_three_skills_and_nothing_else() {
        let set = published_set();
        let resolved = super::PolicyParams::default().resolved_with(Some(&set));
        let names: Vec<&str> = resolved.skills.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["roulade", "kick_left", "kick_right"]);
        let roulade = &resolved.skills[0];
        assert_eq!(roulade.duration, 1.0);
        assert!(roulade.chain);
    }

    /// **Absence is the prototype.** No manifest, or one that predates these fields, resolves to
    /// the literals the daemon has always used — a board is never left with a pick that will not
    /// end or a rise that never hands back.
    #[test]
    fn a_set_that_says_nothing_about_timing_leaves_the_prototypes_numbers() {
        let old: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                { "file": "alpha_ground_pick.onnx", "kind": "scripted" },
                { "file": "roller_crouch.onnx", "kind": "scripted" },
                { "file": "alpha_sitstand.onnx", "kind": "perpetual" },
                { "file": "roulade.onnx", "kind": "episodic", "duration_s": 1.0, "chain": true }
            ]
        }))
        .unwrap();
        for manifest in [None, Some(&old)] {
            let walk = super::PolicyParams::default().resolved_with(manifest);
            assert_eq!(walk.ground_pick_period, 4.0);
            assert_eq!(
                walk.ground_pick_end_phase,
                super::DEFAULT_GROUND_PICK_END_PHASE
            );
            assert_eq!(walk.ground_pick_action_scale, 1.0);
            assert_eq!(walk.sitstand_rise_s, super::DEFAULT_SITSTAND_RISE_S);
            assert_eq!(walk.sitstand_ramp_s, super::DEFAULT_SITSTAND_RAMP_S);
            let roller = super::PolicyParams {
                mode: super::Mode::Roller,
                ..Default::default()
            }
            .resolved_with(manifest);
            assert_eq!(roller.ground_pick_period, 3.0);
            assert_eq!(roller.ground_pick_action_scale, 0.8);
        }
    }

    /// A phase entry with a `period_s` but no `encoding` is still a phase entry — the field
    /// means nothing else — and one with no `end_phase` hands back at the prototype's cutoff.
    #[test]
    fn a_period_alone_makes_a_phase_entry() {
        let set: super::SetManifest = serde_json::from_value(serde_json::json!({
            "policies": [
                { "file": "alpha_ground_pick.onnx", "kind": "episodic", "duration_s": 3.5,
                  "command": { "period_s": 5.0 } }
            ]
        }))
        .unwrap();
        assert_eq!(
            set.ground_pick(super::Mode::Walk),
            Some(super::PhaseTiming {
                period_s: 5.0,
                end_phase: 0.7,
                action_scale: None
            })
        );
        assert_eq!(set.skills().count(), 0, "not a zero-command skill");
        assert_eq!(
            set.ground_pick(super::Mode::Roller),
            None,
            "untagged means walking"
        );
    }

    /// The shipped mapping: A sits, B picks up, the bumpers say yes and no, Y is excited, X is free.
    #[test]
    fn the_default_bindings() {
        let pad = super::PadParams::default();
        assert_eq!(pad.a, "sit_toggle");
        assert_eq!(pad.b, "ground_pick");
        assert_eq!(pad.x, "");
        assert_eq!(pad.y, "excited");
        assert_eq!(pad.lb, "yes");
        assert_eq!(pad.rb, "no");
    }

    /// **A key a newer build wrote into a skill entry is dropped, not fatal** — the skill loads
    /// with what this build knows of it, and the rest of the file with it.
    #[test]
    fn an_unknown_key_in_a_skill_entry_drops_the_key_not_the_file() {
        let text = "[control]\nhz = 50\n\n[[policy.skill]]\nname = \"scoot\"\nduration = 2.5\n\
                    entry_pose = \"seated\"\nsomething_newer = 3\n[policy.skill.params]\ngain_ratio = 0.5\n\
                    later = 1\n";
        let (params, ignored) = Params::parse(text).expect("parses");
        assert_eq!(
            ignored,
            vec![
                "policy.skill[scoot].params.later".to_owned(),
                "policy.skill[scoot].something_newer".to_owned(),
            ]
        );
        let scoot = &params.policy.skills[0];
        assert!(scoot.entry_pose == EntryPose::Seated && scoot.duration == 2.5);
        assert_eq!(scoot.params.gain_ratio, Some(0.5));
    }

    /// A pose this build does not know is standing — the default — not a file refused. A
    /// future build adding a third pose must not stop an older `robotd` from starting.
    #[test]
    fn an_unknown_entry_pose_is_standing_not_fatal() {
        let text = "[[policy.skill]]\nname = \"x\"\nduration = 1.0\nentry_pose = \"lying\"\n";
        let (params, ignored) = Params::parse(text).expect("parses");
        assert!(ignored.is_empty());
        assert_eq!(params.policy.skills[0].entry_pose, EntryPose::Standing);
    }

    /// The manifest's two words, and what people write for the second. Prose is not a claim.
    #[test]
    fn entry_pose_reads_the_two_words_and_nothing_else() {
        assert_eq!(EntryPose::from_manifest("seated"), Some(EntryPose::Seated));
        assert_eq!(
            EntryPose::from_manifest(" Sitting "),
            Some(EntryPose::Seated)
        );
        assert_eq!(
            EntryPose::from_manifest("standing"),
            Some(EntryPose::Standing)
        );
        assert_eq!(
            EntryPose::from_manifest(
                "sitting, after the official alpha_sitstand policy sits the duck down"
            ),
            None
        );
    }

    /// The pruner's list of skill keys is every field serde knows, and nothing else — or a key a
    /// build *does* understand would be pruned, or one it does not would still be fatal.
    #[test]
    fn skill_keys_are_every_skill_field() {
        let full = SkillDef {
            name: "x".into(),
            path: Some(PathBuf::from("/x.onnx")),
            duration: 1.0,
            command: [1.0; 3],
            command_min: Some([0.0; 3]),
            command_max: Some([2.0; 3]),
            unwind: [1.0; 3],
            unwind_s: 1.0,
            chain: true,
            entry_pose: EntryPose::Seated,
            params: SkillOverrides {
                action_scale: Some(1.0),
                gain_ratio: Some(1.0),
            },
        };
        let table = toml::Table::try_from(&full).expect("serialises");
        let mut keys: Vec<&str> = table.keys().map(String::as_str).collect();
        let mut expected = SKILL_KEYS.to_vec();
        keys.sort();
        expected.sort();
        assert_eq!(keys, expected);
        let params = table["params"].as_table().expect("params");
        let mut keys: Vec<&str> = params.keys().map(String::as_str).collect();
        let mut expected = SKILL_PARAMS_KEYS.to_vec();
        keys.sort();
        expected.sort();
        assert_eq!(keys, expected);
    }

    /// **The D-pad stopped being bindable, and a robot still carrying the old key boots.** It is
    /// an unknown key now, so it is ignored and named rather than refusing the whole file.
    #[test]
    fn the_retired_dpad_down_binding_is_ignored_and_named() {
        let (_, ignored) =
            super::without_unknown_keys("[pad]\ndpad_down = \"sit_toggle\"\n").unwrap();
        assert_eq!(ignored, ["pad.dpad_down"]);
    }

    /// Binding one button leaves the rest alone — the file is a list of decisions, and rebinding
    /// X must not silently take the ground pick off B.
    #[test]
    fn binding_one_button_leaves_the_others() {
        let params: super::Params =
            toml::from_str("[pad]\nx = \"polite-bow\"\n").expect("a pad section");
        assert_eq!(params.pad.x, "polite-bow");
        assert_eq!(params.pad.b, "ground_pick", "untouched");
        assert_eq!(params.pad.a, "sit_toggle", "untouched");
    }

    /// An empty binding is a button switched off on purpose, which is different from a button
    /// bound to something that does not exist — `padd` sends nothing rather than a bad name.
    #[test]
    fn an_empty_binding_is_a_button_switched_off() {
        let params: super::Params = toml::from_str("[pad]\nb = \"\"\n").unwrap();
        assert_eq!(params.pad.skill("b"), Some(""));
        assert_eq!(params.pad.skill("nonsense"), None, "not a button at all");
    }

    /// Every bindable button must be reachable through the accessors, or `robotctl pad bind`
    /// would refuse a button the config file happily accepts.
    #[test]
    fn every_listed_button_can_be_read_and_bound() {
        let mut pad = super::PadParams::default();
        for button in super::PadParams::BUTTONS {
            assert!(pad.skill(button).is_some(), "{button} is not readable");
            assert!(pad.bind(button, "polite-bow"), "{button} is not bindable");
            assert_eq!(pad.skill(button), Some("polite-bow"));
        }
        assert!(!pad.bind("triangle", "x"), "and nothing else is");
    }

    /// **Absence resolves to the three a robot has always had.** A board updating onto this
    /// writes no config and runs no migration, and still has its kicks and its roulade.
    #[test]
    fn no_configured_skills_means_the_built_in_three() {
        let resolved = super::PolicyParams::default().resolved();
        let names: Vec<&str> = resolved.skills.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, vec!["roulade", "kick_left", "kick_right"]);
        assert!(
            resolved.skills.iter().all(|s| s.resolved_path().is_some()),
            "each names a file"
        );
    }

    /// Adding one skill does not mean re-declaring the others — the file is a list of decisions.
    /// A rule where config replaced the lot would make forgetting an entry a silent removal.
    #[test]
    fn a_new_skill_is_added_without_re_declaring_the_built_ins() {
        use std::path::PathBuf;

        let params = super::PolicyParams {
            skills: vec![super::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from(
                    "/var/lib/robot/policies/x/y/main/policy.onnx",
                )),
                duration: 4.0,
                chain: false,
                ..Default::default()
            }],
            ..Default::default()
        };

        let names: Vec<String> = params
            .resolved()
            .skills
            .iter()
            .map(|s| s.name.clone())
            .collect();
        assert_eq!(names, ["roulade", "kick_left", "kick_right", "polite-bow"]);
    }

    /// Naming a built-in changes it and keeps its place in the priority order — a retuned
    /// roulade must not become the last thing the cascade considers.
    #[test]
    fn naming_a_built_in_retunes_it_in_place() {
        let params = super::PolicyParams {
            skills: vec![super::SkillDef {
                name: "roulade".into(),
                path: None,
                duration: 2.5,
                chain: false,
                params: super::SkillOverrides {
                    action_scale: Some(0.7),
                    ..Default::default()
                },
                ..Default::default()
            }],
            ..Default::default()
        };

        let resolved = params.resolved();
        assert_eq!(resolved.skills[0].name, "roulade", "still first");
        assert_eq!(resolved.skills[0].duration, 2.5);
        assert_eq!(resolved.skills[0].params.action_scale, Some(0.7));
        assert_eq!(resolved.skills.len(), 3, "and nothing was added");
    }

    /// The `"none"` sentinel removes a built-in, so taking one away needs no second mechanism —
    /// it is the same word that switches off a policy slot.
    #[test]
    fn a_built_in_can_be_switched_off_by_name() {
        use std::path::PathBuf;

        let params = super::PolicyParams {
            skills: vec![super::SkillDef {
                name: "kick_left".into(),
                path: Some(PathBuf::from("none")),
                duration: 0.5,
                chain: false,
                ..Default::default()
            }],
            ..Default::default()
        };

        let names: Vec<String> = params
            .resolved()
            .skills
            .iter()
            .map(|s| s.name.clone())
            .collect();
        assert_eq!(names, ["roulade", "kick_right"]);
    }

    /// A skill with no path runs `<name>.onnx` from this robot's own set, so a built-in needs no
    /// path written and a fetched one carries what `policy load` recorded.
    #[test]
    fn a_skill_without_a_path_runs_its_own_name() {
        let resolved = super::PolicyParams::default().resolved();
        let roulade = &resolved.skills[0];
        assert_eq!(
            roulade.resolved_path().unwrap(),
            std::path::Path::new(super::POLICY_DIR).join("roulade.onnx")
        );
        // The kicks are the exception the built-ins spell out: their files are named for the
        // training run, not the role.
        let kick = resolved
            .skills
            .iter()
            .find(|s| s.name == "kick_left")
            .unwrap();
        assert!(
            kick.resolved_path()
                .unwrap()
                .ends_with("ball_kick_left.onnx"),
            "{:?}",
            kick.resolved_path()
        );
    }

    /// **A skill slot is the file the skill runs.** `robotctl policy load roulade <file>` writes
    /// `[policy] roulade`, and until this the daemon reported that file in the slot while the
    /// `roulade` skill went on running the built-in — a load that changed the report and nothing
    /// else.
    #[test]
    fn a_skill_slot_override_is_what_the_skill_runs() {
        use std::path::PathBuf;

        let params = super::PolicyParams {
            roulade: Some(PathBuf::from("/srv/roll.onnx")),
            kick_left: Some(PathBuf::from("/srv/left.onnx")),
            ..Default::default()
        };
        let resolved = params.resolved();

        let file = |name: &str| {
            resolved
                .skills
                .iter()
                .find(|s| s.name == name)
                .and_then(|s| s.resolved_path())
        };
        assert_eq!(file("roulade"), Some(PathBuf::from("/srv/roll.onnx")));
        assert_eq!(file("kick_left"), Some(PathBuf::from("/srv/left.onnx")));
        assert!(
            file("kick_right")
                .unwrap()
                .ends_with("ball_kick_right.onnx"),
            "an untouched slot keeps the built-in"
        );
        // And the report agrees with the list, in both directions.
        assert_eq!(resolved.roulade, file("roulade"));
        assert_eq!(resolved.kick_left, file("kick_left"));
        assert_eq!(resolved.kick_right, file("kick_right"));
    }

    /// The slot beats a `[[policy.skill]]` entry of the same name: `policy load` is the later,
    /// more explicit decision, and it keeps the entry's timing.
    #[test]
    fn a_skill_slot_overrides_the_entry_path_and_keeps_its_timing() {
        use std::path::PathBuf;

        let params = super::PolicyParams {
            roulade: Some(PathBuf::from("/srv/roll.onnx")),
            skills: vec![super::SkillDef {
                name: "roulade".into(),
                path: Some(PathBuf::from("/srv/other.onnx")),
                duration: 2.5,
                chain: true,
                ..Default::default()
            }],
            ..Default::default()
        };
        let roulade = params
            .resolved()
            .skills
            .into_iter()
            .find(|s| s.name == "roulade")
            .unwrap();
        assert_eq!(roulade.path, Some(PathBuf::from("/srv/roll.onnx")));
        assert_eq!(roulade.duration, 2.5);
    }

    /// `"none"` in a skill slot switches the skill off, exactly as it does in the entry.
    #[test]
    fn a_skill_slot_set_to_none_removes_the_skill() {
        use std::path::PathBuf;

        let params = super::PolicyParams {
            kick_right: Some(PathBuf::from("none")),
            ..Default::default()
        };
        let resolved = params.resolved();
        let names: Vec<&str> = resolved.skills.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["roulade", "kick_left"]);
        assert_eq!(resolved.kick_right, None, "and the report says so");
    }

    /// **A policy that does not end itself needs the daemon to end it.**
    ///
    /// `polite-bow` is episodic: four seconds later it is standing again, so the window simply
    /// expires and walk takes over a robot that is upright. The published flamingo is not — it
    /// holds a foot up until told otherwise — and handing back mid-hold would give walk a robot
    /// balanced on one leg. `unwind` is the daemon supplying the ending, which is what makes a
    /// perpetual policy usable as a one-shot at all.
    #[test]
    fn a_skill_can_declare_how_it_comes_back() {
        let params = super::PolicyParams {
            skills: vec![super::SkillDef {
                name: "flamingo".into(),
                path: Some(std::path::PathBuf::from("/srv/flamingo.onnx")),
                duration: 5.0,
                chain: false,
                // [flag, side, 0]: lift, then stand back on two feet before handing over.
                command: [1.0, 1.0, 0.0],
                unwind: [0.0, 1.0, 0.0],
                unwind_s: 3.0,
                ..Default::default()
            }],
            ..Default::default()
        };
        let resolved = params.resolved();
        let flamingo = resolved.skills.last().unwrap();
        assert_eq!(flamingo.command, [1.0, 1.0, 0.0]);
        assert_eq!(flamingo.unwind, [0.0, 1.0, 0.0]);
        assert_eq!(flamingo.unwind_s, 3.0);
    }

    /// **A command range is both ends or neither, and it refuses rather than clamps.** Inside,
    /// bounds included, is no refusal; outside names the axis, the value and what it may be; an
    /// axis whose bounds are equal — the object grasp's third — says "exactly".
    #[test]
    fn a_command_range_names_the_axis_that_is_outside_it() {
        let range = CommandRange::new([0.05, -0.05, 0.0], [0.15, 0.05, 0.0]).expect("a range");
        for inside in [
            [0.10, 0.0, 0.0],
            [0.05, -0.05, 0.0],
            [0.15, 0.05, 0.0],
            [0.11, -0.02, 0.0],
        ] {
            assert_eq!(range.refusal(inside), None, "{inside:?}");
        }
        for (outside, says) in [
            (
                [1.0, 0.0, 0.0],
                "command x is 1, outside the allowed 0.05 to 0.15",
            ),
            (
                [0.04, 0.0, 0.0],
                "command x is 0.04, outside the allowed 0.05 to 0.15",
            ),
            (
                [0.10, 0.5, 0.0],
                "command y is 0.5, outside the allowed -0.05 to 0.05",
            ),
            (
                [0.10, -0.06, 0.0],
                "command y is -0.06, outside the allowed -0.05 to 0.05",
            ),
            ([0.10, 0.0, 0.2], "command z is 0.2, and must be exactly 0"),
            ([f64::NAN, 0.0, 0.0], "command x is NaN"),
        ] {
            let reason = range.refusal(outside).expect("outside");
            assert!(reason.contains(says), "{outside:?}: {reason}");
        }

        assert!(
            CommandRange::new([0.2, 0.0, 0.0], [0.1, 0.0, 0.0])
                .unwrap_err()
                .contains("min 0.2 is above max 0.1")
        );
        assert!(CommandRange::new([0.0; 3], [f64::INFINITY, 0.0, 0.0]).is_err());
    }

    /// **One rule for whether a skill takes a twist, and it fails closed.** No range is no
    /// command, a malformed range is no command, numbers that are not numbers are no command —
    /// and inside a declared range is the only yes. A pinned axis takes minus zero and nothing
    /// else, however near.
    #[test]
    fn a_skill_takes_a_command_only_inside_a_range_it_declares() {
        let skill = |min: Option<[f64; 3]>, max: Option<[f64; 3]>| SkillDef {
            name: "object-grasp".into(),
            duration: 3.0,
            command: [0.10, 0.0, 0.0],
            command_min: min,
            command_max: max,
            ..Default::default()
        };
        let ranged = skill(Some([0.05, -0.05, 0.0]), Some([0.15, 0.05, 0.0]));
        assert_eq!(ranged.command_refusal([0.11, -0.02, 0.0]), None);
        assert_eq!(ranged.command_refusal([0.11, -0.02, -0.0]), None);
        assert!(
            ranged
                .command_refusal([0.11, -0.02, 1e-9])
                .unwrap()
                .contains("exactly 0")
        );
        assert!(
            ranged
                .command_refusal([0.11, -0.02, -1e-9])
                .unwrap()
                .contains("exactly 0")
        );
        assert!(
            ranged
                .command_refusal([1.0, 0.0, 0.0])
                .unwrap()
                .contains("command x")
        );
        assert!(
            ranged
                .command_refusal([f64::NAN, 0.0, 0.0])
                .unwrap()
                .contains("finite")
        );
        assert!(
            ranged
                .command_refusal([0.1, f64::NEG_INFINITY, 0.0])
                .unwrap()
                .contains("finite")
        );

        // No range: not even the skill's own stored twist, and never the all-zero one.
        let plain = skill(None, None);
        for command in [[0.10, 0.0, 0.0], [0.0; 3], [1.0, 0.5, 0.3]] {
            let reason = plain.command_refusal(command).expect("refused");
            assert!(reason.contains("declares no command range"), "{reason}");
        }
        let half = skill(Some([0.05, -0.05, 0.0]), None);
        assert!(
            half.command_refusal([0.10, 0.0, 0.0])
                .unwrap()
                .contains("until its config entry is fixed")
        );
    }

    /// The range is read from a `[[policy.skill]]` entry, absent is none, and half of one is a
    /// skill that loads — the file is never refused over it — but says what is wrong with it.
    #[test]
    fn a_skill_entry_carries_its_command_range() {
        let parse = |extra: &str| -> SkillDef {
            toml::from_str(&format!(
                "name = \"object-grasp\"\nduration = 3.0\ncommand = [0.10, 0.0, 0.0]\n{extra}"
            ))
            .expect("a skill entry")
        };
        let plain = parse("");
        assert_eq!(plain.command_range(), Ok(None));
        assert_eq!(plain.command_range_problem(), None);
        assert!(!toml::to_string(&plain).unwrap().contains("command_m"));

        let ranged = parse("command_min = [0.05, -0.05, 0.0]\ncommand_max = [0.15, 0.05, 0.0]\n");
        assert_eq!(
            ranged.command_range(),
            Ok(Some(CommandRange {
                min: [0.05, -0.05, 0.0],
                max: [0.15, 0.05, 0.0],
            }))
        );
        assert_eq!(ranged.command_range_problem(), None);

        let half = parse("command_min = [0.05, -0.05, 0.0]\n");
        assert!(half.command_range().unwrap_err().contains("no command_max"));
        assert!(half.command_range_problem().unwrap().contains("refuse"));

        // A stored constant its own range would refuse still runs, and is named.
        let outside = parse("command_min = [0.2, 0.0, 0.0]\ncommand_max = [0.3, 0.0, 0.0]\n");
        assert!(outside.command_range().unwrap().is_some());
        let problem = outside.command_range_problem().unwrap();
        assert!(problem.contains("stored command x is 0.1"), "{problem}");
    }

    /// And the common case declares none of it. A zero command with no unwind is what every
    /// one-shot published so far is, and writing that out would be noise in every config file.
    #[test]
    fn the_built_ins_need_no_command_or_unwind() {
        for skill in super::PolicyParams::default().resolved().skills {
            assert_eq!(skill.command, [0.0; 3], "{} drives on zeros", skill.name);
            assert_eq!(skill.unwind_s, 0.0, "{} ends itself", skill.name);
        }
    }

    /// **A config that disables the walking slot must not panic.**
    ///
    /// It reached a board: `robotctl policy load walk none` wrote `walk = "none"`, and resolving
    /// that killed the control thread — the daemon stayed up answering its socket while the robot
    /// stopped ticking, and a restart panicked again at startup because the file still said it.
    /// One line in a config file must never be able to do that.
    #[test]
    fn disabling_the_walking_slot_falls_back_rather_than_panicking() {
        use super::{Mode, PolicyParams, Slot};
        use std::path::PathBuf;

        for mode in [Mode::Walk, Mode::Roller] {
            let mut params = PolicyParams {
                mode,
                ..Default::default()
            };
            params.set_slot(Slot::Walk, Some(PathBuf::from("none")));
            let resolved = params.resolved();
            assert!(
                resolved.walk.starts_with(super::POLICY_DIR),
                "{mode:?} must fall back to its own walking policy, got {}",
                resolved.walk.display()
            );
        }
    }

    /// Every *other* slot may legitimately be switched off, which is what running a community
    /// policy that owns the whole command block needs. Only `walk` is special.
    #[test]
    fn every_other_slot_can_be_switched_off() {
        use super::{PolicyParams, Slot};
        use std::path::PathBuf;

        let mut params = PolicyParams::default();
        for slot in Slot::ALL {
            params.set_slot(slot, Some(PathBuf::from("none")));
        }
        let resolved = params.resolved();
        for slot in Slot::ALL {
            if slot == Slot::Walk {
                continue;
            }
            assert_eq!(resolved.slot(slot), None, "{slot} must be off");
        }
    }

    /// **The default policy path must not be inside the release directory.**
    ///
    /// That coupling is the whole thing this move undoes: while it held, a gait retrain needed a
    /// daemon release and a daemon fix re-shipped six megabytes of unchanged weights. It would
    /// also come back silently — a default rewritten in terms of `RELEASE_DIR` still resolves to
    /// a real file on a real board, and nothing else would notice.
    #[test]
    fn the_default_policies_live_outside_the_release() {
        let resolved = super::PolicyParams::default().resolved();
        for slot in super::Slot::ALL {
            let Some(path) = resolved.slot(slot) else {
                continue;
            };
            assert!(
                path.starts_with(super::POLICY_DIR),
                "{slot} resolves to {}",
                path.display()
            );
            assert!(
                !path.starts_with(super::RELEASE_DIR),
                "{slot} is back inside the release: {}",
                path.display()
            );
        }
    }

    /// Round-tripping every slot through its own name, so a rename cannot half-land: `parse`
    /// and `as_str` disagreeing would make a slot loadable under a name nothing reports.
    #[test]
    fn slot_names_round_trip() {
        for slot in super::Slot::ALL {
            assert_eq!(super::Slot::parse(slot.as_str()), Some(slot));
        }
        assert_eq!(super::Slot::parse("groundpick"), None);
        assert_eq!(super::Slot::parse(""), None);
    }

    /// The accessors have to agree with `resolved()`, which is the function everything
    /// downstream actually consumes. A `slot()` that read the wrong field would report one
    /// policy while the loop ran another.
    #[test]
    fn slot_accessors_agree_with_the_resolved_paths() {
        use super::{PolicyParams, Slot};
        use std::path::PathBuf;

        let mut params = PolicyParams::default();
        for slot in Slot::ALL {
            params.set_slot(slot, Some(PathBuf::from(format!("/tmp/{slot}.onnx"))));
        }
        let resolved = params.resolved();
        for slot in Slot::ALL {
            assert_eq!(
                params.slot(slot).as_deref(),
                Some(std::path::Path::new(&format!("/tmp/{slot}.onnx"))),
                "{slot} reads back what was set"
            );
            assert_eq!(
                resolved.slot(slot),
                Some(std::path::Path::new(&format!("/tmp/{slot}.onnx"))),
                "{slot} resolves to its override"
            );
        }
    }

    /// Clearing an override must fall back to the mode's default rather than emptying the slot —
    /// that is the whole of `policy reset`, and getting it wrong would leave a robot with no gait
    /// after an undo.
    #[test]
    fn clearing_a_slot_falls_back_to_the_mode_default() {
        use super::{PolicyParams, Slot};
        use std::path::PathBuf;

        let mut params = PolicyParams::default();
        params.set_slot(Slot::Walk, Some(PathBuf::from("/tmp/mine.onnx")));
        assert!(params.resolved().walk.ends_with("mine.onnx"));

        params.set_slot(Slot::Walk, None);
        assert_eq!(
            params.resolved().walk,
            std::path::Path::new(super::POLICY_DIR).join("velstand.onnx"),
            "reset must restore the default, not empty the slot"
        );
    }

    use super::*;

    /// **Every row of `DETECTORS` has its section**, and nothing else does: a row without one is a
    /// detector `mediad` can never be told the threshold of, and `Params::detector` the only map.
    #[test]
    fn every_detector_has_a_section() {
        let params = Params::default();
        for kind in DETECTORS {
            assert!(
                params.detector(kind.name).is_some(),
                "[{}_detector] is missing from Params",
                kind.name
            );
            assert!(
                crate::registry::has_section(&format!("{}_detector", kind.name)),
                "[{}_detector] is missing from the registry",
                kind.name
            );
            assert_eq!(kind.files()[0], format!("{}_detect.rknn", kind.name));
        }
        assert_eq!(params.detector("cat"), None);
        // The overlay is off and the follower's subscription is not: a section off still names
        // its models.
        let duck = detector_kind(Some("duck")).unwrap();
        assert!(params.duck_detector.models(duck).is_empty());
        assert_eq!(
            params.duck_detector.models_for(duck)[0],
            PathBuf::from("/opt/robot/detector/duck/current/duck_detect.rknn")
        );
        assert_eq!(
            params
                .person_detector
                .threshold(detector_kind(Some("person")).unwrap()),
            0.45
        );
        // The object detector is a row like the others, off like the others (as an overlay), and
        // fetched unasked like the others: a fetch needs it, and nobody should have to ask.
        let object = detector_kind(Some("object")).unwrap();
        assert!(!params.object_detector.enabled);
        assert!(params.object_detector.models(object).is_empty());
        assert_eq!(
            params.object_detector.models_for(object)[0],
            PathBuf::from("/opt/robot/detector/object/current/object_detect.rknn")
        );
        assert_eq!(params.object_detector.threshold(object), 0.6);
        let on_demand: Vec<&str> = DETECTORS
            .iter()
            .filter(|kind| kind.on_demand)
            .map(|kind| kind.name)
            .collect();
        assert!(on_demand.is_empty(), "{on_demand:?}");
        // From the org, and a robot that installed the first copy moves off it on its own.
        assert_eq!(object.repo, "pollen-robotics/microduck-object-detector");
        assert_eq!(object.superseded, ["apirrone/microduck-object-detector"]);
        for kind in DETECTORS {
            assert!(kind.repo.starts_with("pollen-robotics/"), "{}", kind.repo);
            assert!(!kind.superseded.contains(&kind.repo), "{}", kind.name);
        }
    }

    fn write(dir: &std::path::Path, body: &str) -> std::path::PathBuf {
        let path = dir.join("robotd.toml");
        std::fs::write(&path, body).unwrap();
        path
    }

    /// The capture device is derived from the playback one, and the derivation must be
    /// idempotent: an operator who writes the full ALSA spec gets the device they wrote,
    /// not one with a second subdevice glued on that no card answers to.
    #[test]
    fn the_capture_device_does_not_double_its_subdevice() {
        let plain = AudioParams {
            device: "plughw:aic3104".to_owned(),
            ..AudioParams::default()
        };
        assert_eq!(plain.capture_device(), "plughw:aic3104,0");

        let spelled_out = AudioParams {
            device: "plughw:aic3104,0".to_owned(),
            ..AudioParams::default()
        };
        assert_eq!(spelled_out.capture_device(), "plughw:aic3104,0");
    }

    /// A board without the configured card plays and records on ALSA's `default`, which the
    /// board's own ALSA configuration routes; one with it is untouched.
    #[test]
    fn a_missing_audio_card_falls_back_to_the_alsa_default() {
        let beta = alsa_card_ids(concat!(
            " 0 [rockchiprk809  ]: simple-card - rockchip-rk809\n",
            "                      rockchip-rk809\n",
            " 1 [facemic        ]: simple-card - face-mic\n",
            "                      face-mic\n",
        ));
        assert_eq!(beta, ["rockchiprk809", "facemic"]);

        let params = AudioParams::default();
        let resolved = params.resolve_devices(&beta);
        assert_eq!(resolved.playback, "default");
        assert_eq!(resolved.capture, "default");
        assert_eq!(resolved.missing_card.as_deref(), Some("aic3104"));

        let zero3 = alsa_card_ids(" 0 [aic3104        ]: simple-card - aic3104\n");
        let resolved = params.resolve_devices(&zero3);
        assert_eq!(resolved.playback, "plughw:aic3104");
        assert_eq!(resolved.capture, "plughw:aic3104,0");
        assert_eq!(resolved.missing_card, None);

        // Spellings that name a card are checked; ones that do not are used as written.
        assert_eq!(named_card("plughw:CARD=aic3104,DEV=0"), Some("aic3104"));
        assert_eq!(named_card("hw:aic3104,0"), Some("aic3104"));
        assert_eq!(named_card("hw:1,0"), None);
        assert_eq!(named_card("default"), None);
        assert_eq!(named_card("dmix:aic3104"), None);
        let custom = AudioParams {
            device: "speaker".to_owned(),
            ..AudioParams::default()
        };
        assert_eq!(custom.resolve_devices(&[]).playback, "speaker");
    }

    /// An unprovisioned board must still come up. A daemon that refuses to start because a
    /// config file is absent is far harder to diagnose on a robot than one running on
    /// documented defaults.
    #[test]
    fn a_missing_default_file_falls_back_to_defaults() {
        let dir = tempfile::tempdir().unwrap();
        let p = Params::load(&dir.path().join("absent.toml"), false).unwrap();
        assert_eq!(p.control.hz, 50);
    }

    /// But a file named explicitly on the command line must exist — silently ignoring
    /// `--params /path/typo.toml` would run the robot on settings nobody chose.
    #[test]
    fn an_explicitly_named_missing_file_is_an_error() {
        let dir = tempfile::tempdir().unwrap();
        assert!(Params::load(&dir.path().join("absent.toml"), true).is_err());
    }

    /// Both layers in one directory, as `Params::load_layered` takes them.
    fn layers(dir: &std::path::Path, base: &str, user: Option<&str>) -> (PathBuf, PathBuf) {
        let base_path = dir.join("base.toml");
        let user_path = dir.join("user.toml");
        std::fs::write(&base_path, base).unwrap();
        if let Some(user) = user {
            std::fs::write(&user_path, user).unwrap();
        }
        (base_path, user_path)
    }

    /// The whole point of the user layer: what the owner set wins, key by key, and what the
    /// image set and the owner did not touch is still the image's — so the next image can move
    /// it.
    #[test]
    fn the_user_layer_wins_key_by_key_over_the_base() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(
            dir.path(),
            "[bus]\nport = \"/dev/ttyS2\"\n[control]\nhz = 50\n",
            Some("[control]\nhz = 100\n"),
        );
        let p = Params::load_layered(&base, &user, true).unwrap();
        assert_eq!(p.control.hz, 100, "the user's value");
        assert_eq!(
            p.bus.port, "/dev/ttyS2",
            "the base's, untouched by the user"
        );
        assert!(p.user_layer_rejected.is_none());
    }

    #[test]
    fn no_user_layer_is_the_base_alone() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(dir.path(), "[control]\nhz = 75\n", None);
        let p = Params::load_layered(&base, &user, true).unwrap();
        assert_eq!(p.control.hz, 75);
        assert!(p.user_layer_rejected.is_none());
    }

    /// A broken user layer must not take the robot down: it would take the update path down
    /// with it, and no update replaces this file any more. The base runs, and the reason is
    /// kept for `robotd`'s health to report — naming the file somebody has to fix.
    #[test]
    fn a_user_layer_that_does_not_parse_is_set_aside() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(
            dir.path(),
            "[control]\nhz = 75\n",
            Some("[control\nhz = 100\n"),
        );
        let p = Params::load_layered(&base, &user, true).expect("the robot still starts");
        assert_eq!(p.control.hz, 75, "the base alone");
        let why = p.user_layer_rejected.expect("and says why");
        assert!(why.contains("user.toml"), "names the file to fix: {why}");
    }

    /// Validation runs on the merged robot, not on either half: `hz = 0` parses fine and is
    /// still a loop that cannot run.
    #[test]
    fn a_user_layer_that_fails_validation_is_set_aside() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(
            dir.path(),
            "[control]\nhz = 75\n",
            Some("[control]\nhz = 0\n"),
        );
        let p = Params::load_layered(&base, &user, true).unwrap();
        assert_eq!(p.control.hz, 75);
        assert!(p.user_layer_rejected.is_some());
    }

    /// The base is the image's, and an image that ships a broken one is a broken image: that
    /// stays fatal, exactly as a broken single file was.
    #[test]
    fn a_broken_base_is_still_fatal() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(dir.path(), "[control\n", Some("[control]\nhz = 100\n"));
        assert!(Params::load_layered(&base, &user, true).is_err());
    }

    /// An image that still writes a section under its old name, under a user layer written by an
    /// editor that uses the new one, is one section — not a duplicate the loader refuses.
    #[test]
    fn renamed_sections_merge_across_layers() {
        let dir = tempfile::tempdir().unwrap();
        let (base, user) = layers(
            dir.path(),
            "[imu_head]\nenabled = true\n",
            Some("[pad_imu_head_control]\ngain = 0.5\n"),
        );
        let p = Params::load_layered(&base, &user, true).unwrap();
        assert!(
            p.pad_imu_head_control.enabled,
            "from the base, under its old name"
        );
        assert_eq!(p.pad_imu_head_control.gain, 0.5, "from the user layer");
        assert!(p.user_layer_rejected.is_none());
    }

    /// A list replaces, it does not merge: otherwise a user layer could add a skill and never
    /// remove one.
    #[test]
    fn a_user_list_replaces_the_base_list() {
        let base: toml::Table = "[policy]\n[[policy.skill]]\nname = \"a\"\nduration = 1.0\n\
                                 [[policy.skill]]\nname = \"b\"\nduration = 1.0\n"
            .parse()
            .unwrap();
        let user: toml::Table = "[[policy.skill]]\nname = \"b\"\nduration = 2.0\n"
            .parse()
            .unwrap();
        let merged = merge_layers(base, user);
        let skills = merged["policy"]["skill"].as_array().unwrap();
        assert_eq!(skills.len(), 1);
        assert_eq!(skills[0]["name"].as_str(), Some("b"));
    }

    /// Only the provisioned path is layered. A file somebody named — a simulated duck's, a
    /// bench override — means exactly what it says.
    #[test]
    fn only_the_provisioned_path_has_a_user_layer() {
        assert_eq!(
            user_layer_for(Path::new(DEFAULT_PATH)),
            Some(PathBuf::from(USER_PATH))
        );
        assert_eq!(user_layer_for(Path::new("/tmp/duck-sim/robotd.toml")), None);
    }

    /// Partial files are the normal case — a board overrides the port and nothing else.
    #[test]
    fn absent_sections_take_their_defaults() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[bus]\nport = \"/dev/ttyUSB0\"\n");
        let p = Params::load(&path, true).unwrap();
        assert_eq!(p.bus.port, "/dev/ttyUSB0");
        assert_eq!(p.control.hz, 50);
        assert_eq!(p.update_gate.stall_periods, 25);
    }

    /// [`QUALITY_LABELS`] is what the registry offers and what the file may contain, and
    /// [`Quality::ALL`] is what the daemon can do — a rung in one and not the other is either a
    /// choice the editor writes and `mediad` cannot read, or a mode nobody can select.
    /// **An absent `[media.intrinsics]` stays `None`.** Only a per-robot solve goes in the config;
    /// the family calibration is `mediad`'s fallback, so that `Some` here means, unambiguously,
    /// that this robot was measured — which is what lets `media.video` tag `source: "robot"` versus
    /// `"family"`. `CameraIntrinsics::alpha` is still the family solve `mediad` reads.
    #[test]
    fn an_absent_intrinsics_table_is_none_not_the_family() {
        assert_eq!(MediaParams::default().intrinsics, None);

        let parsed: Params = toml::from_str("[media]\nbitrate = 2000\n").expect("parses");
        assert_eq!(parsed.media.intrinsics, None, "absent key");
        let parsed: Params = toml::from_str("").expect("parses");
        assert_eq!(parsed.media.intrinsics, None, "absent table");

        // The family solve is a real calibration, just not stored here.
        assert_eq!(CameraIntrinsics::alpha().width, 1280);

        let parsed: Params = toml::from_str(
            "[media.intrinsics]\nwidth = 640\nheight = 360\nfx = 500.0\nfy = 501.0\ncx = 320.0\ncy = 180.0\n",
        )
        .expect("parses");
        let own = parsed.media.intrinsics.expect("this robot's own");
        assert_eq!(
            (own.width, own.fx),
            (640, 500.0),
            "a written table is this robot's own solve"
        );
        assert!(own.distortion.is_empty());
    }

    #[test]
    fn every_quality_label_round_trips() {
        assert_eq!(QUALITY_LABELS.len(), Quality::ALL.len());
        for (label, quality) in QUALITY_LABELS.iter().zip(Quality::ALL) {
            assert_eq!(*label, quality.label());
            let parsed: Params =
                toml::from_str(&format!("[media]\nquality = \"{label}\"\n")).expect("parses");
            assert_eq!(parsed.media.quality, quality);
        }
    }

    /// [`MEDIA_SOURCE_LABELS`] is what the registry offers and what the file may contain, and
    /// [`MediaSource::ALL`] is what `mediad` can build. A name in one and not the other is either
    /// a choice the editor writes and `mediad` cannot read, or a source nobody can select.
    #[test]
    fn every_media_source_label_round_trips() {
        assert_eq!(MEDIA_SOURCE_LABELS.len(), MediaSource::ALL.len());
        for (label, source) in MEDIA_SOURCE_LABELS.iter().zip(MediaSource::ALL) {
            assert_eq!(*label, source.label());
            let parsed: Params =
                toml::from_str(&format!("[media]\nsource = \"{label}\"\n")).expect("parses");
            assert_eq!(parsed.media.source, source);
        }
    }

    #[test]
    fn every_media_sensor_label_round_trips() {
        assert_eq!(MEDIA_SENSOR_LABELS.len(), MediaSensor::ALL.len());
        for (label, sensor) in MEDIA_SENSOR_LABELS.iter().zip(MediaSensor::ALL) {
            assert_eq!(*label, sensor.label());
            let parsed: Params =
                toml::from_str(&format!("[media]\nsensor = \"{label}\"\n")).expect("parses");
            assert_eq!(parsed.media.sensor, sensor);
            if let Some(forced) = sensor.forced() {
                assert_eq!(
                    forced.label(),
                    *label,
                    "a forced choice is the sensor's own name"
                );
            }
        }
    }

    /// The board decides unless a sensor is named, and an unset key is `board`.
    #[test]
    fn the_head_camera_is_the_boards_unless_forced() {
        use board::Board;
        let unset: Params = toml::from_str("").unwrap();
        assert_eq!(unset.media.sensor, MediaSensor::Board);
        assert_eq!(
            MediaSensor::Board.resolve(Board::Zero3),
            CameraSensor::Imx219
        );
        assert_eq!(
            MediaSensor::Board.resolve(Board::Beta),
            CameraSensor::Gc2093
        );
        assert_eq!(
            MediaSensor::Imx219.resolve(Board::Beta),
            CameraSensor::Imx219
        );
    }

    /// **The key that was replaced must not come back as a silent default.** A robot carrying the
    /// old `camera = false` gets the unknown-key warning and this build's default — the camera —
    /// which is a board that starts using a camera it may not have. Better than refusing to boot
    /// over an inert key (the `[chorale]` rule), and only defensible if the warning names it, so
    /// this pins that the key is *ignored* rather than parsed into something.
    #[test]
    fn the_retired_camera_boolean_is_ignored_and_named() {
        let (_, ignored) = without_unknown_keys("[media]\ncamera = false\n").unwrap();
        assert_eq!(ignored, ["media.camera"]);

        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[media]\ncamera = false\n");
        let media = Params::load(&path, true)
            .expect("an inert key must not stop the robot")
            .media;
        assert_eq!(
            media.source,
            MediaSource::Camera,
            "the retired key must not still be steering the source"
        );
    }

    /// The labels are `webrtcsink`'s own property nicknames — the strings that get set on the
    /// element. `gcc`, not `googcc`: a nickname this file spelled its own way would be a config
    /// key that parses, validates, saves, and then silently leaves the element on its default.
    #[test]
    fn every_congestion_label_round_trips() {
        assert_eq!(CONGESTION_LABELS.len(), CongestionControl::ALL.len());
        for (label, mode) in CONGESTION_LABELS.iter().zip(CongestionControl::ALL) {
            assert_eq!(*label, mode.nick());
            let parsed: Params =
                toml::from_str(&format!("[media]\ncongestion_control = \"{label}\"\n"))
                    .expect("parses");
            assert_eq!(parsed.media.congestion_control, mode);
        }
        // `gcc` is webrtcsink's own default, so a robot with no key set must land there — naming
        // it must not change what every robot has been running.
        assert_eq!(
            MediaParams::default().congestion_control,
            CongestionControl::Gcc
        );
    }

    /// The starting bitrate follows the picture unless somebody says otherwise — the whole
    /// reason `bitrate` is optional rather than a number to keep in step by hand.
    #[test]
    fn an_unset_bitrate_follows_the_quality() {
        let mut media = MediaParams::default();
        for quality in Quality::ALL {
            media.quality = quality;
            assert_eq!(media.bitrate_resolved(), quality.default_bitrate());
        }
        media.bitrate = Some(3_000_000);
        assert_eq!(media.bitrate_resolved(), 3_000_000);
    }

    /// **A camera runs at the configured rung and a test pattern does not**, which is the whole
    /// of [`MediaParams::geometry`]. Every rung, so a `quality` edit cannot start reaching the
    /// pattern by accident.
    #[test]
    fn only_a_camera_runs_at_the_configured_quality() {
        let mut media = MediaParams::default();
        for quality in Quality::ALL {
            media.quality = quality;

            media.source = MediaSource::Camera;
            assert_eq!(
                media.geometry(),
                (quality.width(), quality.height(), quality.fps()),
                "a camera streams {}",
                quality.label()
            );

            media.source = MediaSource::Test;
            assert_eq!(
                media.geometry(),
                TEST_PATTERN_GEOMETRY,
                "a test pattern ignores {}",
                quality.label()
            );
        }
    }

    /// The pattern's geometry has to satisfy the same two constraints every [`Quality`] rung does
    /// — 16:9, and both axes a multiple of 8 for the encoder's macroblocks — because it goes
    /// through the same capsfilter and the same encoder. A rate of zero would be a still image.
    #[test]
    fn the_test_pattern_is_16_9_and_encodable() {
        let (width, height, fps) = TEST_PATTERN_GEOMETRY;
        assert_eq!(width % 8, 0, "width {width} is not a multiple of 8");
        assert_eq!(height % 8, 0, "height {height} is not a multiple of 8");
        assert_eq!(width * 9, height * 16, "{width}x{height} is not 16:9");
        assert!(fps > 0, "a test pattern with no frame rate is a photograph");

        // And it is worth having: a pattern as expensive as the rung it replaces would be this
        // constant written the long way.
        let (w, h, f) = MediaParams {
            source: MediaSource::Camera,
            ..MediaParams::default()
        }
        .geometry();
        assert!(
            width * height * fps * 4 < w * h * f,
            "{width}x{height}@{fps} is not materially cheaper than the default {w}x{h}@{f}"
        );
    }

    /// A `_min` written as a magnitude would turn full stick back into walking forward. Refused,
    /// and so `robotctl configure` cannot write it.
    #[test]
    fn a_positive_pad_drive_min_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[pad_drive]\nvx_min = 0.2\n");
        let error = Params::load(&path, true).expect_err("refused").to_string();
        assert!(error.contains("pad_drive.vx_min"), "{error}");

        let path = write(dir.path(), "[pad_drive]\nvyaw_max = -1.0\n");
        assert!(Params::load(&path, true).is_err());

        // Zero is a direction switched off, which is a thing somebody might want.
        let path = write(dir.path(), "[pad_drive]\nvx_min = 0.0\nvy_min = -0.1\n");
        let params = Params::load(&path, true).expect("valid");
        assert_eq!(params.pad_drive.vx_min, 0.0);
        assert_eq!(params.pad_drive.vy_min, -0.1);
    }

    /// The cap is a divisor and a promise about latency: zero divides by it, and a rate above
    /// what a pad link carries only spends the robot's socket.
    #[test]
    fn netpad_max_hz_outside_ten_to_a_hundred_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        for bad in ["0", "9", "101"] {
            let path = write(dir.path(), &format!("[netpad]\nmax_hz = {bad}\n"));
            let error = Params::load(&path, true).expect_err("refused").to_string();
            assert!(error.contains("netpad.max_hz"), "{error}");
        }
        for good in [10, 100] {
            let path = write(dir.path(), &format!("[netpad]\nmax_hz = {good}\n"));
            assert_eq!(
                Params::load(&path, true).expect("valid").netpad.max_hz,
                good
            );
        }
    }

    /// The volume is a percentage: over 100 is refused, and the register mapping spans the
    /// audible part of the codec's range with 0 a real mute rather than the bottom of it.
    #[test]
    fn the_volume_is_a_percentage_and_zero_mutes() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[audio]\nvolume = 101\n");
        let error = Params::load(&path, true).expect_err("refused").to_string();
        assert!(error.contains("audio.volume"), "{error}");
        let path = write(dir.path(), "[audio]\nvolume = 40\n");
        assert_eq!(Params::load(&path, true).expect("valid").audio.volume, 40);

        use SpeakerCodec::{Aic3104, Rk809};
        let w = |codec: SpeakerCodec, p| codec.writes(p);
        let pair = |v: &str| {
            vec![
                ("PCM Playback Volume", format!("{v},{v}")),
                ("Line Playback Switch", "on,on".to_owned()),
            ]
        };
        assert_eq!(w(Aic3104, 100), pair("127"), "full is the codec's 0 dB");
        assert_eq!(w(Aic3104, 1), pair("38"), "1 % is −44.5 dB, still on");
        assert_eq!(w(Aic3104, 250), pair("127"));
        assert_eq!(w(Aic3104, 0)[1].1, "off,off", "0 % mutes the output stage");
        assert_eq!(
            w(Rk809, 100),
            vec![("DAC Playback Volume", "252,252".to_owned())],
            "the highest the driver accepts, though it advertises 255"
        );
        assert_eq!(w(Rk809, 1)[0].1, "131,131", "about −45 dB");
        assert_eq!(w(Rk809, 0)[0].1, "0,0", "the DAC's floor");
    }

    /// The speaker's mixer is the configured card where the board has it, and the board's own
    /// codec where it does not — the face board names no card and plays on `default`, and its
    /// RK809 is where its level goes.
    #[test]
    fn the_speaker_mixer_follows_the_card_the_board_has() {
        let cards = |ids: &[&str]| ids.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let audio = AudioParams::default();
        let zero3 = audio.speaker_mixer(&cards(&["aic3104"])).unwrap();
        assert_eq!(
            (zero3.card.as_str(), zero3.codec),
            ("aic3104", SpeakerCodec::Aic3104)
        );
        let face = audio
            .speaker_mixer(&cards(&["rockchiprk809", "facemic"]))
            .unwrap();
        assert_eq!(
            (face.card.as_str(), face.codec),
            ("rockchiprk809", SpeakerCodec::Rk809)
        );
        assert_eq!(
            audio.speaker_mixer(&cards(&["facemic"])),
            None,
            "a mic is not a speaker"
        );
        assert_eq!(audio.speaker_mixer(&[]), None);
    }

    /// A stale limit at or past the deadman would keep re-sending a stalled client's last stick
    /// until robotd stops the robot anyway — it would protect nothing. The client counts as gone
    /// no sooner than it is stopped. Only checked when netpad is on: robotd loads this file too,
    /// and a board that does not use netpad must never fail to load over it.
    #[test]
    fn netpad_stale_must_be_below_the_deadman_and_the_timeout_not_below_it() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[netpad]\nenabled = true\nstale_ms = 500\n");
        let error = Params::load(&path, true).expect_err("refused").to_string();
        assert!(error.contains("netpad.stale_ms"), "{error}");
        assert!(error.contains("safety.deadman_ms"), "{error}");

        let path = write(dir.path(), "[netpad]\nenabled = true\nstale_ms = 0\n");
        assert!(Params::load(&path, true).is_err(), "zero is always stale");

        let path = write(
            dir.path(),
            "[netpad]\nenabled = true\nstale_ms = 300\ntimeout_ms = 200\n",
        );
        let error = Params::load(&path, true).expect_err("refused").to_string();
        assert!(error.contains("netpad.timeout_ms"), "{error}");

        let path = write(
            dir.path(),
            "[netpad]\nenabled = true\nstale_ms = 500\ntimeout_ms = 5000\n[safety]\ndeadman_ms = 800\n",
        );
        let n = Params::load(&path, true).expect("valid").netpad;
        assert_eq!((n.stale_ms, n.timeout_ms), (500, 5000));

        let path = write(dir.path(), "[netpad]\nenabled = false\nstale_ms = 500\n");
        assert_eq!(
            Params::load(&path, true)
                .expect("off is not checked")
                .netpad
                .stale_ms,
            500
        );
    }

    #[test]
    fn netpad_defaults_are_off_on_4210_at_30_hz() {
        let n = NetpadParams::default();
        assert_eq!(
            (n.enabled, n.port, n.max_hz, n.stale_ms, n.timeout_ms),
            (false, 4210, 30, 300, 1000)
        );
    }

    /// On by default, from the release's own copy of the model — a robot nobody configured stops
    /// thrashing in the hand. `"none"` is the way to keep the switch on and load nothing.
    #[test]
    fn pickup_detection_ships_on_and_resolves_the_releases_model() {
        let pickup = Params::default().pickup;
        assert!(pickup.enabled);
        assert_eq!(
            pickup.model_resolved(),
            Some(PathBuf::from(RELEASE_DIR).join("models/pickup_detector.onnx"))
        );
        let none = PickupParams {
            model: Some(PathBuf::from("none")),
            ..pickup
        };
        assert_eq!(none.model_resolved(), None);
    }

    /// The two thresholds are a hysteresis band. Inverted, the latch would pause and resume on
    /// the same probability — refused, so `robotctl configure` cannot write it.
    /// `[idle]` values the look-around would divide by, or that put a range backwards, are
    /// refused by name; an ordinary retune loads.
    #[test]
    fn a_broken_idle_tuning_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        for (text, key) in [
            ("[idle]\nfade_s = 0.0\n", "idle.fade_s"),
            ("[idle]\nhold_min_s = 4.0\n", "idle.hold_min_s"),
            ("[idle]\ntilt_chance = 2.0\n", "idle.tilt_chance"),
            ("[idle]\nnudge_yaw = -0.1\n", "idle.nudge_yaw"),
        ] {
            let path = write(dir.path(), text);
            let error = Params::load(&path, true).unwrap_err().to_string();
            assert!(error.contains(key), "{error}");
        }
        let path = write(dir.path(), "[idle]\nhold_max_s = 1.5\nnudge_yaw = 0.0\n");
        let idle = Params::load(&path, true).unwrap().idle;
        assert_eq!((idle.hold_max_s, idle.nudge_yaw), (1.5, 0.0));
    }

    /// Impact guard settings the firmware cannot take are refused by name, so `robotctl configure`
    /// cannot write them; a retuned guard loads.
    #[test]
    fn an_impact_guard_the_firmware_cannot_take_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        for (text, key) in [
            (
                "[bus]\nimpact_guard_v_fast = 0\n",
                "bus.impact_guard_v_fast",
            ),
            (
                "[bus]\nimpact_guard_pwm_fast = 0\n",
                "bus.impact_guard_pwm_fast",
            ),
            (
                "[bus]\nimpact_guard_pwm_fast = 120\n",
                "bus.impact_guard_pwm_fast",
            ),
        ] {
            let path = write(dir.path(), text);
            let error = Params::load(&path, true).unwrap_err().to_string();
            assert!(error.contains(key), "{error}");
        }
        let path = write(
            dir.path(),
            "[bus]\nimpact_guard_decel = 1000\nimpact_guard_i_hold_ma = 800\n",
        );
        let bus = Params::load(&path, true).unwrap().bus;
        assert_eq!(
            (bus.impact_guard_decel, bus.impact_guard_i_hold_ma),
            (1000, 800)
        );
    }

    /// The look-around is on for walking and off for the roller unless the file says otherwise.
    /// Its head command is an observation input, and `roller.onnx` folds under one it was not
    /// trained with — seen on the robot as a collapse about three seconds after the stick was
    /// let go. A file that already says `enabled = true` keeps saying it, in either mode.
    #[test]
    fn the_idle_look_around_resolves_per_mode() {
        let dir = tempfile::tempdir().unwrap();
        let unset = Params::load(&write(dir.path(), ""), true).unwrap().idle;
        assert!(unset.enabled_in(Mode::Walk), "walking looks around");
        assert!(!unset.enabled_in(Mode::Roller), "the roller does not");

        let on = Params::load(&write(dir.path(), "[idle]\nenabled = true\n"), true)
            .unwrap()
            .idle;
        assert!(on.enabled_in(Mode::Roller), "an explicit on wins");
        let off = Params::load(&write(dir.path(), "[idle]\nenabled = false\n"), true)
            .unwrap()
            .idle;
        assert!(!off.enabled_in(Mode::Walk), "an explicit off wins");
    }

    /// The twist acceleration limit is the roller's: walking runs exactly as before, with no
    /// limit on any axis. The roller ramps forward/back, and leaves strafe and yaw to the EMA —
    /// a global `cmd_alpha` low enough to keep it up through a full reversal made it hard to turn.
    #[test]
    fn the_twist_acceleration_limit_resolves_per_mode() {
        let walk = super::PolicyParams::default().resolved_with(None);
        assert_eq!(walk.twist_accel, [None; 3], "walking is not limited");

        let roller = super::PolicyParams {
            mode: Mode::Roller,
            ..Default::default()
        }
        .resolved_with(None);
        assert_eq!(roller.twist_accel, [Some(1.0), None, None]);

        let tuned = super::PolicyParams {
            mode: Mode::Roller,
            accel_vx: Some(0.0),
            accel_vyaw: Some(4.0),
            ..Default::default()
        }
        .resolved_with(None);
        assert_eq!(
            tuned.twist_accel,
            [None, None, Some(4.0)],
            "an explicit value wins, and 0 is off"
        );

        let walk_tuned = super::PolicyParams {
            accel_vx: Some(2.0),
            ..Default::default()
        }
        .resolved_with(None);
        assert_eq!(walk_tuned.twist_accel[0], Some(2.0), "walking can opt in");
    }

    #[test]
    fn a_negative_twist_acceleration_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        for (text, key) in [
            ("[policy]\naccel_vx = -1.0\n", "policy.accel_vx"),
            ("[policy]\naccel_vyaw = nan\n", "policy.accel_vyaw"),
        ] {
            let path = write(dir.path(), text);
            let error = Params::load(&path, true).unwrap_err().to_string();
            assert!(error.contains(key), "{error}");
        }
        let path = write(dir.path(), "[policy]\naccel_vy = 0.5\n");
        assert_eq!(
            Params::load(&path, true).unwrap().policy.accel_vy,
            Some(0.5)
        );
    }

    #[test]
    fn an_inverted_pickup_band_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(
            dir.path(),
            "[pickup]\npause_threshold = 0.3\nresume_threshold = 0.5\n",
        );
        let error = Params::load(&path, true).expect_err("refused").to_string();
        assert!(error.contains("pickup.resume_threshold"), "{error}");
        let path = write(dir.path(), "[pickup]\npause_threshold = 1.0\n");
        assert!(Params::load(&path, true).is_err());
        let path = write(
            dir.path(),
            "[pickup]\nenabled = true\nresume_threshold = 0.5\n",
        );
        assert!(Params::load(&path, true).unwrap().pickup.enabled);
    }

    /// Each side of centre scales onto its own bound.
    #[test]
    fn pad_drive_scales_each_direction_onto_its_own_bound() {
        let scale = PadDriveParams::scale;
        assert_eq!(scale(1.0, -0.2, 0.4), 0.4);
        assert_eq!(scale(-1.0, -0.2, 0.4), -0.2);
        assert_eq!(scale(0.5, -0.2, 0.4), 0.2);
        assert_eq!(scale(-0.5, -0.2, 0.4), -0.1);
        assert_eq!(scale(0.0, -0.2, 0.4), 0.0);
        assert_eq!(scale(-1.0, 0.0, 0.4), 0.0);
    }

    /// A bitrate in the wrong unit is the mistake this band exists to catch: `2000` is somebody
    /// who meant kilobits, and it would produce a stream with no picture in it.
    #[test]
    fn a_bitrate_in_kilobits_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[media]\nbitrate = 2000\n");
        assert!(Params::load(&path, true).is_err());
        let path = write(dir.path(), "[media]\nbitrate = 2000000\n");
        assert_eq!(
            Params::load(&path, true).unwrap().media.bitrate_resolved(),
            2_000_000
        );
    }

    /// Today's shipped behaviour, pinned: a robot with no `[media]` section streams its camera
    /// at exactly what `mediad`'s flags used to default to. This section changed where those
    /// numbers live and must not have changed the numbers.
    #[test]
    fn the_defaults_are_what_mediad_streamed_before_the_section_existed() {
        let media = Params::default().media;
        assert_eq!(
            media.source,
            MediaSource::Camera,
            "mediad.service carried --camera"
        );
        assert_eq!(media.quality.size(), (1280, 720));
        assert_eq!(media.quality.fps(), 30);
        assert_eq!(media.bitrate_resolved(), 2_000_000);
    }

    /// The shipped example must agree with the built-in defaults, or the file documents a
    /// robot that does not exist — and an operator reading it would draw wrong conclusions
    /// about what their board is actually doing.
    #[test]
    fn the_shipped_example_matches_the_defaults() {
        let shipped = include_str!("../../deploy/robotd.toml");
        let from_file: Params = toml::from_str(shipped).expect("deploy/robotd.toml must parse");
        let built_in = Params::default();

        assert_eq!(from_file.bus.port, built_in.bus.port);
        assert_eq!(from_file.bus.fast_sync_read, built_in.bus.fast_sync_read);
        assert_eq!(from_file.bus.impact_guard, built_in.bus.impact_guard);
        assert_eq!(
            from_file.bus.battery_voltage_based_pwm_limit,
            built_in.bus.battery_voltage_based_pwm_limit
        );
        let guard = |b: &Bus| {
            (
                b.impact_guard_v_min,
                b.impact_guard_brake_ms,
                b.impact_guard_decel,
                b.impact_guard_i_hold_ma,
                b.impact_guard_v_fast,
                b.impact_guard_pwm_fast,
            )
        };
        assert_eq!(guard(&from_file.bus), guard(&built_in.bus));
        assert_eq!(from_file.control.hz, built_in.control.hz);
        assert_eq!(from_file.control.cmd_alpha, built_in.control.cmd_alpha);
        assert_eq!(from_file.control.head_alpha, built_in.control.head_alpha);
        assert_eq!(
            from_file.control.publish_velocity_and_load,
            built_in.control.publish_velocity_and_load
        );
        assert_eq!(from_file.policy.resolved(), built_in.policy.resolved());
        assert_eq!(from_file.safety.limp_fall, built_in.safety.limp_fall);
        assert_eq!(from_file.pickup, built_in.pickup);
        assert_eq!(from_file.idle, built_in.idle);
        assert_eq!(
            from_file.safety.battery_empty_shutdown,
            built_in.safety.battery_empty_shutdown
        );
        assert_eq!(
            from_file.update_gate.min_achieved_hz,
            built_in.update_gate.min_achieved_hz
        );
        assert_eq!(from_file.pad_drive, built_in.pad_drive);
        assert_eq!(
            from_file.update_gate.stall_periods,
            built_in.update_gate.stall_periods
        );
        assert_eq!(
            from_file.update_gate.max_consecutive_errors,
            built_in.update_gate.max_consecutive_errors
        );
        assert_eq!(from_file.media.source, built_in.media.source);
        assert_eq!(from_file.media.quality, built_in.media.quality);
        assert_eq!(
            from_file.media.bitrate_resolved(),
            built_in.media.bitrate_resolved()
        );
        assert_eq!(
            from_file.media.congestion_control,
            built_in.media.congestion_control
        );
    }

    /// The resolved walk-mode defaults are the prototype's **current alpha configuration**
    /// — the values `microduck_runtime` ships as built-in defaults, which its installer
    /// deliberately passes no flags to override. Changing any of these silently changes how
    /// the robot moves relative to the thing this daemon replaces.
    #[test]
    fn walk_mode_resolves_to_the_prototype_alpha_config() {
        let p = Params::default().policy.resolved();
        assert_eq!(p.mode, Mode::Walk);
        assert_eq!(p.action_scale, 0.9);
        assert_eq!(p.standing_action_scale, 1.0);
        assert_eq!(p.standing_gain_ratio, 0.8, "--standing-kp-ratio");
        assert_eq!(p.gain, 200);
        assert_eq!(
            p.head_lowpass,
            Some(0.5),
            "trained with the filter ON at 0.5"
        );
        assert_eq!(
            p.legs_lowpass,
            Some(0.7),
            "trained with the filter ON at 0.7"
        );
        assert_eq!(p.ground_pick_period, 4.0);
        assert_eq!(p.ground_pick_action_scale, 1.0);
        assert_eq!(p.ground_pick_gain_ratio, 1.0);
        // The three one-shots and their numbers, which used to be four flat keys here.
        let skill = |name: &str| {
            p.skills
                .iter()
                .find(|s| s.name == name)
                .unwrap_or_else(|| panic!("no {name} skill"))
        };
        assert_eq!(skill("kick_left").duration, 0.5);
        assert_eq!(skill("kick_right").duration, 0.5);
        assert_eq!(
            skill("roulade").duration,
            1.0,
            "one roll, the measured time"
        );
        assert!(skill("roulade").chain, "holding the button chains rolls");
        assert!(!skill("kick_left").chain);
        assert!(p.voltage_adapt, "on by default since 2026-09-14");
        assert_eq!(p.nominal_voltage, 7.4);
        assert!(
            !PolicyParams::default().allow_community,
            "only pollen-robotics policies out of the box"
        );

        let name = |p: &Option<std::path::PathBuf>| {
            p.as_ref()
                .and_then(|p| p.file_name())
                .map(|n| n.to_string_lossy().into_owned())
        };
        assert_eq!(p.walk, PathBuf::from(POLICY_DIR).join("velstand.onnx"));
        assert!(
            p.stand.is_none(),
            "velstand stands on its own; no standing network by default"
        );
        assert_eq!(name(&p.sitstand).as_deref(), Some("alpha_sitstand.onnx"));
        assert_eq!(
            name(&p.ground_pick).as_deref(),
            Some("alpha_ground_pick.onnx")
        );
        assert_eq!(name(&p.kick_left).as_deref(), Some("ball_kick_left.onnx"));
        assert_eq!(name(&p.kick_right).as_deref(), Some("ball_kick_right.onnx"));
        assert_eq!(name(&p.roulade).as_deref(), Some("roulade.onnx"));
    }

    /// Command smoothing matches the prototype's `--cmd-alpha` / `--head-alpha`.
    #[test]
    fn command_smoothing_defaults_match_the_prototype() {
        let c = Control::default();
        assert_eq!(c.cmd_alpha, 0.2);
        assert_eq!(c.head_alpha, 0.2);
    }

    /// One line — `mode = "roller"` — must reproduce the prototype's whole roller preset,
    /// which its installer rebased on the alpha defaults: the roller policy and its tuning
    /// (kp 200, scale 0.8, the crouch on the ground-pick trigger at 3 s / 0.8), and
    /// everything else exactly as walking mode has it — sit/stand, kicks, roulade, the
    /// trained low-pass. Only the standing network stays out (the prototype loads it and
    /// then skips every standing transition in roller mode, so it never runs).
    #[test]
    fn roller_mode_resolves_to_the_prototype_roller_preset() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[policy]\nmode = \"roller\"\n");
        let p = Params::load(&path, true).unwrap().policy.resolved();

        assert_eq!(p.mode, Mode::Roller);
        assert_eq!(p.walk, PathBuf::from(POLICY_DIR).join("roller.onnx"));
        assert_eq!(
            p.stand, None,
            "the prototype never runs standing in roller mode"
        );
        assert!(
            p.sitstand
                .as_ref()
                .unwrap()
                .ends_with("alpha_sitstand.onnx"),
            "the rebased roller line keeps the sit"
        );
        assert!(
            p.kick_left
                .as_ref()
                .unwrap()
                .ends_with("ball_kick_left.onnx")
        );
        assert!(
            p.kick_right
                .as_ref()
                .unwrap()
                .ends_with("ball_kick_right.onnx")
        );
        assert!(p.roulade.as_ref().unwrap().ends_with("roulade.onnx"));
        assert!(
            p.ground_pick
                .as_ref()
                .unwrap()
                .ends_with("roller_crouch.onnx")
        );
        assert_eq!(p.action_scale, 0.8);
        assert_eq!(p.ground_pick_period, 3.0);
        assert_eq!(p.ground_pick_action_scale, 0.8);
        assert_eq!(
            p.head_lowpass,
            Some(0.5),
            "the rebased roller line keeps the trained filters"
        );
        assert_eq!(p.legs_lowpass, Some(0.7));
        assert_eq!(p.gain, 200);
    }

    /// `"none"` disables an optional slot outright — the prototype's `--sitstand-policy None`
    /// convention — and `1.0` turns a low-pass into a pass-through, which is how its preset
    /// spells "off".
    #[test]
    fn none_and_unity_are_the_off_switches() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(
            dir.path(),
            "[policy]\nsitstand = \"None\"\nhead_lowpass = 1.0\n",
        );
        let p = Params::load(&path, true).unwrap().policy.resolved();
        assert_eq!(p.sitstand, None);
        assert_eq!(
            p.head_lowpass, None,
            "alpha 1.0 is a pass-through, so store it as off"
        );
        assert_eq!(
            p.legs_lowpass,
            Some(0.7),
            "the other filter keeps its default"
        );
    }

    /// A typo in a key is named and ignored, and the setting it was aimed at keeps its default.
    ///
    /// It used to be fatal, on the argument that silently ignoring `min_acheived_hz` leaves the
    /// operator believing they moved a threshold they did not. The value of that is real and is
    /// why the key is named at `warn`; what it does not justify is a robot that will not start.
    /// See [`without_unknown_keys`].
    #[test]
    fn a_typo_is_ignored_and_leaves_the_real_key_alone() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[update_gate]\nmin_acheived_hz = 10.0\n");
        let p = Params::load(&path, true).expect("a typo must not stop the robot starting");
        assert_eq!(
            p.update_gate.min_achieved_hz,
            UpdateGate::default().min_achieved_hz,
            "the misspelt key must not have moved the real one"
        );

        let (_, ignored) = without_unknown_keys("[update_gate]\nmin_acheived_hz = 10.0\n")
            .expect("an unknown key is what this file has");
        assert_eq!(ignored, ["update_gate.min_acheived_hz"]);
    }

    /// The renamed section, reported as the section rather than as each key under it.
    ///
    /// `install.sh` never overwrites `robotd.toml`, so a board carrying `[health]` keeps it
    /// across every update. That used to mean a `robotd` that would not start; it now means a
    /// line in the journal naming the section and a robot that walks.
    #[test]
    fn the_old_health_section_name_is_ignored_by_name() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[health]\nmin_achieved_hz = 40.0\n");
        assert!(Params::load(&path, true).is_ok());

        let (_, ignored) = without_unknown_keys("[health]\nmin_achieved_hz = 40.0\n").unwrap();
        assert_eq!(ignored, ["[health]"], "one decision, not one line per key");
    }

    /// The incident this came from. A robot running the `duck-chorale` branch had `[chorale]`
    /// in its `robotd.toml`; `main` has no such feature, so the update to it produced a `robotd`
    /// that exited on every start, a health gate that timed out, and four rollbacks in a row —
    /// over a section that does nothing.
    #[test]
    fn a_section_from_another_branch_does_not_stop_the_robot() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(
            dir.path(),
            "[control]\nhz = 50\n\n[chorale]\naccept = true\n",
        );
        let p = Params::load(&path, true).expect("an inert section must not be fatal");
        assert_eq!(p.control.hz, 50, "the rest of the file must still be read");
    }

    /// The other half, so leniency cannot become "accept anything". A value of the wrong type is
    /// still an error, with its position, exactly as before.
    #[test]
    fn a_bad_value_is_still_rejected_with_its_position() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[control]\nhz = \"fast\"\n");
        let err = Params::load(&path, true)
            .expect_err("a string where a number belongs is not something to warn about")
            .to_string();
        assert!(err.contains("line"), "{err}");
    }

    /// A real error sharing a file with an inert one. The error must be about `hz`, and must not
    /// be about `[chorale]` — naming the section this release just declared harmless as the
    /// reason the daemon will not start is how someone spends an afternoon deleting the wrong
    /// thing.
    #[test]
    fn a_bad_value_beside_an_unknown_section_names_the_bad_value() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(
            dir.path(),
            "[chorale]\naccept = true\n\n[control]\nhz = \"fast\"\n",
        );
        let err = Params::load(&path, true)
            .expect_err("the file still does not parse")
            .to_string();
        assert!(err.contains("hz"), "{err}");
        assert!(!err.contains("chorale"), "{err}");
    }

    /// And a file that is not TOML at all fails as it always did, rather than being pruned into
    /// something that parses.
    #[test]
    fn a_syntax_error_is_still_a_syntax_error() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[control\nhz = 50\n");
        assert!(Params::load(&path, true).is_err());
    }

    /// A file this build understands completely takes the strict path and reports nothing.
    #[test]
    fn a_clean_file_has_nothing_to_report() {
        assert!(without_unknown_keys("[control]\nhz = 50\n").is_none());
    }

    /// Zero would divide by zero when computing the period; absurdly high would spin.
    #[test]
    fn an_impossible_rate_is_rejected_at_startup() {
        let dir = tempfile::tempdir().unwrap();
        for hz in ["0", "5000"] {
            let path = write(dir.path(), &format!("[control]\nhz = {hz}\n"));
            assert!(Params::load(&path, true).is_err(), "hz = {hz} was accepted");
        }
    }

    /// `updaterd` asks this before every fetch, so it must answer from a file `robotd` would
    /// reject, and must fall to "no" — the answer that downloads nothing — on anything else.
    #[test]
    fn community_allowed_reads_one_key_and_defaults_to_no() {
        let dir = tempfile::tempdir().expect("temp dir");
        let path = dir.path().join("robotd.toml");

        let read = |text: &str| {
            std::fs::write(&path, text).expect("write");
            PolicyParams::community_allowed(&path)
        };
        assert!(read("[policy]\nallow_community = true\n"));
        assert!(
            read("[policy]\nallow_community = true\n[future]\nx = 2\n"),
            "a section this build does not know is no reason to change the answer"
        );
        assert!(!read("[policy]\nallow_community = false\n"));
        assert!(!read("[policy]\n# allow_community = true\n"));
        assert!(!read("[policy]\nallow_community = \"yes\"\n"));
        assert!(!read("not toml ["));
        std::fs::remove_file(&path).expect("remove");
        assert!(!PolicyParams::community_allowed(&path));
    }

    /// `robotctl configure` writes the user layer, so that is where the answer has to come from:
    /// reading the base alone kept refusing community fetches after the user had turned them on.
    #[test]
    fn community_allowed_lets_the_user_layer_win() {
        let layered = |base: &str, user: &str| {
            let merged = merge_layers(base.parse().unwrap(), user.parse().unwrap()).to_string();
            PolicyParams::community_allowed_in(&merged)
        };
        assert!(layered(
            "[policy]\nwalk = \"x\"\n",
            "[policy]\nallow_community = true\n"
        ));
        assert!(layered(
            "[policy]\nallow_community = false\n",
            "[policy]\nallow_community = true\n"
        ));
        assert!(!layered(
            "[policy]\nallow_community = true\n",
            "[policy]\nallow_community = false\n"
        ));
    }

    /// `updaterd` asks this before every revert, so it must answer from a file `robotd` would
    /// reject, let the user layer win, and fall to "no" — leave the release alone — otherwise.
    #[test]
    fn auto_rollback_reads_one_key_layered_and_defaults_to_off() {
        let dir = tempfile::tempdir().expect("temp dir");
        let path = dir.path().join("robotd.toml");

        let read = |text: &str| {
            std::fs::write(&path, text).expect("write");
            UpdateGate::auto_rollback_enabled(&path)
        };
        assert!(read("[update_gate]\nauto_rollback = true\n"));
        assert!(
            read("[update_gate]\nauto_rollback = true\n[future]\nx = 2\n"),
            "a section this build does not know is no reason to change the answer"
        );
        assert!(!read("[update_gate]\nauto_rollback = false\n"));
        assert!(!read("[update_gate]\n# auto_rollback = true\n"));
        assert!(!read("[update_gate]\nauto_rollback = \"yes\"\n"));
        assert!(!read("not toml ["));
        std::fs::remove_file(&path).expect("remove");
        assert!(!UpdateGate::auto_rollback_enabled(&path));
        assert!(
            !Params::default().update_gate.auto_rollback,
            "off unless asked for"
        );
    }
}
