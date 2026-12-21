//! The ONNX policies.
//!
//! Walking and standing are chosen by the magnitude of the velocity command, exactly as
//! `microduck_runtime` does; the skill networks — sit↔stand, ground pick, the two kicks —
//! are selected explicitly by the scheduler in `robotd`, which owns the priority rules.
//! Every network is one of two observation layouts ([`Family`]: 61-D without the mouth, 65-D
//! with it), read off its own shape at load and kept per network, so a skill is a session choice
//! plus a command-block encoding and the two families can be loaded side by side. LSTM exports
//! additionally pass hidden/cell state, owned by each network; sensor observations and joint
//! actions are unchanged.
//!
//! **Everything is validated at load, not at inference.** A bundle with the wrong
//! observation width, the wrong action count, or a missing ONNX Runtime must fail while the
//! robot is standing still and the caller can be told why — not sixty ticks later, mid
//! stride. `robotd` turns a load failure into "hold the pose and report unhealthy", so the
//! updater rolls the release back instead of leaving a robot that cannot walk.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use duck_footstep_control::Planner;
use ort::session::Session;
use ort::session::builder::GraphOptimizationLevel;
use ort::tensor::TensorElementType;
use ort::value::{Tensor, Value, ValueType};
use sha2::{Digest, Sha256};

use crate::footsteps::{OnnxStepNet, load_planner};
use crate::obs::{ACTION_LEN, Action, Family, MOUTH_ACTION_LEN, MouthOwner, Observation};

/// Below this velocity magnitude the standing policy takes over. The prototype's value.
pub const DEFAULT_STANDING_THRESHOLD: f64 = 0.05;

/// Inference threads per session.
///
/// One, deliberately. The prototype uses two, which on a four-core A55 means the control
/// thread blocks on a pool it does not own — and for a network this small the pool costs
/// more in synchronisation than it recovers in parallelism. Worth re-measuring on the board
/// rather than trusting either number.
const INTRA_THREADS: usize = 1;

#[derive(Debug, thiserror::Error)]
pub enum PolicyError {
    #[error("reading {path}: {source}")]
    Read {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("loading {path}: {source}")]
    Load {
        path: PathBuf,
        #[source]
        source: ort::Error,
    },
    /// The bundle does not match what this build implements. Reported with both shapes
    /// because "wrong policy file" and "wrong daemon" look identical without them.
    #[error("{path}: {what} is {got}, expected {expected}")]
    Shape {
        path: PathBuf,
        what: &'static str,
        expected: String,
        got: String,
    },
    #[error("inference failed: {0}")]
    Inference(String),
    /// ONNX Runtime is not installed, or not where it is being looked for.
    ///
    /// Its own diagnosis, because it is an operator problem with an operator fix — install
    /// the library or set `ORT_DYLIB_PATH` — and not a broken policy bundle.
    #[error("ONNX Runtime not loadable ({searched}): {detail}")]
    RuntimeMissing { searched: String, detail: String },
    /// `ort` panicked instead of returning an error. See [`catching_ort_panics`].
    ///
    /// `detail` is the panic message, and carrying it is the point: the one panic we have
    /// actually seen on a board names the two version numbers that explain it.
    #[error("ort panicked loading the policy: {detail}")]
    RuntimePanic { detail: String },
}

impl PolicyError {
    /// The file this error is about, when it is about one.
    ///
    /// `Read`, `Load` and `Shape` name a file; a missing runtime or an `ort` panic does not, and
    /// blaming whichever policy happened to be loading when the dylib turned out to be absent
    /// would send an operator to replace a file that is fine.
    pub fn path(&self) -> Option<&Path> {
        match self {
            PolicyError::Read { path, .. }
            | PolicyError::Load { path, .. }
            | PolicyError::Shape { path, .. } => Some(path),
            PolicyError::Inference(_)
            | PolicyError::RuntimeMissing { .. }
            | PolicyError::RuntimePanic { .. } => None,
        }
    }
}

/// Where `ort` will look for the runtime, replicating its own logic.
fn dylib_name() -> String {
    match std::env::var("ORT_DYLIB_PATH") {
        Ok(path) if !path.is_empty() => path,
        _ => {
            if cfg!(target_os = "windows") {
                "onnxruntime.dll".to_owned()
            } else if cfg!(any(target_os = "macos", target_os = "ios")) {
                "libonnxruntime.dylib".to_owned()
            } else {
                "libonnxruntime.so".to_owned()
            }
        }
    }
}

/// Confirm ONNX Runtime is loadable **before** calling into `ort`.
///
/// This exists because `ort` does not return an error when the dylib is missing — it
/// `expect`s inside `setup_api`, from a lazy path reachable through any API call, so a
/// missing library aborts the thread that touched it. In the control loop that means the
/// thread dies, no tick ever lands, and `robot.health` reports "the loop has not completed a
/// cycle" forever: the daemon looks wedged instead of saying ONNX Runtime is not installed.
///
/// Probing first turns the *missing library* case into an ordinary error the caller can
/// report, with the operator's fix in it. That is all it does.
///
/// It does **not** mean `ort` cannot then panic, and an earlier version of this comment
/// claimed it did. A board running ONNX Runtime 1.20.1 falsified that: the library loaded, so
/// the probe passed, and `ort` panicked in `setup_api` on its own version check
/// (`expected version >= '1.23.x', but got '1.20.1'`). The probe proves the file loads;
/// nothing more. [`catching_ort_panics`] covers the rest, including panics we have not seen.
pub(crate) fn ensure_runtime() -> Result<(), PolicyError> {
    static PROBE: OnceLock<Result<(), String>> = OnceLock::new();
    let outcome = PROBE.get_or_init(|| {
        let name = dylib_name();
        // Safety: loading a shared library runs its initialisers. This is the same library
        // `ort` is about to load itself, so the risk is not one this probe introduces.
        match unsafe { libloading::Library::new(&name) } {
            Ok(library) => {
                // Leak it: `ort` will dlopen the same file moments later and the OS
                // reference-counts the mapping. Dropping ours would be harmless but
                // pointless churn.
                std::mem::forget(library);
                Ok(())
            }
            Err(e) => Err(e.to_string()),
        }
    });

    outcome
        .clone()
        .map_err(|detail| PolicyError::RuntimeMissing {
            searched: dylib_name(),
            detail,
        })
}

/// Run the `ort` calls, turning a panic from inside them into a [`PolicyError`].
///
/// `ort` treats some initialisation failures as unrecoverable and panics rather than
/// returning `Err` — the version mismatch in [`ensure_runtime`]'s comment is the one a board
/// hit, and it fires from inside a lazy init reachable through any API call. In the control
/// thread a panic is worse than an error: the thread dies, no tick ever lands, and
/// `robot.health` answers "the loop has not completed a cycle yet" — the one message that
/// names no cause — while the daemon stays up serving its socket. The updater then rolls the
/// release back for a reason nobody can act on.
///
/// `robotd` already handles a policy that fails to load: hold the pose, keep ticking at rate,
/// report why, get rolled back. This makes a panic take that same path.
///
/// Deliberately wraps the `ort` work only, and not all of [`Policy::load`], so a genuine bug
/// of ours does not get relabelled "policy unavailable". Note that a caught panic has still
/// run the panic hook, so the backtrace is in the journal either way.
///
/// `AssertUnwindSafe` is needed because `Session` is not `UnwindSafe`. It is sound here
/// because nothing of ours is observed after a catch: the sessions being built are moved into
/// the `Policy` on success and dropped on failure, and the caller's answer is the error.
///
/// **`panic = "abort"` would defeat this.** The root `Cargo.toml` has no `[profile.release]`,
/// so the default unwind strategy applies; adding one would silently turn this back into a
/// dead control thread.
pub(crate) fn catching_ort_panics<T>(
    work: impl FnOnce() -> Result<T, PolicyError>,
) -> Result<T, PolicyError> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(work)).unwrap_or_else(|payload| {
        Err(PolicyError::RuntimePanic {
            detail: panic_message(payload),
        })
    })
}

/// The panic message, or a stand-in saying there wasn't one.
///
/// `panic!` with a literal produces `&'static str`; with arguments, `String`. `ort` uses both.
fn panic_message(payload: Box<dyn std::any::Any + Send>) -> String {
    if let Some(s) = payload.downcast_ref::<&'static str>() {
        (*s).to_owned()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "panicked with no message; see the journal for the backtrace".to_owned()
    }
}

/// Which network drives a tick.
///
/// The choice is the caller's — the skill scheduler in `robotd` owns the priority rules —
/// and this enum is how it names its choice. Asking for a network that is not loaded falls
/// back to walking rather than panicking, but the scheduler is expected to check `has_*`
/// first; the fallback exists so a race cannot kill the control thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Net {
    Walk,
    Stand,
    /// Commanded sit↔stand: the twist `vx` slot carries a posture flag, 1 = sit, 0 = stand.
    SitStand,
    /// Phase-scripted ground pick; the twist slots carry `[cos φ, sin φ, 0]`.
    GroundPick,
    /// Footstep tracking: the twist slots carry the swing foot's target `(dx, dy, dyaw)` in the
    /// support sole frame, from the planner (see [`crate::footsteps`]).
    Footsteps,
    /// A one-shot skill, by its index in [`PolicyPaths::skills`].
    ///
    /// Kicks and roulade used to be variants here. They were the same thing three times over —
    /// a network trained on an all-zero command, driving for a fixed window, selected by an
    /// explicit request — differing only in duration and tuning, which is data. An index means
    /// a robot gains a skill by gaining a config entry rather than a release.
    Skill(usize),
}

/// Which policy files to load. `walk` is mandatory; every other slot is a capability the
/// robot simply does not have when `None`.
#[derive(Debug, Clone, Default)]
pub struct PolicyPaths {
    pub walk: PathBuf,
    pub stand: Option<PathBuf>,
    pub sitstand: Option<PathBuf>,
    pub ground_pick: Option<PathBuf>,
    /// Footstep-tracking policy and the FootstepNet planner that feeds it. Both or neither: one
    /// without the other is a half-installed capability, refused at load like any broken bundle.
    pub footsteps: Option<PathBuf>,
    pub footstep_planner: Option<PathBuf>,
    /// One-shot skills, in the priority order the caller wants them considered. Each is
    /// selected only by an explicit request, so an empty list is a robot with no tricks rather
    /// than a robot missing something.
    pub skills: Vec<PathBuf>,
}

/// The loaded networks.
///
/// A configured path that fails to load fails the whole load — the policies ship inside the
/// release, so a missing or corrupt file is a broken bundle, and the right outcome is
/// "unhealthy, roll it back", not a robot that silently lost its kick.
pub struct Policy {
    walk: Network,
    stand: Option<Network>,
    sitstand: Option<Network>,
    ground_pick: Option<Network>,
    footsteps: Option<Network>,
    planner: Option<Planner<OnnxStepNet>>,
    skills: Vec<Network>,
    standing_threshold: f64,
    active: Option<Net>,
    /// Roller mode and fall-recovery mode reserve the standing network (both keep it for
    /// getting up — roller mode's is the walking gait), so command magnitude must never select it.
    standing_disabled: bool,
}

impl Policy {
    /// Load, validate and warm up.
    ///
    /// `stand` is optional: without it the walking policy runs at every velocity, which is
    /// what a single-policy bundle does.
    pub fn load(paths: &PolicyPaths, standing_threshold: f64) -> Result<Self, PolicyError> {
        ensure_runtime()?;

        // Everything below calls into `ort`, and `ort` panics on failures it considers
        // unrecoverable — so the whole of it, and nothing else, goes inside the catch.
        catching_ort_panics(move || {
            // Warm up before the loop ever calls this. The first inference is always an
            // outlier — lazy initialisation, cold pages, first-touch faults — and paying that
            // on tick one would look exactly like a control loop that missed its deadline.
            // It also proves ONNX Runtime is actually present and usable, which with
            // `load-dynamic` is not known until something is run.
            fn open_warm(path: &Path) -> Result<Network, PolicyError> {
                let mut network = open(path)?;
                network.run(&Observation::zeroed(network.family))?;
                network.reset();
                // Which family each network runs as is what the first hardware run of a new
                // family asks of the journal.
                tracing::info!(
                    path = %path.display(),
                    family = %network.family,
                    layout = network.family.layout(),
                    mouth = network.mouth.as_str(),
                    recurrent = network.state.is_some(),
                    "policy network loaded"
                );
                Ok(network)
            }
            fn open_opt(path: &Option<PathBuf>) -> Result<Option<Network>, PolicyError> {
                path.as_deref().map(open_warm).transpose()
            }

            // The footstep pair is fetched, not shipped in the release, and nothing but a walk
            // on footsteps needs it: a pair that will not load is a robot without that walk,
            // said loudly, and not a robot that cannot walk at all.
            let (footsteps, planner) = match open_footsteps(paths) {
                Ok(pair) => pair,
                Err(e) => {
                    tracing::error!(error = %e, "footstep networks not loaded; walking without them");
                    (None, None)
                }
            };
            fn open_footsteps(
                paths: &PolicyPaths,
            ) -> Result<(Option<Network>, Option<Planner<OnnxStepNet>>), PolicyError> {
                let (policy, planner) = match (&paths.footsteps, &paths.footstep_planner) {
                    (None, None) => return Ok((None, None)),
                    (Some(policy), Some(planner)) => (policy, planner),
                    (one, other) => {
                        return Err(shape_error(
                            one.as_deref().or(other.as_deref()).unwrap_or(Path::new("")),
                            "footstep slots",
                            "`footsteps` and `footstep_planner` together",
                            "one of the two".into(),
                        ));
                    }
                };
                let network = open_warm(policy)?;
                // The October footstep policy is a 61 -> 14 network for the robot before the
                // final CAD, and it is what the public Hub repo still holds: it has the shape of
                // a legacy gait, loads as one, and would walk this robot on another robot's
                // legs. Only the mouth family is a footstep policy here.
                if !network.family.has_mouth() {
                    return Err(shape_error(
                        policy,
                        "footstep policy family",
                        "65 -> 15 (layout mouth-v1), trained on the final-CAD robot",
                        format!("{}", network.family),
                    ));
                }
                // The shape cannot tell a footstep policy from the gait it shares a family
                // with: both are 65 -> 15, and a gait reading a foot placement as a velocity
                // walks off at whatever speed the placement spells. The export says which it
                // is (`task_id`), and one that names another task is refused. One that names
                // none — any export before the tag, a hand-made file — is taken on its shape,
                // with a line saying so: refusing it would refuse every policy older than the
                // tag for want of a string.
                match network.task.as_deref() {
                    Some(task) if !task.contains("Footsteps") => {
                        return Err(shape_error(
                            policy,
                            "footstep policy task (ONNX metadata `task_id`)",
                            "a Footsteps task",
                            format!("{task:?}"),
                        ));
                    }
                    Some(_) => {}
                    None => tracing::warn!(
                        path = %policy.display(),
                        "the footstep policy names no task_id: taken as one on its shape alone"
                    ),
                }
                Ok((Some(network), Some(load_planner(planner)?)))
            }
            Ok(Self {
                walk: open_warm(&paths.walk)?,
                stand: open_opt(&paths.stand)?,
                sitstand: open_opt(&paths.sitstand)?,
                ground_pick: open_opt(&paths.ground_pick)?,
                footsteps,
                planner,
                skills: paths
                    .skills
                    .iter()
                    .map(|path| open_warm(path))
                    .collect::<Result<Vec<_>, _>>()?,
                standing_threshold,
                active: None,
                standing_disabled: false,
            })
        })
    }

    /// Reserve the standing network: command magnitude no longer selects it, and only an
    /// explicit [`Net::Stand`] from the caller (fall recovery, body pose) reaches it.
    pub fn set_standing_disabled(&mut self, disabled: bool) {
        self.standing_disabled = disabled;
    }

    /// Whether the standing policy would be chosen for this command.
    ///
    /// Separate from [`Self::infer`] because the caller needs the same answer to decide
    /// gains and action scale, and asking twice must not be able to disagree.
    pub fn will_stand(&self, twist_magnitude: f64) -> bool {
        self.stand.is_some()
            && !self.standing_disabled
            && twist_magnitude <= self.standing_threshold
    }

    pub fn has_standing(&self) -> bool {
        self.stand.is_some()
    }

    pub fn has_sitstand(&self) -> bool {
        self.sitstand.is_some()
    }

    pub fn has_ground_pick(&self) -> bool {
        self.ground_pick.is_some()
    }

    /// The footstep policy and its planner, both loaded ([`PolicyPaths::footsteps`]).
    pub fn has_footsteps(&self) -> bool {
        self.footsteps.is_some() && self.planner.is_some()
    }

    /// The footstep planner, when [`Self::has_footsteps`].
    pub fn planner_mut(&mut self) -> Option<&mut Planner<OnnxStepNet>> {
        self.planner.as_mut()
    }

    /// How many one-shot skills are loaded. A caller's index is valid below this.
    pub fn skill_count(&self) -> usize {
        self.skills.len()
    }

    /// The network that actually answers for `net`: a missing optional one falls back to
    /// walking. One rule for [`Self::infer`] and [`Self::family`], so the observation is always
    /// built for the network that will read it.
    fn resolve(&self, net: Net) -> Net {
        match net {
            Net::Stand if self.stand.is_none() => Net::Walk,
            Net::SitStand if self.sitstand.is_none() => Net::Walk,
            Net::GroundPick if self.ground_pick.is_none() => Net::Walk,
            Net::Footsteps if self.footsteps.is_none() => Net::Walk,
            Net::Skill(i) if i >= self.skills.len() => Net::Walk,
            net => net,
        }
    }

    fn network(&self, net: Net) -> &Network {
        match self.resolve(net) {
            Net::Walk => &self.walk,
            Net::Stand => self.stand.as_ref().unwrap(),
            Net::SitStand => self.sitstand.as_ref().unwrap(),
            Net::GroundPick => self.ground_pick.as_ref().unwrap(),
            Net::Footsteps => self.footsteps.as_ref().unwrap(),
            Net::Skill(i) => &self.skills[i],
        }
    }

    /// Which observation layout `net` reads — what the caller builds before [`Self::infer`].
    /// Per network, since a robot can run a legacy gait and a mouth-family skill side by side.
    pub fn family(&self, net: Net) -> Family {
        self.network(net).family
    }

    /// Who writes the mouth servo while `net` drives, as its export declared it.
    pub fn mouth_owner(&self, net: Net) -> MouthOwner {
        self.network(net).mouth
    }

    /// One inference on the named network. A missing optional network falls back to
    /// walking — the scheduler checks `has_*` before asking, so reaching the fallback is a
    /// bug, but a wrong gait beats a dead control thread.
    ///
    /// The observation must be in that network's [`Self::family`]; one built for the other
    /// layout is refused as a failed inference rather than fed to a network that would misread
    /// every index after 6.
    pub fn infer(&mut self, observation: &Observation, net: Net) -> Result<Action, PolicyError> {
        // Resolve fallback before comparing: asking for an absent skill must not reset
        // the walking network on every tick.
        let net = self.resolve(net);
        let changed = self.active != Some(net);
        let network = match net {
            Net::Walk => &mut self.walk,
            Net::Stand => self.stand.as_mut().unwrap(),
            Net::SitStand => self.sitstand.as_mut().unwrap(),
            Net::GroundPick => self.ground_pick.as_mut().unwrap(),
            Net::Footsteps => self.footsteps.as_mut().unwrap(),
            Net::Skill(i) => &mut self.skills[i],
        };
        if changed {
            network.reset();
        }
        let result = network.run(observation);
        // Never carry a failed inference's state into another control tick.
        if result.is_err() {
            network.reset();
            self.active = None;
        } else {
            self.active = Some(net);
        }
        result
    }

    /// Preserve the running network when only another slot changed. Compare model
    /// bytes, not paths: a reload may replace a file in place, and a seated swap may
    /// intentionally replace the active network. Those cases must start fresh.
    pub fn carry_over(&mut self, from: &Self) {
        self.reset();
        let Some(net) = from.active else {
            return;
        };
        let target = match net {
            Net::Walk => Some(&mut self.walk),
            Net::Stand => self.stand.as_mut(),
            Net::SitStand => self.sitstand.as_mut(),
            Net::GroundPick => self.ground_pick.as_mut(),
            Net::Footsteps => self.footsteps.as_mut(),
            Net::Skill(i) => self.skills.get_mut(i),
        };
        let source = match net {
            Net::Walk => Some(&from.walk),
            Net::Stand => from.stand.as_ref(),
            Net::SitStand => from.sitstand.as_ref(),
            Net::GroundPick => from.ground_pick.as_ref(),
            Net::Footsteps => from.footsteps.as_ref(),
            Net::Skill(i) => from.skills.get(i),
        };
        if let (Some(target), Some(source)) = (target, source)
            && target.digest == source.digest
        {
            if let (Some(dst), Some(src)) = (&mut target.state, &source.state) {
                dst.h
                    .try_extract_tensor_mut::<f32>()
                    .unwrap()
                    .1
                    .copy_from_slice(src.h.try_extract_tensor::<f32>().unwrap().1);
                dst.c
                    .try_extract_tensor_mut::<f32>()
                    .unwrap()
                    .1
                    .copy_from_slice(src.c.try_extract_tensor::<f32>().unwrap().1);
            }
            self.active = Some(net);
        }
    }

    /// Start a new episode, including when resuming after disable or fall recovery.
    /// A network also starts fresh whenever selection switches away and back to it.
    pub fn reset(&mut self) {
        self.active = None;
        self.walk.reset();
        for network in self
            .stand
            .iter_mut()
            .chain(self.sitstand.iter_mut())
            .chain(self.ground_pick.iter_mut())
            .chain(self.footsteps.iter_mut())
            .chain(self.skills.iter_mut())
        {
            network.reset();
        }
    }
}

/// Can this file be loaded as a policy, without committing to running it?
///
/// Opens the graph and checks both shapes — one of the two [`Family`] shapes — then throws the
/// session away. Two callers, and they
/// want it for the same reason from opposite ends:
///
///  - `robot.loadPolicy` answers a client *synchronously*, while the real swap happens seconds
///    later at the home pose. Validating here is what turns "accepted" followed by a robot that
///    did not change into an immediate refusal naming the shapes this robot runs.
///  - startup and a reload check each overridden slot and configured skill before building the
///    controller, so one bad entry costs that slot or skill rather than the whole policy.
///
/// **No warm-up inference**, unlike [`Policy::load`] — this is a question about a file, not a
/// session about to be driven, and the first-inference cost is the loading path's to pay. It
/// therefore proves less: a graph that opens and has the right shape can still fail to run.
/// Nothing downstream treats a pass as a guarantee, which is why a failed load at the home pose
/// still has to keep the controller it had.
///
/// Not from inside a tick. Opening a session is tens of milliseconds and the loop has 20 to
/// spend — so the IPC caller runs it on its own runtime, a reload on the thread that loads the
/// networks, and the loop only ever calls it in its preamble, before the first tick is due.
pub fn validate(path: &Path) -> Result<(), PolicyError> {
    ensure_runtime()?;
    catching_ort_panics(|| open(path).map(drop))
}

/// The mjlab/rsl_rl LSTM export passes state explicitly. Buffers belong to one
/// session, are allocated at load, and are never shared between policy slots.
struct Network {
    session: Session,
    /// Read off the graph's own input and output widths at load.
    family: Family,
    /// Declared in the ONNX metadata, the robot's when it is not — see [`MouthOwner`].
    mouth: MouthOwner,
    /// The training task the export names (ONNX metadata `task_id`), when it names one.
    task: Option<String>,
    state: Option<LstmState>,
    action_name: String,
    path: PathBuf,
    digest: [u8; 32],
}

struct LstmState {
    h: Tensor<f32>,
    c: Tensor<f32>,
}

impl Network {
    fn reset(&mut self) {
        if let Some(state) = &mut self.state {
            state.h.try_extract_tensor_mut::<f32>().unwrap().1.fill(0.0);
            state.c.try_extract_tensor_mut::<f32>().unwrap().1.fill(0.0);
        }
    }

    fn run(&mut self, observation: &Observation) -> Result<Action, PolicyError> {
        let fail = |e: String| PolicyError::Inference(format!("{}: {e}", self.path.display()));
        if observation.family() != self.family {
            return Err(fail(format!(
                "observation built for {}, network is {}",
                observation.family(),
                self.family
            )));
        }
        if !observation.as_slice().iter().all(|v| v.is_finite()) {
            return Err(fail("non-finite observation".into()));
        }
        let input = Value::from_array((
            [1usize, self.family.obs_len()],
            observation.as_slice().to_vec(),
        ))
        .map_err(|e| fail(format!("building input: {e}")))?;
        let outputs = match &self.state {
            Some(state) => self.session.run(ort::inputs![
                "obs" => &input, "h_in" => &state.h, "c_in" => &state.c
            ]),
            None => self.session.run(ort::inputs!["obs" => &input]),
        }
        .map_err(|e| fail(e.to_string()))?;
        let (_, actions) = outputs[self.action_name.as_str()]
            .try_extract_tensor::<f32>()
            .map_err(|e| fail(e.to_string()))?;
        if actions.len() != self.family.action_len() || !actions.iter().all(|v| v.is_finite()) {
            return Err(fail(format!(
                "expected {} finite actions",
                self.family.action_len()
            )));
        }
        let result = match self.family {
            Family::Legacy => {
                let mut values = [0.0; ACTION_LEN];
                values.copy_from_slice(actions);
                Action::from(values)
            }
            Family::Mouth => {
                let mut values = [0.0; MOUTH_ACTION_LEN];
                values.copy_from_slice(actions);
                Action::from(values).with_mouth_owner(self.mouth)
            }
        };
        if let Some(state) = &mut self.state {
            let (hs, h) = outputs["h_out"]
                .try_extract_tensor::<f32>()
                .map_err(|e| fail(e.to_string()))?;
            let (cs, c) = outputs["c_out"]
                .try_extract_tensor::<f32>()
                .map_err(|e| fail(e.to_string()))?;
            let (expected_h, h_in) = state
                .h
                .try_extract_tensor_mut::<f32>()
                .map_err(|e| fail(e.to_string()))?;
            let (expected_c, c_in) = state
                .c
                .try_extract_tensor_mut::<f32>()
                .map_err(|e| fail(e.to_string()))?;
            // Check both before updating either, including dynamic runtime output shapes.
            if hs != expected_h || cs != expected_c || !h.iter().chain(c).all(|v| v.is_finite()) {
                return Err(fail(
                    "invalid LSTM output state shape or non-finite state".into(),
                ));
            }
            h_in.copy_from_slice(h);
            c_in.copy_from_slice(c);
        }
        Ok(result)
    }
}

fn shape_error(path: &Path, what: &'static str, expected: &str, got: String) -> PolicyError {
    PolicyError::Shape {
        path: path.to_owned(),
        what,
        expected: expected.into(),
        got,
    }
}

/// Require an exact rank and float32 type. Batch may be symbolic, but this runtime
/// always supplies batch one; state layers and hidden width must be known at load.
pub(crate) fn tensor_shape(
    path: &Path,
    outlet: &ort::value::Outlet,
) -> Result<Vec<i64>, PolicyError> {
    match outlet.dtype() {
        ValueType::Tensor {
            ty: TensorElementType::Float32,
            shape,
            ..
        } => Ok(shape.to_vec()),
        other => Err(shape_error(
            path,
            "tensor type",
            "float32",
            format!("{}: {other:?}", outlet.name()),
        )),
    }
}

pub(crate) fn outlet<'a>(
    path: &Path,
    outlets: &'a [ort::value::Outlet],
    name: &str,
) -> Result<&'a ort::value::Outlet, PolicyError> {
    outlets.iter().find(|o| o.name() == name).ok_or_else(|| {
        shape_error(
            path,
            "tensor names",
            name,
            format!("{:?}", outlets.iter().map(|o| o.name()).collect::<Vec<_>>()),
        )
    })
}

/// A `[batch, width]` matrix whose width is one of `widths`, which it returns.
pub(crate) fn check_matrix(
    path: &Path,
    outlet: &ort::value::Outlet,
    widths: &[usize],
) -> Result<usize, PolicyError> {
    let shape = tensor_shape(path, outlet)?;
    let width = shape.get(1).copied().and_then(|w| usize::try_from(w).ok());
    match width {
        Some(width)
            if shape.len() == 2 && (shape[0] == 1 || shape[0] == -1) && widths.contains(&width) =>
        {
            Ok(width)
        }
        _ => {
            let widths: Vec<String> = widths.iter().map(usize::to_string).collect();
            Err(shape_error(
                path,
                "tensor shape",
                &format!("[1 or dynamic, {}]", widths.join(" or ")),
                format!("{}: {shape:?}", outlet.name()),
            ))
        }
    }
}

/// The family a network's input and output widths make it, or the refusal naming both shapes
/// this robot runs. A mix — 65 in, 14 out — is neither, and is refused here at load.
fn family_of(path: &Path, obs_len: usize, action_len: usize) -> Result<Family, PolicyError> {
    Family::from_shape(obs_len, action_len).ok_or_else(|| {
        shape_error(
            path,
            "observation/action widths",
            &Family::ALL.map(|f| f.to_string()).join(", or "),
            format!("obs[1,{obs_len}] -> actions[1,{action_len}]"),
        )
    })
}

fn open(path: &Path) -> Result<Network, PolicyError> {
    let bytes = std::fs::read(path).map_err(|source| PolicyError::Read {
        path: path.to_owned(),
        source,
    })?;
    let digest: [u8; 32] = Sha256::digest(&bytes).into();
    let session = Session::builder()
        .and_then(|b| b.with_optimization_level(GraphOptimizationLevel::Level3))
        .and_then(|b| b.with_intra_threads(INTRA_THREADS))
        .and_then(|b| b.commit_from_file(path))
        .map_err(|source| PolicyError::Load {
            path: path.to_owned(),
            source,
        })?;

    let inputs = session.inputs();
    let outputs = session.outputs();
    let obs_widths = Family::ALL.map(Family::obs_len);
    let action_widths = Family::ALL.map(Family::action_len);
    let obs_len = check_matrix(path, outlet(path, inputs, "obs")?, &obs_widths)?;
    let recurrent = match (inputs.len(), outputs.len()) {
        (1, 1) => false,
        (3, 3) => true,
        counts => {
            return Err(shape_error(
                path,
                "input/output contract",
                "obs -> actions, or obs/h_in/c_in -> actions/h_out/c_out",
                format!("{counts:?} tensors"),
            ));
        }
    };
    // Preserve the existing feed-forward output naming contract (the sole output).
    let action = if recurrent {
        outlet(path, outputs, "actions")?
    } else {
        &outputs[0]
    };
    let action_len = check_matrix(path, action, &action_widths)?;
    let family = family_of(path, obs_len, action_len)?;
    // A name in the metadata must be the one this daemon knows for that shape; none at all is
    // every export before 2026-12, judged by its width (`ort` answers a missing key with "").
    if let Some(layout) = session.metadata().ok().and_then(|m| m.custom("layout"))
        && !layout.is_empty()
        && layout != family.layout()
    {
        return Err(shape_error(
            path,
            "observation layout (ONNX metadata `layout`)",
            &format!("{} for {family}", family.layout()),
            format!("{layout:?}"),
        ));
    }
    // Who writes the mouth servo, if the export says: absent is the robot. A value this daemon
    // does not know, or a claim on a mouth the network has no output for, is refused — neither
    // has an answer that would not be a guess.
    let declared = session
        .metadata()
        .ok()
        .and_then(|m| m.custom(MouthOwner::METADATA_KEY))
        .unwrap_or_default();
    let mouth = match MouthOwner::parse(&declared) {
        Some(MouthOwner::Policy) if !family.has_mouth() => {
            return Err(shape_error(
                path,
                "mouth owner (ONNX metadata `mouth`)",
                &format!("\"robot\" or none for {family}, which has no mouth output"),
                format!("{declared:?}"),
            ));
        }
        Some(owner) => owner,
        None => {
            return Err(shape_error(
                path,
                "mouth owner (ONNX metadata `mouth`)",
                "\"policy\", \"robot\" or none",
                format!("{declared:?}"),
            ));
        }
    };
    let action_name = action.name().to_owned();
    let state = if recurrent {
        let mut shapes = Vec::new();
        for (outlets, name) in [
            (inputs, "h_in"),
            (inputs, "c_in"),
            (outputs, "h_out"),
            (outputs, "c_out"),
        ] {
            let shape = tensor_shape(path, outlet(path, outlets, name)?)?;
            if shape.len() != 3
                || shape[0] <= 0
                || (shape[1] != 1 && shape[1] != -1)
                || shape[2] <= 0
            {
                return Err(shape_error(
                    path,
                    "LSTM state shape",
                    "[positive layers, 1 or dynamic batch, positive hidden size]",
                    format!("{name}: {shape:?}"),
                ));
            }
            shapes.push(vec![shape[0], 1, shape[2]]);
        }
        if shapes.iter().any(|shape| shape != &shapes[0]) {
            return Err(shape_error(
                path,
                "LSTM state shapes",
                "matching h/c input and output shapes",
                format!("{shapes:?}"),
            ));
        }
        let shape = &shapes[0];
        let count = usize::try_from(shape[0])
            .ok()
            .and_then(|n| n.checked_mul(shape[2] as usize))
            .filter(|&n| n <= 1_048_576)
            .ok_or_else(|| {
                shape_error(
                    path,
                    "LSTM state size",
                    "at most 1048576 elements per state",
                    format!("{shape:?}"),
                )
            })?;
        let make = || {
            Tensor::from_array((shape.clone(), vec![0.0f32; count])).map_err(|source| {
                PolicyError::Load {
                    path: path.to_owned(),
                    source,
                }
            })
        };
        Some(LstmState {
            h: make()?,
            c: make()?,
        })
    } else {
        None
    };
    let task = session
        .metadata()
        .ok()
        .and_then(|m| m.custom("task_id"))
        .filter(|task| !task.is_empty());
    Ok(Network {
        session,
        family,
        mouth,
        task,
        state,
        action_name,
        path: path.to_owned(),
        digest,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The threshold decides walking versus standing every tick, so it must match what the
    /// prototype uses or the robot changes gait at a different speed than it was tuned for.
    #[test]
    fn the_standing_threshold_matches_the_prototype() {
        assert_eq!(DEFAULT_STANDING_THRESHOLD, 0.05);
    }

    /// A bundle without a standing policy must never select one. Slice 2 can ship a single
    /// policy, and `will_stand` returning true there would index a session that is not
    /// loaded.
    #[test]
    fn without_a_standing_policy_it_never_stands() {
        // Constructed directly rather than via `load`, which needs ONNX Runtime present.
        // This is the branch that has to hold regardless of what is installed.
        let threshold = DEFAULT_STANDING_THRESHOLD;
        let stands = |has_stand: bool, magnitude: f64| has_stand && magnitude <= threshold;

        assert!(!stands(false, 0.0), "no standing policy, zero command");
        assert!(stands(true, 0.0), "standing policy, zero command");
        assert!(!stands(true, 0.5), "standing policy, walking command");
    }

    /// Roller and fall-recovery modes reserve the standing network, so the magnitude rule
    /// must be inert while `standing_disabled` is set — otherwise a roller duck at zero
    /// stick would swap to a network trained for legs it is not standing on.
    #[test]
    fn disabling_standing_beats_the_magnitude_rule() {
        let threshold = DEFAULT_STANDING_THRESHOLD;
        let stands = |has_stand: bool, disabled: bool, magnitude: f64| {
            has_stand && !disabled && magnitude <= threshold
        };

        assert!(stands(true, false, 0.0));
        assert!(
            !stands(true, true, 0.0),
            "disabled must win at zero command"
        );
    }

    /// **The panic contract.** A panic out of `ort` must come back as a `PolicyError`, because
    /// the caller is the control thread: an escaping panic kills it, no tick ever lands, and
    /// health reports "the loop has not completed a cycle" — naming no cause — instead of
    /// holding the pose and saying the policy is unusable.
    ///
    /// The message must survive too. This is the panic a Radxa actually produced, and the two
    /// version numbers in it are the whole diagnosis; a health reason without them tells an
    /// operator nothing.
    ///
    /// The panic hook still runs, so this test prints a panic and a backtrace hint. That is
    /// wanted — on a board it is what puts the detail in the journal — and is not a failure.
    #[test]
    fn a_panic_out_of_ort_becomes_an_error_that_keeps_its_message() {
        let err = catching_ort_panics::<()>(|| {
            panic!(
                "Failed to load ONNX Runtime dylib: ort 2.0.0-rc.11 is not compatible with \
                 the ONNX Runtime binary found at `libonnxruntime.so`; expected version >= \
                 '1.23.x', but got '1.20.1'"
            )
        })
        .expect_err("a panic in the ort work must not escape to the caller");

        assert!(
            matches!(err, PolicyError::RuntimePanic { .. }),
            "wrong variant: {err:?}"
        );
        let reported = err.to_string();
        for detail in ["1.23.x", "1.20.1"] {
            assert!(
                reported.contains(detail),
                "the version detail must reach the caller, got {reported:?}"
            );
        }
    }

    /// An error that names no file must not be attributed to one. A missing ONNX Runtime is an
    /// operator problem with an operator fix, and reporting it as "this slot's file is bad" sends
    /// them to replace a policy that is fine — which is exactly what the startup fallback would
    /// do with it, silently dropping every override on a board that simply has no dylib.
    #[test]
    fn only_file_errors_name_a_file() {
        let shape = PolicyError::Shape {
            path: PathBuf::from("/tmp/x.onnx"),
            what: "observation width",
            expected: "61".into(),
            got: "51".into(),
        };
        assert_eq!(shape.path(), Some(Path::new("/tmp/x.onnx")));

        let missing = PolicyError::RuntimeMissing {
            searched: "libonnxruntime.so".into(),
            detail: "not found".into(),
        };
        assert_eq!(missing.path(), None, "a missing runtime blames no policy");

        let panicked = PolicyError::RuntimePanic {
            detail: "version mismatch".into(),
        };
        assert_eq!(panicked.path(), None, "an ort panic blames no policy");
    }

    /// The refusal of a shape that is no family names both shapes this robot runs, and the one it
    /// got: a mixed export (65 in, 14 out) reads as exactly that rather than "wrong width".
    #[test]
    fn a_mixed_shape_is_refused_naming_both_families() {
        let path = Path::new("/tmp/x.onnx");
        assert_eq!(family_of(path, 61, 14).unwrap(), Family::Legacy);
        assert_eq!(family_of(path, 65, 15).unwrap(), Family::Mouth);
        for (obs, actions) in [(65, 14), (61, 15)] {
            let why = family_of(path, obs, actions).unwrap_err().to_string();
            for shape in [
                "obs[1,61] -> actions[1,14]",
                "obs[1,65] -> actions[1,15]",
                &format!("obs[1,{obs}] -> actions[1,{actions}]"),
            ] {
                assert!(why.contains(shape), "{why:?} lacks {shape}");
            }
        }
    }

    /// Success must pass straight through — a wrapper that swallowed the value would turn
    /// every load into "policy unavailable" on a board where everything works.
    #[test]
    fn the_catch_is_transparent_when_nothing_panics() {
        assert_eq!(catching_ort_panics(|| Ok(7)).unwrap(), 7);
    }

    /// A panic payload that is neither `&str` nor `String` must still produce a reason. The
    /// alternative is an empty health string, which reads as "no reason given".
    #[test]
    fn an_unprintable_panic_payload_still_reports_something() {
        let detail = panic_message(Box::new(42u32));
        assert!(!detail.is_empty(), "a reason is mandatory");
        assert!(
            detail.contains("journal"),
            "point somewhere useful: {detail:?}"
        );
    }
}
