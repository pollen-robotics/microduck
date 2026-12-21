//! JSON-RPC 2.0 server over a unix socket, for `robotctl` and later `btd`.
//!
//! Framing is NDJSON via `tokio_util::codec::LinesCodec`; message shapes live in
//! [`crate::proto`].
//!
//! Requirements that follow from `docs/design/architecture.md` §1.1:
//!  - Serving never depends on `robotd` being alive.
//!  - A slow or vanished client must not delay an in-flight update.
//!  - An update runs to completion even if every client disconnects — the robot
//!    pulls, so BLE dropping mid-update is normal, not an abort.
//!
//! Structure: one task per connection, and the [`Engine`] behind a mutex. A long
//! operation holds that mutex, so read-only requests use `try_lock` and fall back to
//! a cached snapshot rather than blocking — that is what keeps `status`/`subscribe`
//! answerable *during* an update.
//!
//! **Access control is the socket's file mode.** Anyone who can write to it can
//! trigger an update or a rollback, so it is created `0o660`, group-owned, and every
//! mutating request is logged with the caller's uid/pid from `SO_PEERCRED`.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{UnixListener, UnixStream};
use tokio::sync::{Mutex, broadcast, mpsc};

use crate::config::AutoApply;
use crate::engine::{ApplyOptions, Engine};
use crate::proto::{self, Call, ComponentStatus, Id, Progress, Request, Response};

/// How far a lagging subscriber may fall behind before it's dropped from the
/// broadcast. Progress is advisory: a client that can't keep up gets a gap, never
/// backpressure onto the update.
const PROGRESS_BUFFER: usize = 256;

/// Socket mode: owner and group read/write, nothing for others.
const SOCKET_MODE: u32 = 0o660;

/// Refuse absurdly long lines rather than buffering them.
const MAX_LINE: usize = 1024 * 1024;

/// Delay before the first scheduled check.
///
/// The network is often not up at boot, and a fleet restarting together would arrive
/// as a thundering herd.
const INITIAL_CHECK_DELAY: Duration = Duration::from_secs(60);

/// How often a model refresh asks whether `robotd` is idle enough to reload
/// (`engine::reload_when_idle`).
const ROBOT_IDLE_POLL: Duration = Duration::from_secs(10);

/// How long [`Server::spawn_detector_refresh`] waits before each attempt, after the first delay.
const DETECTOR_RETRIES: &[Duration] = &[
    Duration::ZERO,
    Duration::from_secs(5 * 60),
    Duration::from_secs(30 * 60),
    Duration::from_secs(2 * 60 * 60),
];

/// Whether `path`, or the nearest directory above it that exists, is on a read-only filesystem.
fn read_only(path: &std::path::Path) -> bool {
    use std::os::unix::ffi::OsStrExt;
    let Some(dir) = path.ancestors().find(|dir| dir.exists()) else {
        return false;
    };
    let Ok(c_path) = std::ffi::CString::new(dir.as_os_str().as_bytes()) else {
        return false;
    };
    let mut stats = std::mem::MaybeUninit::<libc::statvfs>::uninit();
    // SAFETY: a valid NUL-terminated path and a pointer to space for one `statvfs`.
    if unsafe { libc::statvfs(c_path.as_ptr(), stats.as_mut_ptr()) } != 0 {
        return false;
    }
    // SAFETY: `statvfs` returned 0, so it filled the struct.
    let stats = unsafe { stats.assume_init() };
    stats.f_flag & libc::ST_RDONLY != 0
}

/// Who may perform mutating operations.
///
/// Two tiers. Reaching the socket at all requires its group (mode 0660); *mutating*
/// additionally requires being listed here. So support can inspect a robot without being
/// able to change it, and a BLE-facing client's group membership does not amount to "may
/// replace the firmware".
#[derive(Debug, Clone)]
pub struct PeerPolicy {
    /// The uid `updaterd` runs as. Always permitted — it can stop or replace the
    /// daemon regardless, so refusing it would protect nothing.
    owner_uid: u32,
    allow_uids: Vec<u32>,
    allow_gids: Vec<u32>,
}

impl PeerPolicy {
    pub fn new(owner_uid: u32, allow_uids: Vec<u32>, allow_gids: Vec<u32>) -> Self {
        Self {
            owner_uid,
            allow_uids,
            allow_gids,
        }
    }

    /// May this peer mutate?
    ///
    /// An *unknown* peer is denied. `peer_cred` failing is not something to shrug at
    /// when the decision is "may this trigger a firmware change".
    fn may_mutate(&self, peer: Option<&tokio::net::unix::UCred>) -> Result<(), String> {
        let Some(peer) = peer else {
            return Err("peer credentials unavailable; refusing a mutating request".into());
        };

        if peer.uid() == self.owner_uid
            || self.allow_uids.contains(&peer.uid())
            || self.allow_gids.contains(&peer.gid())
        {
            return Ok(());
        }

        Err(format!(
            "uid {} / gid {} is not permitted to change this robot's software; add it to \
             allow_uids or allow_gids in updater.toml, or run as uid {}",
            peer.uid(),
            peer.gid(),
            self.owner_uid
        ))
    }
}

/// What the engine's lock is held for, since when, and how far it has got.
///
/// **So that `BUSY` can say what is busy.** "An update is in progress; retry shortly" was the
/// whole answer while a detector install nobody could see held the lock: the command that
/// started it had been interrupted, the install carried on (it must — half a set is worse than
/// none), and nothing said what was running, for how long, or that waiting was the right thing.
///
/// A `std` mutex, held for a string copy: it is read on the refusal path, which must not wait.
#[derive(Clone, Default)]
struct Activity(Arc<std::sync::Mutex<Option<Running>>>);

struct Running {
    what: String,
    since: std::time::Instant,
    /// The newest step, e.g. "downloading object_detect.onnx (2 of 2), 3.1 of 10.0 MB".
    step: Option<String>,
}

impl Activity {
    /// Record `what` as running until the returned guard is dropped. Take it with the lock.
    fn begin(&self, what: impl Into<String>) -> Doing {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(Running {
            what: what.into(),
            since: std::time::Instant::now(),
            step: None,
        });
        Doing(self.clone())
    }

    fn step(&self, step: String) {
        if let Some(running) = self.0.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
            running.step = Some(step);
        }
    }

    /// "installing the object detector, started 95 s ago (downloading …)", or `None` when
    /// whatever holds the lock did not say — a release update, which has its own progress.
    fn describe(&self) -> Option<String> {
        let running = self.0.lock().unwrap_or_else(|e| e.into_inner());
        let running = running.as_ref()?;
        let step = match &running.step {
            Some(step) => format!(" ({step})"),
            None => String::new(),
        };
        Some(format!(
            "{}, started {} s ago{step}",
            running.what,
            running.since.elapsed().as_secs()
        ))
    }
}

/// Clears the [`Activity`] it came from when dropped, however the operation ended.
struct Doing(Activity);

impl Drop for Doing {
    fn drop(&mut self) {
        *self.0.0.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }
}

pub struct Server {
    /// Held by whichever task is running a mutating operation. Read-only requests
    /// use `try_lock` so they stay answerable while that happens.
    engine: Arc<Mutex<Engine>>,

    /// Last known component status, refreshed whenever the engine is obtainable, so
    /// `status` can answer during an update instead of blocking on it.
    cached_status: Arc<Mutex<Vec<ComponentStatus>>>,

    /// Latest progress per component, replayed to a client that connects
    /// mid-update.
    latest: Arc<Mutex<Vec<Progress>>>,

    progress_tx: broadcast::Sender<Progress>,

    /// What is holding the engine's lock, when it is something that says so — see [`Doing`].
    activity: Activity,

    /// Set once the socket exists, since the owning uid is read from it.
    policy: Arc<Mutex<Option<PeerPolicy>>>,

    allow_uids: Vec<u32>,
    allow_gids: Vec<u32>,

    /// Test-only override of the owning uid; `None` means "read it from the socket".
    forced_owner_uid: Option<u32>,

    /// Which Hugging Face account this robot belongs to.
    ///
    /// Not part of the engine: it shares nothing with an update but the network stack, and it
    /// must stay answerable *during* one — `account.status` is polled while a login is in
    /// flight, and queueing that behind a download would make a wizard look stuck.
    account: Arc<crate::account::Account>,

    /// Where `vetbook.share` asks for the book and the robot's name.
    vetbook: crate::vetbook::Sources,

    /// Anonymous usage data: the owner's switch, and the queue the task started by
    /// [`Self::spawn_telemetry`] sends.
    telemetry: Arc<crate::telemetry::Telemetry>,

    /// What runs and watches an OS update. A test points it at stubs.
    os: crate::os::Tools,

    /// Where `chorale.download` stores pieces — [`crate::config::Config::chorale_library`], copied out so the
    /// chorale calls need no engine lock.
    chorale_library: PathBuf,
}

impl Server {
    pub fn new(engine: Engine) -> Self {
        Self::with_policy(engine, Vec::new(), Vec::new())
    }

    /// As [`Self::new`], with uids/gids permitted to mutate beyond the owning uid.
    pub fn with_policy(engine: Engine, allow_uids: Vec<u32>, allow_gids: Vec<u32>) -> Self {
        Self::with_policy_at(
            engine,
            allow_uids,
            allow_gids,
            PathBuf::from(crate::account::DEFAULT_PATH),
        )
    }

    /// [`Self::with_policy`], with the account credential somewhere other than a robot's.
    ///
    /// The simulator, where the daemons run as a person and `/etc/robot` is not writable. See
    /// [`crate::account::account_at`].
    pub fn with_policy_at(
        engine: Engine,
        allow_uids: Vec<u32>,
        allow_gids: Vec<u32>,
        token_path: PathBuf,
    ) -> Self {
        let (progress_tx, _) = broadcast::channel(PROGRESS_BUFFER);
        let chorale_library = engine.config().chorale_library.clone();
        Self {
            chorale_library,
            engine: Arc::new(Mutex::new(engine)),
            cached_status: Arc::new(Mutex::new(Vec::new())),
            latest: Arc::new(Mutex::new(Vec::new())),
            progress_tx,
            activity: Activity::default(),
            policy: Arc::new(Mutex::new(None)),
            allow_uids,
            allow_gids,
            forced_owner_uid: None,
            account: Arc::new(crate::account::account_at(token_path)),
            vetbook: crate::vetbook::Sources::default(),
            telemetry: Arc::new(crate::telemetry::Telemetry::new(PathBuf::from(
                crate::telemetry::DEFAULT_PATH,
            ))),
            os: crate::os::Tools::system(),
        }
    }

    /// Keep the telemetry state somewhere other than a robot's: `updaterd` passes its
    /// `state_dir`, and a test a temporary directory.
    pub fn with_telemetry_at(mut self, path: PathBuf) -> Self {
        self.telemetry = Arc::new(crate::telemetry::Telemetry::new(path));
        self
    }

    /// Where `vetbook.share` finds `robotd` and `configd`, when not at their default sockets.
    pub fn with_vetbook_sources(mut self, sources: crate::vetbook::Sources) -> Self {
        self.vetbook = sources;
        self
    }

    /// Point the account at a token file and a Hugging Face of your choosing.
    ///
    /// Only for tests, and it is not optional there: [`Self::with_policy`] uses
    /// [`crate::account::DEFAULT_PATH`], and a test that ran against it would read — or on a
    /// developer's machine try to write — the real robot's credential.
    #[doc(hidden)]
    pub fn with_account_for_test(mut self, token_path: PathBuf, endpoint: String) -> Self {
        self.account = Arc::new(crate::account::account_for_test(token_path, endpoint));
        self
    }

    /// Run and watch OS updates with these programs instead of the robot's.
    #[doc(hidden)]
    pub fn with_os_tools_for_test(mut self, tools: crate::os::Tools) -> Self {
        self.os = tools;
        self
    }

    /// Build a server with an explicit owning uid.
    ///
    /// Only for tests: normally the owning uid is read back from the socket, and a
    /// test process cannot easily *not* be the socket's owner.
    #[doc(hidden)]
    pub fn with_policy_for_test(
        engine: Engine,
        owner_uid: u32,
        allow_uids: Vec<u32>,
        allow_gids: Vec<u32>,
    ) -> Self {
        let mut server = Self::with_policy(engine, allow_uids.clone(), allow_gids.clone());
        server.forced_owner_uid = Some(owner_uid);
        server
    }

    /// Bind and serve until the process is asked to stop.
    pub async fn serve(self: Arc<Self>, socket_path: &Path) -> std::io::Result<()> {
        // A leftover socket from a killed process must never stop the recovery path
        // from coming up, so remove it rather than failing to bind.
        if socket_path.exists() {
            tracing::warn!(path = %socket_path.display(), "removing stale socket");
            let _ = std::fs::remove_file(socket_path);
        }
        if let Some(parent) = socket_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }

        let listener = UnixListener::bind(socket_path)?;

        // Permissions are the whole access-control story here (see module docs), so
        // a failure to tighten them is fatal rather than a warning: serving a
        // world-writable update socket is worse than not serving.
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(socket_path, std::fs::Permissions::from_mode(SOCKET_MODE))?;

        // The socket's owner is our own effective uid; reading it back avoids a libc
        // dependency just to call getuid().
        let owner_uid = self.forced_owner_uid.unwrap_or_else(|| {
            std::fs::metadata(socket_path)
                .map(|m| {
                    use std::os::unix::fs::MetadataExt;
                    m.uid()
                })
                .unwrap_or(0)
        });
        *self.policy.lock().await = Some(PeerPolicy::new(
            owner_uid,
            self.allow_uids.clone(),
            self.allow_gids.clone(),
        ));

        tracing::info!(
            path = %socket_path.display(),
            mode = format!("{SOCKET_MODE:o}"),
            owner_uid,
            allow_uids = ?self.allow_uids,
            allow_gids = ?self.allow_gids,
            "serving update IPC"
        );

        loop {
            let (stream, _addr) = match listener.accept().await {
                Ok(pair) => pair,
                Err(e) => {
                    tracing::warn!(error = %e, "accept failed");
                    continue;
                }
            };
            let server = Arc::clone(&self);
            tokio::spawn(async move {
                if let Err(e) = server.handle_connection(stream).await {
                    // A client hanging up mid-request is routine, not an error worth
                    // shouting about.
                    tracing::debug!(error = %e, "connection ended");
                }
            });
        }
    }

    /// Poll every component's source on a timer, and apply what `policy` allows with no
    /// client attached.
    ///
    /// At the default [`AutoApply::Mandatory`] this is what makes `min_supported`
    /// (`docs/design/updater-design.md` §8.1) actually work. Without it the floor is inert: a
    /// robot only learns it exists when someone opens the app, which is precisely what
    /// you cannot rely on when remediating a bad release.
    ///
    /// Runs inside `updaterd` rather than as a systemd timer or cron job calling
    /// `robotctl`, and that is a correctness matter rather than a preference. An external
    /// timer would go through `update apply`, which **deliberately bypasses the
    /// `known_bad` guard** below — an operator retrying a release may have fixed the
    /// cause, so refusing them would remove the obvious way to test that. On a timer that
    /// same bypass is the bricking loop the guard exists to prevent. A cron job would
    /// therefore inherit the bypass and lose the protection: exactly the wrong half of
    /// each. It also needs the same engine mutex and progress plumbing as a
    /// client-triggered update.
    pub fn spawn_periodic_checks(
        self: &Arc<Self>,
        interval: Duration,
        policy: AutoApply,
    ) -> tokio::task::JoinHandle<()> {
        let server = Arc::clone(self);
        tokio::spawn(async move {
            // Don't check the instant we boot: the network is often not up yet, and a
            // fleet restarting together would arrive as a thundering herd.
            tokio::time::sleep(INITIAL_CHECK_DELAY).await;

            loop {
                server.check_all(policy).await;
                tokio::time::sleep(interval).await;
            }
        })
    }

    /// Keep the account token from expiring under a robot that is simply left on.
    ///
    /// Separate from [`Self::spawn_periodic_checks`] because it is unconditional: that one is
    /// off unless a `check_interval` is configured, and a robot with update checks disabled
    /// still has an account that stops working after thirty days.
    pub fn spawn_account_maintenance(self: &Arc<Self>) -> tokio::task::JoinHandle<()> {
        tokio::spawn(crate::account::maintain(Arc::clone(&self.account)))
    }

    /// Report this start and send usage data until the process ends. Nothing leaves the robot
    /// while the owner's switch is off; see [`crate::telemetry`].
    pub fn spawn_telemetry(self: &Arc<Self>) -> tokio::task::JoinHandle<()> {
        tokio::spawn(Arc::clone(&self.telemetry).run(self.vetbook.robot_socket.clone()))
    }

    /// Bring every detector to the newest version on the Hub, once per start of this process.
    ///
    /// A start of `updaterd` is every boot and every install of a release, which is when a robot
    /// should pick up a retrained detector — and a person detector it has never had. See
    /// [`Engine::refresh_detectors`] for which sets move. The models this build keeps in the
    /// policy library — the footstep pair and the object grasp — are brought up in the same pass
    /// ([`Engine::refresh_library_models`]), so installing a release is all a fetch needs.
    /// Unconditional, like the account maintenance: it is not an update of the release and
    /// `auto_apply` does not govern it.
    ///
    /// **Not on a read-only root.** The shipping image seeds its detectors with the OS and
    /// updates them through RAUC, by decision (microduck_yocto, `docs/agents/rauc.md`), so a board
    /// whose `/opt/robot/detector` cannot be written is one where this has nothing to do.
    pub fn spawn_detector_refresh(self: &Arc<Self>) -> tokio::task::JoinHandle<()> {
        let server = Arc::clone(self);
        tokio::spawn(async move {
            let detectors = !read_only(std::path::Path::new(robotd_params::DETECTOR_ROOT));
            if !detectors {
                tracing::info!("detectors are read-only here; they come with the OS");
            }
            let library = {
                let engine = server.engine.lock().await;
                !read_only(&engine.config().policy_library)
            };
            if !detectors && !library {
                return;
            }
            tokio::time::sleep(INITIAL_CHECK_DELAY).await;
            // A boot whose network is not up yet, or a Hub that is briefly down, is retried a few
            // times; past that, the next start tries again. Each attempt redoes both halves, and
            // a half already current costs one request per model.
            let mut restart_mediad = false;
            let mut reload_robot = false;
            for wait in DETECTOR_RETRIES {
                tokio::time::sleep(*wait).await;
                let (detected, followed) = {
                    let engine = server.engine.lock().await;
                    let _doing = server.activity.begin(
                        "bringing the detectors and the fetch models to their newest versions",
                    );
                    let detected = match detectors {
                        true => engine.refresh_detectors().await,
                        false => Ok(false),
                    };
                    let followed = match library {
                        true => engine.refresh_library_models().await,
                        false => (false, Ok(())),
                    };
                    (detected, followed)
                };
                restart_mediad |= matches!(detected, Ok(true));
                // A model that moved before another failed still moved: the reload is owed.
                reload_robot |= followed.0;
                if detected.is_ok() && followed.1.is_ok() {
                    break;
                }
                if wait == DETECTOR_RETRIES.last().unwrap() {
                    tracing::warn!(
                        "models not all refreshed; the next start of updaterd tries again"
                    );
                }
            }
            if restart_mediad {
                Engine::restart_mediad_when_idle().await;
            }
            if reload_robot {
                let robot = server.engine.lock().await.robot();
                crate::engine::reload_when_idle(&*robot, ROBOT_IDLE_POLL).await;
                server.engine.lock().await.tidy_library_models().await;
            }
        })
    }

    /// What a request refused for the engine's lock is told: what holds it, when that is known.
    fn busy(&self) -> proto::Error {
        let message = match self.activity.describe() {
            Some(running) => format!(
                "busy: {running}. It carries on if the command that asked was interrupted; \
                 retry when it is done"
            ),
            None => "an update is in progress; retry shortly".to_owned(),
        };
        proto::Error::new(proto::code::BUSY, message)
    }

    /// One pass of the scheduler. Exposed so tests can drive it without waiting for
    /// a timer.
    #[doc(hidden)]
    pub async fn check_all_for_test(&self, policy: AutoApply) {
        self.check_all(policy).await;
    }

    async fn check_all(&self, policy: AutoApply) {
        // An update in flight already supersedes a scheduled check; queueing behind it
        // would only apply something the operator may not want.
        let components = match self.engine.try_lock() {
            Ok(engine) => engine.component_names(),
            Err(_) => {
                tracing::debug!("skipping scheduled check: an update is in progress");
                return;
            }
        };

        for component in components {
            let result = {
                let Ok(engine) = self.engine.try_lock() else {
                    return;
                };
                engine.check(&component).await
            };

            match result {
                Ok(proto::CheckResult::UpToDate { installed }) => {
                    tracing::debug!(%component, %installed, "up to date");
                }
                Ok(proto::CheckResult::Incompatible { candidate, reason }) => {
                    tracing::info!(%component, %candidate, %reason, "update not applicable");
                }
                Ok(proto::CheckResult::Available {
                    candidate,
                    mandatory,
                    ..
                }) => {
                    if !policy.permits(mandatory) {
                        if mandatory {
                            // Visible but not acted on: the operator opted out, and a
                            // silently-ignored mandatory update is worth shouting about.
                            tracing::warn!(
                                %component,
                                %candidate,
                                ?policy,
                                "a MANDATORY update is available but auto_apply does not \
                                 cover it"
                            );
                        } else {
                            tracing::info!(%component, %candidate, "update available");
                        }
                        continue;
                    }

                    // Never reapply a release this robot already rolled back from —
                    // otherwise a bad one loops forever, re-downloading and restarting every
                    // interval. An explicit `update apply` still retries, which is why a cron
                    // job driving `robotctl` is not a substitute for this scheduler
                    // (`updater-design.md` §8.1.1).
                    let known_bad = match self.engine.try_lock() {
                        Ok(engine) => engine.known_bad(&component),
                        Err(_) => return,
                    };
                    if known_bad.contains(&candidate) {
                        tracing::error!(
                            %component,
                            %candidate,
                            mandatory,
                            "release already failed its health gate on this robot; refusing to \
                             reapply it unattended. Needs a fixed release, or an explicit \
                             `robotctl update apply`."
                        );
                        continue;
                    }

                    if crate::os::running(&self.os).await {
                        tracing::info!(
                            %component,
                            %candidate,
                            "an OS update is running; holding this one until the next check"
                        );
                        continue;
                    }
                    if mandatory {
                        tracing::warn!(
                            %component,
                            %candidate,
                            "release is below the minimum supported version; applying without \
                             waiting for a client"
                        );
                    } else {
                        tracing::warn!(
                            %component,
                            %candidate,
                            "auto_apply = all; applying without waiting for a client"
                        );
                    }
                    match self.apply_unattended(&component).await {
                        Ok(outcome) => {
                            tracing::warn!(%component, ?outcome, "unattended update finished")
                        }
                        Err(e) => {
                            tracing::error!(%component, error = %e, "unattended update failed")
                        }
                    }
                }
                Err(e) => {
                    // A source being unreachable is routine on domestic wifi; it must
                    // not look like a fault.
                    tracing::info!(%component, error = %e, "scheduled check failed");
                }
            }
        }
    }

    /// Apply the latest release with no client attached.
    ///
    /// Progress still reaches `subscribe`rs and `latest`, so the app sees an
    /// unattended update in progress rather than an unexplained restart.
    async fn apply_unattended(&self, component: &str) -> Result<proto::ApplyResult, crate::Error> {
        let mut engine = self.engine.try_lock().map_err(|_| crate::Error::Busy)?;
        if crate::os::running(&self.os).await {
            return Err(crate::Error::Busy);
        }

        let (tx, rx) = mpsc::unbounded_channel::<Progress>();
        let pump = self.spawn_progress_pump(rx);

        let result = engine
            .apply(
                component,
                proto::Target::Latest,
                ApplyOptions::default(),
                tx,
            )
            .await;

        pump.abort();
        result
    }

    /// Forward engine progress to `latest` and the broadcast.
    fn spawn_progress_pump(
        &self,
        mut rx: mpsc::UnboundedReceiver<Progress>,
    ) -> tokio::task::JoinHandle<()> {
        let broadcast_tx = self.progress_tx.clone();
        let latest = Arc::clone(&self.latest);
        tokio::spawn(async move {
            while let Some(progress) = rx.recv().await {
                {
                    let mut latest = latest.lock().await;
                    match latest
                        .iter_mut()
                        .find(|e| e.component == progress.component)
                    {
                        Some(slot) => *slot = progress.clone(),
                        None => latest.push(progress.clone()),
                    }
                }
                let _ = broadcast_tx.send(progress);
            }
        })
    }

    /// Read requests, dispatch, write responses, until the peer disconnects.
    ///
    /// A disconnect mid-operation does **not** cancel the operation: the engine call
    /// is awaited here, but the update's effects are committed to disk as it goes,
    /// and boot recovery covers an interruption. See `docs/design/updater-design.md` §7.
    async fn handle_connection(self: Arc<Self>, stream: UnixStream) -> std::io::Result<()> {
        let peer = stream.peer_cred().ok();
        let (read_half, mut write_half) = stream.into_split();
        let mut lines = BufReader::new(read_half).lines();

        while let Some(line) = lines.next_line().await? {
            if line.trim().is_empty() {
                continue;
            }
            if line.len() > MAX_LINE {
                let response = Response::err(
                    None,
                    proto::Error::new(proto::code::INVALID_REQUEST, "request too large"),
                );
                write_line(&mut write_half, &response).await?;
                continue;
            }

            let request: Request = match serde_json::from_str(&line) {
                Ok(request) => request,
                Err(e) => {
                    let response = Response::err(
                        None,
                        proto::Error::new(proto::code::PARSE_ERROR, e.to_string()),
                    );
                    write_line(&mut write_half, &response).await?;
                    continue;
                }
            };

            // Notifications get no reply, per the spec.
            let Some(id) = request.id.clone() else {
                continue;
            };

            let call = match request.as_call() {
                Ok(call) => call,
                Err(e) => {
                    write_line(&mut write_half, &Response::err(Some(id), e)).await?;
                    continue;
                }
            };

            if matches!(call, Call::Subscribe) {
                // Streams until the peer goes away, so it owns the connection.
                self.stream_progress(id, &mut write_half).await?;
                continue;
            }

            let response = self.dispatch(id, call, peer, &mut write_half).await;
            write_line(&mut write_half, &response).await?;
        }
        Ok(())
    }

    async fn dispatch(
        &self,
        id: Id,
        call: Call,
        peer: Option<tokio::net::unix::UCred>,
        out: &mut tokio::net::unix::OwnedWriteHalf,
    ) -> Response {
        // One check covering every mutating call, rather than one per arm: a method added
        // to `Call::is_mutating` is authorised by construction, and a new arm here cannot
        // forget to ask.
        if call.is_mutating()
            && let Err(denied) = self.authorise(&id, &call, peer).await
        {
            return denied;
        }

        match call {
            Call::Hello(params) => {
                if params.api_version != proto::API_VERSION {
                    note_version_skew(params.api_version);
                }
                Response::ok(
                    Some(id),
                    &proto::HelloResult {
                        api_version: proto::API_VERSION,
                        daemon_version: semver::Version::parse(env!("CARGO_PKG_VERSION")).ok(),
                        revision: proto::build_info!().revision.map(str::to_owned),
                    },
                )
            }

            // ── read-only ────────────────────────────────────────────────────
            Call::Status => match self.status().await {
                Ok(status) => Response::ok(Some(id), &status),
                Err(e) => Response::err(Some(id), e.to_rpc_error()),
            },
            Call::Log(params) => self
                .with_engine(id.clone(), |engine| engine.log(params.limit))
                .await
                .map_or_else(|e| e, |v| Response::ok(Some(id), &v)),
            Call::Show(params) => self
                .with_engine(id.clone(), |engine| engine.show(params.run))
                .await
                .map_or_else(|e| e, |v| Response::ok(Some(id), &v)),
            Call::ListInstalled(params) => self
                .with_engine(id.clone(), |engine| {
                    engine.list_installed(params.component.as_str())
                })
                .await
                .map_or_else(|e| e, |v| Response::ok(Some(id), &v)),
            // `try_lock`, like every other read here, and for a reason the header states:
            // a request that blocks on the engine mutex is answered whenever the update
            // finishes, which is minutes for a daemon release. A client asking "is there an
            // update?" during one has an immediate answer — there is one running — and getting
            // `BUSY` back at once is what lets it say so. Blocking instead produced a spinner
            // indistinguishable from a robot that had stopped answering.
            Call::Check(params) => match self.engine.try_lock() {
                Ok(engine) => match engine.check(params.component.as_str()).await {
                    Ok(result) => Response::ok(Some(id), &result),
                    Err(e) => Response::err(Some(id), e.to_rpc_error()),
                },
                Err(_) => Response::err(
                    Some(id),
                    self.busy(),
                ),
            },

            // ── mutating ─────────────────────────────────────────────────────
            Call::Apply(params) => {
                let component = params.component.0.clone();
                // The same three numbers `authorise` has already logged, kept for the transcript.
                // A month later "who ran this?" has no other answer: the journal line that carried
                // them may be gone, and the transcript that outlived it is where the question gets
                // asked.
                let requested_by = peer.map(|p| {
                    format!(
                        "uid={} gid={} pid={}",
                        p.uid(),
                        p.gid(),
                        p.pid().map(|pid| pid.to_string()).unwrap_or_else(|| "?".into())
                    )
                });
                self.run_mutating(id, out, move |engine, tx| {
                    Box::pin(async move {
                        engine
                            .apply(
                                &component,
                                params.target,
                                ApplyOptions {
                                    dry_run: params.options.dry_run,
                                    interrupt_sessions: params.options.interrupt_sessions,
                                    from_dir: params.options.from_dir.map(std::path::PathBuf::from),
                                    requested_by,
                                },
                                tx,
                            )
                            .await
                    })
                })
                .await
            }
            // No engine lock: it reads a directory and makes one HTTP request, touches no engine
            // state, and a question about whether a newer gait exists should stay answerable
            // while an unrelated update runs.
            Call::PolicyCheck => {
                Response::ok(Some(id), &crate::policy::check(
                    std::path::Path::new(crate::policy::POLICY_ROOT),
                ).await)
            }
            // `try_lock` and the same `BUSY` every other mutation answers with. Swapping the
            // policy set while a release is being installed would have two things rewriting what
            // the robot runs at once, and the second one to finish would win by accident.
            Call::PolicyInstall(params) => {
                let engine = match self.engine.try_lock() {
                    Ok(engine) => engine,
                    Err(_) => {
                        return Response::err(
                            Some(id),
                            self.busy(),
                        );
                    }
                };
                match engine.install_policies(params.version.as_deref()).await {
                    Ok(result) => Response::ok(Some(id), &result),
                    Err(e) => Response::err(Some(id), e.to_rpc_error()),
                }
            }
            // The detector's set: the same two questions against the other root, and the same
            // locking — a read that takes no lock, an install that must not run beside a release
            // install because both would be restarting daemons at once.
            Call::DetectorCheck(params) => {
                let Some(kind) = robotd_params::detector_kind(params.detector.as_deref()) else {
                    return Response::err(Some(id), unknown_detector(params.detector.as_deref()));
                };
                Response::ok(Some(id), &crate::policy::check_or(&kind.root(), Some(kind.repo)).await)
            }
            Call::DetectorInstall(params) => {
                let Some(kind) = robotd_params::detector_kind(params.detector.as_deref()) else {
                    return Response::err(Some(id), unknown_detector(params.detector.as_deref()));
                };
                let engine = match self.engine.try_lock() {
                    Ok(engine) => engine,
                    Err(_) => {
                        return Response::err(
                            Some(id),
                            self.busy(),
                        );
                    }
                };
                let _doing = self
                    .activity
                    .begin(format!("installing the {} detector", kind.name));
                // Megabytes over a robot's wifi: say how far it has got, on this connection, the
                // way a release update does — `robotctl` prints any progress note it is sent. A
                // command that printed nothing for a minute is one somebody interrupts.
                let started = std::time::Instant::now();
                let component = proto::ComponentId::new(format!("detector-{}", kind.name));
                let (watcher, mut steps) = mpsc::unbounded_channel();
                let install = engine.install_detector(kind, params.version.as_deref(), Some(&watcher));
                tokio::pin!(install);
                // Once the client has gone we stop writing but keep awaiting: half a set is
                // worse than none, and the next caller is told what is running (`busy`).
                let mut client_gone = false;
                let mut sent = None;
                let outcome = loop {
                    tokio::select! {
                        biased;
                        Some(step) = steps.recv() => {
                            self.activity.step(step.describe());
                            let note = Progress {
                                component: component.clone(),
                                phase: match step {
                                    crate::policy::SetProgress::Downloading { .. } => proto::Phase::Downloading,
                                    crate::policy::SetProgress::Restarting { .. } => proto::Phase::Applying,
                                },
                                percent: step.percent(),
                                detail: Some(step.describe()),
                            };
                            // One note per percent, not one per network chunk.
                            let key = (note.phase, note.percent);
                            if !client_gone && sent != Some(key) {
                                sent = Some(key);
                                client_gone = write_line(out, &Request::notify_progress(&note)).await.is_err();
                            }
                        }
                        outcome = &mut install => break outcome,
                    }
                };
                let seconds = format!("{:.1}", started.elapsed().as_secs_f64());
                match outcome {
                    Ok(result) => {
                        tracing::info!(
                            detector = kind.name,
                            version = %result.installed,
                            reloaded = result.reloaded,
                            seconds,
                            client_gone,
                            "detector.install done"
                        );
                        Response::ok(Some(id), &result)
                    }
                    Err(e) => {
                        tracing::warn!(detector = kind.name, error = %e, seconds, client_gone, "detector.install failed");
                        Response::err(Some(id), e.to_rpc_error())
                    }
                }
            }
            // ── chorale.* ───────────────────────────────────────────────────────
            //
            // No engine lock: one small file in a directory outside every release, and nothing an
            // update touches. `robotd` notices the directory changed on its own.
            Call::ChoraleDownload(params) => {
                match crate::chorale::download(&self.chorale_library, &params).await {
                    Ok(piece) => Response::ok(Some(id), &piece),
                    Err(e) => Response::err(Some(id), e),
                }
            }
            Call::ChoraleRemove(params) => {
                match crate::chorale::remove(&self.chorale_library, params.piece) {
                    Ok(piece) => Response::ok(Some(id), &piece),
                    Err(e) => Response::err(Some(id), e),
                }
            }
            // ── account.* ───────────────────────────────────────────────────────
            //
            // None of the three touches the engine, so none takes its lock: a login is an HTTP
            // round trip and a file, and both are outside every release directory. That is also
            // what makes `status` answerable during an update, which it has to be.
            Call::AccountLogin(params) => {
                match Arc::clone(&self.account).login(params.force).await {
                    Ok(code) => Response::ok(Some(id), &crate::account::login_result(code)),
                    Err(e) => Response::err(Some(id), crate::Error::from(e).to_rpc_error()),
                }
            }
            Call::AccountStatus => Response::ok(
                Some(id),
                &crate::account::status_result(self.account.status().await),
            ),
            Call::AccountLogout => match self.account.logout().await {
                Ok(was) => Response::ok(Some(id), &crate::account::logout_result(was)),
                Err(e) => Response::err(Some(id), crate::Error::from(e).to_rpc_error()),
            },
            // ── telemetry.* ─────────────────────────────────────────────────────
            //
            // No engine lock: a flag and a small file, outside every release directory.
            Call::TelemetryStatus => Response::ok(Some(id), &self.telemetry.status()),
            Call::TelemetrySet(params) => match self.telemetry.set(params.enabled) {
                Ok(result) => Response::ok(Some(id), &result),
                Err(e) => Response::err(Some(id), e.to_rpc_error()),
            },
            // No engine lock, like the account: it reads two daemons and talks to the Hub, and
            // touches nothing an update owns.
            Call::VetbookShare(params) => {
                match crate::vetbook::share(&self.account, &self.vetbook, &params).await {
                    Ok(result) => Response::ok(Some(id), &result),
                    Err(e) => Response::err(Some(id), e.to_rpc_error()),
                }
            }

            // ── os.* ────────────────────────────────────────────────────────────
            //
            // The reads take no engine lock: the OS's state is the script's, not the engine's, and
            // `os.status` is what a client polls while an OS update downloads.
            Call::OsStatus => match crate::os::status(&self.os).await {
                Ok(status) => Response::ok(Some(id), &status),
                Err(e) => Response::err(Some(id), e),
            },
            Call::OsCheck => match crate::os::check(&self.os).await {
                Ok(status) => Response::ok(Some(id), &status),
                Err(e) => Response::err(Some(id), e),
            },
            // No engine lock: two small files the script owns, and a refusal of its own while an
            // OS update runs.
            Call::OsSet(params) => match crate::os::set(&self.os, &params).await {
                Ok(status) => Response::ok(Some(id), &status),
                Err(e) => Response::err(Some(id), e),
            },
            // `try_lock` and `BUSY`, like every other mutation: an OS update started under a
            // daemon release being installed would reboot the board in the middle of its swap.
            // Held until the answer, so neither can start while the other is getting going.
            Call::OsApply(_) | Call::OsSwitch(_) => {
                let (action, interrupt_sessions) = match call {
                    Call::OsApply(p) => (crate::os::Action::Apply(p.build), p.interrupt_sessions),
                    Call::OsSwitch(p) => (crate::os::Action::Switch, p.interrupt_sessions),
                    _ => unreachable!("matched above"),
                };
                let engine = match self.engine.try_lock() {
                    Ok(engine) => engine,
                    Err(_) => {
                        return Response::err(
                            Some(id),
                            self.busy(),
                        );
                    }
                };
                let network = matches!(action, crate::os::Action::Apply(_));
                if let Err(e) = engine.os_preflight(interrupt_sessions, network).await {
                    return Response::err(Some(id), e.to_rpc_error());
                }
                match crate::os::start(&self.os, &action).await {
                    Ok(status) => Response::ok(Some(id), &status),
                    Err(e) => Response::err(Some(id), e),
                }
            }

            // Read-only and no engine lock: asking the Hub what exists changes nothing here.
            Call::PolicySearch(params) => match crate::policy::search(&params.query).await {
                Ok(result) => Response::ok(Some(id), &result),
                Err(e) => Response::err(Some(id), e.to_rpc_error()),
            },
            // `try_lock` like the other mutations. Nothing it writes collides with an update —
            // the library is outside every release directory — but it asks `robotd` for the
            // model API, and doing that mid-swap gets an answer about whichever daemon happens
            // to be running at that instant.
            Call::PolicyFetch(params) => {
                let engine = match self.engine.try_lock() {
                    Ok(engine) => engine,
                    Err(_) => {
                        return Response::err(
                            Some(id),
                            self.busy(),
                        );
                    }
                };
                match engine
                    .fetch_policy(
                        &params.repo,
                        params.revision.as_deref(),
                        params.file.as_deref(),
                    )
                    .await
                {
                    Ok(result) => Response::ok(Some(id), &result),
                    Err(e) => Response::err(Some(id), e.to_rpc_error()),
                }
            }
            Call::Rollback(params) => {
                let component = params.component.0;
                self.run_mutating(id, out, move |engine, _tx| {
                    Box::pin(async move { engine.rollback(&component).await })
                })
                .await
            }
            Call::ResetToGolden(params) => {
                let component = params.component.0;
                self.run_mutating(id, out, move |engine, _tx| {
                    Box::pin(async move { engine.reset_to_golden(&component).await })
                })
                .await
            }
            Call::Select(params) => {
                let component = params.component.0;
                let version = params.version;
                self.run_mutating(id, out, move |engine, _tx| {
                    Box::pin(async move { engine.select(&component, &version).await })
                })
                .await
            }
            // Also `try_lock`, and the same `BUSY` every other mutation answers with. Pinning
            // during an update is a request about which version may be installed, made while one
            // is being installed: waiting for the answer to become moot is worse than saying so.
            Call::Pin(params) => match self.engine.try_lock() {
                Ok(mut engine) => match engine.pin(params.component.as_str(), params.version).await {
                    Ok(()) => Response::ok(Some(id), &serde_json::json!({})),
                    Err(e) => Response::err(Some(id), e.to_rpc_error()),
                },
                Err(_) => Response::err(
                    Some(id),
                    proto::Error::new(proto::code::BUSY, "another update is already in progress"),
                ),
            },

            // Owned by `handle_connection`, which hands the whole connection to
            // `stream_progress` instead of answering once.
            Call::Subscribe => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::INTERNAL_ERROR,
                    "subscribe is served on the connection, not dispatched",
                ),
            ),

            // `robot.*` belongs to `robotd`. Reaching this means a client aimed the wrong
            // socket, so name that rather than reporting a generic failure.
            Call::RobotSafeToRestart
            | Call::RobotHealth
            | Call::RobotModelApi
            | Call::RobotMove(_)
            | Call::RobotHead(_)
            | Call::RobotLook(_)
            | Call::RobotStop
            | Call::RobotEnable(_)
            | Call::RobotInit
            | Call::RobotRelax
            | Call::RobotRebootMotors(_)
            | Call::RobotRest
            | Call::RobotDo(_)
            | Call::RobotSound(_)
            | Call::RobotFlashlight(_)
            | Call::RobotPose(_)
            | Call::RobotMouth(_)
            | Call::RobotFootstepGoal(_)
            | Call::RobotFootsteps(_)
            | Call::RobotFootstepStop
            | Call::RobotTheremin(_)
            | Call::RobotLaserTrack(_)
            | Call::RobotObject(_)
            | Call::RobotReserve(_)
            | Call::RobotFetch(_)
            | Call::RobotSoccer(_)
            | Call::RobotAutonomous(_)
            | Call::RobotChorale(_)
            | Call::RobotChoralePieces
            | Call::ChoraleSubscribe
            | Call::ChoraleBeaconSet(_)
            | Call::ChoraleHeard(_)
            | Call::RobotShutdown
            | Call::RobotMode
            | Call::RobotSetMode(_)
            | Call::RobotPolicies
            | Call::RobotModel
            | Call::RobotVetbook
            | Call::RobotVetbookNote(_)
            | Call::RobotVetbookTally(_)
            | Call::RobotVolume
            | Call::RobotSetVolume(_)
            | Call::RobotLoadPolicy(_)
            | Call::RobotReloadPolicies
            | Call::RobotSubscribe(_) => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "robot.* is served by robotd, not updaterd",
                ),
            ),

            // `net.*` and `system.*` belong to `configd`, for the reason that service exists:
            // config must be reachable when the robot is dead, and wiring it into the update
            // engine would put provisioning behind the engine's lock.
            Call::NetStatus
            | Call::NetScan
            | Call::NetConnect(_)
            | Call::NetForget(_)
            | Call::SystemInfo
            | Call::SystemServices
            | Call::SystemLogs(_)
            | Call::SystemSetName(_)
            | Call::SystemSetLooks(_)
            | Call::SystemReboot
            | Call::SystemPairingPin
            | Call::SystemSetPairingPin(_)
            // `pad.*` is `configd`'s for the same reason: pairing a gamepad is a root-only question
            // about the radio's configuration, and it must be answerable when the robot is not
            // working.
            | Call::PadStatus
            | Call::PadPair(_)
            | Call::PadForget(_)
            // The two exceptions in that namespace go to `robotd` rather than `configd` — a
            // binding needs the skill list to check a name against — but from here the answer is
            // the same either way: not this daemon.
            | Call::PadBindings
            | Call::PadBind(_)
            | Call::RobotSkills
            | Call::RobotSetSkill(_)
            | Call::RobotRemoveSkill(_) => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "net.*, system.* and pad.* are served by configd and robotd, not updaterd",
                ),
            ),

            // `pad.input` is the one call in that namespace `configd` does *not* answer, so it
            // cannot share the arm above: sending someone to `configd` for it would cost them the
            // same wrong-socket round trip this arm exists to save.
            Call::PadInput => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "pad.input is served by padd itself, on /run/padd/pad.sock — unlike the rest \
                     of pad.*, which configd answers",
                ),
            ),

            // And again for the map: `mapd` owns it.
            Call::MapStatus | Call::MapStream | Call::MapGrid(_) | Call::MapWipe => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "map.* is served by mapd, on /run/mapd/map.sock",
                ),
            ),

            // Same story one namespace over: `tofd` owns the sensor and answers for it.
            Call::TofStream | Call::HeadImuStream => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "tof.stream is served by tofd, on /run/tofd/tof.sock; head_imu.stream by tofd on a zero3 and by robotd (/run/robotd.sock) on a beta",
                ),
            ),

            Call::NfcWrite(_) | Call::NfcRead(_) | Call::NfcHold(_) => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "nfc.write, nfc.read and nfc.hold are served by nfcd, on /run/nfcd/nfc.sock",
                ),
            ),
            Call::PhotoList
            | Call::PhotoGet(_)
            | Call::PhotoDelete(_)
            | Call::PhotoTake
            | Call::PhotoSnap(_) => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "photo.* is served by nfcd, on /run/nfcd/nfc.sock",
                ),
            ),

            // Answered by the transport that received it — `btd` checks the PIN itself and never
            // forwards this. Reaching updaterd means a client sent it to the wrong socket, or over
            // a transport that has no PIN gate: on a unix socket, `SO_PEERCRED` already decided who
            // may talk, so there is nothing here for a PIN to add.
            Call::SystemAuthenticate(_) => Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    "system.authenticate is answered by the BLE transport, not by updaterd; \
                     access over a unix socket is decided by the socket's own peer credentials",
                ),
            ),
        }
    }

    /// Run a read-only engine call, falling back to nothing if the engine is busy.
    ///
    /// The `Err` here IS the wire answer, ready to send — that is the point of the shape,
    /// not an accident of it, so clippy's size advice (box the error) would trade one heap
    /// allocation per refusal for nothing: both variants are consumed immediately.
    #[allow(clippy::result_large_err)]
    async fn with_engine<T, F>(&self, id: Id, f: F) -> Result<T, Response>
    where
        F: FnOnce(&Engine) -> Result<T, crate::Error>,
    {
        match self.engine.try_lock() {
            Ok(engine) => f(&engine).map_err(|e| Response::err(Some(id), e.to_rpc_error())),
            Err(_) => Err(Response::err(Some(id), self.busy())),
        }
    }

    /// Component status, answerable *during* an update.
    ///
    /// Uses `try_lock` and serves the cached snapshot on contention, with the live
    /// phase filled in from progress notifications. Blocking here would make the
    /// app go blank for the whole duration of an update — exactly when a user is most
    /// likely to be looking at it.
    async fn status(&self) -> Result<Vec<ComponentStatus>, crate::Error> {
        if let Ok(engine) = self.engine.try_lock() {
            let fresh = engine.status().await?;
            *self.cached_status.lock().await = fresh.clone();
            return Ok(fresh);
        }

        let mut cached = self.cached_status.lock().await.clone();
        let latest = self.latest.lock().await.clone();
        for status in &mut cached {
            if let Some(progress) = latest.iter().find(|p| p.component == status.component) {
                status.phase = progress.phase;
            }
        }
        Ok(cached)
    }

    /// Drive a mutating operation, streaming progress notifications on this
    /// connection until it finishes.
    async fn run_mutating<F>(
        &self,
        id: Id,
        out: &mut tokio::net::unix::OwnedWriteHalf,
        op: F,
    ) -> Response
    where
        F: for<'a> FnOnce(
            &'a mut Engine,
            crate::engine::ProgressTx,
        ) -> std::pin::Pin<
            Box<
                dyn std::future::Future<Output = Result<proto::ApplyResult, crate::Error>>
                    + Send
                    + 'a,
            >,
        >,
    {
        let mut engine = match self.engine.try_lock() {
            Ok(engine) => engine,
            Err(_) => {
                return Response::err(
                    Some(id),
                    proto::Error::new(proto::code::BUSY, "another update is already in progress"),
                );
            }
        };
        // `os.apply` gives the engine back once its update is under way, and that update ends
        // in a reboot that must not land in the middle of a swap. Asked under the lock, so no
        // `os.apply` can start between this and the swap; the 8090 page does not take it.
        if crate::os::running(&self.os).await {
            return Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::BUSY,
                    "an OS update is running; retry once it has finished",
                ),
            );
        }

        let (tx, mut rx) = mpsc::unbounded_channel::<Progress>();

        // Fan progress out to subscribers and remember the latest, so a client that
        // reconnects mid-update still sees where things are.
        let broadcast_tx = self.progress_tx.clone();
        let latest = Arc::clone(&self.latest);
        let (local_tx, mut local_rx) = mpsc::unbounded_channel::<Progress>();
        let pump = tokio::spawn(async move {
            while let Some(progress) = rx.recv().await {
                {
                    let mut latest = latest.lock().await;
                    match latest
                        .iter_mut()
                        .find(|e| e.component == progress.component)
                    {
                        Some(slot) => *slot = progress.clone(),
                        None => latest.push(progress.clone()),
                    }
                }
                let _ = broadcast_tx.send(progress.clone());
                let _ = local_tx.send(progress);
            }
        });

        let mut operation = op(&mut engine, tx);
        // Once the client has gone we stop writing but keep awaiting: the update runs
        // to completion regardless of who is watching (`architecture.md` §1.1).
        let mut client_gone = false;
        let result = loop {
            tokio::select! {
                // Prefer draining progress so the client sees ordered phases.
                biased;
                Some(progress) = local_rx.recv(), if !client_gone => {
                    let note = Request::notify_progress(&progress);
                    if write_line(out, &note).await.is_err() {
                        client_gone = true;
                    }
                }
                outcome = &mut operation => break outcome,
            }
        };

        pump.abort();
        // Anything the pump already queued is still worth sending.
        while let Ok(progress) = local_rx.try_recv() {
            let _ = write_line(out, &Request::notify_progress(&progress)).await;
        }

        match result {
            Ok(outcome) => Response::ok(Some(id), &outcome),
            Err(e) => Response::err(Some(id), e.to_rpc_error()),
        }
    }

    /// Replay the latest progress, then forward notifications until the peer closes.
    async fn stream_progress(
        &self,
        _id: Id,
        out: &mut tokio::net::unix::OwnedWriteHalf,
    ) -> std::io::Result<()> {
        let mut rx = self.progress_tx.subscribe();

        for progress in self.latest.lock().await.iter() {
            write_line(out, &Request::notify_progress(progress)).await?;
        }

        loop {
            match rx.recv().await {
                Ok(progress) => write_line(out, &Request::notify_progress(&progress)).await?,
                // A slow subscriber gets a gap, never backpressure onto the update.
                Err(broadcast::error::RecvError::Lagged(skipped)) => {
                    tracing::debug!(skipped, "subscriber lagged");
                }
                Err(broadcast::error::RecvError::Closed) => return Ok(()),
            }
        }
    }

    /// Authorise a mutating request, and record who asked.
    ///
    /// Both halves matter: the check is the security boundary beyond the socket's
    /// mode, and the log is how support answers "who triggered this rollback" — which
    /// a unix socket is the only transport able to answer (`architecture.md` §2.2).
    ///
    /// Returns the refusal as a ready-made response, so a caller cannot forget to act
    /// on a denial. Which is also why the `Err` is a full `Response` and clippy's
    /// large-error advice is declined — see `with_engine`.
    #[allow(clippy::result_large_err)]
    async fn authorise(
        &self,
        id: &Id,
        call: &Call,
        peer: Option<tokio::net::unix::UCred>,
    ) -> Result<(), Response> {
        let method = call.method();
        let component = call.component().map(proto::ComponentId::as_str);
        let verdict = {
            let policy = self.policy.lock().await;
            match policy.as_ref() {
                Some(policy) => policy.may_mutate(peer.as_ref()),
                // Not serving yet, so nothing legitimate can be calling.
                None => Err("policy not established".into()),
            }
        };

        match verdict {
            Ok(()) => {
                tracing::info!(
                    method,
                    component,
                    uid = peer.map(|p| p.uid()),
                    gid = peer.map(|p| p.gid()),
                    pid = ?peer.and_then(|p| p.pid()),
                    "mutating request"
                );
                Ok(())
            }
            Err(reason) => {
                // Denials are warnings, not debug: someone reaching the socket without
                // authorisation is worth seeing in the journal.
                tracing::warn!(
                    method,
                    component,
                    uid = peer.map(|p| p.uid()),
                    gid = peer.map(|p| p.gid()),
                    %reason,
                    "refused a mutating request"
                );
                Err(Response::err(
                    Some(id.clone()),
                    proto::Error::new(proto::code::PERMISSION_DENIED, reason),
                ))
            }
        }
    }
}

/// A client built against another `API_VERSION` is written down, not turned away.
///
/// **This was a refusal, and the refusal was aimed at the wrong thing.** It fired on two numbers
/// differing, while what it existed to prevent is a *call this release cannot serve* — and those are
/// not the same event. Most bumps here add a namespace (v5's `pad.*`, v8's `pad.input`) and cost an
/// older client nothing, so most of what the gate stopped were calls this daemon would have answered
/// correctly. `hello` precedes every `robotctl` command, so the price of one differing digit was
/// every command at once: `update apply`, which is how a skew ends, and `version`, which is how it
/// gets diagnosed. On a board where the client is a symlink into `current` and the daemon is a
/// resident process mid-restart of itself, that window opens on the ordinary path, not a broken one.
///
/// **What refuses now is the call itself.** A method this release does not have comes back
/// `METHOD_NOT_FOUND` naming it, and a `params` member it does not know comes back `INVALID_PARAMS`
/// naming that — both from `proto::Request::as_call`, both narrower than a handshake can be, and both
/// there already. The gate was a blunter second copy of them.
///
/// So the pair of versions goes to the journal, where it turns a later shape error from a puzzle into
/// a diagnosis, and `HelloResult::api_version` hands the client the same fact so it can say so
/// itself. `duckctl` reached this conclusion from the far end of the link first — see
/// `duckctl/src/main.rs`.
fn note_version_skew(client: u32) {
    tracing::warn!(
        client,
        daemon = proto::API_VERSION,
        "a client was built against a different API version — serving it anyway; a method this \
         release does not have, or a parameter it does not know, will be refused by name"
    );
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

/// A `detector.*` naming a detector this build does not have: an unknown parameter value, which is
/// the one thing allowed to refuse — and the answer lists what it does have.
fn unknown_detector(name: Option<&str>) -> proto::Error {
    let known: Vec<&str> = robotd_params::DETECTORS.iter().map(|k| k.name).collect();
    proto::Error::new(
        proto::code::INVALID_PARAMS,
        format!(
            "no detector called {:?} — this build has {}",
            name.unwrap_or_default(),
            known.join(", ")
        ),
    )
}

#[cfg(test)]
mod activity_tests {
    use super::*;

    /// What a refused caller is told while something that says so holds the lock, and that it
    /// stops being told the moment that thing ends — however it ends.
    #[test]
    fn busy_names_what_is_running_until_it_is_over() {
        let activity = Activity::default();
        assert_eq!(activity.describe(), None);
        {
            let _doing = activity.begin("installing the object detector");
            assert_eq!(
                activity.describe().as_deref(),
                Some("installing the object detector, started 0 s ago")
            );
            activity.step("downloading object_detect.onnx (2 of 2), 3.1 of 10.0 MB".into());
            assert_eq!(
                activity.describe().as_deref(),
                Some(
                    "installing the object detector, started 0 s ago \
                     (downloading object_detect.onnx (2 of 2), 3.1 of 10.0 MB)"
                )
            );
        }
        assert_eq!(activity.describe(), None);
    }
}
