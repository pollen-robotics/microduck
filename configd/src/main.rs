//! `configd` — see the crate docs in `lib.rs` for why this is its own service.
//!
//! This file is the socket, the peer policy and the dispatch.

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

use clap::Parser;
use configd::net::{FakeNet, Net};
use configd::pad::{FakePads, Pads};
use configd::power;
use configd::store::Store;
use configd::{logs, pad, units};
use duck_ipc_proto as proto;
use futures_util::StreamExt;
use tokio::io::AsyncWriteExt;
use tokio::net::{UnixListener, UnixStream};
use tokio_util::codec::{FramedRead, LinesCodec, LinesCodecError};

/// Owner and group read/write, nothing for others — the same as every other socket here. This
/// is the first layer of access control: reaching the socket at all requires the group.
const SOCKET_MODE: u32 = 0o660;

/// Refuse absurdly long lines rather than buffering them.
const MAX_LINE: usize = 64 * 1024;

const DEFAULT_STATE_DIR: &str = "/var/lib/robot/config";

#[derive(Parser, Debug)]
#[command(
    version,
    about = "Wifi and robot identity",
    long_about = "Serves net.* and system.* over a unix socket. Drives NetworkManager for wifi \
                  and never stores a credential. Lives apart from robotd because config must be \
                  reachable when the robot is not."
)]
struct Args {
    #[arg(long, default_value = proto::socket::CONFIG)]
    socket: PathBuf,

    /// Where the config file lives. Outside any release directory, so it survives an update
    /// *and* a rollback.
    #[arg(long, default_value = DEFAULT_STATE_DIR)]
    state_dir: PathBuf,

    /// Users permitted to make changes, by name. Read-only calls are never gated.
    ///
    /// Names rather than numbers, because `systemd-sysusers` allocates uids dynamically: a
    /// numeric uid in a shipped unit file is right on the board it was written for and wrong
    /// on the next one. Unresolvable names are a warning rather than a fatal error, so a
    /// robot missing an optional user still serves everything read-only.
    #[arg(long, value_delimiter = ',')]
    allow_user: Vec<String>,

    /// Groups permitted to make changes, by name.
    #[arg(long, value_delimiter = ',')]
    allow_group: Vec<String>,

    /// Serve an in-memory wifi stack instead of NetworkManager.
    ///
    /// The whole `net.*` surface, including the failures that are awkward to provoke against a
    /// real access point — a wrong passphrase especially — without a board or a radio.
    #[arg(long)]
    fake_net: bool,

    /// Serve an in-memory set of gamepads instead of BlueZ.
    ///
    /// The whole `pad.*` surface, including the cases that need hardware to arrange — two pads in
    /// pairing mode at once, or none at all.
    ///
    /// Separate from `--fake-net` rather than one `--fake`: faking the radio while driving a real
    /// NetworkManager is a combination worth having, and a single flag would make bench work choose
    /// between them.
    #[arg(long)]
    fake_pads: bool,

    /// This robot is a duck in MuJoCo. The value is the serial it answers with.
    ///
    /// **A simulated robot needs an identity for the same reasons a real one does**, and it has
    /// nowhere to read one from: there is no SoC and no devicetree, `/etc/machine-id` is one value
    /// per machine so four ducks in one scene would share it, and macOS has none at all. So the
    /// simulator names them, one per duck and stable across restarts: `sim-duck-a`.
    ///
    /// That identity is load-bearing twice. The robot's default name derives from it, so a duck in
    /// the twin is called `duck-3f9c` as a robot is rather than falling back to the laptop's
    /// hostname. And it is what `mediad` registers with the rendezvous as `hardware_id`, the key
    /// the service evicts an older producer of the same robot on — so a restarted sim duck replaces
    /// itself in the listing instead of appearing twice (`remote-access-design.md` §3.7).
    ///
    /// One flag rather than a `--simulated` beside a `--serial`, because those two can disagree: a
    /// real robot handed a serial override is a robot lying about which one it is, and there is no
    /// reason to build the switch that allows it.
    #[arg(long, value_name = "SERIAL")]
    simulated: Option<String>,
}

/// Who may change this robot's configuration.
///
/// Two tiers, matching `updaterd` (`architecture.md` §2.2): the socket's group decides who may
/// *talk*, and this decides who may *change*. Read-only calls are deliberately ungated so
/// support can inspect a robot it is not authorised to reconfigure — and so `btd` can report
/// wifi status without being trusted to join a network.
///
/// An unknown peer is denied. `SO_PEERCRED` failing is not something to shrug at when the
/// decision is "may this reboot the robot".
struct PeerPolicy {
    owner_uid: u32,
    allow_uids: Vec<u32>,
    allow_gids: Vec<u32>,
}

impl PeerPolicy {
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
            // The flags are `--allow-user`/`--allow-group` and take *names*, not numbers — see the
            // arg docs above for why. Naming `--allow-uid` here sent anyone following the advice
            // straight into "unexpected argument", which is a worse failure than the original.
            "uid {} / gid {} may not change this robot's configuration; add its user or group to \
             --allow-user or --allow-group (in configd.service), or run as uid {}",
            peer.uid(),
            peer.gid(),
            self.owner_uid
        ))
    }
}

/// A user name to a uid.
///
/// `SO_PEERCRED` reports a numeric uid, so a name has to become a number somewhere. Doing it
/// here, once at startup, means a unit file can name `btd` and stay correct on a board where
/// sysusers allocated a different number.
fn resolve_uid(name: &str) -> Option<u32> {
    let cname = std::ffi::CString::new(name).ok()?;
    // Safety: `getpwnam` takes a NUL-terminated string and returns a pointer into a static
    // buffer or null. Read immediately and nothing is retained.
    let entry = unsafe { libc::getpwnam(cname.as_ptr()) };
    if entry.is_null() {
        tracing::warn!(
            user = name,
            "no such user; it cannot change this robot's configuration"
        );
        return None;
    }
    let uid = unsafe { (*entry).pw_uid };
    tracing::info!(user = name, uid, "may change configuration");
    Some(uid)
}

fn resolve_gid(name: &str) -> Option<u32> {
    let cname = std::ffi::CString::new(name).ok()?;
    // Safety: as above, for the group database.
    let entry = unsafe { libc::getgrnam(cname.as_ptr()) };
    if entry.is_null() {
        tracing::warn!(
            group = name,
            "no such group; it cannot change this robot's configuration"
        );
        return None;
    }
    let gid = unsafe { (*entry).gr_gid };
    tracing::info!(group = name, gid, "may change configuration");
    Some(gid)
}

struct Service {
    net: Arc<dyn Net>,
    pads: Arc<dyn Pads>,
    store: Store,
    policy: PeerPolicy,
    /// Read once at startup rather than per call: it comes from the SoC's fuses by way of the
    /// bootloader, so it cannot change while this process is running.
    serial: Option<String>,
    /// Whether that serial names a duck in MuJoCo. See [`Args::simulated`].
    simulated: bool,
}

fn hostname() -> String {
    std::fs::read_to_string("/etc/hostname")
        .map(|s| s.trim().to_owned())
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "robot".to_owned())
}

/// How often bonded-but-disconnected pads are re-paged while there is reason to think they are
/// in reach. A classic `Connect()` against a pad that is off burns its ~5 s page timeout, so this
/// cannot be much tighter.
const PAD_RECONNECT_INTERVAL: Duration = Duration::from_secs(12);

/// Where the interval stops doubling once pages keep missing.
///
/// A pad left switched off in a drawer is the steady state, and every page holds the radio for
/// its timeout — on a chip that carries the Wi-Fi too, so it comes out of the video. Doubling to
/// two minutes leaves that at a few percent of airtime. Nothing is lost by the wait: a classic
/// pad switched back on pages the robot by itself, which is what resets this to the floor.
const PAD_RECONNECT_MAX_INTERVAL: Duration = Duration::from_secs(120);

/// Pairing bonds a pad but nothing chases the link afterwards: a classic pad that drops right
/// after pairing — the Pro Controller clone does — would stay down until someone paged it by
/// hand. This sweep is the someone.
async fn pad_reconnect_loop(pads: Arc<dyn Pads>) {
    let mut interval = PAD_RECONNECT_INTERVAL;
    loop {
        tokio::time::sleep(interval).await;
        interval = match pads.reconnect_bonded().await {
            Ok(true) => (interval * 2).min(PAD_RECONNECT_MAX_INTERVAL),
            Ok(false) => PAD_RECONNECT_INTERVAL,
            Err(e) => {
                tracing::debug!(error = %e, "pad reconnect sweep failed");
                PAD_RECONNECT_INTERVAL
            }
        };
    }
}

#[tokio::main]
async fn main() -> ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    let args = Args::parse();
    duck_ipc_proto::log_startup_identity!("configd");

    // Neither backend is a reason to refuse to start. `configd` answers `net.*`, `pad.*` and
    // `system.*`, and `system.pin` is where `btd` gets the PIN a phone authenticates with — so a
    // `configd` that exits over one missing dependency turns "wifi is unavailable" into "the robot
    // cannot be reached at all", on a board where the phone is the only way in.
    //
    // It is also what admits `configd` to the boot recovery net: a unit may join the set only if it
    // waits for its dependency rather than exiting, so that a `failed` unit means a broken release
    // and not a broken board (`docs/design/boot-recovery-net.md`).
    let net: Arc<dyn Net> = match backend(args.fake_net).await {
        Ok(net) => net,
        Err(e) => {
            tracing::error!(error = %e, "no wifi backend; net.* will report unavailable");
            Arc::new(configd::net::UnavailableNet::new(e))
        }
    };

    // A board whose Bluetooth has not appeared yet — which on this one takes about 73 seconds —
    // degrades to "no pads" and says why.
    let pads: Arc<dyn Pads> = match pad_backend(args.fake_pads).await {
        Ok(pads) => pads,
        Err(e) => {
            tracing::warn!(error = %e, "no gamepad backend; pad.* will report no pads");
            Arc::new(FakePads::with(Vec::new()))
        }
    };

    // The identity, and the name that hangs off it. A board with no readable serial keeps the old
    // behaviour — the hostname — rather than losing its name over a missing devicetree property.
    // A simulated duck's serial comes from the flag rather than the devicetree, and everything
    // downstream — the derived name, `system.info`, what `mediad` registers with — cannot tell the
    // difference. Which is the point of putting it here rather than teaching each of them.
    let simulated = args.simulated.is_some();
    let serial = args.simulated.clone().or_else(configd::identity::serial);
    let default_name = match &serial {
        Some(serial) => configd::identity::default_name(serial),
        None => {
            let name = hostname();
            tracing::warn!(
                default_name = %name,
                "no SoC serial; falling back to the hostname, so boards flashed from one image \
                 are indistinguishable until renamed"
            );
            name
        }
    };
    tracing::info!(serial = ?serial, %default_name, simulated, "identity");

    // The label serial and the PIN a user reads off it. Absent on a Zero 3W and on an unprogrammed
    // beta, which keep the factory PIN — said at `warn`, because that PIN is public.
    let mut store = Store::new(args.state_dir.join("config.json"), default_name);
    let label_serial = configd::identity::label_serial();
    match label_serial
        .as_deref()
        .and_then(configd::identity::default_pin)
    {
        Some(pin) => store = store.with_default_pin(pin),
        None => tracing::warn!(
            path = configd::identity::LABEL_EEPROM_PATH,
            "no label serial in the ID EEPROM; the default pairing PIN is the public factory one"
        ),
    }
    tracing::info!(label_serial = ?label_serial, "label");

    tokio::spawn(configd::indicator::run(Arc::clone(&net), Arc::clone(&pads)));
    tokio::spawn(pad_reconnect_loop(Arc::clone(&pads)));
    tokio::spawn(configd::wifi_ssh::run());

    let service = Arc::new(Service {
        net,
        pads,
        store,
        serial,
        simulated,
        policy: PeerPolicy {
            owner_uid: unsafe { libc::getuid() },
            allow_uids: args
                .allow_user
                .iter()
                .filter_map(|name| resolve_uid(name))
                .collect(),
            allow_gids: args
                .allow_group
                .iter()
                .filter_map(|name| resolve_gid(name))
                .collect(),
        },
    });

    tokio::select! {
        result = serve(service, args.socket) => match result {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                tracing::error!(error = %e, "IPC server failed");
                ExitCode::FAILURE
            }
        },
        () = shutdown() => {
            tracing::info!("shutting down");
            ExitCode::SUCCESS
        }
    }
}

#[cfg(target_os = "linux")]
async fn backend(fake: bool) -> Result<Arc<dyn Net>, String> {
    if fake {
        tracing::warn!("serving a FAKE wifi stack; nothing here touches a real network");
        return Ok(Arc::new(FakeNet::new()));
    }
    // `NetworkManager::new` opens the **system bus**; it does not look for NM on it. So a failure
    // here is a board with no reachable D-Bus, not a board with no NetworkManager — and the advice
    // to run `migrate-network.sh` belonged to the other case, which is diagnosed in `wifi_device`
    // and already reports `Unavailable` without any of this. Naming the wrong cause sends whoever
    // reads it to a script that will not help.
    configd::nm::NetworkManager::new()
        .await
        .map(|nm| Arc::new(nm) as Arc<dyn Net>)
        .map_err(|e| format!("cannot reach the system D-Bus ({e}); is dbus running?"))
}

#[cfg(not(target_os = "linux"))]
async fn backend(_fake: bool) -> Result<Arc<dyn Net>, String> {
    // NetworkManager is Linux-only, so off-board there is only the fake — and saying so is more
    // useful than refusing to start, because `--fake-net` is how the surface is exercised from a
    // laptop anyway.
    tracing::warn!("not Linux: serving a FAKE wifi stack");
    Ok(Arc::new(FakeNet::new()))
}

#[cfg(target_os = "linux")]
async fn pad_backend(fake: bool) -> Result<Arc<dyn Pads>, String> {
    if fake {
        tracing::warn!("serving FAKE gamepads; nothing here touches a real radio");
        return Ok(Arc::new(FakePads::new()));
    }
    configd::bluez::BlueZ::new()
        .await
        .map(|bluez| Arc::new(bluez) as Arc<dyn Pads>)
        .map_err(|e| format!("cannot reach bluetoothd on the system bus ({e})"))
}

#[cfg(not(target_os = "linux"))]
async fn pad_backend(_fake: bool) -> Result<Arc<dyn Pads>, String> {
    // BlueZ is Linux-only. Same reasoning as the wifi backend: the fake is how `pad.*` is exercised
    // from a laptop, so serving it is more useful than refusing.
    tracing::warn!("not Linux: serving FAKE gamepads");
    Ok(Arc::new(FakePads::new()))
}

async fn serve(service: Arc<Service>, socket_path: PathBuf) -> std::io::Result<()> {
    // A leftover socket from a killed process must not stop us coming up.
    if socket_path.exists() {
        tracing::warn!(path = %socket_path.display(), "removing stale socket");
        let _ = std::fs::remove_file(&socket_path);
    }
    if let Some(parent) = socket_path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }

    let listener = UnixListener::bind(&socket_path)?;

    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&socket_path, std::fs::Permissions::from_mode(SOCKET_MODE))?;

    tracing::info!(
        path = %socket_path.display(),
        mode = format!("{SOCKET_MODE:o}"),
        "serving config IPC"
    );

    loop {
        let (stream, _) = match listener.accept().await {
            Ok(pair) => pair,
            Err(e) => {
                tracing::warn!(error = %e, "accept failed");
                continue;
            }
        };
        let service = Arc::clone(&service);
        tokio::spawn(async move {
            if let Err(e) = handle(service, stream).await {
                tracing::debug!(error = %e, "connection ended");
            }
        });
    }
}

async fn handle(service: Arc<Service>, stream: UnixStream) -> std::io::Result<()> {
    // Read once, per connection: credentials cannot change under a live socket, and asking per
    // request would be a syscall for an answer that is already known.
    let peer = stream.peer_cred().ok();
    let (read_half, mut write_half) = stream.into_split();
    // The codec enforces the cap while reading. `lines()` would hold an unterminated line in
    // memory however long it grew, and only then be measured against it.
    let mut lines = FramedRead::new(read_half, LinesCodec::new_with_max_length(MAX_LINE));

    while let Some(line) = lines.next().await {
        let line = match line {
            Ok(line) => line,
            Err(LinesCodecError::MaxLineLengthExceeded) => {
                let response = proto::Response::err(
                    None,
                    proto::Error::new(proto::code::INVALID_REQUEST, "request too large"),
                );
                write_line(&mut write_half, &response).await?;
                // After a decode error `FramedRead` yields one `None` and then reads on, with the
                // codec discarding up to the next newline. Taking that `None` here keeps it from
                // ending the loop, and the connection.
                let _ = lines.next().await;
                continue;
            }
            Err(LinesCodecError::Io(e)) => return Err(e),
        };
        if line.trim().is_empty() {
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

        // Notifications get no reply, per the spec.
        let Some(id) = request.id.clone() else {
            continue;
        };

        let response = match request.as_call() {
            Ok(call) => dispatch(&service, peer.as_ref(), id, &call).await,
            Err(e) => proto::Response::err(Some(id), e),
        };
        write_line(&mut write_half, &response).await?;
    }
    Ok(())
}

async fn dispatch(
    service: &Service,
    peer: Option<&tokio::net::unix::UCred>,
    id: proto::Id,
    call: &proto::Call,
) -> proto::Response {
    // Authorise before doing anything, and log the caller alongside the method: "who told this
    // robot to reboot" is the first thing support asks.
    if call.is_mutating() {
        if let Err(reason) = service.policy.may_mutate(peer) {
            tracing::warn!(method = call.method(), %reason, "refused");
            return proto::Response::err(
                Some(id),
                proto::Error::new(proto::code::PERMISSION_DENIED, reason),
            );
        }
        tracing::info!(
            method = call.method(),
            uid = peer.map(|p| p.uid()),
            gid = peer.map(|p| p.gid()),
            "authorised"
        );
    }

    match call {
        proto::Call::Hello(_) => proto::Response::ok(
            Some(id),
            &proto::HelloResult {
                api_version: proto::API_VERSION,
                daemon_version: proto::semver::Version::parse(env!("CARGO_PKG_VERSION")).ok(),
                revision: proto::build_info!().revision.map(str::to_owned),
            },
        ),

        proto::Call::NetStatus => reply(id, service.net.status().await),
        proto::Call::NetScan => reply(id, service.net.scan().await),
        proto::Call::NetConnect(params) => {
            // `params` redacts the key in its own Debug, which is what makes logging the request
            // safe. See `NetConnectParams` in duck-ipc-proto.
            tracing::info!(?params, "joining a network");
            reply(
                id,
                service
                    .net
                    .connect(&params.ssid, params.psk.as_deref())
                    .await,
            )
        }
        proto::Call::NetForget(params) => reply(id, service.net.forget(&params.ssid).await),

        // Read-only, so not gated behind `may_mutate`: "which release is actually running" is the
        // question support asks first, and needing privilege to ask it would put it out of reach of
        // exactly the person diagnosing a robot.
        proto::Call::SystemServices => proto::Response::ok(Some(id), &units::all().await),

        // Read-only, and not gated behind `may_mutate` for the same reason as the line above: the
        // person who needs a daemon's last words is the person diagnosing a robot, and needing
        // privilege to read them would put them out of that person's reach.
        //
        // The unit is resolved against a fixed list *before* it reaches `journalctl`, which is
        // what makes this safe to route over BLE — see `logs` for the boundary and `btd::route`
        // for the decision to route it.
        proto::Call::SystemLogs(params) => match logs::resolve(&params.unit) {
            None => proto::Response::err(Some(id), logs::refusal(&params.unit)),
            Some(unit) => match logs::read(unit, params.lines, params.boot).await {
                Ok(result) => proto::Response::ok(Some(id), &result),
                // INTERNAL rather than INVALID_PARAMS: the request was well-formed and something
                // on the board could not answer it. The one exception a caller will actually meet
                // — a boot that is not in the journal — carries journalctl's own wording.
                Err(e) => proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INTERNAL_ERROR, e),
                ),
            },
        },

        proto::Call::SystemInfo => proto::Response::ok(
            Some(id),
            &proto::SystemInfoResult {
                name: service.store.name(),
                serial: service.serial.clone(),
                simulated: service.simulated,
                uptime_seconds: uptime_seconds(),
                looks: service.store.looks(),
            },
        ),
        proto::Call::SystemSetName(params) => match service.store.set_name(&params.name) {
            Ok(name) => {
                // `btd` reconciles the advertisement against this every few seconds, so a phone
                // sees the new name on its next scan rather than after a restart. Logged because
                // "a few seconds" is the difference between a client waiting and one retrying.
                tracing::info!(%name, "renamed; btd advertises the new name within a few seconds");
                proto::Response::ok(Some(id), &proto::SetNameResult { name })
            }
            Err(e) => proto::Response::err(
                Some(id),
                proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
            ),
        },
        proto::Call::SystemSetLooks(params) => {
            match service.store.set_looks(&params.colour, &params.pattern) {
                Ok(looks) => {
                    tracing::info!(colour = %looks.colour, pattern = %looks.pattern, "looks changed");
                    proto::Response::ok(Some(id), &looks)
                }
                Err(e) => proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                ),
            }
        }
        proto::Call::SystemPairingPin => {
            let pin = service.store.name_and_pin_result();
            proto::Response::ok(Some(id), &pin)
        }
        proto::Call::SystemSetPairingPin(params) => {
            // The PIN itself is not logged. It is not much of a secret — a default one is
            // printed in this repo — but a per-robot one is meant to be, and a journal is the
            // wrong place for it.
            match service.store.set_pairing_pin(&params.pin) {
                Ok(pin) => {
                    tracing::info!("pairing PIN changed");
                    proto::Response::ok(
                        Some(id),
                        &proto::PairingPinResult {
                            is_default: pin == configd::store::DEFAULT_PIN,
                            pin,
                        },
                    )
                }
                Err(e) => proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                ),
            }
        }
        proto::Call::PadStatus => match service.pads.status().await {
            Ok(mut pads) => {
                // The battery is `padd`'s to read — it can open the pad, and this daemon's private
                // /dev cannot — so it is taken from the file `padd` keeps, while fresh.
                let now_s = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs());
                let reading = proto::pad_battery::read_fresh(
                    std::path::Path::new(proto::pad_battery::FILE),
                    now_s,
                );
                proto::pad_battery::attach(&mut pads, reading.as_ref());
                proto::Response::ok(
                    Some(id),
                    &proto::PadStatusResult {
                        pads,
                        driver: units::state(units::PADD).await,
                    },
                )
            }
            Err(e) => {
                tracing::warn!(error = %e, "backend failed");
                proto::Response::err(Some(id), proto::Error::new(proto::code::INTERNAL_ERROR, e))
            }
        },
        proto::Call::PadPair(params) => {
            let timeout = pad::pair_timeout(params.timeout_seconds);
            tracing::info!(mac = ?params.mac, ?timeout, "pairing a gamepad");
            reply(id, service.pads.pair(params.mac.as_deref(), timeout).await)
        }
        proto::Call::PadForget(params) => reply(id, service.pads.forget(&params.mac).await),

        proto::Call::SystemReboot => {
            power::schedule();
            proto::Response::ok(
                Some(id),
                &proto::RebootResult {
                    in_seconds: power::REBOOT_DELAY.as_secs(),
                },
            )
        }

        // `update.*` is `updaterd`'s and `robot.*` is `robotd`'s. A client reaching here aimed at
        // the wrong socket, so say that rather than report a generic failure.
        other => proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::METHOD_NOT_FOUND,
                format!("{} is not served by configd", other.method()),
            ),
        ),
    }
}

/// A backend result becomes a response. Backend failures are `INTERNAL_ERROR` because they mean
/// the machinery broke — a *refusal* is a successful call with a `Failed` outcome, which is a
/// distinction a client acts on.
fn reply<T: serde::Serialize>(id: proto::Id, result: Result<T, String>) -> proto::Response {
    match result {
        Ok(value) => proto::Response::ok(Some(id), &value),
        Err(e) => {
            tracing::warn!(error = %e, "backend failed");
            proto::Response::err(Some(id), proto::Error::new(proto::code::INTERNAL_ERROR, e))
        }
    }
}

/// Seconds since boot, from `/proc/uptime`. Zero where there is no procfs, which is only ever a
/// developer's laptop.
fn uptime_seconds() -> u64 {
    std::fs::read_to_string("/proc/uptime")
        .ok()
        .and_then(|s| s.split_whitespace().next()?.parse::<f64>().ok())
        .map(|secs| secs as u64)
        .unwrap_or(0)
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
    tokio::select! {
        _ = term.recv() => {}
        _ = tokio::signal::ctrl_c() => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use tokio::io::{AsyncBufReadExt, BufReader};

    /// The line cap must bound what is buffered, not just what is parsed: a peer that never sends
    /// a newline must be told no while it is still writing, and the connection must survive it.
    #[tokio::test]
    async fn an_unterminated_oversized_request_is_refused_while_it_arrives() {
        let dir = tempfile::tempdir().unwrap();
        let service = Arc::new(Service {
            net: Arc::new(FakeNet::new()),
            pads: Arc::new(FakePads::new()),
            store: Store::new(dir.path().join("config.json"), "duck"),
            policy: PeerPolicy {
                owner_uid: unsafe { libc::getuid() },
                allow_uids: Vec::new(),
                allow_gids: Vec::new(),
            },
            serial: None,
            simulated: false,
        });
        let (server, client) = UnixStream::pair().unwrap();
        tokio::spawn(handle(service, server));
        let (read_half, mut writer) = client.into_split();
        let mut reader = BufReader::new(read_half);

        writer.write_all(&vec![b'x'; MAX_LINE + 1]).await.unwrap();
        let mut line = String::new();
        tokio::time::timeout(Duration::from_secs(5), reader.read_line(&mut line))
            .await
            .expect("an oversized line must be refused before its newline arrives")
            .unwrap();
        let response: proto::Response = serde_json::from_str(line.trim()).unwrap();
        assert_eq!(response.error.unwrap().code, proto::code::INVALID_REQUEST);

        writer
            .write_all(b"xxxx\n{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"hello\",\"params\":{\"api_version\":1}}\n")
            .await
            .unwrap();
        line.clear();
        reader.read_line(&mut line).await.unwrap();
        let response: proto::Response = serde_json::from_str(line.trim()).unwrap();
        assert!(response.error.is_none(), "{line}");
    }
}
