//! `navd`: navigation on the floor the camera sees.
//!
//! Subscribes to `robot.state` and, while navigation is on, to `mediad`'s floor masks; turns each
//! look into a virtual laser scan, a map and a command with Navette (`navette-core`); sends the
//! command as an ordinary `robot.move` when asked to explore or to go somewhere; and answers
//! `nav.*` on its socket. The design lives in `docs/design/navd-design.md`.
//!
//! Four threads and the socket: the state feed, the floor feed, the navigator (`worker`) and the
//! legs (`drive`), sharing one [`shared::Hub`].

mod drive;
mod feeds;
mod geometry;
mod mask;
mod navigator;
mod server;
mod shared;
mod worker;

use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use clap::Parser;
use duck_ipc_proto as proto;
use tokio::net::UnixListener;

/// `robot` may connect, as for every other socket a client of the robot reads — and here, may
/// switch navigation on: the same people who may drive the robot with `robot.move`.
const SOCKET_MODE: u32 = 0o660;
const GROUP: &str = "robot";

/// How long the way out waits for the drive thread's stop.
const STOP_WAIT: Duration = Duration::from_secs(1);

#[derive(Parser, Debug, Clone)]
#[command(about = "Navigation on the floor the camera sees (Navette)")]
struct Args {
    /// `robotd.toml`, for `[nav]` and `[floor_seg]`.
    #[arg(long)]
    config: Option<PathBuf>,
    #[arg(long, default_value = proto::socket::NAV)]
    socket: PathBuf,
    #[arg(long, default_value = proto::socket::ROBOT)]
    robot_socket: PathBuf,
    #[arg(long, default_value = proto::socket::MEDIA)]
    media_socket: PathBuf,
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> std::process::ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();
    duck_ipc_proto::log_startup_identity!("navd");
    match run(Args::parse()).await {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            tracing::error!(error = format!("{e:#}"), "navd stopped");
            std::process::ExitCode::FAILURE
        }
    }
}

async fn run(args: Args) -> Result<()> {
    let config_path = args
        .config
        .clone()
        .unwrap_or_else(|| PathBuf::from(robotd_params::DEFAULT_PATH));
    // A file this daemon cannot read is not a reason to stop — `robotd` is the one that refuses a
    // broken params file, loudly; here the defaults carry on and the journal says so. `mapd`'s rule.
    let params = match robotd_params::Params::load(&config_path, args.config.is_some()) {
        Ok(p) => p,
        Err(e) => {
            tracing::warn!(error = %e, path = %config_path.display(), "unusable params file; carrying on with the built-in defaults");
            robotd_params::Params::default()
        }
    };
    let nav = params.nav.clone();
    // Refused here too, in case the file was never loaded by a `robotd` that would have refused it.
    if let Some((key, reason)) = nav.check() {
        anyhow::bail!("[nav] {key} {reason}");
    }
    navigator::Core::new(&nav).map_err(|e| anyhow::anyhow!("Navette refused [nav]: {e}"))?;
    let mode = match nav.mode {
        robotd_params::NavStartMode::Off => proto::NavMode::Off,
        robotd_params::NavStartMode::Watch => proto::NavMode::Watch,
        robotd_params::NavStartMode::Explore => proto::NavMode::Explore,
    };
    tracing::info!(?mode, nav = ?nav, "starting");
    if !params.floor_seg.enabled {
        // Not a refusal: `media.floorSubscribe` runs the model on demand. Said because the
        // console's overlay will not show what navd sees.
        tracing::info!("[floor_seg] enabled is off — the console shows no floor overlay");
    }

    let hub = Arc::new(shared::Hub::default());
    hub.lock().mode = mode;
    let core_slot = Arc::new(Mutex::new(None));

    feeds::spawn_robot(args.robot_socket.clone(), hub.clone());
    feeds::spawn_floor(
        args.media_socket.clone(),
        nav.floor_hz.or(Some(params.floor_seg.hz())),
        hub.clone(),
    );
    {
        let (hub, core_slot, nav) = (hub.clone(), core_slot.clone(), nav.clone());
        std::thread::Builder::new()
            .name("navigator".to_owned())
            .spawn(move || worker::run(hub, core_slot, nav))
            .context("spawning the navigator")?;
    }
    let driver = {
        let (hub, nav, socket) = (hub.clone(), nav.clone(), args.robot_socket.clone());
        std::thread::Builder::new()
            .name("drive".to_owned())
            .spawn(move || drive::run(hub, nav, socket))
            .context("spawning the drive thread")?
    };

    let listener = bind(&args.socket)?;
    let ctx = server::Ctx {
        hub: hub.clone(),
        core: core_slot,
    };
    let mut term = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    let mut int = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())?;
    loop {
        tokio::select! {
            accepted = listener.accept() => match accepted {
                Ok((stream, _)) => {
                    let ctx = ctx.clone();
                    tokio::spawn(async move {
                        if let Err(e) = server::connection(stream, ctx).await {
                            tracing::debug!(error = %e, "connection ended");
                        }
                    });
                }
                Err(e) => {
                    tracing::warn!(error = %e, "accept failed; retrying in one second");
                    tokio::time::sleep(Duration::from_secs(1)).await;
                }
            },
            _ = term.recv() => break,
            _ = int.recv() => break,
        }
    }

    // Stop the legs on the way out, if they were ours: the deadman would, half a second later.
    tracing::info!("stopping");
    hub.lock().shutdown = true;
    hub.wake.notify_all();
    let deadline = Instant::now() + STOP_WAIT;
    while !driver.is_finished() && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    Ok(())
}

fn bind(socket: &Path) -> Result<UnixListener> {
    if let Some(parent) = socket.parent() {
        // `RuntimeDirectory=navd` made this on a board; tried anyway for a `navd` run by hand.
        let _ = std::fs::create_dir_all(parent);
    }
    // systemd removes the runtime directory when the unit stops, so a leftover socket is from a
    // `navd` killed outside its unit.
    if socket.exists() {
        let _ = std::fs::remove_file(socket);
    }
    let listener =
        UnixListener::bind(socket).with_context(|| format!("binding {}", socket.display()))?;
    std::fs::set_permissions(socket, std::fs::Permissions::from_mode(SOCKET_MODE))?;
    if let Err(e) = give_to_group(socket, GROUP) {
        tracing::warn!(error = %e, group = GROUP, socket = %socket.display(), "navigation stays private to navd — nothing else can reach it");
    }
    tracing::info!(path = %socket.display(), "serving nav.*");
    Ok(listener)
}

/// Hand the socket to `GROUP`. The same as `mapd`'s, including that a missing group is a warning:
/// a laptop has none.
fn give_to_group(socket: &Path, group: &str) -> std::io::Result<()> {
    use std::ffi::CString;
    use std::os::unix::ffi::OsStrExt;

    let name = CString::new(group).map_err(std::io::Error::other)?;
    // SAFETY: `getgrnam` reads the group database and returns a pointer into storage it owns; the
    // name is a valid C string for the length of the call.
    let entry = unsafe { libc::getgrnam(name.as_ptr()) };
    if entry.is_null() {
        return Err(std::io::Error::other(format!(
            "no {group} group on this system"
        )));
    }
    // SAFETY: checked non-null above; `getgrnam` fills the struct when it returns a pointer.
    let gid = unsafe { (*entry).gr_gid };
    let path = CString::new(socket.as_os_str().as_bytes()).map_err(std::io::Error::other)?;
    // SAFETY: a valid C string path; `-1` for the owner leaves it alone.
    if unsafe { libc::chown(path.as_ptr(), u32::MAX, gid) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}
