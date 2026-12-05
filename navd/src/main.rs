//! `navd`: navigation on the floor the camera sees — Navette's runtime, on the duck.
//!
//! The runtime (`navette-runtime`: the loop, the survey, the controller and its dead-man, the
//! explorer, the map) is Navette's own, the same that runs on its other robots; `navd` is the duck
//! under it ([`duck`]: the floor looks, the head IMU, the legs, the head) and the ways in: `nav.*`
//! on its socket ([`server`]) and Navette's status page on 127.0.0.1 ([`page`]). The design lives
//! in `docs/design/navd-design.md`.

mod config;
mod duck;
mod geometry;
mod mask;
mod page;
mod server;
mod session;

use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::time::Duration;

use anyhow::{Context, Result};
use clap::Parser;
use duck_ipc_proto as proto;
use tokio::net::UnixListener;

/// `robot` may connect, as for every other socket a client of the robot reads — and here, may
/// switch navigation on: the same people who may drive the robot with `robot.move`.
const SOCKET_MODE: u32 = 0o660;
const GROUP: &str = "robot";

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
    /// Where each run's folder goes (Navette's run log and meta; the last few are kept).
    #[arg(long, default_value = "/var/lib/navd/runs")]
    runs: PathBuf,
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
    if let Some((key, reason)) = nav.check() {
        anyhow::bail!("[nav] {key} {reason}");
    }
    let (cfg, mut duck, overrides) = config::build(&nav, &args.robot_socket, &args.media_socket)?;
    if duck.floor_hz.is_none() {
        duck.floor_hz = Some(params.floor_seg.hz());
    }
    tracing::info!(
        config = %cfg.path,
        overrides = %overrides.join(", "),
        camera_pitch_deg = duck.camera_pitch_deg,
        survey = cfg.survey.enabled,
        map_moving = cfg.survey.map_moving,
        "Navette config"
    );
    if !params.floor_seg.enabled {
        // Not a refusal: `media.floorSubscribe` runs the model on demand. Said because the
        // console's overlay will not show what navd sees.
        tracing::info!("[floor_seg] enabled is off — the console shows no floor overlay");
    }
    let _ = std::fs::create_dir_all(&args.runs);
    let session = session::Session::new(cfg, duck, args.runs.clone());

    let start = match nav.mode {
        robotd_params::NavStartMode::Off => None,
        robotd_params::NavStartMode::Watch => Some(proto::NavMode::Watch),
        robotd_params::NavStartMode::Explore => Some(proto::NavMode::Explore),
    };
    if let Some(mode) = start {
        let s = session.clone();
        // Not before the socket is up: opening the duck waits for robotd and mediad.
        tokio::task::spawn_blocking(move || {
            if let Err(e) = s.set_mode(mode) {
                tracing::warn!(error = %e, ?mode, "[nav] mode at start");
            }
        });
    }
    if nav.page_port != 0 {
        page::spawn(session.clone(), nav.page_port);
    }

    let listener = bind(&args.socket)?;
    let ctx = server::Ctx {
        session: session.clone(),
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

    // Stop the legs on the way out, if they were ours (the runtime's stop), and the head back.
    tracing::info!("stopping");
    tokio::task::spawn_blocking(move || session.shutdown()).await?;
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
