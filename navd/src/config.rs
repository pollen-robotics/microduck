//! Navette's config for this duck: the built-in `navd/navette.toml` (or `[nav] config`), with the
//! keys `[nav]` sets written over it, and what the adapter takes from its `[adapter]`.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

use anyhow::{Context, Result, bail};
use navette_runtime::config::{self, Config};
use robotd_params::NavParams;
use toml::Value;

use crate::duck::DuckCfg;

/// The duck's Navette config, as shipped.
pub const BUILT_IN: &str = include_str!("../navette.toml");

/// `[nav]` key → where it goes in the Navette config (a key may go to several places).
fn overrides(nav: &NavParams) -> Vec<(&'static str, &'static str, Value)> {
    let mut out = Vec::new();
    let mut f = |v: Option<f64>, places: &[(&'static str, &'static str)]| {
        if let Some(v) = v {
            for (t, k) in places {
                out.push((*t, *k, Value::Float(v)));
            }
        }
    };
    f(nav.v_max, &[("safety", "v_max"), ("controller", "v_max")]);
    f(nav.w_max, &[("controller", "w_max")]);
    f(nav.radius_m, &[("footprint", "radius")]);
    f(nav.margin_m, &[("footprint", "margin")]);
    f(nav.decel, &[("safety", "decel")]);
    f(nav.lag_s, &[("safety", "base_lag_s")]);
    f(nav.stale_s, &[("perception", "stale_s")]);
    f(nav.blind_m, &[("camera", "blind_m")]);
    f(nav.map_size_m, &[("perception", "map_size_m")]);
    f(nav.cmd_hz, &[("controller", "cmd_hz")]);
    f(nav.floor_hz, &[("adapter", "floor_hz")]);
    f(nav.camera_pitch_deg, &[("adapter", "camera_pitch_deg")]);
    f(nav.camera_roll_deg, &[("adapter", "camera_roll_deg")]);
    f(nav.state_lead_s, &[("adapter", "state_lead_s")]);
    if let Some(on) = nav.survey {
        out.push(("survey", "enabled", Value::Boolean(on)));
        if !on {
            // The SLAM maps from the survey's still looks and relocalises from its sweep: without the
            // survey it has neither, so it is off too (and its settings that need the survey with it).
            out.push(("slam", "enabled", Value::Boolean(false)));
            out.push(("slam", "still_only", Value::Boolean(false)));
            out.push(("slam", "reloc_look", Value::String("turn".into())));
            out.push(("slam", "look_sweeps", Value::Integer(0)));
        }
    }
    if let Some(on) = nav.map_moving {
        out.push(("survey", "map_moving", Value::Boolean(on)));
    }
    out
}

/// The config text and the path it is shown as.
fn source(nav: &NavParams) -> Result<(String, PathBuf)> {
    match nav.config.as_deref() {
        Some(p) if !p.is_empty() => {
            let path = PathBuf::from(p);
            let text = std::fs::read_to_string(&path)
                .with_context(|| format!("[nav] config {}", path.display()))?;
            Ok((text, path))
        }
        _ => Ok((
            BUILT_IN.to_owned(),
            PathBuf::from("navd/navette.toml (built in)"),
        )),
    }
}

/// The Navette config with `[nav]` applied, the adapter's part, and the overrides made (for the log).
pub fn build(
    nav: &NavParams,
    robot_socket: &Path,
    media_socket: &Path,
) -> Result<(Config, DuckCfg, Vec<String>)> {
    let (text, path) = source(nav)?;
    let mut table: toml::Table = text
        .parse()
        .with_context(|| format!("{}", path.display()))?;
    let mut said = Vec::new();
    for (t, k, v) in overrides(nav) {
        let Some(Value::Table(sec)) = table.get_mut(t) else {
            bail!("{}: no [{t}] for [nav]'s override of {k}", path.display());
        };
        said.push(format!("{t}.{k} = {v}"));
        sec.insert(k.to_owned(), v);
    }
    for (key, v) in [
        ("max_range_m", nav.max_range_m),
        ("max_head_yaw_deg", nav.max_head_yaw_deg),
    ] {
        if v.is_some() {
            tracing::warn!(
                key,
                "[nav] {key} is no longer used (Navette's runtime): ignored"
            );
        }
    }
    let text = toml::to_string(&table)?;
    let cfg = config::parse(&text, &path).map_err(|e| anyhow::anyhow!("{e}"))?;
    let duck = duck_cfg(&cfg, robot_socket, media_socket)?;
    Ok((cfg, duck, said))
}

fn duck_cfg(cfg: &Config, robot_socket: &Path, media_socket: &Path) -> Result<DuckCfg> {
    let a = &cfg.adapter;
    let num = |k: &str, default: f64| -> Result<f64> {
        match a.get(k) {
            None => Ok(default),
            Some(Value::Float(v)) => Ok(*v),
            Some(Value::Integer(v)) => Ok(*v as f64),
            Some(v) => bail!("[adapter] {k} = {v}: a number"),
        }
    };
    let floor_hz = num("floor_hz", 0.0)?;
    let head_nav = match a.get("head_nav") {
        None => None,
        Some(Value::Array(v)) if v.len() == 4 => {
            let mut out = [0.0; 4];
            for (o, x) in out.iter_mut().zip(v) {
                *o = x
                    .as_float()
                    .or_else(|| x.as_integer().map(|i| i as f64))
                    .context("[adapter] head_nav: numbers")?;
            }
            Some(out)
        }
        Some(v) => {
            bail!("[adapter] head_nav = {v}: [neck_pitch, head_pitch, head_yaw, head_roll], rad")
        }
    };
    let glance_pitch = num("glance_pitch", 0.0)?;
    if glance_pitch < 0.0 {
        bail!("[adapter] glance_pitch = {glance_pitch}: 0 (never look down) or more, rad");
    }
    Ok(DuckCfg {
        robot_socket: robot_socket.to_owned(),
        media_socket: media_socket.to_owned(),
        floor_hz: (floor_hz > 0.0).then_some(floor_hz),
        gray_width: None, // crate::slam::prepare, with [slam] on
        state_lead_s: num("state_lead_s", 0.0)?,
        camera_pitch_deg: num("camera_pitch_deg", 0.0)?,
        camera_roll_deg: num("camera_roll_deg", 0.0)?,
        head_nav,
        glance_pitch,
        dry: Arc::new(AtomicBool::new(false)),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sockets() -> (PathBuf, PathBuf) {
        (
            PathBuf::from("/run/robotd.sock"),
            PathBuf::from("/run/mediad/media.sock"),
        )
    }

    /// The shipped file parses as Navette's runtime reads it, and is the duck's: the survey on,
    /// mapping only standing still, the head held, no camera pitch of any one duck.
    #[test]
    fn the_built_in_config_is_the_ducks() {
        let (r, m) = sockets();
        let (cfg, duck, said) = build(&NavParams::default(), &r, &m).unwrap();
        assert!(said.is_empty());
        assert!(cfg.survey.enabled);
        assert!(!cfg.survey.map_moving);
        assert_eq!(cfg.controller.v_max, 0.3);
        assert_eq!(duck.camera_pitch_deg, 0.0);
        assert_eq!(duck.camera_roll_deg, 0.0);
        assert_eq!(duck.head_nav, Some([0.0, 0.48, 0.0, 0.0]));
        assert_eq!(duck.glance_pitch, 0.40);
        assert_eq!(duck.floor_hz, None);
        assert!((duck.state_lead_s - 0.021).abs() < 1e-12);
        // the SLAM in shadow, from the still looks, relocalising from the head sweep first
        assert!(cfg.slam.enabled && !cfg.slam.live && cfg.slam.still_only);
        assert_eq!((cfg.slam.spin_deg, cfg.slam.look_deg), (100.0, 120.0));
        assert_eq!(
            (
                cfg.slam.sweep_view_deg,
                cfg.slam.look_net,
                cfg.slam.look_sweeps
            ),
            (15.0, true, 3)
        );
        assert_eq!(
            (cfg.slam.reloc.as_str(), cfg.slam.reloc_look.as_str()),
            ("votes", "sweep")
        );
        assert_eq!(cfg.slam.maps_dir, "/var/lib/navd/maps");
        assert_eq!(cfg.slam.vocab, "/var/lib/navd/orb_vocab_k1000.npz");
        assert_eq!(
            crate::slam::calib_path(&cfg),
            Some(PathBuf::from("/var/lib/navd/camera_gray.json"))
        );
        assert_eq!(
            duck.gray_width, None,
            "asked for by slam::prepare, once its files are written"
        );
    }

    /// `[nav] survey = false`: the SLAM, which maps from the survey's still looks and relocalises from
    /// its sweep, is off with it (the config would not parse otherwise).
    #[test]
    fn without_the_survey_the_slam_is_off() {
        let (r, m) = sockets();
        let nav = NavParams {
            survey: Some(false),
            ..NavParams::default()
        };
        let (cfg, _, said) = build(&nav, &r, &m).unwrap();
        assert!(!cfg.survey.enabled && !cfg.slam.enabled);
        assert!(!cfg.slam.still_only && cfg.slam.reloc_look == "turn" && cfg.slam.look_sweeps == 0);
        assert_eq!(said.len(), 5);
    }

    /// A key `[nav]` sets is written over the file's, everywhere it belongs; an unset one is not.
    #[test]
    fn nav_keys_override_the_file() {
        let (r, m) = sockets();
        let nav = NavParams {
            v_max: Some(0.2),
            camera_pitch_deg: Some(0.81),
            camera_roll_deg: Some(2.0),
            map_moving: Some(true),
            floor_hz: Some(5.0),
            ..NavParams::default()
        };
        let (cfg, duck, said) = build(&nav, &r, &m).unwrap();
        assert_eq!(cfg.safety.v_max, 0.2);
        assert_eq!(cfg.controller.v_max, 0.2);
        assert_eq!(cfg.controller.w_max, 1.2, "unset: the file's");
        assert!(cfg.survey.map_moving);
        assert_eq!(duck.camera_pitch_deg, 0.81);
        assert_eq!(duck.camera_roll_deg, 2.0);
        assert_eq!(duck.floor_hz, Some(5.0));
        assert_eq!(said.len(), 6);
    }

    #[test]
    fn a_config_file_replaces_the_built_in_one() {
        let dir = std::env::temp_dir().join(format!("navd-cfg-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("navette.toml");
        std::fs::write(
            &path,
            BUILT_IN
                .replace("every_m = 1.0", "every_m = 3.0")
                .replace("camera_roll_deg = 0.0", "camera_roll_deg = 1.6")
                .replace("glance_pitch = 0.40", "glance_pitch = 0.27"),
        )
        .unwrap();
        let nav = NavParams {
            config: Some(path.display().to_string()),
            ..NavParams::default()
        };
        let (r, m) = sockets();
        let (cfg, duck, _) = build(&nav, &r, &m).unwrap();
        assert_eq!(cfg.survey.every_m, 3.0);
        assert_eq!(duck.camera_roll_deg, 1.6);
        assert_eq!(duck.glance_pitch, 0.27);
        let nav = NavParams {
            config: Some(dir.join("absent.toml").display().to_string()),
            ..NavParams::default()
        };
        assert!(build(&nav, &r, &m).is_err());
    }
}
