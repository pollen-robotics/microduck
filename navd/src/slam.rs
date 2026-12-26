//! What Navette's SLAM shadow reads, written by `navd` where `navd/navette.toml` says: the ORB
//! vocabulary (shipped in the binary) at start, and the camera's calibration for the grey picture
//! when the duck is opened (from the first floor look's intrinsics). Either one that cannot be
//! written switches the SLAM off with a warning: navigation never depends on it
//! (`docs/design/navd-design.md`).

use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use duck_ipc_proto as proto;
use navette_runtime::config::Config;

use crate::duck::DuckCfg;

/// The grey picture's width asked of `mediad` (360 high from the upright 16:9 frame): the size the
/// place recognition was measured at (goto6 offline, `docs/project/navette-handoff.md`).
pub const GRAY_WIDTH: u32 = 640;

/// Navette's ORB vocabulary (`robots/places/orb_vocab_k1000.npz` in Navette), 31 kB.
pub const VOCAB: &[u8] = include_bytes!("../orb_vocab_k1000.npz");

/// `[adapter] calib`: where the calibration of the grey picture is written; None without one.
pub fn calib_path(cfg: &Config) -> Option<PathBuf> {
    cfg.adapter
        .get("calib")
        .and_then(|v| v.as_str())
        .filter(|p| !p.is_empty())
        .map(PathBuf::from)
}

/// At start, with `[slam] enabled`: the vocabulary written to `[slam] vocab`, the maps' folder made,
/// and the grey picture asked for. Anything that fails is a warning and the SLAM off.
pub fn prepare(cfg: &mut Config, duck: &mut DuckCfg) {
    duck.gray_width = None;
    if !cfg.slam.enabled {
        return;
    }
    let r = write_if_changed(Path::new(&cfg.slam.vocab), VOCAB)
        .and_then(|()| {
            let maps = PathBuf::from(&cfg.slam.maps_dir);
            std::fs::create_dir_all(&maps).with_context(|| format!("{}", maps.display()))
        })
        .and_then(|()| {
            calib_path(cfg)
                .map(|_| ())
                .context("[adapter] calib names no file for the camera's calibration")
        });
    match r {
        Ok(()) => duck.gray_width = Some(GRAY_WIDTH),
        Err(e) => {
            tracing::warn!(
                error = format!("{e:#}"),
                "SLAM off: navigation carries on without it"
            );
            cfg.slam.enabled = false;
        }
    }
}

/// `bytes` at `path`, its folder made; left alone when it already holds them.
fn write_if_changed(path: &Path, bytes: &[u8]) -> Result<()> {
    if std::fs::read(path).is_ok_and(|b| b == bytes) {
        return Ok(());
    }
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).with_context(|| format!("{}", dir.display()))?;
    }
    std::fs::write(path, bytes).with_context(|| format!("{}", path.display()))
}

/// The calibration of a `gray` (width, height) picture, as Navette reads one (`rays::Calib`:
/// `K`, `D`, `image_resolution`), from intrinsics in a `mask` (width, height)'s pixels. Both are the
/// same upright frame stretched, so each axis scales on its own, pixel centres to pixel centres —
/// `mediad`'s `mask_intrinsics`, the other way.
pub fn calib_json(
    k: &proto::FloorIntrinsics,
    mask: (u32, u32),
    gray: (u32, u32),
) -> serde_json::Value {
    let sx = gray.0 as f64 / mask.0.max(1) as f64;
    let sy = gray.1 as f64 / mask.1.max(1) as f64;
    let d = if k.distortion.is_empty() {
        vec![0.0; 5]
    } else {
        k.distortion.clone()
    };
    serde_json::json!({
        "K": [
            [k.fx * sx, 0.0, (k.cx + 0.5) * sx - 0.5],
            [0.0, k.fy * sy, (k.cy + 0.5) * sy - 0.5],
            [0.0, 0.0, 1.0],
        ],
        "D": d,
        "image_resolution": [gray.0, gray.1],
    })
}

/// When the duck is opened with the SLAM on: the calibration written to `[adapter] calib` from the
/// first look. A look without a grey picture (a `mediad` that sends none) or a write that fails is a
/// warning, and the SLAM off for this run.
pub fn write_calib(cfg: &mut Config, first: &crate::duck::FirstLook) {
    if !cfg.slam.enabled {
        return;
    }
    let r = (|| -> Result<()> {
        let gray = first
            .gray
            .context("the floor looks carry no grey picture (a mediad older than v75?)")?;
        let path = calib_path(cfg).context("[adapter] calib names no file")?;
        let text = serde_json::to_string_pretty(&calib_json(&first.intrinsics, first.mask, gray))?;
        write_if_changed(&path, text.as_bytes())
    })();
    if let Err(e) = r {
        tracing::warn!(
            error = format!("{e:#}"),
            "SLAM off for this run: navigation carries on without it"
        );
        cfg.slam.enabled = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("navd-slam-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn built(dir: &Path) -> (Config, DuckCfg) {
        let (mut cfg, duck, _) = crate::config::build(
            &robotd_params::NavParams::default(),
            Path::new("/run/robotd.sock"),
            Path::new("/run/mediad/media.sock"),
        )
        .unwrap();
        cfg.slam.vocab = dir.join("orb_vocab_k1000.npz").display().to_string();
        cfg.slam.maps_dir = dir.join("maps").display().to_string();
        cfg.adapter.insert(
            "calib".into(),
            toml::Value::String(dir.join("camera.json").display().to_string()),
        );
        (cfg, duck)
    }

    /// The vocabulary is Navette's and loads; the maps' folder is made; the grey picture asked for.
    #[test]
    fn prepare_writes_the_vocabulary_and_asks_for_the_grey_picture() {
        let dir = tmp("prepare");
        let (mut cfg, mut duck) = built(&dir);
        prepare(&mut cfg, &mut duck);
        assert!(cfg.slam.enabled && duck.gray_width == Some(GRAY_WIDTH));
        assert!(navette_runtime::slam::places::Vocabulary::load(&cfg.slam.vocab).is_ok());
        assert!(dir.join("maps").is_dir());
        // again: left as it is
        prepare(&mut cfg, &mut duck);
        assert!(cfg.slam.enabled);
    }

    /// A vocabulary that cannot be written: the SLAM off, the grey picture not asked for.
    #[test]
    fn a_vocabulary_that_cannot_be_written_switches_the_slam_off() {
        let dir = tmp("unwritable");
        let (mut cfg, mut duck) = built(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("file"), b"").unwrap();
        cfg.slam.vocab = dir.join("file").join("vocab.npz").display().to_string(); // under a file
        prepare(&mut cfg, &mut duck);
        assert!(!cfg.slam.enabled && duck.gray_width.is_none());
    }

    /// The SLAM off in the config: nothing written, no grey picture.
    #[test]
    fn without_the_slam_nothing_is_written() {
        let dir = tmp("off");
        let (mut cfg, mut duck) = built(&dir);
        cfg.slam.enabled = false;
        prepare(&mut cfg, &mut duck);
        assert!(duck.gray_width.is_none() && !dir.exists());
    }

    /// The DVT's mask (320×192 of 1280×720) to the 640×360 grey picture: twice across, 1.875 down,
    /// pixel centres kept; Navette reads it back.
    #[test]
    fn the_calibration_is_the_mask_intrinsics_scaled_to_the_grey_picture() {
        let k = proto::FloorIntrinsics {
            fx: 173.9,
            fy: 185.6,
            cx: 156.5,
            cy: 96.6,
            distortion: vec![-0.37, 0.14, 0.0001, 0.0009, -0.022],
        };
        let j = calib_json(&k, (320, 192), (640, 360));
        assert!((j["K"][0][0].as_f64().unwrap() - 347.8).abs() < 1e-9);
        assert!((j["K"][1][1].as_f64().unwrap() - 185.6 * 1.875).abs() < 1e-9);
        assert!((j["K"][0][2].as_f64().unwrap() - (157.0 * 2.0 - 0.5)).abs() < 1e-9);
        assert!((j["K"][1][2].as_f64().unwrap() - (97.1 * 1.875 - 0.5)).abs() < 1e-9);
        let dir = tmp("calib");
        let (mut cfg, _) = built(&dir);
        let first = crate::duck::FirstLook {
            intrinsics: k.clone(),
            mask: (320, 192),
            gray: Some((640, 360)),
        };
        write_calib(&mut cfg, &first);
        assert!(cfg.slam.enabled);
        let camera =
            navette_runtime::slam::places::FloorCamera::from_calib(dir.join("camera.json"))
                .unwrap();
        assert_eq!(camera.calib_width, 640);
        assert_eq!(camera.d, k.distortion);
        // a look without a grey picture: the SLAM off for the run
        let no_gray = crate::duck::FirstLook {
            gray: None,
            ..first
        };
        write_calib(&mut cfg, &no_gray);
        assert!(!cfg.slam.enabled);
    }
}
