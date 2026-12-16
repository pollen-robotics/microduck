//! `robotctl robot fetch --stats`: the robot's record of fetch tries, counted.
//!
//! `robotd` adds one JSON object a line to `/var/lib/robot/fetch.jsonl` for every try that ends
//! (`robotd/src/fetch.rs`, `record`). The journal's tail is a few hundred lines, which a test
//! session of seventy fetches outlives; this file is kept, readable by anybody, and this counts
//! it: how many held, by kind of object, by how it lay, why the others failed, and how many
//! walks and corrections a try took.

use std::collections::BTreeMap;
use std::path::Path;

use serde::Deserialize;

/// One try, as `robotd` records it. Fields it did not know of yet are absent.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default)]
pub struct Try {
    pub unix: u64,
    pub outcome: String,
    pub reason: String,
    pub skill: String,
    pub kind: String,
    pub length_cm: Option<f64>,
    pub width_cm: Option<f64>,
    pub angle_deg: Option<f64>,
    pub corrections: u32,
    pub turned: u32,
    pub walks: u32,
    pub steps: u32,
    pub drives: u32,
    pub target: Option<[Option<f64>; 2]>,
    pub first: Option<[Option<f64>; 2]>,
    pub cmd: Option<[Option<f64>; 2]>,
    pub cmd_angle_deg: Option<f64>,
    pub secs: f64,
}

/// The tries in `path` since `since` (unix seconds), oldest first; lines that do not read are
/// skipped and counted.
pub fn read(path: &Path, since: u64) -> std::io::Result<(Vec<Try>, usize)> {
    let mut text = String::new();
    let mut old = path.as_os_str().to_owned();
    old.push(".1");
    // The one before it was started over, first.
    if let Ok(before) = std::fs::read_to_string(&old) {
        text.push_str(&before);
    }
    text.push_str(&std::fs::read_to_string(path)?);
    let mut tries = Vec::new();
    let mut bad = 0;
    for line in text.lines().filter(|l| !l.trim().is_empty()) {
        match serde_json::from_str::<Try>(line) {
            Ok(t) if t.unix >= since => tries.push(t),
            Ok(_) => {}
            Err(_) => bad += 1,
        }
    }
    Ok((tries, bad))
}

/// A held share: `12/20 (60 %)`.
fn share(held: usize, of: usize) -> String {
    if of == 0 {
        "–".to_owned()
    } else {
        format!("{held}/{of} ({:.0} %)", 100.0 * held as f64 / of as f64)
    }
}

/// What a failed try's reason is about, in a few words, so that they can be counted.
fn why(reason: &str) -> &'static str {
    let r = reason.to_lowercase();
    if r.contains("fell") {
        "fell"
    } else if r.contains("closed to") && r.contains("still on the floor") {
        "missed (beak empty)"
    } else if r.contains("open by") && r.contains("still on the floor") {
        "beak open, object still there"
    } else if r.contains("closed to") {
        "beak empty, object gone"
    } else if r.contains("landed on the object") {
        "a foot would land on it"
    } else if r.contains("outside the box") {
        "not placed in the box"
    } else if r.contains("see the object") || r.contains("nothing") || r.contains("found") {
        "not seen / not found"
    } else if r.contains("stopped") || r.contains("stick") || r.contains("cancel") {
        "stopped"
    } else if r.contains("not done after") || r.contains("timed") {
        "too long"
    } else {
        "other"
    }
}

/// The counts, as lines to print.
pub fn summary(tries: &[Try]) -> Vec<String> {
    let mut out = Vec::new();
    let held = |t: &&Try| t.outcome == "held";
    let n = tries.len();
    let ok = tries.iter().filter(held).count();
    // A fetch is its tries up to the one that ended it: the last try of each is the one that
    // is not "failed" with more to come — counted here as tries that held or ended the fetch.
    out.push(format!("tries    {}", share(ok, n)));
    if n == 0 {
        return out;
    }
    let first = tries.first().map_or(0, |t| t.unix);
    let last = tries.last().map_or(0, |t| t.unix);
    out.push(format!(
        "span     {:.1} h, {} skill{}",
        (last.saturating_sub(first)) as f64 / 3600.0,
        tries
            .iter()
            .map(|t| t.skill.as_str())
            .collect::<std::collections::BTreeSet<_>>()
            .into_iter()
            .collect::<Vec<_>>()
            .join(", "),
        ""
    ));

    let mut by_kind: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
    for t in tries {
        let e = by_kind.entry(t.kind.as_str()).or_default();
        e.1 += 1;
        e.0 += usize::from(t.outcome == "held");
    }
    out.push(String::new());
    out.push("by kind".to_owned());
    for (kind, (h, of)) in &by_kind {
        let kind = if kind.is_empty() { "?" } else { kind };
        out.push(format!("  {kind:<10} {}", share(*h, *of)));
    }

    // Length on the floor, in bands: a pen is not a bottle cap.
    let bands: [(&str, f64, f64); 4] = [
        ("< 3 cm", 0.0, 3.0),
        ("3–6 cm", 3.0, 6.0),
        ("6–10 cm", 6.0, 10.0),
        ("≥ 10 cm", 10.0, f64::INFINITY),
    ];
    out.push(String::new());
    out.push("by length on the floor".to_owned());
    for (name, low, high) in bands {
        let of: Vec<&Try> = tries
            .iter()
            .filter(|t| t.length_cm.is_some_and(|l| l >= low && l < high))
            .collect();
        if !of.is_empty() {
            out.push(format!(
                "  {name:<10} {}",
                share(of.iter().filter(|t| t.outcome == "held").count(), of.len())
            ));
        }
    }

    // How a long one lay to the beak when it was grasped: 0 across, 90 pointing ahead.
    let long: Vec<&Try> = tries.iter().filter(|t| t.angle_deg.is_some()).collect();
    if !long.is_empty() {
        out.push(String::new());
        out.push("long objects, how they lay to the beak at the last look".to_owned());
        for (name, low, high) in [
            ("0–20°", 0.0, 20.0),
            ("20–45°", 20.0, 45.0),
            ("45–90°", 45.0, 90.1),
        ] {
            let of: Vec<&&Try> = long
                .iter()
                .filter(|t| {
                    t.angle_deg
                        .is_some_and(|a| a.abs() >= low && a.abs() < high)
                })
                .collect();
            if !of.is_empty() {
                out.push(format!(
                    "  {name:<10} {}",
                    share(of.iter().filter(|t| t.outcome == "held").count(), of.len())
                ));
            }
        }
    }

    let mut reasons: BTreeMap<&str, usize> = BTreeMap::new();
    for t in tries.iter().filter(|t| t.outcome != "held") {
        *reasons.entry(why(&t.reason)).or_default() += 1;
    }
    if !reasons.is_empty() {
        let mut reasons: Vec<_> = reasons.into_iter().collect();
        reasons.sort_by_key(|r| std::cmp::Reverse(r.1));
        out.push(String::new());
        out.push("why the others did not hold".to_owned());
        for (why, count) in reasons {
            out.push(format!("  {count:>3}  {why}"));
        }
    }

    // How much walking a try took, and where the object was in the grasp frame at the first
    // look after the walk: the placing error before any correction.
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let corrections: Vec<f64> = tries.iter().map(|t| f64::from(t.corrections)).collect();
    let turned: Vec<f64> = tries.iter().map(|t| f64::from(t.turned)).collect();
    let steps: Vec<f64> = tries.iter().map(|t| f64::from(t.steps)).collect();
    let secs: Vec<f64> = tries.iter().map(|t| t.secs).collect();
    out.push(String::new());
    out.push(format!(
        "a try    {:.1} corrections ({:.1} for the angle alone), {:.0} footsteps, {:.0} s",
        mean(&corrections),
        mean(&turned),
        mean(&steps),
        mean(&secs)
    ));
    let firsts: Vec<[f64; 2]> = tries
        .iter()
        .filter_map(|t| match t.first {
            Some([Some(x), Some(y)]) => Some([x, y]),
            _ => None,
        })
        .collect();
    if !firsts.is_empty() {
        let xs: Vec<f64> = firsts.iter().map(|p| p[0]).collect();
        let ys: Vec<f64> = firsts.iter().map(|p| p[1]).collect();
        out.push(format!(
            "placed   the object at x {:+.1} y {:+.1} cm on average from the trunk, after the walk ({} tries)",
            mean(&xs) * 100.0,
            mean(&ys) * 100.0,
            firsts.len()
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_record_is_counted_by_kind_length_angle_and_reason() {
        let dir = std::env::temp_dir().join(format!("fetch-stats-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("fetch.jsonl");
        let lines = [
            r#"{"unix":100,"outcome":"held","kind":"compact","length_cm":2.5,"corrections":1,"first":[0.1,0.01],"skill":"object-grasp-v2","secs":12}"#,
            r#"{"unix":200,"outcome":"failed","reason":"the beak closed to -5.0° and the object is still on the floor","kind":"long","length_cm":14.0,"angle_deg":70.0,"corrections":2,"turned":1,"first":[0.11,-0.01],"skill":"object-grasp-v2","secs":20}"#,
            "not json",
            r#"{"unix":300,"outcome":"aborted","reason":"the robot fell","kind":"long","length_cm":12.0,"angle_deg":10.0,"skill":"object-grasp-v2","secs":5}"#,
        ];
        std::fs::write(&path, lines.join("\n") + "\n").unwrap();
        let (tries, bad) = read(&path, 0).unwrap();
        assert_eq!((tries.len(), bad), (3, 1));
        let text = summary(&tries).join("\n");
        assert!(text.contains("tries    1/3 (33 %)"), "{text}");
        assert!(text.contains("compact    1/1 (100 %)"), "{text}");
        assert!(text.contains("long       0/2 (0 %)"), "{text}");
        assert!(text.contains("≥ 10 cm    0/2"), "{text}");
        assert!(text.contains("45–90°     0/1"), "{text}");
        assert!(
            text.contains("1  fell") && text.contains("1  missed (beak empty)"),
            "{text}"
        );
        assert!(text.contains("x +10.5 y +0.0 cm"), "{text}");
        let (later, _) = read(&path, 150).unwrap();
        assert_eq!(later.len(), 2);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
