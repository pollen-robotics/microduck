//! What the on-board benches measure with: this process's CPU, the SoC's temperature, latency
//! percentiles, and a directory of images to feed them. Shared by `duck-bench` and `floor-bench`, so
//! the two report numbers that mean the same thing.

use std::path::{Path, PathBuf};
use std::time::Duration;

use anyhow::{Context, Result, bail};

/// CPU seconds this process has used, from `/proc/self/stat` — user + system, in seconds.
///
/// Measured rather than sampled with a tool, so the number belongs to this process and not to
/// whatever else the board was doing.
pub fn cpu_seconds() -> Result<f64> {
    let stat = std::fs::read_to_string("/proc/self/stat").context("cannot read /proc/self/stat")?;
    // The comm field can contain spaces and parentheses, so fields are counted from the last ')'.
    let tail = stat.rsplit_once(')').map(|(_, rest)| rest).unwrap_or(&stat);
    let fields: Vec<&str> = tail.split_whitespace().collect();
    // utime and stime are fields 14 and 15 of the full line, which are 11 and 12 after the comm.
    let utime: f64 = fields.get(11).unwrap_or(&"0").parse().unwrap_or(0.0);
    let stime: f64 = fields.get(12).unwrap_or(&"0").parse().unwrap_or(0.0);
    let ticks = unsafe { sysconf_clk_tck() } as f64;
    Ok((utime + stime) / ticks)
}

/// `sysconf(_SC_CLK_TCK)`, without taking a dependency on libc for one constant that is 100
/// everywhere this runs — but asked for rather than assumed, because the arithmetic above is
/// meaningless if it is not.
unsafe fn sysconf_clk_tck() -> i64 {
    unsafe extern "C" {
        fn sysconf(name: i32) -> i64;
    }
    // _SC_CLK_TCK is 2 on Linux.
    let value = unsafe { sysconf(2) };
    if value > 0 { value } else { 100 }
}

/// The SoC's own thermal zone, in °C. `None` where the board does not publish one.
///
/// Reported because it is a result: the duck detector is cheap at 2 Hz and cooks the board flat
/// out, and a benchmark that measured only speed would have said the second half was free.
pub fn soc_temperature() -> Option<f64> {
    for zone in 0..8 {
        let base = format!("/sys/class/thermal/thermal_zone{zone}");
        let kind = std::fs::read_to_string(format!("{base}/type")).ok()?;
        if kind.trim() == "soc-thermal" {
            let milli: f64 = std::fs::read_to_string(format!("{base}/temp"))
                .ok()?
                .trim()
                .parse()
                .ok()?;
            return Some(milli / 1000.0);
        }
    }
    None
}

/// The `fraction` percentile of an already sorted list; zero for an empty one.
pub fn percentile(sorted: &[Duration], fraction: f64) -> Duration {
    if sorted.is_empty() {
        return Duration::ZERO;
    }
    let index = ((sorted.len() - 1) as f64 * fraction).round() as usize;
    sorted[index]
}

/// The `.jpg` / `.jpeg` / `.png` files of a directory, sorted; an error if there are none. PNG
/// because that is what `mediad`'s `/frame` route serves.
pub fn images(directory: &Path) -> Result<Vec<PathBuf>> {
    let mut found: Vec<PathBuf> = std::fs::read_dir(directory)
        .with_context(|| format!("cannot read {}", directory.display()))?
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|path| {
            path.extension().is_some_and(|ext| {
                ext.eq_ignore_ascii_case("jpg")
                    || ext.eq_ignore_ascii_case("jpeg")
                    || ext.eq_ignore_ascii_case("png")
            })
        })
        .collect();
    found.sort();
    if found.is_empty() {
        bail!("no jpeg or png images in {}", directory.display());
    }
    Ok(found)
}
