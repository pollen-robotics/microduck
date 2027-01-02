//! Cliff detection for MicroDuck.
//!
//! Geometric detection of floor discontinuities
//! using gravity-levelled 3D ToF measurements.

use kinematics::tof::{FOV_DEG, Zone, level_from_gravity};

/// Minimum downward deviation from the reference floor plane (metres).
pub const MIN_POINT_ERROR_M: f64 = 0.100;

/// Maximum horizontal distance to check for cliffs (metres).
pub const MAX_CLIFF_RANGE_M: f64 = 1.20;

/// Lowest row index allowed for establishing the standing floor reference.
const MIN_REF_ROW: usize = 4;

/// Maximum allowed deviation of the IMU gravity vector magnitude from 1 g
/// before skipping cliff checks due to dynamic impacts/bounces.
const MAX_GRAVITY_DEV: f64 = 0.15;

/// Result of a geometric cliff detection.
#[derive(Debug, Clone, Copy)]
pub struct CliffDetection {
    /// Maximum measured deviation from the reference plane.
    pub point_error_m: f64,

    /// Number of suspicious columns.
    pub confirmed_columns: usize,

    /// Estimated horizontal distance to the discontinuity.
    pub distance_m: f64,

    /// Lateral offset of the cliff in the body frame (+y = left, -y = right).
    pub lateral_offset_m: f64,
}

/// A horizontal reference plane at `z_m` in a gravity-levelled frame.
#[derive(Debug, Clone, Copy)]
pub struct ReferencePlane {
    pub z_m: f64,
}

/// Signed vertical distance of a 3D point from the horizontal reference plane.
///
/// Negative values indicate points below the floor plane.
pub fn signed_point_error(plane: &ReferencePlane, point: [f64; 3]) -> f64 {
    point[2] - plane.z_m
}

/// Detect spatially adjacent suspicious ToF fields.
///
/// Two fields must:
/// - be in adjacent columns,
/// - be in the same or neighbouring rows,
/// - have a negative point error exceeding the threshold.
pub fn detect_spatial_cliff_neighbors(errors: &[Option<f64>; 64]) -> bool {
    const ROWS: usize = 8;
    const COLS: usize = 8;

    let suspicious = |row: usize, col: usize| -> bool {
        let index = row * COLS + col;
        errors[index].is_some_and(|error| error.is_finite() && error < -MIN_POINT_ERROR_M)
    };

    for row in 0..ROWS {
        for col in 0..(COLS - 1) {
            if !suspicious(row, col) {
                continue;
            }
            if suspicious(row, col + 1) {
                return true;
            }
            if row > 0 && suspicious(row - 1, col + 1) {
                return true;
            }
            if row + 1 < ROWS && suspicious(row + 1, col + 1) {
                return true;
            }
        }
    }

    false
}

/// Convert reprojected ToF zones into gravity-levelled 3D points.
///
/// Floor and Hit zones provide usable points.
/// Empty and TooClose zones remain None.
pub fn zones_to_level_points(zones: &[Zone; 64], gravity: [f64; 3]) -> [Option<[f64; 3]>; 64] {
    let mut points = [None; 64];

    let gravity_norm = gravity.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !gravity_norm.is_finite() || (gravity_norm - 1.0).abs() > MAX_GRAVITY_DEV {
        return points;
    }

    let level = level_from_gravity(gravity);

    for (i, zone) in zones.iter().enumerate() {
        let point = match zone {
            Zone::Floor { point } => Some(*point),
            Zone::Hit { point, .. } => Some(*point),
            Zone::Empty | Zone::TooClose => None,
        };

        if let Some(p) = point {
            let rotated = level.rotate(p);
            if rotated.iter().all(|v| v.is_finite()) {
                points[i] = Some(rotated);
            }
        }
    }

    points
}

/// High-level cliff detection from a reprojected ToF frame.
pub fn detect_cliff_from_zones(zones: &[Zone; 64], gravity: [f64; 3]) -> Option<CliffDetection> {
    let points = zones_to_level_points(zones, gravity);

    // 1. Collect floor heights from the closest rows (row 4..8) and deep hits across all rows
    let mut floor_zs = Vec::with_capacity(32);
    let mut has_near_floor = [false; 8];
    let mut has_deeper_floor = [false; 8];
    let mut deep_hits = 0usize;

    for row in 0..8 {
        for col in 0..8 {
            let idx = row * 8 + col;
            match zones[idx] {
                Zone::Floor { .. } if row >= MIN_REF_ROW => {
                    if let Some(p) = points[idx]
                        && p[0].hypot(p[1]) <= MAX_CLIFF_RANGE_M
                    {
                        floor_zs.push(p[2]);
                        has_near_floor[col] = true;
                        if row == 7 {
                            has_deeper_floor[col] = true;
                        }
                    }
                }
                Zone::Hit { .. } => {
                    if let Some(p) = points[idx]
                        && p[0].hypot(p[1]) <= MAX_CLIFF_RANGE_M
                        && p[2] < -(MIN_POINT_ERROR_M + 0.15)
                    {
                        deep_hits += 1;
                    }
                }
                _ => {}
            }
        }
    }

    // Use the upper quartile (75th percentile) as reference floor height so a cliff
    // entering the lower rows does not pull the reference plane down.
    // Only fall back to nominal ground height (-0.22 m below trunk) when actual deep hits
    // are measured within MAX_CLIFF_RANGE_M, never on empty NO_TARGET frames.
    let plane = if floor_zs.len() >= 2 {
        floor_zs.sort_by(f64::total_cmp);
        let ref_idx = (floor_zs.len() * 3) / 4;
        ReferencePlane {
            z_m: floor_zs[ref_idx],
        }
    } else if gravity[2] < -0.85 && deep_hits >= 2 {
        ReferencePlane { z_m: -0.22 }
    } else {
        return None;
    };

    // 2. Compute signed errors for visible points AND check for sudden Zone::Empty drops.
    // Ignore Zone::Empty in row 6 if row 7 directly underneath still sees valid floor
    // (typical dark-carpet photon dropout at flatter angles).
    let mut errors = [None; 64];
    for (i, point) in points.iter().enumerate() {
        let row = i / 8;
        let col = i % 8;

        if let Some(p) = point {
            if p[0].hypot(p[1]) <= MAX_CLIFF_RANGE_M {
                errors[i] = Some(signed_point_error(&plane, *p));
            }
        } else if matches!(zones[i], Zone::Empty)
            && row == 6
            && has_near_floor[col]
            && !has_deeper_floor[col]
            && (0..8).any(|c| matches!(zones[row * 8 + c], Zone::Floor { .. }))
        {
            errors[i] = Some(-(MIN_POINT_ERROR_M + 0.05));
        }
    }

    // 3. Check spatial neighbourhood for negative elevation drops.
    if !detect_spatial_cliff_neighbors(&errors) {
        return None;
    }

    // 4. Compute max drop error, confirmed columns, horizontal distance, and lateral offset.
    let mut max_error = 0.0_f64;
    let mut min_distance = f64::INFINITY;
    let mut suspicious_cols = [false; 8];
    let mut lateral_sum = 0.0_f64;
    let mut lateral_count = 0usize;
    let zone_step_rad = (FOV_DEG / 8.0).to_radians();

    for (i, err_opt) in errors.iter().enumerate() {
        if let Some(err) = err_opt
            && err.is_finite()
            && *err < -MIN_POINT_ERROR_M
        {
            let col = i % 8;
            max_error = max_error.max(-err);
            suspicious_cols[col] = true;

            if let Some(p) = points[i] {
                min_distance = min_distance.min(p[0].hypot(p[1]));
                lateral_sum += p[1];
                lateral_count += 1;
            } else {
                // Estimate lateral offset from beam azimuth (+y = left, -y = right) at 0.50 m.
                let az = (3.5 - col as f64) * zone_step_rad;
                lateral_sum += 0.50 * az.tan();
                lateral_count += 1;
            }
        }
    }

    let distance_m = if min_distance.is_finite() {
        min_distance
    } else {
        0.50
    };

    let lateral_offset_m = if lateral_count > 0 {
        lateral_sum / lateral_count as f64
    } else {
        0.0
    };

    Some(CliffDetection {
        point_error_m: max_error,
        confirmed_columns: suspicious_cols.iter().filter(|&&c| c).count(),
        distance_m,
        lateral_offset_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_floor_zones() -> [Zone; 64] {
        let mut zones = [Zone::Empty; 64];
        for row in 0..8 {
            let x = 1.00 - (row as f64) * 0.10;
            for col in 0..8 {
                let y = (3.5 - col as f64) * 0.05;
                zones[row * 8 + col] = Zone::Floor {
                    point: [x, y, -0.22],
                };
            }
        }
        zones
    }

    #[test]
    fn flat_floor_triggers_no_cliff() {
        let zones = flat_floor_zones();
        assert!(detect_cliff_from_zones(&zones, [0.0, 0.0, -1.0]).is_none());
    }

    #[test]
    fn drop_ahead_triggers_cliff_with_distance() {
        let mut zones = flat_floor_zones();
        for row in 0..=4 {
            let x = 1.00 - (row as f64) * 0.10;
            for col in 0..8 {
                let y = (3.5 - col as f64) * 0.05;
                zones[row * 8 + col] = Zone::Hit {
                    point: [x, y, -0.47],
                    range: x,
                    height: -0.25,
                };
            }
        }
        let res = detect_cliff_from_zones(&zones, [0.0, 0.0, -1.0]).expect("cliff expected");
        assert!(res.point_error_m > 0.20);
        assert!(res.confirmed_columns >= 2);
        assert!((res.distance_m - 0.60).abs() < 0.05);
        assert!(res.lateral_offset_m.abs() < 0.02);
    }

    #[test]
    fn cliff_on_right_side_reports_negative_lateral_offset() {
        let mut zones = flat_floor_zones();
        for col in 5..8 {
            zones[6 * 8 + col] = Zone::Empty;
            zones[7 * 8 + col] = Zone::Empty;
        }
        let res = detect_cliff_from_zones(&zones, [0.0, 0.0, -1.0]).expect("right cliff expected");
        assert!(
            res.lateral_offset_m < 0.0,
            "expected negative y, got {}",
            res.lateral_offset_m
        );
    }

    #[test]
    fn dark_carpet_dropout_in_row6_ignored_when_row7_sees_floor() {
        let mut zones = flat_floor_zones();
        for col in 2..6 {
            zones[6 * 8 + col] = Zone::Empty;
        }
        assert!(
            detect_cliff_from_zones(&zones, [0.0, 0.0, -1.0]).is_none(),
            "row 7 still sees floor directly below, so row 6 Empty is a dark-surface dropout"
        );
    }

    #[test]
    fn dynamic_imu_spike_pauses_cliff_detection() {
        let mut zones = flat_floor_zones();
        for row in 0..=4 {
            let x = 1.00 - (row as f64) * 0.10;
            for col in 0..8 {
                let y = (3.5 - col as f64) * 0.05;
                zones[row * 8 + col] = Zone::Hit {
                    point: [x, y, -0.47],
                    range: x,
                    height: -0.25,
                };
            }
        }
        // 1.3 g vertical impact spike should suppress false positives
        assert!(detect_cliff_from_zones(&zones, [0.0, 0.0, -1.30]).is_none());
    }
}
