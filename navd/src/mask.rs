//! A floor look's run-length mask, back to one flag per pixel.

/// Decode [`duck_ipc_proto::FloorSeen::runs`] into a row-major mask, `true` = walkable — Navette's
/// "floor". Runs alternate starting with *not* walkable. A mask whose runs do not add up to its
/// size is refused rather than padded: a short mask shifted by a row puts every obstacle at the
/// wrong range, and a scan built on it would be believed.
pub fn decode(width: u32, height: u32, runs: &[u32]) -> Result<Vec<bool>, String> {
    let n = width as usize * height as usize;
    if n == 0 {
        return Err("an empty mask".to_owned());
    }
    let total: u64 = runs.iter().map(|&r| u64::from(r)).sum();
    if total != n as u64 {
        return Err(format!(
            "a {width}×{height} mask whose runs add up to {total} pixels"
        ));
    }
    let mut mask = Vec::with_capacity(n);
    let mut walkable = false;
    for &run in runs {
        mask.resize(mask.len() + run as usize, walkable);
        walkable = !walkable;
    }
    Ok(mask)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The first run is not walkable, and a zero-length first run is how a mask starting on floor
    /// says so.
    #[test]
    fn runs_alternate_from_not_walkable() {
        assert_eq!(
            decode(3, 2, &[2, 3, 1]).unwrap(),
            vec![false, false, true, true, true, false]
        );
        assert_eq!(decode(2, 1, &[0, 2]).unwrap(), vec![true, true]);
    }

    #[test]
    fn a_mask_that_does_not_add_up_is_refused() {
        assert!(decode(3, 2, &[2, 3]).is_err());
        assert!(decode(3, 2, &[2, 3, 2]).is_err());
        assert!(decode(0, 2, &[]).is_err());
    }
}
