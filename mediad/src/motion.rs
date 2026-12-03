//! What moved in the picture between one look and the next — for `autod`'s attention, which turns
//! the head to it (`docs/design/autonomous.md` §4 "Attention").
//!
//! Built to cost nothing beside the rest of the board's work. One brightness byte per cell of a
//! grid about [`COLUMNS`] cells across, read in place from the tee's `UYVY` frame: a few thousand
//! bytes a look, against the ball's tens of thousands.
//!
//! **The camera moves.** It rides on a head that drifts even at rest, so the earlier look is first
//! slid by the whole picture's own shift — the one of the ±[`SLIDE`] cells each way that matches
//! best — and the whole picture's change of brightness is taken out, so the exposure settling is
//! not motion either. What still differs by `min_change` is a changed cell, and changed cells are
//! grouped into regions as the ball's are. A look where more than `max_changed` of the picture
//! changed was taken on the move, or the light changed: it reports nothing, and says how much.
//! Judging whether the *robot* was still across the two looks is the subscriber's, which knows
//! the head and the legs.

use duck_ipc_proto::{MotionDetectParams, MotionSeen, Moved};

use crate::ball::{Blob, blobs};
use crate::laser::Geometry;

/// About this many cells across, whatever the resolution.
pub const COLUMNS: usize = 80;
/// The whole picture's shift is searched this many cells each way: a head drifting at rest moves
/// the picture a cell or two between looks.
pub const SLIDE: isize = 2;
/// At most this many regions are reported.
const REGIONS: usize = 3;

/// One look's brightness, a byte per cell.
#[derive(Debug, Clone)]
struct Grid {
    w: usize,
    h: usize,
    /// Pixels per cell side, even, so a cell starts on a macropixel.
    cell: usize,
    frame: [usize; 2],
    luma: Vec<u8>,
}

impl Grid {
    /// A `UYVY` frame, `width × height`, tightly packed: the first luma of each cell's top-left
    /// macropixel. `None` for a frame too small or too short.
    fn of(data: &[u8], width: usize, height: usize) -> Option<Self> {
        let stride = width * 2;
        let cell = ((width / COLUMNS).max(2)) & !1;
        let (w, h) = (width / cell, height / cell);
        if w < 2 * SLIDE as usize + 2 || h < 2 * SLIDE as usize + 2 || data.len() < stride * height
        {
            return None;
        }
        let mut luma = Vec::with_capacity(w * h);
        for cy in 0..h {
            let row = cy * cell * stride;
            for cx in 0..w {
                // U Y0 V Y1
                luma.push(data[row + cx * cell * 2 + 1]);
            }
        }
        Some(Self {
            w,
            h,
            cell,
            frame: [width, height],
            luma,
        })
    }
}

/// One look's answer, in the delivered frame's cells.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    /// The regions, biggest first, `min_cells` or more each.
    pub regions: Vec<Blob>,
    /// The picture's own shift since the last look, cells.
    pub shift: [isize; 2],
    /// The fraction of the overlap that changed.
    pub changed: f64,
    /// Pixels per cell.
    pub cell: usize,
}

/// The state a subscription keeps: the last look.
#[derive(Debug, Default)]
pub struct Motion {
    last: Option<Grid>,
}

impl Motion {
    /// Compare a `UYVY` frame with the last one looked at. The first look, and any after the
    /// resolution changed, finds nothing.
    pub fn look(
        &mut self,
        data: &[u8],
        width: usize,
        height: usize,
        p: &MotionDetectParams,
    ) -> Found {
        let Some(now) = Grid::of(data, width, height) else {
            return Found {
                regions: Vec::new(),
                shift: [0, 0],
                changed: 0.0,
                cell: 2,
            };
        };
        let found = match &self.last {
            Some(then) if then.frame == now.frame => compare(then, &now, p),
            _ => Found {
                regions: Vec::new(),
                shift: [0, 0],
                changed: 0.0,
                cell: now.cell,
            },
        };
        self.last = Some(now);
        found
    }
}

/// The cells of `now` whose shifted counterpart in `then` exists, as `(index in now, in then)`.
fn overlap(g: &Grid, [dx, dy]: [isize; 2]) -> impl Iterator<Item = (usize, usize)> + '_ {
    let s = SLIDE as usize;
    // The same inner window for every shift, so each shift is judged on the same cells.
    (s..g.h - s).flat_map(move |y| {
        (s..g.w - s).map(move |x| {
            let (tx, ty) = ((x as isize - dx) as usize, (y as isize - dy) as usize);
            (y * g.w + x, ty * g.w + tx)
        })
    })
}

fn compare(then: &Grid, now: &Grid, p: &MotionDetectParams) -> Found {
    // The picture's own shift: the slide of the earlier look that matches best, judged with each
    // slide's own change of brightness taken out — the exposure moving would otherwise hide a
    // slide as small as a cell.
    let n = overlap(now, [0, 0]).count().max(1) as i64;
    let mut best = ([0isize; 2], u64::MAX);
    for dy in -SLIDE..=SLIDE {
        for dx in -SLIDE..=SLIDE {
            let d = |(i, j): (usize, usize)| i64::from(now.luma[i]) - i64::from(then.luma[j]);
            let mean = overlap(now, [dx, dy]).map(d).sum::<i64>() / n;
            let cost: u64 = overlap(now, [dx, dy])
                .map(|ij| (d(ij) - mean).unsigned_abs())
                .sum();
            // Ties go to the smaller slide: a still picture is not called a shifted one.
            if cost < best.1
                || (cost == best.1 && dx.abs() + dy.abs() < best.0[0].abs() + best.0[1].abs())
            {
                best = ([dx, dy], cost);
            }
        }
    }
    let shift = best.0;
    // The picture's own change of brightness: the median difference, which a moving thing in a
    // corner does not drag the way it drags a mean.
    let mut diffs: Vec<i16> = overlap(now, shift)
        .map(|(i, j)| i16::from(now.luma[i]) - i16::from(then.luma[j]))
        .collect();
    let n = diffs.len();
    let mid = n / 2;
    let offset = *diffs.select_nth_unstable(mid).1;
    let mut mask = vec![false; now.w * now.h];
    let mut changed = 0usize;
    for (i, j) in overlap(now, shift) {
        let d = i16::from(now.luma[i]) - i16::from(then.luma[j]) - offset;
        if d.unsigned_abs() >= u16::from(p.min_change) {
            mask[i] = true;
            changed += 1;
        }
    }
    let changed = changed as f64 / n.max(1) as f64;
    let regions = if changed > p.max_changed {
        Vec::new()
    } else {
        blobs(&mut mask, now.w, now.h)
            .into_iter()
            .take_while(|b| b.cells >= p.min_cells)
            .take(REGIONS)
            .collect()
    };
    Found {
        regions,
        shift,
        changed,
        cell: now.cell,
    }
}

/// [`Motion::look`]'s answer, as the wire carries it.
pub fn seen(
    found: &Found,
    geometry: &Geometry,
    width: usize,
    height: usize,
    hz: f64,
    took_ms: f64,
) -> MotionSeen {
    let c = found.cell as f64;
    let moved: Vec<Moved> = found
        .regions
        .iter()
        .map(|b| {
            let (x0, y0) = (b.min[0] as f64 * c, b.min[1] as f64 * c);
            let (x1, y1) = ((b.max[0] + 1) as f64 * c, (b.max[1] + 1) as f64 * c);
            let a = geometry.upright_px(x0, y0, width, height);
            let z = geometry.upright_px(x1, y1, width, height);
            Moved {
                ray: geometry.ray((x0 + x1) / 2.0, (y0 + y1) / 2.0),
                box_px: [
                    a[0].min(z[0]),
                    a[1].min(z[1]),
                    a[0].max(z[0]),
                    a[1].max(z[1]),
                ],
                cells: b.cells,
            }
        })
        .collect();
    MotionSeen {
        seen: !moved.is_empty(),
        moved,
        shift_px: [found.shift[0] as f64 * c, found.shift[1] as f64 * c],
        changed: found.changed,
        frame: {
            let (w, h) = geometry.turn.upright(width, height);
            [w as u32, h as u32]
        },
        hz,
        took_ms,
    }
}

/// One look as a line for the subscriber.
pub fn notification(seen: &MotionSeen) -> String {
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": duck_ipc_proto::method::MEDIA_MOVED,
        "params": seen,
    })
    .to_string()
}

/// The local subscription: answer, then one [`duck_ipc_proto::method::MEDIA_MOVED`] per look
/// until the subscriber hangs up.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub async fn serve<R>(
    reader: R,
    write: tokio::net::unix::OwnedWriteHalf,
    frames: crate::pipeline::Frames,
    geometry: Geometry,
    params: MotionDetectParams,
) -> anyhow::Result<()>
where
    R: tokio::io::AsyncRead + Unpin,
{
    tracing::info!(?params, "motion: looking");
    let looks = crate::laser::Looks {
        name: "motion",
        search_hz: params.search_hz,
        track_hz: params.track_hz,
        seen: |s: &MotionSeen| s.seen,
        notification,
    };
    let mut motion = Motion::default();
    // Nobody else watches motion: the console has no overlay for it.
    let watchers = tokio::sync::broadcast::channel(1).0;
    crate::laser::serve_looks(
        reader,
        write,
        frames,
        looks,
        watchers,
        move |data, w, h, hz| {
            let started = std::time::Instant::now();
            let found = motion.look(data, w, h, &params);
            let took_ms = started.elapsed().as_secs_f64() * 1e3;
            seen(&found, &geometry, w, h, hz, took_ms)
        },
    )
    .await
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 1280;
    const H: usize = 720;

    /// A textured room — brightness varying smoothly across it, so a slide is visible — with a
    /// dark square at `(sx, sy)` pixels, `side` across, all of it shifted by `(dx, dy)` pixels and
    /// brightened by `lift`.
    fn room(dx: isize, dy: isize, lift: i16, square: Option<(usize, usize, usize)>) -> Vec<u8> {
        let mut data = vec![0u8; W * H * 2];
        for y in 0..H {
            for m in 0..W / 2 {
                let x = m * 2;
                let (wx, wy) = (x as isize - dx, y as isize - dy);
                let base =
                    110.0 + 50.0 * (wx as f64 / 97.0).sin() + 40.0 * (wy as f64 / 61.0).cos();
                let mut l = base as i16 + lift;
                if let Some((sx, sy, side)) = square
                    && (sx..sx + side).contains(&x)
                    && (sy..sy + side).contains(&y)
                {
                    l = 20;
                }
                let l = l.clamp(0, 255) as u8;
                let i = y * W * 2 + m * 4;
                data[i..i + 4].copy_from_slice(&[128, l, 128, l]);
            }
        }
        data
    }

    fn p() -> MotionDetectParams {
        MotionDetectParams::default()
    }

    /// Nothing moved, nothing found — the first look included.
    #[test]
    fn a_still_room_is_still() {
        let mut m = Motion::default();
        assert!(m.look(&room(0, 0, 0, None), W, H, &p()).regions.is_empty());
        let f = m.look(&room(0, 0, 0, None), W, H, &p());
        assert!(f.regions.is_empty());
        assert_eq!(f.shift, [0, 0]);
    }

    /// Something that appears is found where it appeared.
    #[test]
    fn something_that_moves_is_found_where_it_is() {
        let mut m = Motion::default();
        m.look(&room(0, 0, 0, None), W, H, &p());
        let f = m.look(&room(0, 0, 0, Some((900, 200, 120))), W, H, &p());
        let b = f.regions.first().expect("a region");
        let c = f.cell as f64;
        let centre = [
            (b.min[0] + b.max[0] + 1) as f64 * c / 2.0,
            (b.min[1] + b.max[1] + 1) as f64 * c / 2.0,
        ];
        assert!((centre[0] - 960.0).abs() < 2.0 * c, "{centre:?}");
        assert!((centre[1] - 260.0).abs() < 2.0 * c, "{centre:?}");
    }

    /// The head drifting a cell and the exposure settling are not motion: the slide and the
    /// lift are taken out.
    #[test]
    fn the_camera_drifting_and_the_light_settling_are_not_motion() {
        let mut m = Motion::default();
        m.look(&room(0, 0, 0, None), W, H, &p());
        let cell = (W / COLUMNS) as isize;
        let f = m.look(&room(cell, -cell, 12, None), W, H, &p());
        assert_eq!(f.shift, [1, -1]);
        assert!(f.regions.is_empty(), "{f:?}");
    }

    /// And something moving while the camera drifts is still found.
    #[test]
    fn motion_is_found_through_a_drift() {
        let mut m = Motion::default();
        m.look(&room(0, 0, 0, None), W, H, &p());
        let cell = (W / COLUMNS) as isize;
        let f = m.look(&room(cell, 0, 0, Some((300, 400, 128))), W, H, &p());
        assert_eq!(f.shift, [1, 0]);
        assert!(!f.regions.is_empty());
    }

    /// The camera swinging past is too much change to call any of it motion.
    #[test]
    fn a_swinging_camera_reports_nothing() {
        let mut m = Motion::default();
        m.look(&room(0, 0, 0, None), W, H, &p());
        let f = m.look(&room(200, 0, 0, None), W, H, &p());
        assert!(f.changed > p().max_changed, "{f:?}");
        assert!(f.regions.is_empty());
    }

    /// What a 720p look costs. A measurement, not a check — instrumented and debug builds are
    /// many times slower — so run by hand, in release, on the machine in question:
    /// `cargo test --release -p mediad --lib a_look_is_cheap -- --ignored --nocapture`.
    #[test]
    #[ignore = "a measurement: run in release, by hand"]
    fn a_look_is_cheap() {
        let mut m = Motion::default();
        let (a, b) = (room(0, 0, 0, None), room(0, 0, 0, Some((600, 300, 100))));
        m.look(&a, W, H, &p());
        let started = std::time::Instant::now();
        for k in 0..100 {
            m.look(if k % 2 == 0 { &b } else { &a }, W, H, &p());
        }
        let per = started.elapsed().as_secs_f64() * 1e3 / 100.0;
        eprintln!("{per:.3} ms a look");
    }
}
