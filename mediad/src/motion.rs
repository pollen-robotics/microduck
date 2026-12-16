//! What moved in the picture between one look and the next — for `autod`'s attention, which turns
//! the head to it (`docs/design/autonomous.md` §4 "Attention").
//!
//! Built to cost nothing beside the rest of the board's work. One brightness byte per cell of a
//! grid about [`COLUMNS`] cells across, read in place from the tee's `UYVY` frame: a few thousand
//! bytes a look, against the ball's tens of thousands.
//!
//! **A cell is its average, not a pixel.** Each is the mean of every pixel in it, built from four
//! half-cells. One pixel per cell, as this started, made a fine texture (a radiator's grille) or a
//! sharp edge (a chair leg) flip between bright and dark with sensor noise and with any shift under
//! a pixel, and the room lit up with motion while nothing moved.
//!
//! **The camera moves.** It rides on a head that drifts even at rest, so the earlier look is first
//! slid by the whole picture's own shift — the one of the ±[`SLIDE`] cells each way that matches
//! best — and the whole picture's change of brightness is taken out, so the exposure settling is
//! not motion either. The slide is whole cells, and a head settling moves the picture by less than
//! one: every edge shifts partway into the next cell, and a leg thinner than a cell can go from
//! straddling two cells to filling one. So a cell has changed only when its brightness lies more
//! than `min_change` outside the range of the earlier look's cells within one cell of it, taken at
//! every half-cell offset — an edge that slid partway is between its neighbours, a thin leg is
//! whole in one of the half-offset cells, something new is neither — or the earlier cell lies
//! outside the same range in the new look, which is what catches something that left. Changed
//! cells are grouped into regions as the ball's are. A look where more than `max_changed` of the
//! picture changed was taken on the move, or the light changed: it reports nothing, and says how
//! much.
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

/// One look's brightness, a byte per cell, and the half-cells it was built from.
#[derive(Debug, Clone)]
struct Grid {
    w: usize,
    h: usize,
    /// Pixels per cell side, even, so a cell starts on a macropixel.
    cell: usize,
    frame: [usize; 2],
    luma: Vec<u8>,
    /// Every cell at every half-cell offset, `(2w − 1) × (2h − 1)`, each the mean of four
    /// half-cells: `luma` is the ones at even offsets.
    offsets: Vec<u8>,
}

impl Grid {
    /// A `UYVY` frame, `width × height`, tightly packed: each cell the mean luma of every pixel in
    /// it. `None` for a frame too small or too short.
    fn of(data: &[u8], width: usize, height: usize) -> Option<Self> {
        let stride = width * 2;
        let cell = ((width / COLUMNS).max(2)) & !1;
        let (w, h) = (width / cell, height / cell);
        if w < 2 * SLIDE as usize + 2 || h < 2 * SLIDE as usize + 2 || data.len() < stride * height
        {
            return None;
        }
        let half = cell / 2;
        let (hw, hh) = (2 * w, 2 * h);
        let mut halves = Vec::with_capacity(hw * hh);
        let mut sums = vec![0u32; hw];
        for hy in 0..hh {
            sums.fill(0);
            for y in hy * half..(hy + 1) * half {
                // U Y0 V Y1: every pixel's luma is the second byte of its pair.
                let row = &data[y * stride..y * stride + hw * half * 2];
                for (sum, pixels) in sums.iter_mut().zip(row.chunks_exact(half * 2)) {
                    *sum += pixels
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .map(|&[_, luma]| u32::from(luma))
                        .sum::<u32>();
                }
            }
            let count = (half * half) as u32;
            halves.extend(sums.iter().map(|s| (s / count) as u16));
        }
        let (ow, oh) = (hw - 1, hh - 1);
        let mut offsets = Vec::with_capacity(ow * oh);
        for hy in 0..oh {
            for hx in 0..ow {
                let i = hy * hw + hx;
                let four = halves[i] + halves[i + 1] + halves[i + hw] + halves[i + hw + 1];
                offsets.push(((four + 2) / 4) as u8);
            }
        }
        let luma = (0..h)
            .flat_map(|y| (0..w).map(move |x| 2 * y * ow + 2 * x))
            .map(|i| offsets[i])
            .collect();
        Some(Self {
            w,
            h,
            cell,
            frame: [width, height],
            luma,
            offsets,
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
    let tolerance = i16::from(p.min_change);
    for (i, j) in overlap(now, shift) {
        // Both in the earlier look's brightness.
        let here = i16::from(now.luma[i]) - offset;
        let there = i16::from(then.luma[j]);
        let outside = |v: i16, (lo, hi): (i16, i16)| v < lo - tolerance || v > hi + tolerance;
        // New here, or gone from here.
        if outside(here, range(then, j, 0)) || outside(there, range(now, i, offset)) {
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

/// The darkest and brightest of the cells within one cell of cell `i`, at every half-cell offset —
/// 25 of them, each four half-cells — less `offset`.
fn range(g: &Grid, i: usize, offset: i16) -> (i16, i16) {
    let (x, y) = (2 * (i % g.w), 2 * (i / g.w));
    let ow = 2 * g.w - 1;
    let (mut lo, mut hi) = (u8::MAX, u8::MIN);
    for hy in y.saturating_sub(2)..=(y + 2).min(2 * g.h - 2) {
        let row = &g.offsets[hy * ow..(hy + 1) * ow];
        for &v in &row[x.saturating_sub(2)..=(x + 2).min(ow - 1)] {
            lo = lo.min(v);
            hi = hi.max(v);
        }
    }
    (i16::from(lo) - offset, i16::from(hi) - offset)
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
        camera_ms: None,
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
    watchers: tokio::sync::broadcast::Sender<std::sync::Arc<MotionSeen>>,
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
    let mut light = crate::light::Light::default();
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
            let mut seen = seen(&found, &geometry, w, h, hz, took_ms);
            seen.camera_ms = light.camera_ms(started);
            seen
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

    /// What the board's camera actually looks at: a fine grille (a radiator's, 6 px a bar), sharp
    /// dark legs, a bright window, and every pixel's own noise drawn from `seed` — shifted by
    /// `(dx, dy)` pixels, with a dark square at `(sx, sy)`, `side` across.
    fn office(dx: isize, dy: isize, seed: u64, square: Option<(usize, usize, usize)>) -> Vec<u8> {
        let mut data = vec![0u8; W * H * 2];
        let mut rng = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut noise = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng % 13) as i16 - 6
        };
        for y in 0..H {
            for x in 0..W {
                let (wx, wy) = (x as isize - dx, y as isize - dy);
                let mut l: i16 = 150;
                if (900..1150).contains(&wx) && (150..400).contains(&wy) {
                    // The grille.
                    l = if (wx / 3) % 2 == 0 { 230 } else { 60 };
                } else if (300..700).contains(&wx) && (50..250).contains(&wy) {
                    l = 245;
                } else if (400..640).contains(&wy)
                    && [120isize, 260, 410, 640, 780]
                        .iter()
                        .any(|&lx| (lx..lx + 10).contains(&wx))
                {
                    l = 25;
                }
                if let Some((sx, sy, side)) = square
                    && (sx..sx + side).contains(&x)
                    && (sy..sy + side).contains(&y)
                {
                    l = 20;
                }
                let l = (l + noise()).clamp(0, 255) as u8;
                data[y * W * 2 + x * 2 + 1] = l;
                data[y * W * 2 + x * 2] = 128;
            }
        }
        data
    }

    /// A cluttered room, nothing moving, the sensor's noise different each look: still.
    #[test]
    fn noise_on_a_cluttered_room_is_not_motion() {
        let mut m = Motion::default();
        m.look(&office(0, 0, 1, None), W, H, &p());
        for seed in 2..6 {
            let f = m.look(&office(0, 0, seed, None), W, H, &p());
            assert!(f.regions.is_empty(), "{f:?}");
        }
    }

    /// The head settling by less than a cell slides every edge and the grille partway into the
    /// next cell. That is not motion — what the robot's first test lit up all over the room.
    #[test]
    fn a_cluttered_room_sliding_under_a_cell_is_still() {
        for (dx, dy) in [(5, 0), (0, 7), (-8, 3), (11, -5), (3, 3)] {
            let mut m = Motion::default();
            m.look(&office(0, 0, 1, None), W, H, &p());
            let f = m.look(&office(dx, dy, 2, None), W, H, &p());
            assert!(f.regions.is_empty(), "slid ({dx}, {dy}): {f:?}");
        }
    }

    /// And something that moves there is still found, on the grille or off it, arriving or leaving.
    #[test]
    fn motion_in_a_cluttered_room_is_found() {
        for square in [(1000, 200, 96), (500, 450, 96)] {
            let mut m = Motion::default();
            m.look(&office(0, 0, 1, None), W, H, &p());
            let f = m.look(&office(4, 2, 2, Some(square)), W, H, &p());
            assert!(!f.regions.is_empty(), "arriving at {square:?}: {f:?}");
            let f = m.look(&office(0, 0, 3, None), W, H, &p());
            assert!(!f.regions.is_empty(), "leaving {square:?}: {f:?}");
        }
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
