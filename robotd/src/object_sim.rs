//! The estimator against a camera that is not the one it believes in: the error map.
//!
//! No renderer and no network. An object of a known shape is put at a known place on the floor,
//! its surface is projected through the head FK and the production camera model (the beta
//! family solve, distortion and all) to the box a perfect detector would draw, the box is spoilt
//! the way a real one is, and what goes to the estimator is exactly what `mediad` would send: the
//! box, and its centre turned back into a ray by `mediad`'s own eight rounds of undistortion.
//!
//!   cargo test -p robotd object_error_map -- --nocapture
//!
//! prints the table `docs/design/object-position.md` quotes. The assertions under it pin the
//! figures that page argues from, so a change that moves them fails here rather than in the doc.
//!
//! **What this does not cover** is in that page too, and it is most of what can go wrong on a
//! robot: the real detector's boxes, the real unit's camera against the family solve, backlash
//! in the neck, the beak in the way, motion blur.

use super::synth::{Rng, Shape, Spoil, look, ray_to};
use super::tests::looking_at;
use super::*;

/// Which way the head is pointed for a look.
#[derive(Clone, Copy, PartialEq)]
enum Gaze {
    /// At the object, to within the 3 cm a tracker chasing its own estimate is good for.
    Track,
    /// Head mode `down`: the floor 10 cm ahead, whatever is there.
    Down,
    /// Head mode `track` before anything is seen: the floor 35 cm ahead.
    Search,
}

fn pose_for(gaze: Gaze, at: [f64; 2], spoil: Spoil, rng: &mut Rng) -> Pose {
    let fk = HeadFk::alpha();
    let height = Model::alpha().trunk_height_m() + spoil.height_m;
    let aim = match gaze {
        Gaze::Track => [at[0] + 0.03 * rng.unit(), at[1] + 0.03 * rng.unit()],
        Gaze::Down => [0.10, 0.0],
        Gaze::Search => [0.35, 0.0],
    };
    Pose {
        head: fk.look_at([aim[0], aim[1], -height], 0.0).joints,
        odom: [0.0, 0.0, height],
        ..looking_at(0.1)
    }
}

/// Errors over one cell of the table, metres.
#[derive(Default, Clone, Copy)]
struct Cell {
    n: u32,
    sum: f64,
    worst: f64,
    /// Looks the picture cut, and places not seen at all.
    clipped: u32,
    unseen: u32,
    tried: u32,
}

impl Cell {
    fn add(&mut self, error: f64) {
        self.n += 1;
        self.sum += error;
        self.worst = self.worst.max(error);
    }

    fn mean(&self) -> f64 {
        if self.n == 0 {
            f64::NAN
        } else {
            self.sum / f64::from(self.n)
        }
    }

    fn cm(&self) -> String {
        if self.n == 0 {
            "      —     ".to_owned()
        } else {
            format!("{:4.1} / {:4.1} ", self.mean() * 100.0, self.worst * 100.0)
        }
    }
}

/// The distance bands, by how far ahead of the trunk the object is, metres.
const BANDS: [(&str, [f64; 2]); 4] = [
    ("7–13 cm", [0.07, 0.13]),
    ("13–25 cm", [0.13, 0.25]),
    ("25–40 cm", [0.25, 0.40]),
    ("40–60 cm", [0.40, 0.60]),
];

const SHAPES: [Shape; 6] = [
    Shape::Cap,
    Shape::Cube,
    Shape::Pen(0.0),
    Shape::Pen(std::f64::consts::FRAC_PI_4),
    Shape::Pen(std::f64::consts::FRAC_PI_2),
    Shape::Pen(3.0 * std::f64::consts::FRAC_PI_4),
];

/// What is made of one box: [`measure`] as it is (the top and bottom edges), [`measure`] as an
/// older `mediad` gets it (the centre, at half the height), or the bottom edge on the floor.
#[derive(Clone, Copy, PartialEq)]
enum Point {
    Edges,
    Centre,
    Bottom,
}

/// One row: every place of the grid, every shape, `draws` looks of each, by band.
///
/// The estimator is given the pose odometry believes in, and — `corrected` — the mount error as
/// its `[object]` correction or not. `grasp_only` keeps to the grasp's own sideways range.
fn row(
    gaze: Gaze,
    shapes: &[Shape],
    spoil: Spoil,
    point: Point,
    corrected: bool,
    grasp_only: bool,
) -> [Cell; 4] {
    let k = CameraIntrinsics::beta();
    let fk = HeadFk::alpha();
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let mut params = ObjectParams::default();
    if corrected {
        params.camera_yaw_deg = spoil.yaw_deg;
        params.camera_pitch_deg = spoil.pitch_deg;
    }
    let draws = if spoil.jitter_px > 0.0 || spoil.loose > 0.0 || gaze == Gaze::Track {
        3
    } else {
        1
    };
    let mut cells = [Cell::default(); 4];
    // Every centimetre where the grasp happens, every four beyond; every two centimetres
    // sideways inside the grasp's range, every four over the whole ±20.
    let ahead = (0..=6)
        .map(|i| 0.07 + 0.01 * f64::from(i))
        .chain((0..=11).map(|i| 0.16 + 0.04 * f64::from(i)));
    for x in ahead {
        for yi in -10..=10 {
            let y = 0.02 * f64::from(yi);
            if grasp_only && !(GRASP_Y[0] - 1e-9..=GRASP_Y[1] + 1e-9).contains(&y) {
                continue;
            }
            if !grasp_only && yi % 2 != 0 {
                continue;
            }
            let Some(band) = BANDS.iter().position(|(_, [_, to])| x <= to + 1e-9) else {
                continue;
            };
            for shape in shapes {
                for _ in 0..draws {
                    let cell = &mut cells[band];
                    cell.tried += 1;
                    let pose = pose_for(gaze, [x, y], spoil, &mut rng);
                    let Some(seen) = look(&k, *shape, [x, y], &pose, spoil, &mut rng) else {
                        cell.unseen += 1;
                        continue;
                    };
                    // What odometry believes: the trunk at its nominal height.
                    let believed = Pose {
                        odom: [0.0, 0.0, Model::alpha().trunk_height_m()],
                        ..pose
                    };
                    let at = match point {
                        Point::Edges => measure(&fk, &seen, [1280, 720], &believed, 0.0, &params)
                            .map(|m| (m.at, m.clipped)),
                        Point::Centre => {
                            let seen = proto::SeenObject {
                                edge_rays: None,
                                ..seen.clone()
                            };
                            measure(&fk, &seen, [1280, 720], &believed, 0.0, &params)
                                .map(|m| (m.at, m.clipped))
                        }
                        Point::Bottom => correct(seen.foot_ray, 0.0, 0.0)
                            .and_then(|ray| project(&fk, ray, &believed, 0.0, 1.0))
                            .map(|at| (at, seen.clipped)),
                    };
                    match at {
                        Some((_, true)) => cell.clipped += 1,
                        Some((at, false)) => cell.add((at[0] - x).hypot(at[1] - y)),
                        None => cell.unseen += 1,
                    }
                }
            }
        }
    }
    cells
}

fn print(label: &str, cells: &[Cell; 4]) {
    let line: String = cells.iter().map(Cell::cm).collect::<Vec<_>>().join(" │ ");
    println!("{label:<44} │ {line}");
}

/// **The error map.** Mean / worst error of one look, centimetres, by how far ahead the object
/// is — and the bounds the design page argues from.
#[test]
fn object_error_map() {
    let all = &SHAPES[..];
    let compact = &SHAPES[..2];
    let pens = &SHAPES[2..];
    let none = Spoil::default();
    let jitter = Spoil {
        jitter_px: 3.0,
        ..none
    };
    let real = Spoil {
        jitter_px: 3.0,
        loose: 0.2,
        ..none
    };
    let yaw = |deg: f64| Spoil {
        yaw_deg: deg,
        ..real
    };

    println!();
    println!("one look, mean / worst error in cm, by distance ahead of the trunk; ±20 cm sideways");
    let header: String = BANDS
        .iter()
        .map(|(name, _)| format!("{name:^12}"))
        .collect::<Vec<_>>()
        .join(" │ ");
    println!("{:<44} │ {header}", "head on the object (track)");
    let perfect = row(Gaze::Track, all, none, Point::Edges, false, false);
    print("perfect box, all shapes", &perfect);
    print(
        "  compact (cap, cube)",
        &row(Gaze::Track, compact, none, Point::Edges, false, false),
    );
    print(
        "  pen, four angles",
        &row(Gaze::Track, pens, none, Point::Edges, false, false),
    );
    let centre = row(Gaze::Track, all, none, Point::Centre, false, false);
    print("  the same, centre of the box instead", &centre);
    print(
        "  pen, centre of the box",
        &row(Gaze::Track, pens, none, Point::Centre, false, false),
    );
    let bottom = row(Gaze::Track, all, none, Point::Bottom, false, false);
    print("  the same, bottom of the box instead", &bottom);
    print(
        "  pen, bottom of the box",
        &row(Gaze::Track, pens, none, Point::Bottom, false, false),
    );
    print(
        "box edges ±3 px",
        &row(Gaze::Track, all, jitter, Point::Edges, false, false),
    );
    let noisy = row(Gaze::Track, all, real, Point::Edges, false, false);
    print("box edges ±3 px and up to 20 % loose", &noisy);
    let yaw3 = row(Gaze::Track, all, yaw(3.0), Point::Edges, false, false);
    let yaw6 = row(Gaze::Track, all, yaw(6.0), Point::Edges, false, false);
    print("  + camera yaw 3°, not corrected", &yaw3);
    print("  + camera yaw 6°, not corrected", &yaw6);
    let fixed = row(Gaze::Track, all, yaw(6.0), Point::Edges, true, false);
    print("  + camera yaw 6°, corrected in [object]", &fixed);
    print(
        "  + camera pitch 2°, not corrected",
        &row(
            Gaze::Track,
            all,
            Spoil {
                pitch_deg: 2.0,
                ..real
            },
            Point::Edges,
            false,
            false,
        ),
    );
    print(
        "  + trunk 5 mm higher than odometry says",
        &row(
            Gaze::Track,
            all,
            Spoil {
                height_m: 0.005,
                ..real
            },
            Point::Edges,
            false,
            false,
        ),
    );
    println!("{:<44} │", "head fixed");
    let down = row(Gaze::Down, all, real, Point::Edges, false, false);
    print("down (floor 10 cm ahead), ±3 px, 20 % loose", &down);
    print(
        "search (floor 35 cm ahead), same",
        &row(Gaze::Search, all, real, Point::Edges, false, false),
    );
    println!("{:<44} │", "inside the grasp's sideways range only");
    let grasp = row(Gaze::Track, all, real, Point::Edges, false, true);
    let grasp6 = row(Gaze::Track, all, yaw(6.0), Point::Edges, false, true);
    let grasp_down = row(Gaze::Down, all, real, Point::Edges, false, true);
    let grasp_down6 = row(Gaze::Down, all, yaw(6.0), Point::Edges, false, true);
    print("track, ±3 px, 20 % loose", &grasp);
    print("track, + camera yaw 6°", &grasp6);
    print("down, ±3 px, 20 % loose", &grasp_down);
    print("down, + camera yaw 6°", &grasp_down6);
    println!();
    for (name, cells) in [
        ("track", &noisy),
        ("down", &down),
        ("down, grasp range", &grasp_down),
    ] {
        let seen: Vec<String> = cells
            .iter()
            .map(|c| {
                format!(
                    "{:3.0} % cut, {:3.0} % unseen",
                    100.0 * f64::from(c.clipped) / f64::from(c.tried.max(1)),
                    100.0 * f64::from(c.unseen) / f64::from(c.tried.max(1)),
                )
            })
            .collect();
        println!("{name}: {}", seen.join(" │ "));
    }

    // Where the beak is in the picture, and how much of the picture the lens model covers.
    let k = CameraIntrinsics::beta();
    let model = Model::alpha();
    let limit = k.invertible_radius();
    println!(
        "lens model invertible to {:.0}° off axis: {:.0} px from the centre, of 640 to the side",
        limit.atan().to_degrees(),
        (k.pixel_of([0.98 * limit, 0.0])[0] - k.cx) / 0.98
    );
    if let Some(tip) = model.site("mouth_tip") {
        let pose = looking_at(0.10);
        let mut angles = vec![0.0; model.num_joints()];
        for (name, angle) in ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
            .into_iter()
            .zip(pose.head)
        {
            angles[model.joint_index(name).unwrap()] = angle;
        }
        let tip = model.site_pose(tip, &angles).pos;
        let world = [tip[0], tip[1], tip[2] + pose.odom[2]];
        let ray = ray_to(&pose, world);
        let px = k.pixel_of(ray);
        println!(
            "beak tip, head down: {:.0},{:.0} px of 1280×720; {:.1} cm ahead of the trunk, {:.1} cm above the floor",
            px[0],
            px[1],
            world[0] * 100.0,
            world[2] * 100.0
        );
    }
    println!();

    // ── What the design page argues from ─────────────────────────────────────────────────────
    // A perfect box is the object to half a centimetre when it is compact, and to a centimetre
    // and a half when it is a pen at an angle — whose ends the box's corners only bracket.
    let compact_perfect = row(Gaze::Track, compact, none, Point::Edges, false, false);
    assert!(
        compact_perfect[0].worst < 0.008,
        "{}",
        compact_perfect[0].worst
    );
    assert!(perfect[0].worst < 0.015, "{}", perfect[0].worst);
    // The edges beat the centre, and the bottom of the box is not the object at all.
    assert!(centre[0].mean() > 1.2 * perfect[0].mean());
    assert!(bottom[0].mean() > 4.0 * perfect[0].mean());
    // A realistic box costs millimetres at grasp range on average, two centimetres at worst.
    assert!(grasp[0].mean() < 0.006, "{}", grasp[0].mean());
    assert!(grasp[0].worst < 0.025, "{}", grasp[0].worst);
    // Six degrees of camera yaw is the whole budget by itself; three is half of it.
    assert!(
        (0.015..0.03).contains(&grasp6[0].mean()),
        "{}",
        grasp6[0].mean()
    );
    assert!(yaw3[0].mean() < 0.6 * yaw6[0].mean());
    // The correction takes it out.
    assert!((fixed[0].mean() - noisy[0].mean()).abs() < 0.001);
    // And a mount error grows with range, which is why the looks taken close in count most.
    assert!(yaw6[3].mean() > 1.5 * yaw6[0].mean());
}

/// **A stream of spoilt looks, through the filter.** Eight looks of a cap from where the grasp
/// starts, each with its own box error: the estimate is nearer than the looks are on average.
#[test]
fn the_filter_beats_one_look_on_box_noise() {
    let k = CameraIntrinsics::beta();
    let fk = HeadFk::alpha();
    let mut rng = Rng(0x1234_5678_9ABC_DEF1);
    let spoil = Spoil {
        jitter_px: 3.0,
        loose: 0.2,
        ..Default::default()
    };
    let (mut single, mut filtered, mut n) = (0.0, 0.0, 0);
    for xi in 0..=6 {
        for yi in -3..=2 {
            let at = [0.07 + 0.01 * f64::from(xi), 0.02 * f64::from(yi)];
            // No latency: each look here is of the pose it is ticked with.
            let mut o = Object::new(
                ObjectParams {
                    latency_ms: 0,
                    ..Default::default()
                },
                None,
            );
            let mut t = Instant::now();
            o.ask(None, HeadMode::Off, None, t);
            let mut last = None;
            for seq in 1..=8u64 {
                let pose = pose_for(Gaze::Track, at, spoil, &mut rng);
                let Some(seen) = look(&k, Shape::Cap, at, &pose, spoil, &mut rng) else {
                    continue;
                };
                if let Some(m) = measure(
                    &fk,
                    &seen,
                    [1280, 720],
                    &pose,
                    0.0,
                    &ObjectParams::default(),
                ) {
                    single += (m.at[0] - at[0]).hypot(m.at[1] - at[1]);
                    n += 1;
                }
                o.shared.latest.store(Some(Arc::new(Sighting {
                    seen: proto::ObjectsSeen {
                        objects: vec![seen],
                        frame: [1280, 720],
                        ..Default::default()
                    },
                    at: t,
                    seq,
                })));
                last = o
                    .tick(&pose, &[0.0; 15], 0.0, t)
                    .and_then(|d| d.state.target_m);
                t += Duration::from_millis(125);
            }
            let target = last.expect("a cap in the grasp range is seen");
            filtered += (target[0] - at[0]).hypot(target[1] - at[1]);
        }
    }
    let (single, filtered) = (single / f64::from(n), filtered / 42.0);
    println!(
        "cap in the grasp range: one look {:.2} mm, eight looks filtered {:.2} mm",
        single * 1e3,
        filtered * 1e3
    );
    assert!(filtered < single, "{filtered} vs {single}");
    assert!(filtered < 0.004, "{filtered}");
}
