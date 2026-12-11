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

use super::tests::{looking_at, ray_to};
use super::*;

const FRAME: [f64; 2] = [1280.0, 720.0];

/// `mediad::laser::Geometry::ray`, for an upright camera: a pixel back to a direction by the
/// same eight rounds of fixed-point undistortion.
fn ray_of(k: &CameraIntrinsics, [u, v]: [f64; 2]) -> [f64; 2] {
    let (xd, yd) = ((u - k.cx) / k.fx, (v - k.cy) / k.fy);
    let d = &k.distortion;
    let (k1, k2, p1, p2, k3) = (d[0], d[1], d[2], d[3], d[4]);
    let (mut x, mut y) = (xd, yd);
    for _ in 0..8 {
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (xd - dx) / radial;
        y = (yd - dy) / radial;
    }
    [x, y]
}

/// A small deterministic generator: the table must be the same on every machine.
struct Rng(u64);

impl Rng {
    /// Uniform in `-1..1`.
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
}

#[derive(Clone, Copy)]
enum Shape {
    /// A bottle cap: a 3 cm disc, 1.2 cm tall.
    Cap,
    /// A 2.5 cm cube.
    Cube,
    /// A pen lying on the floor, 14 cm by 1 cm, at this angle to the robot's heading, radians.
    Pen(f64),
}

impl Shape {
    /// Points of its surface, with its footprint centred on `at`.
    fn surface(self, at: [f64; 2]) -> Vec<[f64; 3]> {
        let mut points = Vec::new();
        match self {
            Shape::Cap => {
                for i in 0..24 {
                    let a = f64::from(i) * std::f64::consts::TAU / 24.0;
                    for z in [0.0, 0.012] {
                        points.push([at[0] + 0.015 * a.cos(), at[1] + 0.015 * a.sin(), z]);
                    }
                }
            }
            Shape::Cube => {
                for dx in [-0.0125, 0.0125] {
                    for dy in [-0.0125, 0.0125] {
                        for z in [0.0, 0.025] {
                            points.push([at[0] + dx, at[1] + dy, z]);
                        }
                    }
                }
            }
            Shape::Pen(angle) => {
                let (s, c) = angle.sin_cos();
                for i in 0..=14 {
                    let along = -0.07 + 0.01 * f64::from(i);
                    for j in 0..8 {
                        let a = f64::from(j) * std::f64::consts::TAU / 8.0;
                        let (across, z) = (0.005 * a.cos(), 0.005 + 0.005 * a.sin());
                        points.push([
                            at[0] + along * c - across * s,
                            at[1] + along * s + across * c,
                            z,
                        ]);
                    }
                }
            }
        }
        points
    }
}

/// What is wrong with the look, beyond the object's own shape.
#[derive(Clone, Copy, Default)]
struct Spoil {
    /// Every box edge moves by up to this, pixels, either way.
    jitter_px: f64,
    /// Every box edge moves outward by up to this share of the box.
    loose: f64,
    /// The real camera looks this far left / further down than the head model, degrees.
    yaw_deg: f64,
    pitch_deg: f64,
    /// The trunk is really this much higher than odometry says, metres.
    height_m: f64,
}

/// The box a detector draws for `shape` at `at` seen from `pose`, as `mediad` would send it —
/// or `None` when none of it is in the picture.
fn look(
    k: &CameraIntrinsics,
    shape: Shape,
    at: [f64; 2],
    pose: &Pose,
    spoil: Spoil,
    rng: &mut Rng,
) -> Option<proto::SeenObject> {
    let limit = 0.98 * k.invertible_radius();
    let mut edges = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    let mut inside = 0;
    for point in shape.surface(at) {
        // The real camera: the model's, turned by the mount error.
        let model = ray_to(pose, point);
        let Some(real) = uncorrect(model, spoil.yaw_deg, spoil.pitch_deg) else {
            continue;
        };
        if real[0].hypot(real[1]) > limit {
            // Past what the lens model covers: out of the picture, on whichever side it is.
            if real[0].abs() > real[1].abs() {
                edges[if real[0] < 0.0 { 0 } else { 2 }] = real[0].signum() * 1e9;
            } else {
                edges[if real[1] < 0.0 { 1 } else { 3 }] = real[1].signum() * 1e9;
            }
            continue;
        }
        let [u, v] = k.pixel_of(real);
        if (0.0..FRAME[0]).contains(&u) && (0.0..FRAME[1]).contains(&v) {
            inside += 1;
        }
        edges = [
            edges[0].min(u),
            edges[1].min(v),
            edges[2].max(u),
            edges[3].max(v),
        ];
    }
    if inside == 0 {
        return None;
    }
    let (w, h) = (edges[2] - edges[0], edges[3] - edges[1]);
    let mut out = |edge: f64, size: f64, outward: f64| {
        edge + outward * spoil.loose * size * (rng.unit() + 1.0) / 2.0
            + spoil.jitter_px * rng.unit()
    };
    let x0 = out(edges[0], w, -1.0).clamp(0.0, FRAME[0]);
    let y0 = out(edges[1], h, -1.0).clamp(0.0, FRAME[1]);
    let x1 = out(edges[2], w, 1.0).clamp(0.0, FRAME[0]);
    let y1 = out(edges[3], h, 1.0).clamp(0.0, FRAME[1]);
    let centre = [(x0 + x1) / 2.0, (y0 + y1) / 2.0];
    Some(proto::SeenObject {
        label: LABEL.into(),
        score: 0.8,
        box_px: [x0, y0, x1, y1],
        ray: ray_of(k, centre),
        foot_ray: ray_of(k, [centre[0], y1]),
        edge_rays: Some(
            [
                [x0, centre[1]],
                [centre[0], y0],
                [x1, centre[1]],
                [centre[0], y1],
            ]
            .map(|at| ray_of(k, at)),
        ),
        clipped: y1 >= FRAME[1] - 2.0,
    })
}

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
