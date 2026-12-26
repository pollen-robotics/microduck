//! `robotctl nav`: what `navd` is doing, its map drawn in the terminal, a goal, and its mode.
//!
//! `navd`'s, on its own socket — Navette's floor-segmentation navigation, the second navigation
//! stack beside `mapd`/`autod` (`robotctl map`). The two are compared, not merged, so this mirrors
//! `map` rather than extending it.

use std::path::Path;

use clap::{Subcommand, ValueEnum};
use duck_ipc_proto as proto;

use crate::{Client, Failure, decode, result_of};

#[derive(Subcommand, Debug)]
pub enum NavCommand {
    /// What navigation is doing: mode, state, pose, command, goal, the floor it sees. The default.
    Status,
    /// Draw navigation's map: `#` obstacles, `.` floor seen clear, `+` frontier, `*` the plan,
    /// `G` the goal, an arrow the robot (pointing where it faces).
    Show,
    /// Walk to a point of navigation's map, `X Y` metres (x ahead, y left of where `navd`
    /// started). Switches the mode to `goto` unless navigation is off.
    #[command(allow_negative_numbers = true)]
    Goal {
        #[arg(required_unless_present = "clear", requires = "y")]
        x: Option<f64>,
        #[arg(requires = "x")]
        y: Option<f64>,
        /// Forget the goal instead.
        #[arg(long, conflicts_with_all = ["x", "y"])]
        clear: bool,
        /// The heading to turn to once there, degrees, as `nav status` shows it. Without it the
        /// robot faces the way it came.
        #[arg(long, requires = "x", allow_negative_numbers = true)]
        heading: Option<f64>,
    },
    /// Switch navigation off, to watching (map and scan, no motion), exploring, or going to the
    /// goal.
    Mode { mode: ModeArg },
    /// Record what navigation is fed, for checking it offline: `robot.state` at its full rate,
    /// `head_imu.stream`, and the floor looks with their capture times, into `robot.jsonl`,
    /// `head_imu.jsonl` and `floor.jsonl` under DIR. Each line is `{"rx_ns": .., "msg": ..}`, the
    /// message as the daemon sent it and when it arrived here (`CLOCK_MONOTONIC`). Moves nothing;
    /// the floor subscription runs the model on the NPU while it records. Masks only, no
    /// pictures — but a run still shows where it was taken, so it stays off shared places.
    Record {
        dir: std::path::PathBuf,
        /// How long, seconds. Ctrl-C also ends it, losing at most the last line.
        #[arg(long, default_value_t = 30)]
        seconds: u64,
    },
}

/// The sockets `nav record` reads besides `navd`'s.
pub struct Feeds<'a> {
    pub robot: &'a Path,
    pub media: &'a Path,
}

/// [`proto::NavMode`], as a command-line word.
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeArg {
    Off,
    Watch,
    Explore,
    Goto,
}

impl From<ModeArg> for proto::NavMode {
    fn from(m: ModeArg) -> Self {
        match m {
            ModeArg::Off => Self::Off,
            ModeArg::Watch => Self::Watch,
            ModeArg::Explore => Self::Explore,
            ModeArg::Goto => Self::Goto,
        }
    }
}

pub fn run(socket: &Path, feeds: Feeds, command: Option<NavCommand>) -> Result<(), Failure> {
    if let Some(NavCommand::Record { dir, seconds }) = &command {
        return record(feeds, dir, std::time::Duration::from_secs(*seconds));
    }
    let mut client = Client::connect_to("navd", socket)?;
    let call = match command.unwrap_or(NavCommand::Status) {
        NavCommand::Status => None,
        NavCommand::Record { .. } => unreachable!("answered above"),
        NavCommand::Show => {
            let g: proto::NavGridResult = decode(&result_of(client.call(&proto::Call::NavGrid)?)?)?;
            if g.width == 0 {
                println!("nothing mapped yet — navigation maps while it watches, explores or goes");
                return Ok(());
            }
            print!("{}", render_grid(&g));
            return Ok(());
        }
        NavCommand::Goal {
            x,
            y,
            clear,
            heading,
        } => {
            let goal = match (x, y, clear) {
                (Some(x), Some(y), false) => Some([x, y]),
                _ => None,
            };
            let yaw = heading.map(f64::to_radians);
            Some(proto::Call::NavGoal(proto::NavGoalParams { goal, yaw }))
        }
        NavCommand::Mode { mode } => Some(proto::Call::NavMode(proto::NavModeParams {
            mode: mode.into(),
        })),
    };
    if let Some(call) = call {
        result_of(client.call(&call)?)?;
    }
    // After a change too: what `navd` is doing now is the answer to "did it take?".
    let s: proto::NavStatusResult = decode(&result_of(client.call(&proto::Call::NavStatus)?)?)?;
    print!("{}", render_status(&s));
    Ok(())
}

/// `nav record`: one thread per subscription, each writing its own file, until the time is up.
///
/// Raw lines, not parsed and re-serialised: the point is to see what the daemons sent, and a
/// field this build does not know is still recorded.
fn record(feeds: Feeds, dir: &Path, seconds: std::time::Duration) -> Result<(), Failure> {
    use crate::exit;
    std::fs::create_dir_all(dir)
        .map_err(|e| Failure::new(exit::FAILED, format!("{}: {e}", dir.display())))?;
    let streams: [(&str, &Path, proto::Request); 3] = [
        (
            "robot",
            feeds.robot,
            proto::Request::call(
                proto::Id::Number(1),
                // No `hz`: every tick. robotd's decimation drops about a third of a 50 Hz
                // request to timing jitter, and these are measurements.
                &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: None }),
            ),
        ),
        (
            "head_imu",
            feeds.robot,
            proto::Request::call(proto::Id::Number(1), &proto::Call::HeadImuStream),
        ),
        (
            "floor",
            feeds.media,
            // Not a `Call`: `media.floorSubscribe` is local-only.
            proto::Request {
                jsonrpc: proto::JSONRPC_VERSION.to_owned(),
                id: Some(proto::Id::Number(1)),
                method: proto::method::MEDIA_FLOOR_SUBSCRIBE.to_owned(),
                params: serde_json::to_value(proto::FloorSubscribeParams {
                    hz: None,
                    gray_width: None,
                })
                .ok(),
            },
        ),
    ];
    let until = std::time::Instant::now() + seconds;
    let mut threads = Vec::new();
    for (name, socket, request) in streams {
        let stream = std::os::unix::net::UnixStream::connect(socket).map_err(|e| {
            Failure::new(
                exit::UNREACHABLE,
                format!("{name}: {}: {e}", socket.display()),
            )
        })?;
        let path = dir.join(format!("{name}.jsonl"));
        let file = std::fs::File::create(&path)
            .map_err(|e| Failure::new(exit::FAILED, format!("{}: {e}", path.display())))?;
        threads.push(std::thread::spawn(move || {
            one_stream(stream, request, file, until)
        }));
    }
    println!(
        "recording {} s into {} — robot.jsonl, head_imu.jsonl, floor.jsonl",
        seconds.as_secs(),
        dir.display()
    );
    let mut failed = None;
    for (thread, name) in threads.into_iter().zip(["robot", "head_imu", "floor"]) {
        match thread.join() {
            Ok(Ok(lines)) => println!("{name:9} {lines} lines"),
            Ok(Err(e)) => {
                println!("{name:9} failed: {e}");
                failed = Some(e);
            }
            Err(_) => failed = Some(format!("{name}: the recording thread panicked")),
        }
    }
    match failed {
        Some(e) => Err(Failure::new(exit::FAILED, e)),
        None => Ok(()),
    }
}

/// Send `request` and copy every line that comes back, stamped on arrival, until `until`.
fn one_stream(
    stream: std::os::unix::net::UnixStream,
    request: proto::Request,
    file: std::fs::File,
    until: std::time::Instant,
) -> Result<u64, String> {
    use std::io::{BufRead, Write};
    // Short, so the deadline is noticed on a stream that has gone quiet.
    stream
        .set_read_timeout(Some(std::time::Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    let mut writer = stream.try_clone().map_err(|e| e.to_string())?;
    let mut line = serde_json::to_vec(&request).map_err(|e| e.to_string())?;
    line.push(b'\n');
    writer.write_all(&line).map_err(|e| e.to_string())?;
    let mut reader = std::io::BufReader::new(stream);
    let mut out = std::io::BufWriter::new(file);
    let mut raw = String::new();
    let mut lines = 0u64;
    while std::time::Instant::now() < until {
        match reader.read_line(&mut raw) {
            Ok(0) => return Err("the daemon closed the stream".to_owned()),
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                // A partial line stays in `raw` and is completed by the next read.
                continue;
            }
            Err(e) => return Err(e.to_string()),
        }
        let rx_ns = proto::clock::monotonic_ns();
        writeln!(out, "{{\"rx_ns\":{rx_ns},\"msg\":{}}}", raw.trim_end())
            .map_err(|e| e.to_string())?;
        raw.clear();
        lines += 1;
    }
    out.flush().map_err(|e| e.to_string())?;
    Ok(lines)
}

/// A mode as the word the protocol spells it.
pub fn mode_name(m: proto::NavMode) -> &'static str {
    match m {
        proto::NavMode::Off => "off",
        proto::NavMode::Watch => "watch",
        proto::NavMode::Explore => "explore",
        proto::NavMode::Goto => "goto",
    }
}

/// The nearest thing the scan saw: metres, and the sector's bearing in degrees (0 ahead, + left).
pub fn nearest_in_scan(scan: &[f32]) -> Option<(f32, f32)> {
    scan.iter()
        .enumerate()
        .filter(|(_, r)| **r >= 0.0)
        .min_by(|a, b| a.1.total_cmp(b.1))
        .map(|(k, r)| (*r, sector_bearing_deg(k, scan.len())))
}

/// Sector `k` of `n`'s centre, degrees: 0 ahead, positive to the left (`NavStatusResult::scan`).
pub fn sector_bearing_deg(k: usize, n: usize) -> f32 {
    (k as f32 + 0.5) * 360.0 / n as f32 - 180.0
}

fn render_status(s: &proto::NavStatusResult) -> String {
    let mut out = String::new();
    let state = if s.state.is_empty() { "–" } else { &s.state };
    out.push_str(&format!("mode        {} — {state}\n", mode_name(s.mode)));
    match &s.pose {
        Some(p) => out.push_str(&format!(
            "pose        x {:+.2} m  y {:+.2} m  heading {:+.0}°\n",
            p.x,
            p.y,
            p.yaw.to_degrees()
        )),
        None => out.push_str("pose        not yet\n"),
    }
    let [v, w] = s.command;
    let [rv, rw] = s.request;
    if s.mode == proto::NavMode::Watch {
        out.push_str(&format!(
            "command     none while watching; would send v {rv:+.2} m/s  w {rw:+.2} rad/s\n"
        ));
    } else {
        out.push_str(&format!("command     v {v:+.2} m/s  w {w:+.2} rad/s"));
        if (rv - v).abs() > 1e-3 || (rw - w).abs() > 1e-3 {
            out.push_str(&format!(
                "  (asked v {rv:+.2}  w {rw:+.2}; the collision monitor cut it)"
            ));
        }
        out.push('\n');
    }
    let goal_state = if s.goal_state.is_empty() {
        "none"
    } else {
        &s.goal_state
    };
    match s.goal {
        Some([x, y]) => out.push_str(&format!(
            "goal        x {x:+.2} m  y {y:+.2} m — {goal_state}\n"
        )),
        None => out.push_str(&format!("goal        none ({goal_state})\n")),
    }
    out.push_str(&format!("floor       {:.1} looks/s", s.floor_hz));
    match s.floor_age_ms {
        Some(ms) => out.push_str(&format!(", newest {ms} ms old\n")),
        None => out.push_str(", none yet\n"),
    }
    match nearest_in_scan(&s.scan) {
        Some((r, deg)) => out.push_str(&format!(
            "scan        {} sectors, least free {r:.2} m at {deg:+.0}°\n",
            s.scan.len()
        )),
        None if s.scan.is_empty() => out.push_str("scan        none yet\n"),
        None => out.push_str(&format!(
            "scan        {} sectors, nothing seen\n",
            s.scan.len()
        )),
    }
    if s.finished {
        out.push_str("explored    nothing left to see\n");
    }
    if s.blind_stop {
        out.push_str("blind stop  forward is held by floor the camera has never seen\n");
    }
    if let Some(why) = &s.why {
        out.push_str(&format!("NOT NAVIGATING {why}\n"));
    }
    out
}

/// The robot as an arrow, pointing where it faces on a north-up drawing (x right, y up).
fn heading_glyph(yaw: f64) -> char {
    const ARROWS: [char; 8] = ['→', '↗', '↑', '↖', '←', '↙', '↓', '↘'];
    let octant = (yaw.rem_euclid(std::f64::consts::TAU) / std::f64::consts::FRAC_PI_4).round();
    ARROWS[octant as usize % 8]
}

/// The grid, north up like `robotctl map show`, two characters per cell.
fn render_grid(g: &proto::NavGridResult) -> String {
    let (w, h) = (g.width as usize, g.height as usize);
    let cells: Vec<char> = g.cells.chars().collect();
    let mut marks = vec![None; w * h];
    let mut mark = |x: f64, y: f64, c: char| {
        let i = ((x - g.origin[0]) / g.res_m).floor();
        let j = ((y - g.origin[1]) / g.res_m).floor();
        if i >= 0.0 && j >= 0.0 && (i as usize) < w && (j as usize) < h {
            marks[j as usize * w + i as usize] = Some(c);
        }
    };
    // Least important first: each later mark wins its cell.
    for [x, y] in &g.frontier {
        mark(*x, *y, '+');
    }
    for [x, y] in &g.path {
        mark(*x, *y, '*');
    }
    if let Some([x, y]) = g.goal {
        mark(x, y, 'G');
    }
    if let Some(p) = g.pose {
        mark(p.x, p.y, heading_glyph(p.yaw));
    }
    let mut out = String::new();
    for j in (0..h).rev() {
        for i in 0..w {
            let k = j * w + i;
            let s = match (marks[k], cells.get(k)) {
                (Some(c), _) => format!("{c} "),
                (None, Some('#')) => "██".to_owned(),
                (None, Some('.')) => "· ".to_owned(),
                _ => "  ".to_owned(),
            };
            out.push_str(&s);
        }
        out.push('\n');
    }
    out.push_str(&format!(
        "{} × {} cells of {} m; + frontier, * plan, G goal, arrow the robot\n",
        w, h, g.res_m
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[derive(Parser)]
    struct Cli {
        #[command(subcommand)]
        nav: NavCommand,
    }

    fn parse(args: &[&str]) -> Result<NavCommand, clap::Error> {
        Cli::try_parse_from(std::iter::once("nav").chain(args.iter().copied())).map(|c| c.nav)
    }

    #[test]
    fn a_goal_is_two_numbers_negative_included_or_clear() {
        match parse(&["goal", "-1.5", "2"]).expect("parses") {
            NavCommand::Goal {
                x: Some(x),
                y: Some(y),
                clear: false,
                heading: None,
            } => assert_eq!((x, y), (-1.5, 2.0)),
            other => panic!("{other:?}"),
        }
        assert!(matches!(
            parse(&["goal", "--clear"]).expect("parses"),
            NavCommand::Goal {
                x: None,
                y: None,
                clear: true,
                heading: None,
            }
        ));
        match parse(&["goal", "1", "2", "--heading", "-90"]).expect("parses") {
            NavCommand::Goal {
                heading: Some(h), ..
            } => assert_eq!(h, -90.0),
            other => panic!("{other:?}"),
        }
        assert!(
            parse(&["goal", "--heading", "10"]).is_err(),
            "a heading is not a goal"
        );
        assert!(parse(&["goal"]).is_err(), "nothing is not a goal");
        assert!(parse(&["goal", "1"]).is_err(), "half a goal is not one");
        assert!(parse(&["goal", "1", "2", "--clear"]).is_err());
    }

    #[test]
    fn modes_are_the_protocol_words() {
        for (word, mode) in [
            ("off", proto::NavMode::Off),
            ("watch", proto::NavMode::Watch),
            ("explore", proto::NavMode::Explore),
            ("goto", proto::NavMode::Goto),
        ] {
            match parse(&["mode", word]).expect("parses") {
                NavCommand::Mode { mode: m } => {
                    assert_eq!(proto::NavMode::from(m), mode);
                    assert_eq!(mode_name(mode), word);
                }
                other => panic!("{other:?}"),
            }
        }
        assert!(parse(&["mode", "run"]).is_err());
    }

    #[test]
    fn the_grid_is_north_up_with_its_marks() {
        let g = proto::NavGridResult {
            res_m: 1.0,
            origin: [0.0, 0.0],
            width: 4,
            height: 2,
            // Row 0 is the lowest y: a wall along the bottom, floor above it.
            cells: "####....".into(),
            frontier: vec![[3.5, 1.5]],
            path: vec![[1.5, 1.5], [2.5, 1.5]],
            goal: Some([2.5, 1.5]),
            pose: Some(proto::NavPose {
                x: 0.5,
                y: 1.5,
                yaw: 0.0,
            }),
        };
        let text = render_grid(&g);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], "→ * G + ");
        assert_eq!(lines[1], "████████");
    }

    #[test]
    fn the_arrow_points_where_the_robot_faces() {
        use std::f64::consts::{FRAC_PI_2, PI};
        assert_eq!(heading_glyph(0.0), '→');
        assert_eq!(heading_glyph(FRAC_PI_2), '↑');
        assert_eq!(heading_glyph(PI), '←');
        assert_eq!(heading_glyph(-FRAC_PI_2), '↓');
        assert_eq!(heading_glyph(-0.1), '→');
    }

    #[test]
    fn sectors_are_centred_from_behind_counter_clockwise() {
        assert_eq!(sector_bearing_deg(0, 4), -135.0);
        assert_eq!(sector_bearing_deg(2, 4), 45.0);
        let scan = [-1.0, 2.0, 0.5, -1.0];
        assert_eq!(nearest_in_scan(&scan), Some((0.5, 45.0)));
        assert_eq!(nearest_in_scan(&[-1.0, -1.0]), None);
    }

    #[test]
    fn status_says_why_and_what_watching_would_do() {
        let s = proto::NavStatusResult {
            mode: proto::NavMode::Watch,
            state: "explore".into(),
            request: [0.1, -0.3],
            floor_hz: 4.8,
            floor_age_ms: Some(120),
            why: Some("no floor looks: [floor_seg] is off".into()),
            ..Default::default()
        };
        let text = render_status(&s);
        assert!(text.contains("mode        watch — explore"), "{text}");
        assert!(text.contains("would send v +0.10 m/s  w -0.30"), "{text}");
        assert!(text.contains("4.8 looks/s, newest 120 ms old"), "{text}");
        assert!(text.contains("NOT NAVIGATING no floor looks"), "{text}");
        assert!(text.contains("pose        not yet"), "{text}");
    }

    /// The request goes out, every line comes back stamped and intact — one split across two
    /// reads included — and the deadline ends a stream that has gone quiet.
    #[test]
    fn a_recorded_stream_is_the_daemon_s_lines_stamped() {
        use std::io::{BufRead, Write};
        let (ours, mut theirs) = std::os::unix::net::UnixStream::pair().unwrap();
        let dir = std::env::temp_dir().join(format!("nav-record-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("robot.jsonl");
        let file = std::fs::File::create(&path).unwrap();
        let until = std::time::Instant::now() + std::time::Duration::from_millis(700);
        let request = proto::Request::call(proto::Id::Number(1), &proto::Call::HeadImuStream);
        let worker = std::thread::spawn(move || one_stream(ours, request, file, until));

        let mut asked = String::new();
        std::io::BufReader::new(theirs.try_clone().unwrap())
            .read_line(&mut asked)
            .unwrap();
        assert!(asked.contains("head_imu.stream"), "{asked}");
        theirs.write_all(b"{\"a\":1}\n{\"b\":").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(300));
        theirs.write_all(b"2}\n").unwrap();

        assert_eq!(worker.join().unwrap(), Ok(2));
        let text = std::fs::read_to_string(&path).unwrap();
        let lines: Vec<serde_json::Value> = text
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect();
        assert_eq!(lines[0]["msg"], serde_json::json!({"a": 1}));
        assert_eq!(lines[1]["msg"], serde_json::json!({"b": 2}));
        assert!(lines[1]["rx_ns"].as_u64() >= lines[0]["rx_ns"].as_u64());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
