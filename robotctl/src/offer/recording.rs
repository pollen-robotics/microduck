//! Recording an `object-offer` session, and running the decisions over it again.
//!
//! One JSON object per line: every depth frame and jaw reading the loop received, the events it
//! decided, and what the person typed. `--replay` feeds the frames back through the tracker and
//! the state machine with whatever thresholds it is given, so a change is compared on the same
//! offers. The jaw in a recording answered the beak as it moved *then*: replay is evidence about
//! when the beak opens and closes, not about whether a close at another moment would have held.

use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use kinematics::hand::Tracker;
use kinematics::offer::{Config, Jaw, Machine, tracker_config};
use serde::{Deserialize, Serialize};

use super::{FRAME_STALE, MOUTH, Update};
use crate::{Failure, exit};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub(super) enum Entry {
    /// The decisions start here, against this empty-closed jaw.
    Start { closed_rad: f64 },
    Tof {
        distance_mm: Vec<i16>,
        status: Vec<u8>,
    },
    Jaw {
        angle_rad: f64,
        current_ma: Option<f64>,
        /// Where the head was: it decides what the depth sensor looks at.
        head: [f64; 4],
    },
    /// What the machine decided on the robot.
    Event { name: String },
    /// What the person typed; empty is "it is in the beak now".
    Mark { text: String },
}

#[derive(Serialize, Deserialize)]
struct Line {
    /// Milliseconds since the recording was opened.
    ms: u64,
    #[serde(flatten)]
    entry: Entry,
}

pub(super) struct Recorder {
    path: PathBuf,
    out: BufWriter<File>,
    started: Instant,
    /// The first write that failed; reported at the end rather than stopping a held object.
    failed: Option<std::io::Error>,
}

impl Recorder {
    pub(super) fn create(path: &Path) -> Result<Self, Failure> {
        // Never over an earlier session: recordings are the measurement.
        let file = File::create_new(path)
            .map_err(|e| Failure::new(exit::FAILED, format!("{}: {e}", path.display())))?;
        Ok(Self {
            path: path.to_owned(),
            out: BufWriter::new(file),
            started: Instant::now(),
            failed: None,
        })
    }

    pub(super) fn write(&mut self, entry: &Entry) {
        if self.failed.is_some() {
            return;
        }
        let line = Line {
            ms: u64::try_from(self.started.elapsed().as_millis()).unwrap_or(u64::MAX),
            entry: entry.clone(),
        };
        let written = serde_json::to_writer(&mut self.out, &line)
            .map_err(std::io::Error::from)
            .and_then(|()| self.out.write_all(b"\n"));
        self.failed = written.err();
    }

    pub(super) fn update(&mut self, update: &Update) {
        let entry = match update {
            Update::Tof(frame) => Entry::Tof {
                distance_mm: frame.distance_mm.clone(),
                status: frame.status.clone(),
            },
            Update::State(state) => {
                let Some(&angle_rad) = state.joints.get(MOUTH) else {
                    return;
                };
                Entry::Jaw {
                    angle_rad,
                    current_ma: state.currents_ma.get(MOUTH).copied(),
                    head: state.head,
                }
            }
            Update::Mark(text) => Entry::Mark { text: text.clone() },
            Update::Lost(_) => return,
        };
        self.write(&entry);
    }

    pub(super) fn finish(mut self) -> Result<(), Failure> {
        let failed = self.failed.take().or_else(|| self.out.flush().err());
        match failed {
            None => {
                println!("recorded to {}", self.path.display());
                Ok(())
            }
            Some(e) => Err(Failure::new(
                exit::FAILED,
                format!("the recording is incomplete — {}: {e}", self.path.display()),
            )),
        }
    }
}

/// `robotctl object-offer --replay FILE`: the same offers, decided again with `config`. Talks to
/// nothing.
pub fn replay(path: &Path, config: Config) -> Result<(), Failure> {
    let fail = |e: String| Failure::new(exit::FAILED, format!("{}: {e}", path.display()));
    let file = File::open(path).map_err(|e| fail(e.to_string()))?;
    let mut lines = Vec::new();
    for (n, line) in BufReader::new(file).lines().enumerate() {
        let line = line.map_err(|e| fail(e.to_string()))?;
        lines.push(
            serde_json::from_str::<Line>(&line)
                .map_err(|e| fail(format!("line {}: {e}", n + 1)))?,
        );
    }
    for said in decide(&lines, config) {
        println!("{said}");
    }
    Ok(())
}

/// The recorded events and marks, and the events `config` gives on the same input, in time order.
fn decide(lines: &[Line], config: Config) -> Vec<String> {
    /// The live loop steps at least this often even when nothing arrives.
    const TICK_MS: u64 = 30;
    let t0 = Instant::now();
    let mut tracker = Tracker::new(tracker_config(config.leave_m + 0.10));
    let mut machine: Option<Machine> = None;
    let mut frame: Option<(&[i16], &[u8], u64)> = None;
    let mut jaw = None;
    let mut seen = "nothing".to_owned();
    let mut said = Vec::new();
    let mut clock = 0;

    for line in lines {
        // Catch up to this line with what was known before it.
        while let Some(m) = machine.as_mut() {
            let at = (clock + TICK_MS).min(line.ms);
            if at == clock {
                break;
            }
            clock = at;
            let now = t0 + Duration::from_millis(at);
            let fresh = frame.filter(|f| Duration::from_millis(at - f.2) < FRAME_STALE);
            let hand = fresh.and_then(|(mm, status, _)| tracker.track(mm, status, now));
            if let Some(event) = m.step(now, hand, jaw, true).event {
                said.push(format!("{:8.2} s  replay  {event:?}", secs(at)));
            }
            seen = hand.map_or_else(
                || "nothing".to_owned(),
                |h| format!("{:.1} cm, {} zones", h.range_m * 100.0, h.zones),
            );
        }
        match &line.entry {
            Entry::Start { closed_rad } => {
                machine = Some(Machine::new(config.clone(), *closed_rad));
                clock = line.ms;
            }
            Entry::Tof {
                distance_mm,
                status,
            } => frame = Some((distance_mm, status, line.ms)),
            Entry::Jaw {
                angle_rad,
                current_ma,
                ..
            } => {
                jaw = Some(Jaw {
                    angle_rad: *angle_rad,
                    current_ma: *current_ma,
                });
            }
            Entry::Event { name } => {
                said.push(format!("{:8.2} s  robot   {name}", secs(line.ms)));
            }
            Entry::Mark { text } if text.is_empty() => said.push(format!(
                "{:8.2} s  you     in the beak (tracker: {seen})",
                secs(line.ms)
            )),
            Entry::Mark { text } => {
                said.push(format!("{:8.2} s  you     {text}", secs(line.ms)));
            }
        }
    }
    said
}

fn secs(ms: u64) -> f64 {
    Duration::from_millis(ms).as_secs_f64()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 15 Hz recording: `(duration ms, [(zones, mm)])` after the start line.
    fn recording(steps: &[(u64, &[(usize, i16)])]) -> Vec<Line> {
        let mut lines = vec![Line {
            ms: 0,
            entry: Entry::Start { closed_rad: 0.0 },
        }];
        let mut ms = 0;
        for &(for_ms, groups) in steps {
            let until = ms + for_ms;
            while ms < until {
                let mut distance_mm = Vec::new();
                for &(zones, mm) in groups {
                    distance_mm.extend(std::iter::repeat_n(mm, zones));
                }
                let mut status = vec![5; distance_mm.len()];
                distance_mm.resize(64, 0);
                status.resize(64, 255);
                lines.push(Line {
                    ms,
                    entry: Entry::Tof {
                        distance_mm,
                        status,
                    },
                });
                ms += 66;
            }
        }
        lines
    }

    #[test]
    fn a_replay_decides_like_the_robot_would() {
        let lines = recording(&[
            (800, &[]),
            (800, &[(10, 180)]),
            (300, &[(10, 120)]),
            (1_000, &[]),
        ]);
        let said = decide(&lines, Config::default());
        assert!(said[0].ends_with("replay  Opened"), "{said:?}");
        assert!(said[1].ends_with("replay  Closing"), "{said:?}");
    }

    #[test]
    fn a_replay_takes_the_thresholds_it_is_given() {
        let lines = recording(&[(800, &[]), (1_500, &[(10, 180)])]);
        let config = Config {
            offer_m: 0.15,
            ..Config::default()
        };
        assert!(decide(&lines, config).is_empty());
        assert_eq!(decide(&lines, Config::default()).len(), 1);
    }

    #[test]
    fn a_recording_reads_back_and_is_never_overwritten() {
        let dir = tempfile::tempdir().expect("a temporary directory");
        let path = dir.path().join("offers.jsonl");
        let Ok(mut recorder) = Recorder::create(&path) else {
            panic!("the recording should open");
        };
        let entries = [
            Entry::Start { closed_rad: -0.08 },
            Entry::Tof {
                distance_mm: vec![150, -1],
                status: vec![5, 255],
            },
            Entry::Mark {
                text: String::new(),
            },
        ];
        for entry in &entries {
            recorder.write(entry);
        }
        assert!(recorder.finish().is_ok());
        let read: Vec<Entry> = std::fs::read_to_string(&path)
            .expect("the recording")
            .lines()
            .map(|l| serde_json::from_str::<Line>(l).expect("a line").entry)
            .collect();
        assert_eq!(read, entries);
        assert!(Recorder::create(&path).is_err(), "never over an old one");
    }
}
