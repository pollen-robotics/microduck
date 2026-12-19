//! Emotions: a head, body and beak timeline with a sound, played as a skill.
//!
//! An emotion is two files named after it: `sad.json`, the keyframes, and `sad.wav`, the sound,
//! which starts with them. `robot.do sad` plays it, so it goes on a pad button like any skill
//! (`robotctl pad bind y sad`).
//!
//! **The set ships inside the release** (`robotd/emotions/`, packaged as `emotions/`, regenerated
//! by `scripts/vendor-emotions.py`), so every robot on a release has them with nothing to install.
//! `[emotions] dir` is read on top: a file there adds an emotion or replaces the shipped one of the
//! same name, which is copying two files and restarting `robotd` — no release.
//!
//! **It drives the policy's commands, nothing below them.** While it plays, the head command, the
//! body pose and the mouth come from the keyframes and the twist is zero, exactly as if one client
//! sent `robot.head`, `robot.pose`, `robot.mouth` and a zero `robot.move` every tick — the pad's
//! body + head mode, scripted. So it reaches the motors through the same policy and the same
//! safety as a stick does, and a fall ends it like anything else. The sticks do nothing until it is
//! over; the robot then goes back to whatever the clients last asked for.
//!
//! The keyframes are the format of `pollen-robotics/microduck_emotions`, read as they are:
//!
//! ```json
//! {"keyframes": [{"t": 0.0, "neck": 0.0, "head_pitch": 0.1, "head_yaw": 0.0, "head_roll": 0.0,
//!                 "body_pitch": 0.0, "body_z": 0.0, "mouth": 0.0, "skill": null}, ...]}
//! ```
//!
//! **Whose voice.** The sounds were designed by ear on one duck, so as files they are in that duck's
//! voice, and every other duck playing them would sing its emotions in somebody else's. A file that
//! says which voice its sound was made in — `"voice_seed": 4145077059` beside the keyframes, the
//! seed the bank derives a voice from — is sung again in this duck's own voice at startup
//! ([`Library::revoice`], `sounds::revoice`): the same calls, timing, loudness and contour, moved
//! into this duck's register and timbre. Until that is done, and for a file that does not say, the
//! wav plays as it is.
//!
//! **The beak is sent ahead of its sound** by [`MOUTH_LEAD_S`]: the keyframes put it on the sound, and
//! the servo takes that long to get there.
//!
//! Head values are the head command (radians, `head_pitch` > 0 is beak down), the body pitch and
//! height are the body pose, the mouth is 0..1. A missing field is 0, other fields are ignored, and
//! the emotion ends at the last keyframe. `"skill": "sit"` sits the robot at that keyframe, if it is
//! standing; it stays seated afterwards, and the sit toggle stands it up.

use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use duck_ipc_proto as proto;
use serde::Deserialize;

use crate::intents::{PoseIntent, Snapshot};

/// How far ahead of the keyframes the beak is commanded, seconds, so that it is seen to open with the
/// sound. An estimate, not a measurement: the mouth's 35° take an XL330 about 0.1 s flat out.
const MOUTH_LEAD_S: f64 = 0.1;

/// One keyframe as the file has it.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default)]
struct Key {
    t: f64,
    neck: f64,
    head_pitch: f64,
    head_yaw: f64,
    head_roll: f64,
    body_pitch: f64,
    body_z: f64,
    mouth: f64,
    skill: Option<String>,
}

#[derive(Debug, Deserialize)]
struct File {
    keyframes: Vec<Key>,
    /// The seed of the voice the wav was made in, when the file says.
    #[serde(default)]
    voice_seed: Option<u32>,
}

/// What an emotion asks for at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    /// Neck pitch, head pitch, head yaw, head roll — the head command's order.
    pub head: [f64; 4],
    /// z, roll, pitch — the body pose's order.
    pub body: [f64; 3],
    pub mouth: f64,
}

impl Frame {
    /// Put this frame in place of what the clients asked for, for this tick only.
    ///
    /// The snapshot rather than the intent slots: a client still sending (the pad heartbeat)
    /// cannot win half the ticks, and when the emotion ends the robot is back on the clients'
    /// own values with nothing to restore. The head reads as freshly steered, so the idle
    /// look-around keeps out of the way. The twist keeps its real age: a fresh one would arm the
    /// deadman's report, and a robot with no pad would then log a lost driver every second after.
    pub fn apply(&self, snapshot: &mut Snapshot) {
        snapshot.command.twist = [0.0; 3];
        snapshot.command.head = self.head;
        snapshot.head_age = std::time::Duration::ZERO;
        snapshot.pose = PoseIntent {
            body: self.body,
            active: true,
        };
        snapshot.mouth = self.mouth;
    }
}

/// One emotion, loaded.
#[derive(Debug)]
pub struct Emotion {
    keys: Vec<Key>,
    /// When it sits the robot down, seconds from its start.
    sit_at: Option<f64>,
    /// Its sound, played from the start. `None` for a silent one.
    sound: Option<PathBuf>,
    /// The voice `sound` was made in, when the file says: what makes it worth re-voicing.
    voice_seed: Option<u32>,
    /// `sound` sung again in this duck's voice, once [`Library::revoice`] has made it.
    revoiced: OnceLock<PathBuf>,
}

impl Emotion {
    /// Parse one keyframes file. Refused rather than repaired: a file with keyframes out of order
    /// or a value that is not a number would move the head somewhere nobody designed.
    fn parse(text: &str, sound: Option<PathBuf>) -> Result<Self, String> {
        let file: File = serde_json::from_str(text).map_err(|e| e.to_string())?;
        let keys = file.keyframes;
        if keys.is_empty() {
            return Err("no keyframes".to_owned());
        }
        for (i, k) in keys.iter().enumerate() {
            let values = [
                k.t,
                k.neck,
                k.head_pitch,
                k.head_yaw,
                k.head_roll,
                k.body_pitch,
                k.body_z,
                k.mouth,
            ];
            if values.iter().any(|v| !v.is_finite()) {
                return Err(format!("keyframe {i} has a value that is not a number"));
            }
            if i > 0 && k.t <= keys[i - 1].t {
                return Err(format!("keyframe {i} is not after the one before it"));
            }
        }
        let sit_at = keys
            .iter()
            .find(|k| k.skill.as_deref() == Some("sit"))
            .map(|k| k.t);
        Ok(Self {
            keys,
            sit_at,
            sound,
            voice_seed: file.voice_seed,
            revoiced: OnceLock::new(),
        })
    }

    /// What to play: the sound in this duck's voice once it has been made, the file until then.
    pub fn sound(&self) -> Option<&Path> {
        self.revoiced
            .get()
            .map(PathBuf::as_path)
            .or(self.sound.as_deref())
    }

    /// The keyframes either side of `t`, and how far between them it is, 0..1. Past either end it
    /// is that end's keyframe.
    fn around(&self, t: f64) -> Option<(&Key, &Key, f64)> {
        let next = self.keys.partition_point(|k| k.t < t);
        let b = self.keys.get(next).or(self.keys.last())?;
        let a = self.keys.get(next.saturating_sub(1))?;
        let w = if b.t > a.t {
            (t - a.t) / (b.t - a.t)
        } else {
            0.0
        };
        Some((a, b, w))
    }

    /// The frame `t` seconds in, interpolated between keyframes, or `None` past the last one. The
    /// mouth is the one [`MOUTH_LEAD_S`] later.
    pub fn frame_at(&self, t: f64) -> Option<Frame> {
        if t > self.keys.last()?.t {
            return None;
        }
        let lerp = |x: f64, y: f64, w: f64| x + (y - x) * w;
        let (a, b, w) = self.around(t)?;
        let (mouth_a, mouth_b, mouth_w) = self.around(t + MOUTH_LEAD_S)?;
        Some(Frame {
            head: [
                lerp(a.neck, b.neck, w),
                lerp(a.head_pitch, b.head_pitch, w),
                lerp(a.head_yaw, b.head_yaw, w),
                lerp(a.head_roll, b.head_roll, w),
            ],
            body: [
                lerp(a.body_z, b.body_z, w),
                0.0,
                lerp(a.body_pitch, b.body_pitch, w),
            ],
            mouth: lerp(mouth_a.mouth, mouth_b.mouth, mouth_w).clamp(0.0, 1.0),
        })
    }
}

/// Every emotion this robot has, by name. Read once at startup, like the policies.
#[derive(Debug, Default)]
pub struct Library(Vec<(String, Arc<Emotion>)>);

impl Library {
    /// Every `*.json` in `dir`, with the `.wav` of the same name when there is one.
    ///
    /// A directory that is not there is a robot with no emotions, not a fault. A file that will
    /// not parse is skipped with a warning naming it, so one bad file does not cost the others.
    /// The emotions the running release ships, then `own` on top — see [`Library::layered`].
    pub fn load_release(own: &Path) -> Self {
        Self::layered(&Path::new(robotd_params::RELEASE_DIR).join("emotions"), own)
    }

    /// `shipped`, then `own` on top: an emotion in `own` replaces the shipped one of the same name
    /// and keeps its place, and a new one is added after them.
    pub fn layered(shipped: &Path, own: &Path) -> Self {
        let mut library = Self::load(shipped);
        for (name, emotion) in Self::load(own).0 {
            match library.index(&name) {
                Some(i) => library.0[i].1 = emotion,
                None => library.0.push((name, emotion)),
            }
        }
        library
    }

    pub fn load(dir: &Path) -> Self {
        let entries = match std::fs::read_dir(dir) {
            Ok(entries) => entries,
            Err(e) => {
                if e.kind() != std::io::ErrorKind::NotFound {
                    tracing::warn!(dir = %dir.display(), error = %e, "emotions not read");
                }
                return Self::default();
            }
        };
        let mut files: Vec<PathBuf> = entries
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "json"))
            .collect();
        files.sort();
        let mut emotions = Vec::new();
        for path in files {
            let Some(name) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            let wav = path.with_extension("wav");
            let sound = wav.is_file().then_some(wav);
            match std::fs::read_to_string(&path)
                .map_err(|e| e.to_string())
                .and_then(|text| Emotion::parse(&text, sound))
            {
                Ok(emotion) => emotions.push((name.to_owned(), Arc::new(emotion))),
                Err(e) => {
                    tracing::warn!(file = %path.display(), error = %e, "emotion skipped")
                }
            }
        }
        if !emotions.is_empty() {
            let names: Vec<&str> = emotions.iter().map(|(n, _)| n.as_str()).collect();
            tracing::info!(dir = %dir.display(), emotions = ?names, "emotions loaded");
        }
        Self(emotions)
    }

    pub fn index(&self, name: &str) -> Option<usize> {
        self.0.iter().position(|(n, _)| n == name)
    }

    pub fn get(&self, index: usize) -> Option<(&str, &Arc<Emotion>)> {
        self.0.get(index).map(|(n, e)| (n.as_str(), e))
    }

    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.0.iter().map(|(n, _)| n.as_str())
    }

    /// Sing every sound made in another voice again in `own`, into `dir`, on a thread of its own.
    ///
    /// A few seconds of work on the board for the whole set, so not on the loop and not before the
    /// robot can stand: an emotion played before its turn comes plays its file as it is, and the
    /// next one is in this duck's voice. A sound that cannot be read or re-voiced stays as it is,
    /// with a warning naming it.
    pub fn revoice(
        &self,
        own: sounds::Personality,
        dir: PathBuf,
    ) -> Option<std::thread::JoinHandle<()>> {
        let todo: Vec<(String, Arc<Emotion>, PathBuf, u32)> = self
            .0
            .iter()
            .filter_map(|(name, e)| {
                let from = e.voice_seed.filter(|&seed| seed != own.seed)?;
                Some((name.clone(), Arc::clone(e), e.sound.clone()?, from))
            })
            .collect();
        if todo.is_empty() {
            return None;
        }
        let spawned = std::thread::Builder::new()
            .name("emotion-voice".into())
            .spawn(move || {
                let started = Instant::now();
                let mut done = 0;
                for (name, emotion, wav, from) in todo {
                    let out = dir.join(format!("{name}.wav"));
                    let part = dir.join(format!(".{name}.wav.part"));
                    let made = sounds::revoice_file(
                        &wav,
                        &part,
                        &sounds::Personality::from_seed(from),
                        &own,
                    )
                    .and_then(|()| Ok(std::fs::rename(&part, &out)?));
                    match made {
                        Ok(()) => {
                            let _ = emotion.revoiced.set(out);
                            done += 1;
                        }
                        Err(e) => {
                            let _ = std::fs::remove_file(&part);
                            tracing::warn!(emotion = name, error = %e, "emotion left in the voice it was made in");
                        }
                    }
                }
                tracing::info!(
                    emotions = done,
                    seed = own.seed,
                    ms = started.elapsed().as_millis() as u64,
                    "emotions sung in this duck's voice"
                );
            });
        match spawned {
            Ok(handle) => Some(handle),
            Err(e) => {
                tracing::warn!(error = %e, "emotions left in the voice they were made in");
                None
            }
        }
    }
}

/// Where this duck's re-voiced emotion sounds go: the daemon's runtime directory, which systemd
/// empties when it stops, so nothing outlives the release or the voice it was made for. One folder
/// per voice, because the simulator runs several ducks over one runtime directory.
pub fn voice_dir(seed: u32) -> PathBuf {
    proto::runtime_root()
        .join("robotd")
        .join("emotion-voice")
        .join(seed.to_string())
}

/// The emotion being played.
#[derive(Debug)]
pub struct Playing {
    pub name: String,
    emotion: Arc<Emotion>,
    since: Instant,
    /// The sit has been dealt with, so it is asked for once.
    sat: bool,
}

impl Playing {
    pub fn start(name: &str, emotion: Arc<Emotion>, now: Instant) -> Self {
        Self {
            name: name.to_owned(),
            emotion,
            since: now,
            sat: false,
        }
    }

    /// This tick's frame, or `None` once it is over.
    pub fn frame(&self, now: Instant) -> Option<Frame> {
        self.emotion
            .frame_at(now.duration_since(self.since).as_secs_f64())
    }

    /// True on the one tick the emotion reaches its sit.
    pub fn sit_due(&mut self, now: Instant) -> bool {
        let due = !self.sat
            && self
                .emotion
                .sit_at
                .is_some_and(|at| now.duration_since(self.since).as_secs_f64() >= at);
        self.sat |= due;
        due
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn emotion(json: &str) -> Emotion {
        Emotion::parse(json, None).expect("valid")
    }

    #[test]
    fn frames_interpolate_between_keyframes_and_end_after_the_last() {
        let e = emotion(
            r#"{"keyframes": [{"t": 0.0, "head_pitch": 0.0, "mouth": 0.0},
                              {"t": 0.1, "head_pitch": 0.4, "mouth": 1.0, "body_pitch": 0.1}]}"#,
        );
        let mid = e.frame_at(0.05).expect("playing");
        assert!((mid.head[1] - 0.2).abs() < 1e-9);
        assert!((mid.body[2] - 0.05).abs() < 1e-9);
        assert_eq!(e.frame_at(0.1).expect("last keyframe").head[1], 0.4);
        assert_eq!(e.frame_at(0.11), None, "over after the last keyframe");
    }

    /// The beak runs ahead of the head by the servo's lag, and holds its last opening at the end.
    #[test]
    fn the_mouth_leads_the_rest_of_the_frame() {
        let e =
            emotion(r#"{"keyframes": [{"t": 0.0}, {"t": 1.0, "head_pitch": 1.0, "mouth": 1.0}]}"#);
        let f = e.frame_at(0.5).expect("playing");
        assert!((f.head[1] - 0.5).abs() < 1e-9);
        assert!((f.mouth - (0.5 + MOUTH_LEAD_S)).abs() < 1e-9);
        assert_eq!(e.frame_at(1.0).expect("last keyframe").mouth, 1.0);
    }

    /// The shipped beaks are on their sounds: what the keyframes open follows the wav's loudness
    /// better where it is than 0.1 s earlier or later. They were vendored 0.16 s late once, and
    /// every duck's beak trailed its voice.
    #[test]
    fn the_shipped_beaks_are_on_their_sounds() {
        const STEP: f64 = 0.02;
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("emotions");
        for (name, e) in &Library::load(&dir).0 {
            let wav = sounds::read_wav(e.sound.as_deref().expect("a sound")).expect("a wav");
            let loudness: Vec<f64> = wav
                .chunks((f64::from(sounds::SR) * STEP) as usize)
                .map(|c| (c.iter().map(|&x| f64::from(x * x)).sum::<f64>() / c.len() as f64).sqrt())
                .collect();
            let follows = |shift: f64| -> f64 {
                let mouth = |i: usize| {
                    let (a, b, w) = e.around(i as f64 * STEP + shift).expect("keyframes");
                    a.mouth + (b.mouth - a.mouth) * w
                };
                loudness.iter().enumerate().map(|(i, l)| l * mouth(i)).sum()
            };
            let on = follows(0.0);
            assert!(on > follows(0.1), "{name}: the beak is late");
            assert!(on > follows(-0.1), "{name}: the beak is early");
        }
    }

    /// The format is the emotions repo's, which carries fields this player has no use for
    /// (`twist`, `soften`, `relax`) and older files without `body_z`. Neither may refuse a file.
    #[test]
    fn unknown_fields_are_ignored_and_missing_ones_are_zero() {
        let e = emotion(
            r#"{"step_s": 0.1, "keyframes": [{"t": 0.0, "twist": [0, 0, 0], "soften": false,
                                              "relax": false, "head_yaw": 0.3}]}"#,
        );
        let f = e.frame_at(0.0).expect("playing");
        assert_eq!(f.head, [0.0, 0.0, 0.3, 0.0]);
        assert_eq!(f.body, [0.0; 3]);
    }

    #[test]
    fn a_file_out_of_order_or_empty_is_refused() {
        assert!(Emotion::parse(r#"{"keyframes": []}"#, None).is_err());
        assert!(
            Emotion::parse(r#"{"keyframes": [{"t": 0.2}, {"t": 0.1}]}"#, None).is_err(),
            "keyframes out of order would play backwards"
        );
    }

    /// Asked once, at its keyframe: the sit is a toggle, and a second request would stand the
    /// robot back up.
    #[test]
    fn the_sit_is_due_once_at_its_keyframe() {
        let e = Arc::new(emotion(
            r#"{"keyframes": [{"t": 0.0}, {"t": 0.3, "skill": "sit"}, {"t": 1.0, "skill": "sit"}]}"#,
        ));
        let t0 = Instant::now();
        let mut p = Playing::start("devastated", e, t0);
        assert!(!p.sit_due(t0));
        assert!(p.sit_due(t0 + std::time::Duration::from_millis(300)));
        assert!(!p.sit_due(t0 + std::time::Duration::from_millis(900)));
    }

    #[test]
    fn the_library_reads_a_directory_and_pairs_each_wav() {
        let dir = tempfile::tempdir().expect("tempdir");
        std::fs::write(
            dir.path().join("yes.json"),
            r#"{"keyframes": [{"t": 0.0}]}"#,
        )
        .unwrap();
        std::fs::write(dir.path().join("yes.wav"), b"RIFF").unwrap();
        std::fs::write(
            dir.path().join("quiet.json"),
            r#"{"keyframes": [{"t": 0.0}]}"#,
        )
        .unwrap();
        std::fs::write(dir.path().join("broken.json"), "{").unwrap();
        let library = Library::load(dir.path());
        assert_eq!(library.names().collect::<Vec<_>>(), ["quiet", "yes"]);
        let (_, yes) = library.get(library.index("yes").unwrap()).unwrap();
        assert_eq!(yes.sound(), Some(dir.path().join("yes.wav").as_path()));
        let (_, quiet) = library.get(library.index("quiet").unwrap()).unwrap();
        assert_eq!(quiet.sound(), None);
        assert!(
            Library::load(&dir.path().join("absent"))
                .names()
                .next()
                .is_none()
        );
    }

    /// The robot's own folder adds to the shipped set and wins a name they share, and either
    /// may be missing.
    #[test]
    fn the_robots_own_emotions_go_on_top_of_the_shipped_ones() {
        let (shipped, own) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        let key = r#"{"keyframes": [{"t": 0.0}]}"#;
        for name in ["no", "yes"] {
            std::fs::write(shipped.path().join(format!("{name}.json")), key).unwrap();
        }
        std::fs::write(own.path().join("yes.json"), key).unwrap();
        std::fs::write(own.path().join("yes.wav"), b"RIFF").unwrap();
        std::fs::write(own.path().join("sad.json"), key).unwrap();

        let library = Library::layered(shipped.path(), own.path());
        assert_eq!(library.names().collect::<Vec<_>>(), ["no", "yes", "sad"]);
        let (_, yes) = library.get(library.index("yes").unwrap()).unwrap();
        assert_eq!(yes.sound(), Some(own.path().join("yes.wav").as_path()));

        let absent = shipped.path().join("absent");
        assert_eq!(Library::layered(&absent, own.path()).names().count(), 2);
        assert_eq!(Library::layered(shipped.path(), &absent).names().count(), 2);
    }

    /// The vendored set parses: every file the release ships is one robotd plays, with its
    /// sound, including the four the pad binds by default.
    #[test]
    fn the_shipped_emotions_all_load() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("emotions");
        let files = std::fs::read_dir(&dir)
            .unwrap()
            .filter(|e| {
                e.as_ref()
                    .unwrap()
                    .path()
                    .extension()
                    .is_some_and(|x| x == "json")
            })
            .count();
        let library = Library::load(&dir);
        assert_eq!(library.names().count(), files, "one skipped");
        for name in ["yes", "no", "excited", "devastated"] {
            let (_, e) = library.get(library.index(name).expect(name)).unwrap();
            assert!(e.sound().is_some(), "{name} has no sound");
        }
        // Every shipped sound says the voice it was made in, or a duck would sing it in that one.
        for name in library.names() {
            let (_, e) = library.get(library.index(name).unwrap()).unwrap();
            assert_eq!(
                e.voice_seed,
                Some(4_145_077_059),
                "{name} does not say its voice"
            );
        }
    }

    /// A sound made in another voice is sung again in this duck's, and played from there once it
    /// is; one in this duck's own voice, or one that does not say, plays as it is.
    #[test]
    fn a_sound_made_in_another_voice_is_sung_in_this_ducks() {
        let (shipped, out) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        let tone: Vec<f32> = (0..sounds::SR as usize / 2)
            .map(|i| 0.5 * (std::f32::consts::TAU * 238.0 * i as f32 / sounds::SR as f32).sin())
            .collect();
        let own = sounds::Personality::from_seed(21);
        let key = r#""keyframes": [{"t": 0.0}]"#;
        for (name, seed) in [("other", "4145077059"), ("mine", "21"), ("unsaid", "")] {
            let json = if seed.is_empty() {
                format!("{{{key}}}")
            } else {
                format!(r#"{{"voice_seed": {seed}, {key}}}"#)
            };
            std::fs::write(shipped.path().join(format!("{name}.json")), json).unwrap();
            sounds::to_wav(&tone, &shipped.path().join(format!("{name}.wav"))).unwrap();
        }
        let library = Library::load(shipped.path());
        library
            .revoice(own, out.path().to_owned())
            .expect("one to re-voice")
            .join()
            .unwrap();

        let sound = |name: &str| {
            let (_, e) = library.get(library.index(name).unwrap()).unwrap();
            e.sound().unwrap().to_owned()
        };
        assert_eq!(sound("other"), out.path().join("other.wav"));
        let sung = sounds::read_wav(&sound("other")).unwrap();
        assert_eq!(
            sung.len(),
            tone.len(),
            "the same length, so it stays on its keyframes"
        );
        assert_ne!(
            sung,
            sounds::read_wav(&shipped.path().join("other.wav")).unwrap()
        );
        assert_eq!(sound("mine"), shipped.path().join("mine.wav"));
        assert_eq!(sound("unsaid"), shipped.path().join("unsaid.wav"));
        assert_eq!(
            std::fs::read_dir(out.path()).unwrap().count(),
            1,
            "nothing else written"
        );
    }
}
