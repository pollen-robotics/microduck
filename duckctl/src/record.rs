//! `duckctl record`: the robot's camera and microphone into one file on this machine, with nothing
//! new on the robot.
//!
//! The two tracks arrive by different roads, because `mediad` owns the camera and does not carry
//! the microphone:
//!
//! - **video** is the WebRTC stream every consumer gets. `gst-launch-1.0` runs a `webrtcsrc`
//!   against [`console::program_tunnel`](crate::console::program_tunnel) — the same authenticated
//!   gateway `duckctl open` goes through — and asks for H.264, which is written as it arrives,
//!   never decoded or re-encoded;
//! - **audio** is `arecord` on the robot over ssh, raw PCM on its stdout, piped into the same
//!   `gst-launch-1.0` on its stdin and encoded here.
//!
//! # A hard stop, then a remux
//!
//! `webrtcsrc` does not pass an EOS through, so `gst-launch -e` cannot finish a file: it waits
//! forever. Recording therefore stops hard, into Matroska — which is written as it goes and stays
//! playable however it is cut off — and a second, offline `gst-launch-1.0` remuxes that into the
//! file asked for, which is where the duration and the seek index get written. The audio codec is
//! chosen for the final container: AAC for `.mp4`, so QuickTime opens it; Opus for `.mkv`. If the
//! remux fails the partial recording is kept, and the error names it.
//!
//! # Lining the two tracks up
//!
//! Video is stamped in the pipeline's running time, which starts when `gst-launch` says it is
//! setting the pipeline to PLAYING. Audio is stamped from its sample count, starting at zero — so
//! the first audio sample is put where it actually arrived by writing that much silence ahead of
//! it. What is left is the difference between WebRTC's latency and ssh's, around a tenth of a
//! second, and `--av-offset` corrects it by hand.

use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::time::{Duration, Instant};

use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::process::{Child, Command};

const GST_LAUNCH: &str = "gst-launch-1.0";

/// What `arecord` is asked for, and what `rawaudioparse` is told it is getting. Mono, because the
/// face board has one microphone; 48 kHz, because Opus wants it and AAC takes it.
const RATE: u32 = 48_000;
const BYTES_PER_SECOND: u64 = RATE as u64 * 2;

/// The container asked for, from the output's extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Container {
    Mp4,
    Mkv,
}

impl Container {
    pub fn of(path: &Path) -> Result<Self, String> {
        match path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase)
            .as_deref()
        {
            Some("mp4") => Ok(Self::Mp4),
            Some("mkv") => Ok(Self::Mkv),
            _ => Err(format!(
                "{} is neither .mp4 nor .mkv. `.mp4` plays anywhere, QuickTime included; `.mkv` \
                 is the same recording with Opus audio.",
                path.display()
            )),
        }
    }

    fn audio_encoder(self) -> &'static str {
        match self {
            Self::Mp4 => "avenc_aac",
            Self::Mkv => "opusenc",
        }
    }

    /// What the remux puts between the demuxer and the muxer, so the muxer is given complete caps.
    /// Without it Matroska waits forever on Opus that has come straight off a demuxer.
    fn audio_parser(self) -> &'static str {
        match self {
            Self::Mp4 => "aacparse",
            Self::Mkv => "opusparse",
        }
    }

    fn muxer(self) -> &'static str {
        match self {
            Self::Mp4 => "mp4mux",
            Self::Mkv => "matroskamux",
        }
    }
}

/// Where the microphone is read: `ssh <login> arecord -D <device>`.
pub struct Audio {
    pub login: String,
    pub device: String,
}

pub struct Recording {
    pub out: PathBuf,
    pub container: Container,
    pub audio: Option<Audio>,
    pub duration: Option<Duration>,
    /// Milliseconds the audio is moved later by; negative moves it earlier.
    pub av_offset_ms: i64,
}

/// Fail before the robot is searched for, rather than after: a laptop without the plugins is the
/// likeliest reason this command cannot work, and saying so costs no Bluetooth scan.
pub fn check_tools(container: Container, audio: bool) -> Result<(), String> {
    let mut wanted = vec!["webrtcsrc", "h264parse", "matroskamux", "matroskademux"];
    if container == Container::Mp4 {
        wanted.push("mp4mux");
    }
    if audio {
        wanted.extend([
            "fdsrc",
            "rawaudioparse",
            container.audio_encoder(),
            container.audio_parser(),
        ]);
    }
    let missing: Vec<&str> = wanted
        .into_iter()
        .filter(|element| {
            !std::process::Command::new("gst-inspect-1.0")
                .args(["--exists", element])
                .status()
                .is_ok_and(|s| s.success())
        })
        .collect();
    if missing.is_empty() {
        return Ok(());
    }
    Err(format!(
        "GStreamer on this machine is missing {}. `duckctl record` runs `{GST_LAUNCH}` here and \
         needs gst-plugins-rs's `webrtc` plugin for `webrtcsrc`: on macOS `brew install \
         gstreamer` has everything; on Linux, the `-good`, `-bad` and `libav` plugins and a \
         gst-plugins-rs that includes `webrtc`.",
        missing.join(", ")
    ))
}

/// The partial recording, beside the file asked for: `clip.mp4` records into `clip.mp4.part.mkv`.
fn part_path(out: &Path) -> PathBuf {
    let mut name = out.file_name().unwrap_or_default().to_os_string();
    name.push(".part.mkv");
    out.with_file_name(name)
}

/// The recording pipeline, one `gst-launch-1.0` argument per element so a path with spaces in it
/// survives: `gst_parse_launchv` escapes each argument before joining them.
fn record_args(signalling: &str, part: &Path, audio: Option<Container>) -> Vec<String> {
    let mut args: Vec<String> = [
        "webrtcsrc",
        "name=src",
        "connect-to-first-producer=true",
        &format!("signaller::uri={signalling}"),
        // H.264 only, so the pad can be linked encoded: `webrtcsrc` decodes only when downstream
        // will not take what is on the wire.
        "video-codecs=<H264>",
        "src.video_0",
        "!",
        "video/x-h264",
        "!",
        "h264parse",
        "!",
        "queue",
        "!",
        "mux.",
    ]
    .map(String::from)
    .to_vec();
    if let Some(container) = audio {
        args.extend(
            [
                "fdsrc",
                "fd=0",
                "!",
                "rawaudioparse",
                "format=pcm",
                "pcm-format=s16le",
                &format!("sample-rate={RATE}"),
                "num-channels=1",
                "!",
                "audioconvert",
                "!",
                container.audio_encoder(),
                "!",
                "queue",
                "!",
                "mux.",
            ]
            .map(String::from),
        );
    }
    args.extend(
        [
            "matroskamux",
            "name=mux",
            "!",
            "filesink",
            // Every buffer reaches the disk as it is muxed, so stopping hard loses nothing that
            // was already recorded.
            "buffer-mode=unbuffered",
            &format!("location={}", part.display()),
        ]
        .map(String::from),
    );
    args
}

/// The remux, Matroska to `container`. The queues are unbounded on purpose: a recording stopped
/// hard has tracks that end apart, and with the default one-second queues the muxer waits on the
/// track that has ended while the other fills its queue — a deadlock. They hold that difference
/// and nothing more.
fn remux_args(part: &Path, out: &Path, container: Container, audio: bool) -> Vec<String> {
    let queue = [
        "queue",
        "max-size-time=0",
        "max-size-buffers=0",
        "max-size-bytes=0",
    ];
    let mut args: Vec<String> = vec![
        "filesrc".into(),
        format!("location={}", part.display()),
        "!".into(),
        "matroskademux".into(),
        "name=d".into(),
        "d.video_0".into(),
        "!".into(),
    ];
    args.extend(queue.map(String::from));
    args.extend(["!", "h264parse", "!", "mux."].map(String::from));
    if audio {
        args.extend(["d.audio_0".into(), "!".into()]);
        args.extend(queue.map(String::from));
        args.extend(["!", container.audio_parser(), "!", "mux."].map(String::from));
    }
    args.extend([
        container.muxer().into(),
        "name=mux".into(),
        "!".into(),
        "filesink".into(),
        format!("location={}", out.display()),
    ]);
    args
}

/// The `arecord` command line run on the robot.
fn arecord_command(device: &str) -> String {
    format!("arecord -q -D {device} -f S16_LE -r {RATE} -c 1 -t raw")
}

/// How much silence goes ahead of the first audio sample, or (negative) how many bytes of audio are
/// dropped, to put it where it arrived. Whole samples, so the stream stays aligned.
fn lead_in_bytes(arrived_after: Duration, av_offset_ms: i64) -> i64 {
    let ms = arrived_after.as_millis() as i64 + av_offset_ms;
    (ms * BYTES_PER_SECOND as i64 / 1000) & !1
}

pub async fn run(
    recording: Recording,
    signalling: String,
    tunnel: impl std::future::Future<Output = Result<(), std::io::Error>>,
) -> Result<(), Box<dyn std::error::Error>> {
    let part = part_path(&recording.out);
    let audio_container = recording.audio.as_ref().map(|_| recording.container);

    let mut gst = Command::new(GST_LAUNCH)
        .args(record_args(&signalling, &part, audio_container))
        .stdin(if audio_container.is_some() {
            Stdio::piped()
        } else {
            Stdio::null()
        })
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        // Its narration is matched below, so it is asked for untranslated: with no `LANG`, macOS
        // hands gettext the system language and PLAYING is announced in French.
        .env("LC_ALL", "C")
        .kill_on_drop(true)
        .spawn()
        .map_err(|e| format!("could not run {GST_LAUNCH}: {e}"))?;

    // `gst-launch` narrates its state changes on stdout. The one that matters is PLAYING: it is
    // running time zero, which the audio is lined up against. The rest is drained and dropped.
    // The tunnel is served meanwhile: `webrtcsrc` reaches PLAYING only once it has signalled
    // through it.
    tokio::pin!(tunnel);
    let mut lines = BufReader::new(gst.stdout.take().expect("piped")).lines();
    let playing = loop {
        let line = tokio::select! {
            line = lines.next_line() => line?,
            result = &mut tunnel => {
                result?;
                return Err("the tunnel to the robot closed before the video started".into());
            }
        };
        match line {
            Some(line) if line.starts_with("Setting pipeline to PLAYING") => break Instant::now(),
            Some(_) => continue,
            None => return Err(failed(&mut gst, &part).await.into()),
        }
    };
    tokio::spawn(async move { while let Ok(Some(_)) = lines.next_line().await {} });

    let mut ssh = match (&recording.audio, gst.stdin.take()) {
        (Some(audio), Some(stdin)) => {
            Some(start_audio(audio, stdin, playing, recording.av_offset_ms)?)
        }
        _ => None,
    };

    eprintln!(
        "recording into {}{} — Ctrl-C to stop",
        part.display(),
        match recording.duration {
            Some(d) => format!(" for {}s", d.as_secs()),
            None => String::new(),
        }
    );
    let stop = async {
        match recording.duration {
            Some(d) => tokio::time::sleep(d).await,
            None => std::future::pending().await,
        }
    };
    let ended_itself = tokio::select! {
        status = gst.wait() => Some(status?),
        _ = tokio::signal::ctrl_c() => None,
        _ = stop => None,
        result = &mut tunnel => {
            result?;
            None
        }
    };

    // On Ctrl-C the terminal has sent SIGINT to `gst-launch` and `ssh` too; on a duration nothing
    // has. Either way they are made to stop now — the file is written unbuffered, and a hard stop
    // is the only stop `webrtcsrc` allows (the module comment).
    if let Some(ssh) = ssh.as_mut() {
        let _ = ssh.start_kill();
        let _ = ssh.wait().await;
    }
    if ended_itself.is_none() {
        let _ = gst.start_kill();
        let _ = gst.wait().await;
    }
    if let Some(status) = ended_itself
        && !status.success()
    {
        return Err(format!(
            "{GST_LAUNCH} stopped on its own ({status}); what it said is above. Anything recorded \
             is in {}.",
            part.display()
        )
        .into());
    }

    if !std::fs::metadata(&part).is_ok_and(|m| m.len() > 0) {
        return Err(
            "nothing was recorded: the robot's video never arrived. `duckctl open` shows whether \
             its camera streams at all."
                .into(),
        );
    }
    eprintln!("stopped; writing {}", recording.out.display());
    let remux = Command::new(GST_LAUNCH)
        .arg("-q")
        .args(remux_args(
            &part,
            &recording.out,
            recording.container,
            audio_container.is_some(),
        ))
        .stdin(Stdio::null())
        .output()
        .await?;
    if !remux.status.success() {
        return Err(format!(
            "the recording is in {}, but writing {} from it failed:\n{}{}",
            part.display(),
            recording.out.display(),
            String::from_utf8_lossy(&remux.stdout),
            String::from_utf8_lossy(&remux.stderr),
        )
        .into());
    }
    let _ = std::fs::remove_file(&part);
    println!("{}", recording.out.display());
    Ok(())
}

/// Why `gst-launch` exited before it reached PLAYING — it has said so on stderr already.
async fn failed(gst: &mut Child, part: &Path) -> String {
    let status = gst.wait().await.map(|s| s.to_string()).unwrap_or_default();
    let _ = std::fs::remove_file(part);
    format!("{GST_LAUNCH} did not start ({status}); what it said is above")
}

async fn write_silence(
    sink: &mut tokio::process::ChildStdin,
    mut bytes: usize,
) -> std::io::Result<()> {
    let silence = [0u8; 8192];
    while bytes > 0 {
        let take = bytes.min(silence.len());
        sink.write_all(&silence[..take]).await?;
        bytes -= take;
    }
    Ok(())
}

/// Start `arecord` on the robot and pump its PCM into `gst-launch`, lined up against `playing`.
fn start_audio(
    audio: &Audio,
    mut sink: tokio::process::ChildStdin,
    playing: Instant,
    av_offset_ms: i64,
) -> Result<Child, Box<dyn std::error::Error>> {
    let mut ssh = Command::new("ssh")
        .arg(&audio.login)
        .arg(arecord_command(&audio.device))
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .kill_on_drop(true)
        .spawn()
        .map_err(|e| format!("could not run ssh: {e}"))?;
    let mut source = ssh.stdout.take().expect("piped");
    tokio::spawn(async move {
        let mut chunk = vec![0u8; 8192];
        let mut first = true;
        // Bytes still to drop from the start, when the offset moves the audio earlier than it
        // arrived.
        let mut skip = 0usize;
        loop {
            let n = match source.read(&mut chunk).await {
                Ok(0) | Err(_) => {
                    if first {
                        eprintln!("the robot sent no audio; the recording has video only");
                    }
                    return;
                }
                Ok(n) => n,
            };
            if first {
                first = false;
                let lead = lead_in_bytes(playing.elapsed(), av_offset_ms);
                if lead < 0 {
                    skip = lead.unsigned_abs() as usize;
                } else if write_silence(&mut sink, lead as usize).await.is_err() {
                    return;
                }
            }
            let dropped = skip.min(n);
            skip -= dropped;
            if sink.write_all(&chunk[dropped..n]).await.is_err() {
                return;
            }
        }
    });
    Ok(ssh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_extension_picks_the_container() {
        assert_eq!(Container::of(Path::new("a.mp4")), Ok(Container::Mp4));
        assert_eq!(Container::of(Path::new("a.MKV")), Ok(Container::Mkv));
        assert!(Container::of(Path::new("a.mov")).is_err());
        assert!(Container::of(Path::new("clip")).is_err());
    }

    #[test]
    fn the_partial_recording_sits_beside_the_output() {
        assert_eq!(
            part_path(Path::new("/x/clip.mp4")),
            Path::new("/x/clip.mp4.part.mkv")
        );
        assert_eq!(
            part_path(Path::new("clip.mkv")),
            Path::new("clip.mkv.part.mkv")
        );
    }

    /// A path with a space stays one argument, which `gst-launch` escapes rather than splits.
    #[test]
    fn the_output_path_is_one_argument() {
        let args = record_args("ws://127.0.0.1:1/t", Path::new("/a b/c.part.mkv"), None);
        assert!(args.contains(&"location=/a b/c.part.mkv".to_owned()));
        assert!(!args.contains(&"fdsrc".to_owned()));
    }

    #[test]
    fn audio_is_encoded_for_the_container_it_ends_up_in() {
        let mp4 = record_args("ws://x", Path::new("p"), Some(Container::Mp4));
        assert!(mp4.contains(&"avenc_aac".to_owned()));
        let mkv = record_args("ws://x", Path::new("p"), Some(Container::Mkv));
        assert!(mkv.contains(&"opusenc".to_owned()));
        assert!(
            remux_args(Path::new("p"), Path::new("o.mp4"), Container::Mp4, true)
                .contains(&"d.audio_0".to_owned())
        );
        assert!(
            !remux_args(Path::new("p"), Path::new("o.mp4"), Container::Mp4, false)
                .contains(&"d.audio_0".to_owned())
        );
    }

    #[test]
    fn the_lead_in_is_whole_samples_and_the_offset_moves_it() {
        assert_eq!(lead_in_bytes(Duration::from_millis(500), 0), 48_000);
        assert_eq!(lead_in_bytes(Duration::from_millis(500), 100), 57_600);
        assert_eq!(lead_in_bytes(Duration::from_millis(100), -300), -19_200);
        assert_eq!(lead_in_bytes(Duration::from_micros(10_417), 0) % 2, 0);
    }
}
