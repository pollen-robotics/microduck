//! A recording through the pet worker, exactly as `robotd` runs it on the mic: the sentry, its
//! gate and the petting classifier. One line per event, in the order heard, then a count.
//!
//! ```text
//! arecord -D plughw:aic3104,0 -f S16_LE -r 16000 -c 1 -t raw > take.pcm
//! pet-replay --model pet_detect.onnx take.pcm
//! ```
//!
//! The recording is read as fast as the disk allows; the sentry and the classifier count samples,
//! not wall time, so what they hear is what they would hear live, only sooner.

use std::path::PathBuf;
use std::time::Duration;

use anyhow::Result;
use clap::Parser;
use pet_detect::PettingEvent;
use pet_detect::worker::{AudioSource, PetConfig, PetHandle, SoundEvent};

#[derive(Parser)]
#[command(
    name = "pet-replay",
    about = "Play a recording through the pet worker: petting, voices and noises",
    version
)]
struct Args {
    /// 16-bit signed LE mono PCM at 16 kHz, as `arecord -t raw` writes it.
    recording: PathBuf,
    /// Path to the trained ONNX model.
    #[arg(
        long,
        default_value = "/opt/robot/daemon/current/models/pet_detect.onnx"
    )]
    model: PathBuf,
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_writer(std::io::stderr)
        .init();
    let args = Args::parse();
    let handle = PetHandle::spawn(PetConfig {
        source: AudioSource::File(args.recording),
        model_path: args.model,
        ..PetConfig::default()
    })?;
    let (mut petting, mut voices, mut noises) = (0u32, 0u32, 0u32);
    loop {
        // Checked before draining, so the events of the last read are not left behind.
        let done = handle.finished();
        while let Some(ev) = handle.try_recv_event() {
            if ev == PettingEvent::Start {
                petting += 1;
            }
            println!("petting {ev:?}");
        }
        while let Some(ev) = handle.try_recv_sound() {
            match ev {
                SoundEvent::Voice => voices += 1,
                SoundEvent::Noise => noises += 1,
            }
            println!("sound {ev:?}");
        }
        if done {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    handle.shutdown();
    println!("{petting} petting, {voices} voices, {noises} noises");
    Ok(())
}
