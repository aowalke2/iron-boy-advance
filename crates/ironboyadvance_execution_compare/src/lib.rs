use std::{
    env,
    error::Error,
    fs, io,
    path::PathBuf,
    process,
    sync::atomic::{AtomicUsize, Ordering},
};

use clap::Parser;
use ironboyadvance::InputRecording;

mod bench;
mod compare;

pub use bench::bench;
pub use compare::compare;

pub(crate) const IDLE_BUTTONS: u16 = 0x03FF;

const DEFAULT_FRAMES: usize = 3600;
const FRAMES_BETWEEN_PRESSES: usize = 30;
const FRAMES_HELD: usize = 10;
const A_PRESSED: u16 = IDLE_BUTTONS & !(1 << 0);
const START_PRESSED: u16 = IDLE_BUTTONS & !(1 << 3);

static TEMP_COUNT: AtomicUsize = AtomicUsize::new(0);

pub(crate) fn fresh_temp_directory() -> io::Result<PathBuf> {
    let count = TEMP_COUNT.fetch_add(1, Ordering::Relaxed);
    let directory = env::temp_dir()
        .join("ironboyadvance-compare")
        .join(format!("{}-{}", process::id(), count));
    fs::create_dir_all(&directory)?;
    Ok(directory)
}

#[derive(Parser)]
pub struct RunOptions {
    bios: String,
    rom: String,
    #[arg(long)]
    inputs: Option<String>,
}

pub struct LoadedRun {
    pub rom_buffer: Vec<u8>,
    pub bios_buffer: Vec<u8>,
    pub recording: InputRecording,
}

fn default_recording() -> InputRecording {
    let changes = (0..DEFAULT_FRAMES)
        .step_by(FRAMES_BETWEEN_PRESSES)
        .zip([A_PRESSED, START_PRESSED].into_iter().cycle())
        .flat_map(|(frame, buttons)| [(frame, buttons), (frame + FRAMES_HELD, IDLE_BUTTONS)])
        .collect();

    InputRecording::new(changes, DEFAULT_FRAMES)
}

impl RunOptions {
    pub fn load(self) -> Result<LoadedRun, Box<dyn Error>> {
        let bios_buffer = fs::read(self.bios)?;
        let rom_buffer = fs::read(self.rom)?;
        let recording = match self.inputs {
            Some(path) => InputRecording::parse(&fs::read_to_string(path)?)?,
            None => default_recording(),
        };
        recording.verify(&rom_buffer, &bios_buffer)?;

        Ok(LoadedRun {
            rom_buffer,
            bios_buffer,
            recording,
        })
    }
}
