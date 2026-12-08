use std::{error::Error, fs};

use clap::Parser;
use ironboyadvance::InputRecording;
use ironboyadvance_execution_compare::compare;
use ironboyadvance_gba::CYCLES_PER_FRAME;

const DEFAULT_FRAMES: usize = 3600;
const FRAMES_BETWEEN_PRESSES: usize = 30;
const FRAMES_HELD: usize = 10;
const IDLE_BUTTONS: u16 = 0x03FF;
const A_PRESSED: u16 = IDLE_BUTTONS & !(1 << 0);
const START_PRESSED: u16 = IDLE_BUTTONS & !(1 << 3);

#[derive(Parser)]
struct LongCompareCli {
    bios: String,
    rom: String,
    #[arg(long)]
    inputs: Option<String>,
}

fn default_recording() -> InputRecording {
    let changes = (0..DEFAULT_FRAMES)
        .step_by(FRAMES_BETWEEN_PRESSES)
        .zip([A_PRESSED, START_PRESSED].into_iter().cycle())
        .flat_map(|(frame, buttons)| [(frame, buttons), (frame + FRAMES_HELD, IDLE_BUTTONS)])
        .collect();

    InputRecording::new(changes, DEFAULT_FRAMES)
}

fn main() -> Result<(), Box<dyn Error>> {
    let cli = LongCompareCli::parse();
    let bios_buffer = fs::read(cli.bios)?;
    let rom_buffer = fs::read(cli.rom)?;
    let recording = match cli.inputs {
        Some(path) => InputRecording::parse(&fs::read_to_string(path)?)?,
        None => default_recording(),
    };
    recording.verify(&rom_buffer, &bios_buffer)?;

    let button_inputs: Vec<(usize, u16)> = recording
        .changes()
        .iter()
        .map(|&(frame, buttons)| (frame * CYCLES_PER_FRAME, buttons))
        .collect();

    compare(rom_buffer, bios_buffer, &button_inputs, recording.frames() * CYCLES_PER_FRAME)?;
    println!("passed: no mismatch in {} frames", recording.frames());

    Ok(())
}
