use std::{env, error::Error, fs};

use ironboyadvance_execution_compare::compare;
use ironboyadvance_gba::CYCLES_PER_FRAME;

const FRAMES: usize = 3600;
const FRAMES_BETWEEN_PRESSES: usize = 30;
const FRAMES_HELD: usize = 10;
const IDLE_BUTTONS: u16 = 0x03FF;
const A_PRESSED: u16 = IDLE_BUTTONS & !(1 << 0);
const START_PRESSED: u16 = IDLE_BUTTONS & !(1 << 3);

fn default_button_inputs() -> Vec<(usize, u16)> {
    (0..FRAMES)
        .step_by(FRAMES_BETWEEN_PRESSES)
        .zip([A_PRESSED, START_PRESSED].into_iter().cycle())
        .flat_map(|(frame, buttons)| {
            [
                (frame * CYCLES_PER_FRAME, buttons),
                ((frame + FRAMES_HELD) * CYCLES_PER_FRAME, IDLE_BUTTONS),
            ]
        })
        .collect()
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut arguments = env::args().skip(1);
    let bios_path = arguments.next().ok_or("missing bios path")?;
    let rom_path = arguments.next().ok_or("missing rom path")?;
    let bios_buffer = fs::read(bios_path)?;
    let rom_buffer = fs::read(rom_path)?;

    compare(rom_buffer, bios_buffer, &default_button_inputs(), FRAMES * CYCLES_PER_FRAME)?;
    println!("passed: no mismatch in {FRAMES} frames");

    Ok(())
}
