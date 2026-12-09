use std::error::Error;

use clap::Parser;
use ironboyadvance_execution_compare::{LoadedRun, RunOptions, compare};
use ironboyadvance_gba::CYCLES_PER_FRAME;

fn main() -> Result<(), Box<dyn Error>> {
    let LoadedRun {
        rom_buffer,
        bios_buffer,
        recording,
    } = RunOptions::parse().load()?;

    let button_inputs: Vec<(usize, u16)> = recording
        .changes()
        .iter()
        .map(|&(frame, buttons)| (frame * CYCLES_PER_FRAME, buttons))
        .collect();

    compare(rom_buffer, bios_buffer, &button_inputs, recording.frames() * CYCLES_PER_FRAME)?;
    println!("passed: no mismatch in {} frames", recording.frames());

    Ok(())
}
