use std::error::Error;

use clap::Parser;
use ironboyadvance::ExecutionMode;
use ironboyadvance_execution_compare::{LoadedRun, RunOptions, bench};

fn main() -> Result<(), Box<dyn Error>> {
    let LoadedRun {
        rom_buffer,
        bios_buffer,
        recording,
    } = RunOptions::parse().load()?;

    for mode in [ExecutionMode::Interpreter, ExecutionMode::Jit] {
        bench(mode, &rom_buffer, &bios_buffer, &recording)?;
    }

    Ok(())
}
