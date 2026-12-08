use std::{
    env,
    error::Error,
    fs, io,
    path::PathBuf,
    process,
    sync::atomic::{AtomicUsize, Ordering},
};

use ironboyadvance::RECORDING_UNIX_SECONDS;
use ironboyadvance_arm7tdmi_interpreter::Interpreter;
use ironboyadvance_arm7tdmi_jit::JitCompiler;
use ironboyadvance_gba::{CYCLES_PER_FRAME, GameBoyAdvance, TraceLine};

use crate::report::assert_lines_match;

mod report;

const PROGRESS_CYCLES: usize = 600 * CYCLES_PER_FRAME;

static TEMP_COUNT: AtomicUsize = AtomicUsize::new(0);

fn fresh_temp_directory() -> io::Result<PathBuf> {
    let count = TEMP_COUNT.fetch_add(1, Ordering::Relaxed);
    let directory = env::temp_dir()
        .join("ironboyadvance-compare")
        .join(format!("{}-{}", process::id(), count));
    fs::create_dir_all(&directory)?;
    Ok(directory)
}

pub fn compare(
    rom_buffer: Vec<u8>,
    bios_buffer: Vec<u8>,
    button_inputs: &[(usize, u16)],
    end: usize,
) -> Result<TraceLine, Box<dyn Error>> {
    let interpreter_directory = fresh_temp_directory()?;
    let jit_directory = fresh_temp_directory()?;

    let mut interpreter = GameBoyAdvance::new(
        interpreter_directory.join("program.gba"),
        rom_buffer.clone(),
        bios_buffer.clone(),
        RECORDING_UNIX_SECONDS,
        Interpreter::new(),
    )?;

    let mut jit = GameBoyAdvance::new(
        jit_directory.join("program.gba"),
        rom_buffer,
        bios_buffer,
        RECORDING_UNIX_SECONDS,
        JitCompiler::new()?,
    )?;

    interpreter.start_tracer();
    jit.start_tracer();

    for &(timestamp, input) in button_inputs {
        interpreter.handle_pressed_buttons_at(timestamp, input);
        jit.handle_pressed_buttons_at(timestamp, input);
    }

    let mut last_line: Option<TraceLine> = None;
    let mut compared_lines = 0;
    let mut next_progress = PROGRESS_CYCLES;
    while jit.elapsed_cycles() < end {
        jit.cycle();
        while interpreter.elapsed_cycles() < jit.elapsed_cycles() {
            interpreter.cycle();
        }

        let interpreter_lines = interpreter.trace_lines();
        let jit_lines = jit.trace_lines();
        assert_lines_match(last_line.as_ref(), &interpreter_lines, &jit_lines, compared_lines);
        assert_eq!(
            interpreter.elapsed_cycles(),
            jit.elapsed_cycles(),
            "elapsed cycles differ after position {compared_lines}"
        );

        compared_lines += interpreter_lines.len();
        last_line = interpreter_lines.into_iter().last().or(last_line);

        if jit.elapsed_cycles() >= next_progress {
            println!("no mismatch after {} frames", jit.elapsed_cycles() / CYCLES_PER_FRAME);
            next_progress += PROGRESS_CYCLES;
        }
    }

    fs::remove_dir_all(interpreter_directory)?;
    fs::remove_dir_all(jit_directory)?;

    last_line.ok_or_else(|| "no lines were traced".into())
}
