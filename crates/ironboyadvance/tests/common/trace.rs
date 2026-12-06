use ironboyadvance::System;
use ironboyadvance_arm7tdmi_interpreter::Interpreter;
use ironboyadvance_arm7tdmi_jit::JitCompiler;
use ironboyadvance_gba::{CYCLES_PER_FRAME, GameBoyAdvance, TraceLine};

use super::files::{fresh_temp_directory, remove_temp_directory};

fn interpreter_lines(rom: Vec<u8>, frames: usize, button_inputs: &[(usize, u16)]) -> Vec<TraceLine> {
    let directory = fresh_temp_directory();
    let path = directory.join("program.gba");
    let mut gba = GameBoyAdvance::new(path, rom, Vec::new(), 0, false, Interpreter::new()).unwrap();
    gba.start_tracer();

    for &(timestamp, input) in button_inputs {
        gba.handle_pressed_buttons_at(timestamp, input);
    }

    gba.run(frames * CYCLES_PER_FRAME, 0);
    let lines = gba.trace_lines().to_vec();
    remove_temp_directory(&directory);
    lines
}

fn jit_lines(rom: Vec<u8>, frames: usize, button_inputs: &[(usize, u16)]) -> Vec<TraceLine> {
    let directory = fresh_temp_directory();
    let path = directory.join("program.gba");
    let mut gba = GameBoyAdvance::new(path, rom, Vec::new(), 0, false, JitCompiler::new().unwrap()).unwrap();
    gba.start_tracer();

    for &(timestamp, input) in button_inputs {
        gba.handle_pressed_buttons_at(timestamp, input);
    }

    gba.run(frames * CYCLES_PER_FRAME, 0);
    let lines = gba.trace_lines().to_vec();
    remove_temp_directory(&directory);
    lines
}

pub fn trace_lines(rom: Vec<u8>, frames: usize, button_inputs: &[(usize, u16)]) -> (Vec<TraceLine>, Vec<TraceLine>) {
    (
        interpreter_lines(rom.clone(), frames, button_inputs),
        jit_lines(rom, frames, button_inputs),
    )
}

pub fn assert_traces_match(interpreter_lines: &[TraceLine], jit_lines: &[TraceLine], frames: usize) {
    for (position, (interpreter_line, jit_line)) in interpreter_lines.iter().zip(jit_lines).enumerate() {
        if interpreter_line != jit_line {
            println!(
                "previous line: {:#x?}",
                position.checked_sub(1).map(|previous| &interpreter_lines[previous])
            );

            let interpreter_snapshot = interpreter_line.cpu_snapshot();
            let jit_snapshot = jit_line.cpu_snapshot();
            assert_eq!(
                interpreter_snapshot.general_registers(),
                jit_snapshot.general_registers(),
                "general_registers differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.cpsr(),
                jit_snapshot.cpsr(),
                "cpsr differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.spsrs(),
                jit_snapshot.spsrs(),
                "spsrs differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.banked_registers_fiq(),
                jit_snapshot.banked_registers_fiq(),
                "banked_registers_fiq differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.banked_registers_svc(),
                jit_snapshot.banked_registers_svc(),
                "banked_registers_svc differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.banked_registers_abt(),
                jit_snapshot.banked_registers_abt(),
                "banked_registers_abt differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.banked_registers_irq(),
                jit_snapshot.banked_registers_irq(),
                "banked_registers_irq differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.banked_registers_und(),
                jit_snapshot.banked_registers_und(),
                "banked_registers_und differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.pipeline(),
                jit_snapshot.pipeline(),
                "pipeline differs at position {position}"
            );
            assert_eq!(
                interpreter_snapshot.next_memory_access(),
                jit_snapshot.next_memory_access(),
                "next_memory_access differs at position {position}"
            );
            assert_eq!(
                interpreter_line.halted(),
                jit_line.halted(),
                "halted differs at position {position}"
            );
            assert_eq!(
                interpreter_line.timestamp(),
                jit_line.timestamp(),
                "timestamp differs at position {position}"
            );
            assert_eq!(
                interpreter_line, jit_line,
                "a field without its own assert differs at position {position}"
            );
        }
    }

    assert!(
        jit_lines.len() >= interpreter_lines.len(),
        "jit has fewer lines: {} against {}",
        jit_lines.len(),
        interpreter_lines.len()
    );

    let end_time = frames * CYCLES_PER_FRAME;
    for (position, jit_line) in jit_lines.iter().enumerate().skip(interpreter_lines.len()) {
        assert!(
            *jit_line.timestamp() >= end_time,
            "extra jit line at position {position} is before the cycle limit {end_time}: {jit_line:#x?}"
        );
    }
}
