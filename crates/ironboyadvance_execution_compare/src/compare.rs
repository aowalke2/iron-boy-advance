use std::{error::Error, fs};

use ironboyadvance::RECORDING_UNIX_SECONDS;
use ironboyadvance_arm7tdmi::{CpuState, Dissasemble, cpu::Arm7tdmiCpu, testing::TestBus};
use ironboyadvance_arm7tdmi_interpreter::Interpreter;
use ironboyadvance_arm7tdmi_jit::{JitCompiler, decode_arm, decode_thumb};
use ironboyadvance_common::save_state::SaveState;
use ironboyadvance_gba::{CYCLES_PER_FRAME, GameBoyAdvance, TraceLine};

use crate::fresh_temp_directory;

const PROGRESS_CYCLES: usize = 600 * CYCLES_PER_FRAME;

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

fn describe(line: &TraceLine) -> String {
    let mut cpu = Arm7tdmiCpu::new(TestBus::default(), false);
    cpu.load_state(*line.cpu_snapshot());

    let encoding = *line.encoding();
    let program_counter = line.cpu_snapshot().general_registers()[15];
    match cpu.cpsr().state() {
        CpuState::Arm => {
            let address = program_counter.wrapping_sub(8);
            let instruction = decode_arm(encoding).disassemble(&mut cpu);
            format!("{address:#010X} ARM   {encoding:08X} {instruction}")
        }
        CpuState::Thumb => {
            let address = program_counter.wrapping_sub(4);
            let instruction = decode_thumb(encoding as u16).disassemble(&mut cpu);
            format!("{address:#010X} THUMB {encoding:04X}     {instruction}")
        }
    }
}

fn report_mismatch(previous_line: Option<&TraceLine>, interpreter_line: &TraceLine, jit_line: &TraceLine, position: usize) {
    println!("previous line: {previous_line:#x?}");
    if let Some(previous_line) = previous_line {
        println!("suspect:     {}", describe(previous_line));
    }
    println!("interpreter: {}", describe(interpreter_line));
    println!("jit:         {}", describe(jit_line));

    assert_eq!(
        interpreter_line.encoding(),
        jit_line.encoding(),
        "encoding differs at position {position}"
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
        interpreter_snapshot.next_access_pattern(),
        jit_snapshot.next_access_pattern(),
        "next_access_pattern differs at position {position}"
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
        interpreter_line.accesses().len(),
        jit_line.accesses().len(),
        "accesses not the same length at position {position}"
    );
    for (interpreter_access, jit_access) in interpreter_line.accesses().iter().zip(jit_line.accesses().iter()) {
        assert_eq!(interpreter_access, jit_access, "accesses differs at position {position}");
    }

    assert_eq!(
        interpreter_line, jit_line,
        "a field without its own assert differs at position {position}"
    );
}

fn assert_lines_match(
    previous_line: Option<&TraceLine>,
    interpreter_lines: &[TraceLine],
    jit_lines: &[TraceLine],
    first_position: usize,
) {
    for (offset, (interpreter_line, jit_line)) in interpreter_lines.iter().zip(jit_lines).enumerate() {
        if interpreter_line != jit_line {
            let previous_line = match offset.checked_sub(1) {
                Some(previous) => Some(&interpreter_lines[previous]),
                None => previous_line,
            };
            report_mismatch(previous_line, interpreter_line, jit_line, first_position + offset);
        }
    }

    assert_eq!(
        interpreter_lines.len(),
        jit_lines.len(),
        "line counts differ at position {first_position}\ninterpreter: {:#?}\njit: {:#?}",
        interpreter_lines.iter().map(describe).collect::<Vec<_>>(),
        jit_lines.iter().map(describe).collect::<Vec<_>>()
    );
}
