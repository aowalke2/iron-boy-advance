mod common;

const ENTRY_BRANCH_TO_PROGRAM: u32 = 0xEA00002E;
const HEADER_SIZE: usize = 0xC0;
const HEADER_CHECKSUM_START: usize = 0xA0;
const HEADER_CHECKSUM_END: usize = 0xBC;
const HEADER_CHECKSUM_OFFSET: usize = 0xBD;
const HEADER_CHECKSUM_BIAS: u8 = 0x19;
const MINIMUM_ROM_SIZE: usize = 0x1000;

const PROGRAM: &[u8] = include_bytes!("self_modifying.bin");

fn build_rom(program: &[u8]) -> Vec<u8> {
    let mut rom = vec![0u8; HEADER_SIZE];
    rom[0..4].copy_from_slice(&ENTRY_BRANCH_TO_PROGRAM.to_le_bytes());

    let mut checksum = 0u8;
    for byte in &rom[HEADER_CHECKSUM_START..=HEADER_CHECKSUM_END] {
        checksum = checksum.wrapping_sub(*byte);
    }
    rom[HEADER_CHECKSUM_OFFSET] = checksum.wrapping_sub(HEADER_CHECKSUM_BIAS);

    rom.extend_from_slice(program);
    rom.resize(rom.len().max(MINIMUM_ROM_SIZE), 0);
    rom
}

mod rom_output {
    use super::{PROGRAM, build_rom, common::Headless};
    use ironboyadvance::ExecutionMode;
    use std::{
        env, fs, process,
        sync::atomic::{AtomicUsize, Ordering},
    };

    const RESULT_BASE: u32 = 0x0300_0100;
    const FUNCTION_ONE_RESULT: u32 = 1;
    const OVERWRITTEN_WITH_FUNCTION_TWO_RESULT: u32 = 2;
    const SELF_REWRITING_FUNCTION_RESULT: u32 = 2;
    const EXPECTED_RESULTS: [u32; 3] = [
        FUNCTION_ONE_RESULT,
        OVERWRITTEN_WITH_FUNCTION_TWO_RESULT,
        SELF_REWRITING_FUNCTION_RESULT,
    ];

    static ROM_COUNT: AtomicUsize = AtomicUsize::new(0);

    fn load_program(program: &[u8], mode: ExecutionMode) -> Headless {
        let count = ROM_COUNT.fetch_add(1, Ordering::Relaxed);
        let directory = env::temp_dir()
            .join("ironboyadvance-tests")
            .join(format!("rom-{}-{}", process::id(), count));
        fs::create_dir_all(&directory).unwrap_or_else(|error| panic!("failed to create {directory:?}: {error}"));

        let path = directory.join("program.gba");
        fs::write(&path, build_rom(program)).unwrap_or_else(|error| panic!("failed to write {path:?}: {error}"));

        let headless = Headless::load_with(&path.to_string_lossy(), mode);
        fs::remove_dir_all(&directory).unwrap_or_else(|error| panic!("failed to remove {directory:?}: {error}"));
        headless
    }

    fn read_word(headless: &Headless, address: u32) -> u32 {
        let bytes = [0, 1, 2, 3].map(|offset| headless.read_memory(address + offset));
        u32::from_le_bytes(bytes)
    }

    fn run_results(mode: ExecutionMode) -> [u32; 3] {
        let mut headless = load_program(PROGRAM, mode);
        headless.run_frames(2);
        [0, 4, 8].map(|offset| read_word(&headless, RESULT_BASE + offset))
    }

    #[test]
    fn interpreter_sees_rewritten_code() {
        assert_eq!(run_results(ExecutionMode::Interpreter), EXPECTED_RESULTS);
    }

    #[cfg(target_arch = "aarch64")]
    #[test]
    fn jit_sees_rewritten_code() {
        assert_eq!(run_results(ExecutionMode::Jit), EXPECTED_RESULTS);
    }
}

#[cfg(target_arch = "aarch64")]
mod trace_compare {
    use super::{PROGRAM, build_rom};
    use ironboyadvance::System;
    use ironboyadvance_arm7tdmi_interpreter::Interpreter;
    use ironboyadvance_arm7tdmi_jit::JitCompiler;
    use ironboyadvance_gba::{CYCLES_PER_FRAME, GameBoyAdvance, TraceLine};
    use std::env;

    const TRACED_CYCLES: usize = 2 * CYCLES_PER_FRAME;

    fn interpreter_lines() -> Vec<TraceLine> {
        let path = env::temp_dir().join("interpreter-trace.gba");
        let mut gba = GameBoyAdvance::new(path, build_rom(PROGRAM), Vec::new(), 0, false, Interpreter::new()).unwrap();
        gba.start_tracer();
        gba.run(TRACED_CYCLES, 0);
        gba.trace_lines().to_vec()
    }

    fn jit_lines() -> Vec<TraceLine> {
        let path = env::temp_dir().join("jit-trace.gba");
        let mut gba =
            GameBoyAdvance::new(path, build_rom(PROGRAM), Vec::new(), 0, false, JitCompiler::new().unwrap()).unwrap();
        gba.start_tracer();
        gba.run(TRACED_CYCLES, 0);
        gba.trace_lines().to_vec()
    }

    #[test]
    fn interpreter_and_jit_lines_match() {
        let interpreter_lines = interpreter_lines();
        let jit_lines = jit_lines();

        for (position, (interpreter_line, jit_line)) in interpreter_lines.iter().zip(&jit_lines).enumerate() {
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

        assert_eq!(interpreter_lines.len(), jit_lines.len());
    }
}
