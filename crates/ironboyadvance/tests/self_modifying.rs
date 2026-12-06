mod common;

const PROGRAM: &[u8] = include_bytes!("roms/self_modifying.bin");

mod rom_output {
    use super::{PROGRAM, common::rom::load_program};
    use ironboyadvance::ExecutionMode;

    const RESULT_BASE: u32 = 0x0300_0100;
    const FUNCTION_ONE_RESULT: u32 = 1;
    const OVERWRITTEN_WITH_FUNCTION_TWO_RESULT: u32 = 2;
    const SELF_REWRITING_FUNCTION_RESULT: u32 = 2;
    const EXPECTED_RESULTS: [u32; 3] = [
        FUNCTION_ONE_RESULT,
        OVERWRITTEN_WITH_FUNCTION_TWO_RESULT,
        SELF_REWRITING_FUNCTION_RESULT,
    ];

    fn run_results(mode: ExecutionMode) -> [u32; 3] {
        let mut headless = load_program(PROGRAM, mode);
        headless.run_frames(2);
        [0, 4, 8].map(|offset| headless.read_word(RESULT_BASE + offset))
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
    use super::{
        PROGRAM,
        common::{
            rom::build_rom,
            trace::{assert_traces_match, trace_lines},
        },
    };

    const TRACED_FRAMES: usize = 2;

    #[test]
    fn interpreter_and_jit_lines_match() {
        let (interpreter_lines, jit_lines) = trace_lines(build_rom(PROGRAM), TRACED_FRAMES, &[]);
        assert_traces_match(&interpreter_lines, &jit_lines, TRACED_FRAMES);
    }
}
