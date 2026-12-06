mod common;

const PROGRAM: &[u8] = include_bytes!("roms/input.bin");

mod rom_output {
    use super::{PROGRAM, common::rom::load_program};
    use ironboyadvance::ExecutionMode;

    const PRESSED_RESULT: u32 = 0x0300_0100;
    const RELEASED_RESULT: u32 = 0x0300_0104;
    const IDLE_BUTTONS: u16 = 0x03FF;
    const START_BIT: u16 = 1 << 3;

    fn run_results(mode: ExecutionMode) -> [[u32; 2]; 3] {
        let mut headless = load_program(PROGRAM, mode);
        let mut run_with = |buttons: u16| {
            headless.set_buttons(buttons);
            headless.run_frame();
            [PRESSED_RESULT, RELEASED_RESULT].map(|address| headless.read_word(address))
        };

        [IDLE_BUTTONS, IDLE_BUTTONS & !START_BIT, IDLE_BUTTONS].map(&mut run_with)
    }

    const EXPECTED_RESULTS: [[u32; 2]; 3] = [[0, 0], [START_BIT as u32, 0], [START_BIT as u32, 1]];

    #[test]
    fn interpreter_sees_buttons() {
        assert_eq!(run_results(ExecutionMode::Interpreter), EXPECTED_RESULTS);
    }

    #[cfg(target_arch = "aarch64")]
    #[test]
    fn jit_sees_buttons() {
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
    const RELEASE_SEEN_REGISTER: usize = 2;
    const RELEASE_SEEN: u32 = 1;
    const BUTTON_INPUTS: [(usize, u16); 10] = [
        (50_000, 0x03F7),
        (90_000, 0x03FF),
        (150_000, 0x03FE),
        (190_000, 0x03FF),
        (250_000, 0x03FD),
        (290_000, 0x03FF),
        (350_000, 0x03BF),
        (390_000, 0x03FF),
        (450_000, 0x037F),
        (490_000, 0x03FF),
    ];

    #[test]
    fn interpreter_and_jit_lines_match() {
        let (interpreter_lines, jit_lines) = trace_lines(build_rom(PROGRAM), TRACED_FRAMES, &BUTTON_INPUTS);
        assert_traces_match(&interpreter_lines, &jit_lines, TRACED_FRAMES);

        let last_line = interpreter_lines.last().expect("no lines were traced");
        assert_eq!(
            last_line.cpu_snapshot().general_registers()[RELEASE_SEEN_REGISTER],
            RELEASE_SEEN,
            "the rom did not see a press and a release"
        );
    }
}
