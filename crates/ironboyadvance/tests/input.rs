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
