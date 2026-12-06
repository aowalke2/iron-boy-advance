use bitfields::bitfield;
use getset::{CopyGetters, Setters};
use ironboyadvance_common::{
    memory::{AccessPattern, AccessWidth, SystemMemoryAccess},
    register_ops::RegisterOps,
};
use tracing::debug;

use crate::system_bus::{PALETTE_RAM_BASE, ROM_WS0_LO, ROM_WS1_LO, ROM_WS2_LO, SRAM_LO, VRAM_BASE, WRAM_BOARD_BASE};

const INDEX_WRAM_BOARD: usize = (WRAM_BOARD_BASE >> 24) as usize;
const INDEX_PALETTE_RAM: usize = (PALETTE_RAM_BASE >> 24) as usize;
const INDEX_VRAM: usize = (VRAM_BASE >> 24) as usize;
const INDEX_ROM_WS0: usize = (ROM_WS0_LO >> 24) as usize;
const INDEX_ROM_WS1: usize = (ROM_WS1_LO >> 24) as usize;
const INDEX_ROM_WS2: usize = (ROM_WS2_LO >> 24) as usize;
const INDEX_SRAM_LO: usize = (SRAM_LO >> 24) as usize;

const GAMEPAK_NON_SEQUENTIAL_CYCLES: [usize; 4] = [4, 3, 2, 8];
const GAMEPAK_WS0_SEQUENTIAL_CYCLES: [usize; 2] = [2, 1];
const GAMEPAK_WS1_SEQUENTIAL_CYCLES: [usize; 2] = [4, 1];
const GAMEPAK_WS2_SEQUENTIAL_CYCLES: [usize; 2] = [8, 1];

struct ClockCycleLuts {
    n_cycles_32_lut: [usize; 16],
    s_cycles_32_lut: [usize; 16],
    n_cycles_16_lut: [usize; 16],
    s_cycles_16_lut: [usize; 16],
}

impl ClockCycleLuts {
    fn new() -> Self {
        let mut n_cycles_16_lut = [1; 16];
        let mut s_cycles_16_lut = [1; 16];
        let mut n_cycles_32_lut = [1; 16];
        let mut s_cycles_32_lut = [1; 16];

        n_cycles_32_lut[INDEX_WRAM_BOARD] = 6;
        s_cycles_32_lut[INDEX_WRAM_BOARD] = 6;
        n_cycles_16_lut[INDEX_WRAM_BOARD] = 3;
        s_cycles_16_lut[INDEX_WRAM_BOARD] = 3;

        n_cycles_32_lut[INDEX_PALETTE_RAM] = 2;
        s_cycles_32_lut[INDEX_PALETTE_RAM] = 2;

        n_cycles_32_lut[INDEX_VRAM] = 2;
        s_cycles_32_lut[INDEX_VRAM] = 2;

        for i in 0..2 {
            n_cycles_16_lut[INDEX_ROM_WS0 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
            n_cycles_16_lut[INDEX_ROM_WS1 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
            n_cycles_16_lut[INDEX_ROM_WS2 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];

            s_cycles_16_lut[INDEX_ROM_WS0 + i] = 1 + GAMEPAK_WS0_SEQUENTIAL_CYCLES[0];
            s_cycles_16_lut[INDEX_ROM_WS1 + i] = 1 + GAMEPAK_WS1_SEQUENTIAL_CYCLES[0];
            s_cycles_16_lut[INDEX_ROM_WS2 + i] = 1 + GAMEPAK_WS2_SEQUENTIAL_CYCLES[0];

            // 1N + 1S
            n_cycles_32_lut[INDEX_ROM_WS0 + i] = n_cycles_16_lut[INDEX_ROM_WS0 + i] + s_cycles_16_lut[INDEX_ROM_WS0 + i];
            n_cycles_32_lut[INDEX_ROM_WS1 + i] = n_cycles_16_lut[INDEX_ROM_WS1 + i] + s_cycles_16_lut[INDEX_ROM_WS1 + i];
            n_cycles_32_lut[INDEX_ROM_WS2 + i] = n_cycles_16_lut[INDEX_ROM_WS2 + i] + s_cycles_16_lut[INDEX_ROM_WS2 + i];

            // 2S
            s_cycles_32_lut[INDEX_ROM_WS0 + i] = 2 * s_cycles_16_lut[INDEX_ROM_WS0 + i];
            s_cycles_32_lut[INDEX_ROM_WS1 + i] = 2 * s_cycles_16_lut[INDEX_ROM_WS1 + i];
            s_cycles_32_lut[INDEX_ROM_WS2 + i] = 2 * s_cycles_16_lut[INDEX_ROM_WS2 + i];

            // SRAM
            n_cycles_16_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
            n_cycles_32_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
            s_cycles_16_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
            s_cycles_32_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[0];
        }

        ClockCycleLuts {
            n_cycles_32_lut,
            s_cycles_32_lut,
            n_cycles_16_lut,
            s_cycles_16_lut,
        }
    }

    fn update_gamepak_wait_states(&mut self, waitcnt: &WaitStateControl) {
        let ws0_first_access = waitcnt.ws0_first_access() as usize;
        let ws1_first_access = waitcnt.ws1_first_access() as usize;
        let ws2_first_access = waitcnt.ws2_first_access() as usize;
        let ws0_second_access = waitcnt.ws0_second_access() as usize;
        let ws1_second_access = waitcnt.ws1_second_access() as usize;
        let ws2_second_access = waitcnt.ws2_second_access() as usize;
        let sram_wait_control = waitcnt.sram_wait_control() as usize;

        for i in 0..2 {
            self.n_cycles_16_lut[INDEX_ROM_WS0 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[ws0_first_access];
            self.n_cycles_16_lut[INDEX_ROM_WS1 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[ws1_first_access];
            self.n_cycles_16_lut[INDEX_ROM_WS2 + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[ws2_first_access];

            self.s_cycles_16_lut[INDEX_ROM_WS0 + i] = 1 + GAMEPAK_WS0_SEQUENTIAL_CYCLES[ws0_second_access];
            self.s_cycles_16_lut[INDEX_ROM_WS1 + i] = 1 + GAMEPAK_WS1_SEQUENTIAL_CYCLES[ws1_second_access];
            self.s_cycles_16_lut[INDEX_ROM_WS2 + i] = 1 + GAMEPAK_WS2_SEQUENTIAL_CYCLES[ws2_second_access];

            // 1N + 1S
            self.n_cycles_32_lut[INDEX_ROM_WS0 + i] =
                self.n_cycles_16_lut[INDEX_ROM_WS0 + i] + self.s_cycles_16_lut[INDEX_ROM_WS0 + i];
            self.n_cycles_32_lut[INDEX_ROM_WS1 + i] =
                self.n_cycles_16_lut[INDEX_ROM_WS1 + i] + self.s_cycles_16_lut[INDEX_ROM_WS1 + i];
            self.n_cycles_32_lut[INDEX_ROM_WS2 + i] =
                self.n_cycles_16_lut[INDEX_ROM_WS2 + i] + self.s_cycles_16_lut[INDEX_ROM_WS2 + i];

            // 2S
            self.s_cycles_32_lut[INDEX_ROM_WS0 + i] = 2 * self.s_cycles_16_lut[INDEX_ROM_WS0 + i];
            self.s_cycles_32_lut[INDEX_ROM_WS1 + i] = 2 * self.s_cycles_16_lut[INDEX_ROM_WS1 + i];
            self.s_cycles_32_lut[INDEX_ROM_WS2 + i] = 2 * self.s_cycles_16_lut[INDEX_ROM_WS2 + i];

            // SRAM
            self.n_cycles_16_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[sram_wait_control];
            self.n_cycles_32_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[sram_wait_control];
            self.s_cycles_16_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[sram_wait_control];
            self.s_cycles_32_lut[INDEX_SRAM_LO + i] = 1 + GAMEPAK_NON_SEQUENTIAL_CYCLES[sram_wait_control];
        }
    }

    fn update_wram_wait_states(&mut self, wait_control_wram: u8) {
        let wait_state = 0x0F - wait_control_wram as usize;
        self.n_cycles_32_lut[INDEX_WRAM_BOARD] = 2 * (1 + wait_state);
        self.s_cycles_32_lut[INDEX_WRAM_BOARD] = 2 * (1 + wait_state);
        self.n_cycles_16_lut[INDEX_WRAM_BOARD] = 1 + wait_state;
        self.s_cycles_16_lut[INDEX_WRAM_BOARD] = 1 + wait_state;
    }
}

#[bitfield(u32)]
#[derive(PartialEq, Eq)]
struct WaitStateControl {
    #[bits(2)]
    sram_wait_control: u8,
    #[bits(2)]
    ws0_first_access: u8,
    ws0_second_access: bool,
    #[bits(2)]
    ws1_first_access: u8,
    ws1_second_access: bool,
    #[bits(2)]
    ws2_first_access: u8,
    ws2_second_access: bool,
    #[bits(2)]
    phi_terminal_output: u8,
    _not_used_13: bool,
    game_pak_prefetch_buffer_enabled: bool,
    game_pak_type_flag: bool,
    _not_used_16_31: u16,
}

impl RegisterOps<u32> for WaitStateControl {
    fn register(&self) -> u32 {
        self.into_bits()
    }

    fn write_register(&mut self, bits: u32) {
        self.write_bits(bits);
    }
}

#[bitfield(u32)]
#[derive(PartialEq, Eq)]
struct InternalMemoryControl {
    disable_32k_256k_wram: bool,
    #[bits(3)]
    unknown_1_3: u8,
    _unknown_4: bool,
    enable_256k_wram: bool,
    #[bits(18)]
    _unknown_6_23: u32,
    #[bits(4)]
    wait_control_wram: u8,
    #[bits(4)]
    unknown_28_31: u8,
}

impl RegisterOps<u32> for InternalMemoryControl {
    fn register(&self) -> u32 {
        self.into_bits()
    }

    fn write_register(&mut self, bits: u32) {
        self.write_bits(bits);
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
#[allow(unused)]
pub enum HaltMode {
    Halted,
    Stopped,
    Running,
}

#[derive(CopyGetters, Setters)]
pub struct SystemController {
    cycle_luts: ClockCycleLuts,
    waitstate_control: WaitStateControl,
    post_flag: bool,
    #[getset(get_copy = "pub", set = "pub")]
    halt_mode: HaltMode,
    internal_memory_control: InternalMemoryControl,
}

impl SystemController {
    pub fn new() -> Self {
        SystemController {
            cycle_luts: ClockCycleLuts::new(),
            waitstate_control: WaitStateControl::from_bits(0),
            post_flag: false,
            //TODO: see if i can refactor this out once i have hardware implemented
            halt_mode: HaltMode::Running,
            internal_memory_control: InternalMemoryControl::from_bits(0x0D000020),
        }
    }

    pub fn cycles(&self, lut_index: usize, width: AccessWidth, access: AccessPattern) -> usize {
        match width {
            AccessWidth::Byte | AccessWidth::HalfWord => match access {
                AccessPattern::NonSequential => self.cycle_luts.n_cycles_16_lut[lut_index],
                AccessPattern::Sequential => self.cycle_luts.s_cycles_16_lut[lut_index],
                _ => panic!("Should be NonSequential or Sequential"),
            },
            AccessWidth::Word => match access {
                AccessPattern::NonSequential => self.cycle_luts.n_cycles_32_lut[lut_index],
                AccessPattern::Sequential => self.cycle_luts.s_cycles_32_lut[lut_index],
                _ => panic!("Should be NonSequential or Sequential"),
            },
        }
    }
}

impl SystemMemoryAccess for SystemController {
    type Address = u32;

    fn read_8(&self, address: u32) -> u8 {
        match address {
            // WAITCNT
            0x04000204..=0x04000207 => self.waitstate_control.read_byte(address),
            // POSTFLG
            0x04000300 => self.post_flag as u8,
            // HALTCNT
            0x04000301 => 0,
            // Undocumented - Purpose Unknown
            0x04000410 => 0,
            // Undocumented - Internal Memory Control
            0x04000800..=0x04FFFFFF => {
                if (0x0800..=0x0803).contains(&(address & 0xFFFF)) {
                    self.internal_memory_control.read_byte(address)
                } else {
                    debug!("Read byte from unused I/O: {:#010X}", address);
                    0
                }
            }
            _ => panic!("Invalid byte read for SystemController: {:#010X}", address),
        }
    }

    fn write_8(&mut self, address: u32, value: u8) {
        match address {
            // WAITCNT
            0x04000204..=0x04000207 => {
                self.waitstate_control.write_byte(address, value);
                if (0x04000204..=0x04000205).contains(&address) {
                    self.cycle_luts.update_gamepak_wait_states(&self.waitstate_control);
                }
            }
            // POSTFLG
            0x04000300 => self.post_flag = value & 0x1 != 0,
            // HALTCNT
            0x04000301 => match value & 0x80 != 0 {
                true => todo!("Stopped"),
                false => self.halt_mode = HaltMode::Halted,
            },
            // Undocumented - Purpose Unknown
            0x04000410 => {}
            // Undocumented - Internal Memory Control
            0x04000800..=0x04FFFFFF => {
                if (0x0800..=0x0803).contains(&(address & 0xFFFF)) {
                    self.internal_memory_control.write_byte(address, value);
                    if address & 0xFFFF == 0x0803 {
                        self.cycle_luts
                            .update_wram_wait_states(self.internal_memory_control.wait_control_wram());
                    }
                } else {
                    debug!("Write byte to unused I/O: {:#010X}", address);
                }
            }
            _ => panic!("Invalid byte write in SystemController: {:#010X}", address),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_cycles() {
        let mut clock_cycle_luts = ClockCycleLuts::new();
        assert_eq!(
            clock_cycle_luts.n_cycles_16_lut,
            [1, 1, 3, 1, 1, 1, 1, 1, 5, 5, 5, 5, 5, 5, 5, 5]
        );
        assert_eq!(
            clock_cycle_luts.s_cycles_16_lut,
            [1, 1, 3, 1, 1, 1, 1, 1, 3, 3, 5, 5, 9, 9, 5, 5]
        );
        assert_eq!(
            clock_cycle_luts.n_cycles_32_lut,
            [1, 1, 6, 1, 1, 2, 2, 1, 8, 8, 10, 10, 14, 14, 5, 5]
        );
        assert_eq!(
            clock_cycle_luts.s_cycles_32_lut,
            [1, 1, 6, 1, 1, 2, 2, 1, 6, 6, 10, 10, 18, 18, 5, 5]
        );

        clock_cycle_luts.update_gamepak_wait_states(&WaitStateControl::from_bits(0b100001100010111));
        assert_eq!(
            clock_cycle_luts.n_cycles_16_lut,
            [1, 1, 3, 1, 1, 1, 1, 1, 4, 4, 5, 5, 9, 9, 9, 9]
        );
        assert_eq!(
            clock_cycle_luts.s_cycles_16_lut,
            [1, 1, 3, 1, 1, 1, 1, 1, 2, 2, 5, 5, 9, 9, 9, 9]
        );
        assert_eq!(
            clock_cycle_luts.n_cycles_32_lut,
            [1, 1, 6, 1, 1, 2, 2, 1, 6, 6, 10, 10, 18, 18, 9, 9]
        );
        assert_eq!(
            clock_cycle_luts.s_cycles_32_lut,
            [1, 1, 6, 1, 1, 2, 2, 1, 4, 4, 10, 10, 18, 18, 9, 9]
        );
    }

    #[test]
    fn wram_wait_states_default() {
        let clock_cycle_luts = ClockCycleLuts::new();
        // Default: 0x0D (13) -> 15 - 13 = 2 waitstates -> 3/3/6 cycles
        assert_eq!(clock_cycle_luts.n_cycles_16_lut[INDEX_WRAM_BOARD], 3);
        assert_eq!(clock_cycle_luts.s_cycles_16_lut[INDEX_WRAM_BOARD], 3);
        assert_eq!(clock_cycle_luts.n_cycles_32_lut[INDEX_WRAM_BOARD], 6);
        assert_eq!(clock_cycle_luts.s_cycles_32_lut[INDEX_WRAM_BOARD], 6);
    }

    #[test]
    fn wram_wait_states_fastest() {
        let mut clock_cycle_luts = ClockCycleLuts::new();
        // 0x0E (14) -> 15 - 14 = 1 waitstate -> 2/2/4 cycles
        clock_cycle_luts.update_wram_wait_states(0x0E);
        assert_eq!(clock_cycle_luts.n_cycles_16_lut[INDEX_WRAM_BOARD], 2);
        assert_eq!(clock_cycle_luts.s_cycles_16_lut[INDEX_WRAM_BOARD], 2);
        assert_eq!(clock_cycle_luts.n_cycles_32_lut[INDEX_WRAM_BOARD], 4);
        assert_eq!(clock_cycle_luts.s_cycles_32_lut[INDEX_WRAM_BOARD], 4);
    }

    #[test]
    fn wram_wait_states_slowest() {
        let mut clock_cycle_luts = ClockCycleLuts::new();
        // 0x00 (0) -> 15 - 0 = 15 waitstates -> 16/16/32 cycles
        clock_cycle_luts.update_wram_wait_states(0x00);
        assert_eq!(clock_cycle_luts.n_cycles_16_lut[INDEX_WRAM_BOARD], 16);
        assert_eq!(clock_cycle_luts.s_cycles_16_lut[INDEX_WRAM_BOARD], 16);
        assert_eq!(clock_cycle_luts.n_cycles_32_lut[INDEX_WRAM_BOARD], 32);
        assert_eq!(clock_cycle_luts.s_cycles_32_lut[INDEX_WRAM_BOARD], 32);
    }
}
