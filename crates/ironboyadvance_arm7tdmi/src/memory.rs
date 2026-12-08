use ironboyadvance_common::bits::SignExtend;

use crate::cpu::Arm7tdmiCpu;

pub trait MemoryInterface {
    fn load_8(&mut self, address: u32, access_pattern: u8) -> u32;

    fn load_16(&mut self, address: u32, access_pattern: u8) -> u32;

    fn load_32(&mut self, address: u32, access_pattern: u8) -> u32;

    fn store_8(&mut self, address: u32, value: u8, access_pattern: u8);

    fn store_16(&mut self, address: u32, value: u16, access_pattern: u8);

    fn store_32(&mut self, address: u32, value: u32, access_pattern: u8);

    fn idle_cycle(&mut self);

    fn halted(&self) -> bool;

    fn elapsed_cycles(&self) -> usize;
}

impl<I: MemoryInterface> Arm7tdmiCpu<I> {
    pub fn load_signed_8(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.load_8(address, access_pattern).sign_extend(8) as u32
    }

    pub fn load_signed_16(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.load_16(address, access_pattern);
        let shift = (address & 0x1) << 3;
        (value >> shift).sign_extend(16 - shift) as u32
    }

    pub fn load_rotated_16(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.load_16(address, access_pattern);
        let rotation = (address & 0x1) << 3;
        value.rotate_right(rotation)
    }

    pub fn load_rotated_32(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.load_32(address, access_pattern);
        let rotation = (address & 0x3) << 3;
        value.rotate_right(rotation)
    }
}
