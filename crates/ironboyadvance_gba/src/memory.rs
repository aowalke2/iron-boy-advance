use ironboyadvance_common::memory::SystemMemoryAccess;
use tracing::debug;

const WRAM_BOARD_SIZE: usize = 0x40000;
const WRAM_CHIP_SIZE: usize = 0x8000;

pub struct Memory {
    wram_board: Vec<u8>,
    wram_chip: Vec<u8>,
    watched_board_halfwords: Vec<bool>,
    watched_chip_halfwords: Vec<bool>,
    overwritten_addresses: Vec<u32>,
}

impl Memory {
    pub fn new() -> Self {
        Self {
            wram_board: vec![0; WRAM_BOARD_SIZE],
            wram_chip: vec![0; WRAM_CHIP_SIZE],
            watched_board_halfwords: vec![false; WRAM_BOARD_SIZE / 2],
            watched_chip_halfwords: vec![false; WRAM_CHIP_SIZE / 2],
            overwritten_addresses: vec![],
        }
    }

    pub fn watch_memory_range(&mut self, address: u32, length: u32) {
        match address {
            0x02000000..=0x02FFFFFF => {
                let offset = (address & 0x3FFFF) as usize;
                let start = offset / 2;
                let end = (offset + length as usize - 1) / 2;
                self.watched_board_halfwords[start..=end].fill(true);
            }
            0x03000000..=0x03FFFFFF => {
                let offset = (address & 0x7FFF) as usize;
                let start = offset / 2;
                let end = (offset + length as usize - 1) / 2;
                self.watched_chip_halfwords[start..=end].fill(true);
            }
            _ => debug!("Cannot watch in this range {:08X}", address),
        }
    }

    pub fn take_overwritten_addresses(&mut self) -> Vec<u32> {
        std::mem::take(&mut self.overwritten_addresses)
    }

    pub fn overwrite_pending(&self) -> bool {
        !self.overwritten_addresses.is_empty()
    }
}

impl SystemMemoryAccess for Memory {
    type Address = u32;

    fn read_8(&self, address: u32) -> u8 {
        match address {
            0x02000000..=0x02FFFFFF => self.wram_board[(address & 0x3FFFF) as usize],
            0x03000000..=0x03FFFFFF => self.wram_chip[(address & 0x7FFF) as usize],
            _ => panic!("Invalid byte read for Memory: {:08X}", address),
        }
    }

    fn write_8(&mut self, address: u32, value: u8) {
        match address {
            0x02000000..=0x02FFFFFF => {
                let offset = (address & 0x3FFFF) as usize;
                let current_value = self.wram_board[offset];
                let halfword = offset / 2;
                if self.watched_board_halfwords[halfword] && current_value != value {
                    self.watched_board_halfwords[halfword] = false;
                    self.overwritten_addresses.push(0x02000000 | (offset as u32 & !1));
                }
                self.wram_board[offset] = value;
            }
            0x03000000..=0x03FFFFFF => {
                let offset = (address & 0x7FFF) as usize;
                let current_value = self.wram_chip[offset];
                let halfword = offset / 2;
                if self.watched_chip_halfwords[halfword] && current_value != value {
                    self.watched_chip_halfwords[halfword] = false;
                    self.overwritten_addresses.push(0x03000000 | (offset as u32 & !1));
                }
                self.wram_chip[offset] = value;
            }
            _ => panic!("Invalid byte write for Memory: {:08X}", address),
        }
    }
}
