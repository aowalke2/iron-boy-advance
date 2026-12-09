use std::{cell::RefCell, rc::Rc};

use getset::{Getters, MutGetters};
use ironboyadvance_arm7tdmi::{CpuState, memory::MemoryInterface};
use ironboyadvance_arm7tdmi_jit::JitInterface;
use ironboyadvance_common::{
    memory::{AccessPattern, AccessWidth, SystemMemoryAccess},
    scheduler::Scheduler,
};
use tracing::debug;

use crate::{
    bios::Bios,
    cartridge::Cartridge,
    dma_control::ChunkSize,
    events::{ApuEvent, CartridgeEvent, DmaEvent, GbaEvent, InterruptEvent, KeypadEvent, PpuEvent, TimerEvent},
    io_registers::IoRegisters,
    memory::Memory,
    system_control::HaltMode,
};

pub const BIOS_BASE: u32 = 0x0000_0000;
pub const WRAM_BOARD_BASE: u32 = 0x0200_0000;
pub const WRAM_CHIP_BASE: u32 = 0x0300_0000;
pub const IO_REGISTERS_BASE: u32 = 0x0400_0000;
pub const PALETTE_RAM_BASE: u32 = 0x0500_0000;
pub const VRAM_BASE: u32 = 0x0600_0000;
pub const OAM_BASE: u32 = 0x0700_0000;
pub const ROM_WS0_LO: u32 = 0x0800_0000;
pub const ROM_WS0_HI: u32 = 0x0900_0000;
pub const ROM_WS1_LO: u32 = 0x0A00_0000;
pub const ROM_WS1_HI: u32 = 0x0B00_0000;
pub const ROM_WS2_LO: u32 = 0x0C00_0000;
pub const ROM_WS2_HI: u32 = 0x0D00_0000;
pub const SRAM_LO: u32 = 0x0E00_0000;
pub const SRAM_HI: u32 = 0x0F00_0000;

#[derive(Debug, Copy, Clone)]
struct LastInstructionFetch {
    pc: u32,
    cpu_state: CpuState,
    pipeline: [u32; 2],
}

impl Default for LastInstructionFetch {
    fn default() -> Self {
        Self {
            pc: 0,
            cpu_state: CpuState::Arm,
            pipeline: [0; 2],
        }
    }
}

#[derive(Getters, MutGetters)]
pub struct SystemBus {
    bios: Bios,
    memory: Memory,
    #[getset(get = "pub", get_mut = "pub")]
    io_registers: IoRegisters,
    cartridge: Cartridge,
    scheduler: Rc<RefCell<Scheduler<GbaEvent>>>,
    last_instruction_fetch: LastInstructionFetch,
    last_access_pattern: u8,
    dma_open_bus_value: u32,
}

impl MemoryInterface for SystemBus {
    fn load_8(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.cycle(address, access_pattern, AccessWidth::Byte);
        let value = self.read_8(address) as u32;
        self.latch_dma_open_bus(access_pattern, value);
        value
    }

    fn load_16(&mut self, address: u32, access_pattern: u8) -> u32 {
        if AccessPattern::Instruction.is_set(access_pattern) {
            self.last_instruction_fetch.pc = address;
        }

        self.cycle(address, access_pattern, AccessWidth::HalfWord);
        let value = self.read_16(address) as u32;

        if AccessPattern::Instruction.is_set(access_pattern) {
            self.last_instruction_fetch.cpu_state = CpuState::Thumb;
            self.last_instruction_fetch.pipeline = [self.last_instruction_fetch.pipeline[1], value];
        }

        self.latch_dma_open_bus(access_pattern, (value << 16) | value);
        value
    }

    fn load_32(&mut self, address: u32, access_pattern: u8) -> u32 {
        if AccessPattern::Instruction.is_set(access_pattern) {
            self.last_instruction_fetch.pc = address;
        }

        self.cycle(address, access_pattern, AccessWidth::Word);
        let value = self.read_32(address);

        if AccessPattern::Instruction.is_set(access_pattern) {
            self.last_instruction_fetch.cpu_state = CpuState::Arm;
            self.last_instruction_fetch.pipeline = [self.last_instruction_fetch.pipeline[1], value];
        }

        self.latch_dma_open_bus(access_pattern, value);
        value
    }

    fn store_8(&mut self, address: u32, value: u8, access_pattern: u8) {
        self.cycle(address, access_pattern, AccessWidth::Byte);
        self.write_8(address, value);
        self.latch_dma_open_bus(access_pattern, u32::from(value));
    }

    fn store_16(&mut self, address: u32, value: u16, access_pattern: u8) {
        self.cycle(address, access_pattern, AccessWidth::HalfWord);
        self.write_16(address, value);
        let value = u32::from(value);
        self.latch_dma_open_bus(access_pattern, (value << 16) | value);
    }

    fn store_32(&mut self, address: u32, value: u32, access_pattern: u8) {
        self.cycle(address, access_pattern, AccessWidth::Word);
        self.write_32(address, value);
        self.latch_dma_open_bus(access_pattern, value);
    }

    fn idle_cycle(&mut self) {
        if self.io_registers.dma_controller().is_active() {
            self.run_dma();
        }
        self.scheduler.borrow_mut().step(1);
        self.handle_events();
    }

    fn halted(&self) -> bool {
        self.halt_mode() == HaltMode::Halted
    }

    fn elapsed_cycles(&self) -> usize {
        self.scheduler.borrow().elapsed_cycles()
    }
}

impl JitInterface for SystemBus {
    fn peek_16(&mut self, address: u32) -> Option<u32> {
        let address = self.align(address, AccessWidth::HalfWord);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.peek_16(address),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => Some(self.memory.read_16(address) as u32),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI => {
                Some(self.cartridge.read_16(address) as u32)
            }
            _ => None,
        }
    }

    fn peek_32(&mut self, address: u32) -> Option<u32> {
        let address = self.align(address, AccessWidth::Word);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.peek_32(address),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => Some(self.memory.read_32(address)),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI => {
                Some(self.cartridge.read_32(address))
            }
            _ => None,
        }
    }

    fn watch_memory_range(&mut self, address: u32, length: u32) {
        match address & 0xFF000000 {
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.watch_memory_range(address, length),
            _ => {}
        }
    }

    fn take_overwritten_addresses(&mut self) -> Vec<u32> {
        self.memory.take_overwritten_addresses()
    }

    fn block_exit_pending(&mut self, irq_enabled: bool) -> bool {
        self.memory.overwrite_pending()
            || self.halt_mode() == HaltMode::Halted
            || (irq_enabled && self.io_registers.interrupt_controller().interrupt_pending())
    }

    fn unmirrored_address(&self, address: u32) -> u32 {
        match address & 0xFF000000 {
            WRAM_BOARD_BASE => WRAM_BOARD_BASE | (address & 0x3FFFF),
            WRAM_CHIP_BASE => WRAM_CHIP_BASE | (address & 0x7FFF),
            _ => address,
        }
    }
}

impl SystemMemoryAccess for SystemBus {
    type Address = u32;

    fn read_8(&self, address: u32) -> u8 {
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.read_8(address),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.read_8(address),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.read_8(address),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.read_8(address)
            }
            _ => {
                debug!("Unused Read from {:08X}", address);
                self.open_bus_read(address, AccessWidth::Byte) as u8
            }
        }
    }

    fn read_16(&self, address: u32) -> u16 {
        let address = self.align(address, AccessWidth::HalfWord);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.read_16(address),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.read_16(address),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.read_16(address),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.read_16(address)
            }
            _ => {
                debug!("Unused Read from {:08X}", address);
                self.open_bus_read(address, AccessWidth::HalfWord) as u16
            }
        }
    }

    fn read_32(&self, address: u32) -> u32 {
        let address = self.align(address, AccessWidth::Word);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.read_32(address),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.read_32(address),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.read_32(address),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.read_32(address)
            }
            _ => {
                debug!("Unused Read from {:08X}", address);
                self.open_bus_read(address, AccessWidth::Word)
            }
        }
    }

    fn write_8(&mut self, address: u32, value: u8) {
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.write_8(address, value),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.write_8(address, value),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.write_8(address, value),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.write_8(address, value)
            }
            _ => debug!("Unused Write {} to {:08X}", value, address),
        }
    }

    fn write_16(&mut self, address: u32, value: u16) {
        let address = self.align(address, AccessWidth::HalfWord);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.write_16(address, value),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.write_16(address, value),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.write_16(address, value),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.write_16(address, value)
            }
            _ => debug!("Unused Write {} to {:08X}", value, address),
        }
    }

    fn write_32(&mut self, address: u32, value: u32) {
        let address = self.align(address, AccessWidth::Word);
        match address & 0xFF000000 {
            BIOS_BASE => self.bios.write_32(address, value),
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.write_32(address, value),
            IO_REGISTERS_BASE | PALETTE_RAM_BASE | VRAM_BASE | OAM_BASE => self.io_registers.write_32(address, value),
            ROM_WS0_LO | ROM_WS0_HI | ROM_WS1_LO | ROM_WS1_HI | ROM_WS2_LO | ROM_WS2_HI | SRAM_LO | SRAM_HI => {
                self.cartridge.write_32(address, value)
            }
            _ => debug!("Unused Write {} to {:08X}", value, address),
        }
    }
}

impl SystemBus {
    pub fn new(cartridge: Cartridge, bios: Bios, scheduler: Rc<RefCell<Scheduler<GbaEvent>>>) -> Self {
        SystemBus {
            bios,
            memory: Memory::new(),
            io_registers: IoRegisters::new(scheduler.clone()),
            cartridge,
            scheduler,
            last_instruction_fetch: LastInstructionFetch::default(),
            last_access_pattern: 0,
            dma_open_bus_value: 0,
        }
    }

    fn latch_dma_open_bus(&mut self, access: u8, value: u32) {
        if AccessPattern::Dma.is_set(access) {
            self.dma_open_bus_value = value;
        }
    }

    fn align(&self, address: u32, width: AccessWidth) -> u32 {
        match address & 0xFF000000 {
            SRAM_LO | SRAM_HI => address,
            _ => match width {
                AccessWidth::Byte => address,
                AccessWidth::HalfWord => address & !1,
                AccessWidth::Word => address & !3,
            },
        }
    }

    fn open_bus_read(&self, address: u32, width: AccessWidth) -> u32 {
        let value = match AccessPattern::Dma.is_set(self.last_access_pattern) {
            true => self.dma_open_bus_value,
            false => match self.last_instruction_fetch.cpu_state {
                CpuState::Arm => self.last_instruction_fetch.pipeline[1],
                CpuState::Thumb => {
                    let decoded = self.last_instruction_fetch.pipeline[0] & 0xFFFF;
                    let fetched = self.last_instruction_fetch.pipeline[1] & 0xFFFF;
                    let pc = self.last_instruction_fetch.pc;
                    match pc & 0xFF00_0000 {
                        // Approximation, cant get to $+6 for aligned and $+2 for unaligned
                        // See GBATEK - GBA Unpredictable Things.
                        BIOS_BASE | OAM_BASE => match pc & 2 == 0 {
                            true => (fetched << 16) | decoded,
                            false => (fetched << 16) | fetched,
                        },
                        WRAM_CHIP_BASE => match pc & 2 == 0 {
                            true => (decoded << 16) | fetched,
                            false => (fetched << 16) | decoded,
                        },
                        _ => (fetched << 16) | fetched,
                    }
                }
            },
        };

        match width {
            AccessWidth::Byte => value >> ((address & 3) * 8),
            AccessWidth::HalfWord => value >> ((address & 2) * 8),
            AccessWidth::Word => value,
        }
    }

    fn cycle(&mut self, address: u32, access_pattern: u8, width: AccessWidth) {
        if self.io_registers.dma_controller().is_active()
            && (access_pattern & (AccessPattern::Dma | AccessPattern::Lock)) == 0
        {
            self.run_dma();
        }

        self.last_access_pattern = access_pattern;
        self.bios.set_pc(self.last_instruction_fetch.pc);

        let access = match AccessPattern::Sequential.is_set(access_pattern) {
            true => AccessPattern::Sequential,
            false => AccessPattern::NonSequential,
        };

        let index = ((address >> 24) & 0xF) as usize;
        let cycles = self.io_registers.system_controller().cycles(index, width, access);
        self.scheduler.borrow_mut().step(cycles);
        self.handle_events();
    }

    pub fn handle_events(&mut self) {
        loop {
            let Some((event, timestamp)) = self.scheduler.borrow_mut().pop() else {
                return;
            };

            match event {
                GbaEvent::Interrupt(interrupt_event) => self.raise_interrupt(interrupt_event),
                GbaEvent::Timer(timers_event) => self.handle_timer_event(timers_event),
                GbaEvent::Ppu(ppu_event) => self.handle_ppu_event(ppu_event, timestamp),
                GbaEvent::Apu(apu_event) => self.handle_apu_event(apu_event),
                GbaEvent::Dma(dma_event) => self.handle_dma_event(dma_event),
                GbaEvent::Cartridge(cartridge_event) => self.handle_cartridge_event(cartridge_event),
                GbaEvent::Keypad(keypad_event) => self.handle_keypad_event(keypad_event),
            }
        }
    }

    pub fn interrupt_pending(&self) -> bool {
        self.io_registers.interrupt_controller().interrupt_pending()
    }

    fn raise_interrupt(&mut self, interrupt_event: InterruptEvent) {
        self.io_registers.interrupt_controller_mut().raise_interrupt(interrupt_event);
    }

    pub fn halt_mode(&self) -> HaltMode {
        self.io_registers.system_controller().halt_mode()
    }

    pub fn un_halt(&mut self) {
        self.io_registers.system_controller_mut().set_halt_mode(HaltMode::Running);
    }

    fn handle_ppu_event(&mut self, ppu_event: PpuEvent, timestamp: usize) {
        self.io_registers.ppu_mut().handle_event(ppu_event, timestamp);
    }

    fn handle_apu_event(&mut self, apu_event: ApuEvent) {
        self.io_registers.apu_mut().handle_event(apu_event);
    }

    fn handle_timer_event(&mut self, timer_event: TimerEvent) {
        self.io_registers.timer_controller_mut().handle_event(timer_event);
    }

    fn handle_dma_event(&mut self, dma_event: DmaEvent) {
        self.io_registers.dma_controller_mut().handle_event(dma_event);
    }

    fn handle_cartridge_event(&mut self, cartridge_event: CartridgeEvent) {
        self.cartridge.handle_event(cartridge_event);
    }

    fn handle_keypad_event(&mut self, keypad_event: KeypadEvent) {
        let keypad = self.io_registers.keypad_mut();
        keypad.handle_event(keypad_event);
        if keypad.keypad_interrupt_raised() {
            self.raise_interrupt(InterruptEvent::Keypad);
        }
    }

    pub fn schedule_keypad_event(&mut self, timestamp: usize, input: u16) {
        self.scheduler
            .borrow_mut()
            .schedule_at_timestamp(GbaEvent::Keypad(KeypadEvent::SetInput { input }), timestamp);
    }

    pub fn run_dma(&mut self) {
        self.scheduler.borrow_mut().step(1);

        while let Some(transfer) = self.io_registers.dma_controller().next_transfer() {
            match transfer.chunk_size {
                ChunkSize::Size16 => {
                    let value = self.load_16(transfer.source, transfer.source_access) as u16;
                    self.store_16(transfer.destination, value, transfer.destination_access);
                }
                ChunkSize::Size32 => {
                    let value = self.load_32(transfer.source, transfer.source_access);
                    self.store_32(transfer.destination, value, transfer.destination_access);
                }
            }

            self.io_registers.dma_controller_mut().complete_transfer();

            while let Some(channel_id) = self.io_registers.dma_controller().pending_dma_request() {
                self.io_registers
                    .dma_controller_mut()
                    .handle_event(DmaEvent::Activate { channel_id });
            }
        }

        self.scheduler.borrow_mut().step(1);
    }

    pub fn dma_active(&self) -> bool {
        self.io_registers.dma_controller().is_active()
    }

    pub fn read_memory(&self, address: u32) -> u8 {
        match address & 0xFF000000 {
            WRAM_BOARD_BASE | WRAM_CHIP_BASE => self.memory.read_8(address),
            _ => 0xFF,
        }
    }
}
