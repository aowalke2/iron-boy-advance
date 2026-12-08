use std::{cell::RefCell, path::PathBuf, rc::Rc};

use ironboyadvance_arm7tdmi::{CPU_CLOCK_SPEED, ExecutionStrategy, cpu::Arm7tdmiCpu, memory::MemoryInterface};
use ironboyadvance_common::{
    scheduler::Scheduler,
    system::{System, SystemInspection},
};
use thiserror::Error;

use crate::{
    bios::{Bios, BiosError},
    cartridge::{Cartridge, CartridgeError},
    events::GbaEvent,
    system_bus::SystemBus,
    system_control::HaltMode,
};

mod apu;
mod bios;
mod cartridge;
mod dma_control;
mod events;
mod interrupt_control;
mod io_registers;
mod keypad;
mod memory;
mod ppu;
mod system_bus;
mod system_control;
mod timer_control;

pub const FPS: f32 = CPU_CLOCK_SPEED as f32 / CYCLES_PER_FRAME as f32;

pub use apu::APU_SAMPLING_FREQUENCY;
pub use ironboyadvance_arm7tdmi::trace::TraceLine;
pub use ppu::{CYCLES_PER_FRAME, VIEWPORT_HEIGHT, VIEWPORT_WIDTH};

#[derive(Error, Debug)]
pub enum GbaError {
    #[error("Failed to load bios: {0}")]
    BiosError(#[from] BiosError),
    #[error("Failed to load cartridge: {0}")]
    CartridgeError(#[from] CartridgeError),
}

pub struct GameBoyAdvance<E: ExecutionStrategy<SystemBus>> {
    arm7tdmi: Arm7tdmiCpu<SystemBus>,
    strategy: E,
    scheduler: Rc<RefCell<Scheduler<GbaEvent>>>,
}

impl<E: ExecutionStrategy<SystemBus>> GameBoyAdvance<E> {
    pub fn new(
        rom_path: PathBuf,
        rom_buffer: Vec<u8>,
        bios_buffer: Vec<u8>,
        base_unix_seconds: u64,
        strategy: E,
    ) -> Result<GameBoyAdvance<E>, GbaError> {
        let scheduler = Rc::new(RefCell::new(Scheduler::new()));
        let cartridge = Cartridge::load(rom_path, rom_buffer, base_unix_seconds, scheduler.clone())?;
        let bios = Bios::load(bios_buffer)?;
        let bios_loaded = bios.loaded();

        let gba = GameBoyAdvance {
            arm7tdmi: Arm7tdmiCpu::new(SystemBus::new(cartridge, bios, scheduler.clone()), bios_loaded),
            strategy,
            scheduler,
        };
        Ok(gba)
    }

    pub fn cycle(&mut self) {
        match self.arm7tdmi.bus().halt_mode() {
            HaltMode::Stopped => todo!(),
            HaltMode::Halted => {
                if self.arm7tdmi.bus().interrupt_pending() {
                    self.arm7tdmi.bus_mut().un_halt();
                    self.arm7tdmi.irq();
                } else if self.arm7tdmi.bus().dma_active() {
                    self.arm7tdmi.bus_mut().run_dma();
                } else {
                    self.scheduler.borrow_mut().step_to_next_event();
                    self.arm7tdmi.bus_mut().handle_events();
                }
            }
            HaltMode::Running => {
                if self.arm7tdmi.bus().interrupt_pending() {
                    self.arm7tdmi.irq();
                }
                self.strategy.cycle(&mut self.arm7tdmi);
            }
        }
    }

    pub fn handle_pressed_buttons_at(&mut self, timestamp: usize, input: u16) {
        self.arm7tdmi.bus_mut().schedule_keypad_event(timestamp, input);
    }

    pub fn start_tracer(&mut self) {
        self.arm7tdmi.start_tracer();
    }

    pub fn elapsed_cycles(&self) -> usize {
        self.arm7tdmi.elapsed_cycles()
    }

    pub fn trace_lines(&mut self) -> Vec<TraceLine> {
        match self.arm7tdmi.tracer_mut() {
            Some(tracer) => tracer.take_lines(),
            None => vec![],
        }
    }
}

impl<E: ExecutionStrategy<SystemBus>> System for GameBoyAdvance<E> {
    fn run(&mut self, cycles: usize, overshoot: usize) -> usize {
        let start_time = self.scheduler.borrow().elapsed_cycles();
        let target = cycles.saturating_sub(overshoot);
        let end_time = start_time + target;

        while self.scheduler.borrow().elapsed_cycles() < end_time {
            self.cycle();
        }

        let elapsed = self.scheduler.borrow().elapsed_cycles() - start_time;
        elapsed.saturating_sub(target)
    }

    fn frame_buffer(&self) -> &[u32] {
        self.arm7tdmi.bus().io_registers().ppu().frame_buffer()
    }

    fn audio_buffer(&self) -> &[(f32, f32)] {
        self.arm7tdmi.bus().io_registers().apu().audio_buffer()
    }

    fn clear_audio_buffer(&mut self) {
        self.arm7tdmi.bus_mut().io_registers_mut().apu_mut().clear_audio_buffer();
    }

    fn handle_pressed_buttons(&mut self, input: u16) {
        let now = self.scheduler.borrow().elapsed_cycles();
        self.handle_pressed_buttons_at(now, input);
    }
}

impl<E: ExecutionStrategy<SystemBus>> SystemInspection for GameBoyAdvance<E> {
    fn read_memory(&self, address: u32) -> u8 {
        self.arm7tdmi.bus().read_memory(address)
    }
}
