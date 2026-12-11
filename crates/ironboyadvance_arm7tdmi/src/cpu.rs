use getset::{Getters, MutGetters, Setters};
use ironboyadvance_common::{
    memory::{AccessPattern, AccessWidth},
    save_state::SaveState,
};

use crate::{
    Condition, Exception,
    memory::MemoryInterface,
    trace::{MemoryAccess, Tracer},
};

use super::{CpuMode, CpuState, psr::ProgramStatusRegister};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Getters)]
#[getset(get = "pub")]
pub struct CpuSnapshot {
    general_registers: [u32; 16],
    banked_registers_fiq: [u32; 7],
    banked_registers_svc: [u32; 2],
    banked_registers_abt: [u32; 2],
    banked_registers_irq: [u32; 2],
    banked_registers_und: [u32; 2],
    spsrs: [u32; 5],
    cpsr: u32,
    pipeline: [u32; 2],
    next_access_pattern: u8,
}

pub const SP: usize = 13;
pub const LR: usize = 14;
pub const PC: usize = 15;
const NEVER_EXECUTED_OPCODE: u32 = 0xF000_0000;

#[repr(C)]
#[derive(Getters, MutGetters, Setters)]
#[getset(get = "pub", set = "pub")]
pub struct Arm7tdmiCpu<I: MemoryInterface> {
    general_registers: [u32; 16],
    banked_registers_fiq: [u32; 7], //r8 to r14
    banked_registers_svc: [u32; 2], //r13 to r14
    banked_registers_abt: [u32; 2], //r13 to r14
    banked_registers_irq: [u32; 2], //r13 to r14
    banked_registers_und: [u32; 2], //r13 to r14
    spsrs: [ProgramStatusRegister; 5],
    #[getset(get_mut = "pub")]
    cpsr: ProgramStatusRegister,
    pipeline: [u32; 2],
    next_access_pattern: u8,
    #[getset(get = "pub", get_mut = "pub", set = "pub")]
    bus: I,
    #[getset(skip)]
    bios_loaded: bool,
    #[getset(get = "pub", get_mut = "pub")]
    tracer: Option<Tracer>,
}

impl<I: MemoryInterface> MemoryInterface for Arm7tdmiCpu<I> {
    fn load_8(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.bus.load_8(address, access_pattern);
        self.record_memory_access(MemoryAccess::read(address, value, AccessWidth::Byte, access_pattern));
        value
    }

    fn load_16(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.bus.load_16(address, access_pattern);
        self.record_memory_access(MemoryAccess::read(address, value, AccessWidth::HalfWord, access_pattern));
        value
    }

    fn load_32(&mut self, address: u32, access_pattern: u8) -> u32 {
        let value = self.bus.load_32(address, access_pattern);
        self.record_memory_access(MemoryAccess::read(address, value, AccessWidth::Word, access_pattern));
        value
    }

    fn store_8(&mut self, address: u32, value: u8, access_pattern: u8) {
        self.bus.store_8(address, value, access_pattern);
        self.record_memory_access(MemoryAccess::write(address, value as u32, AccessWidth::Byte, access_pattern));
    }

    fn store_16(&mut self, address: u32, value: u16, access_pattern: u8) {
        self.bus.store_16(address, value, access_pattern);
        self.record_memory_access(MemoryAccess::write(
            address,
            value as u32,
            AccessWidth::HalfWord,
            access_pattern,
        ));
    }

    fn store_32(&mut self, address: u32, value: u32, access_pattern: u8) {
        self.bus.store_32(address, value, access_pattern);
        self.record_memory_access(MemoryAccess::write(address, value, AccessWidth::Word, access_pattern));
    }

    fn idle_cycle(&mut self) {
        self.bus.idle_cycle();
        self.record_idle_cycle();
    }

    fn halted(&self) -> bool {
        self.bus.halted()
    }

    fn elapsed_cycles(&self) -> usize {
        self.bus.elapsed_cycles()
    }
}

impl<I: MemoryInterface> Arm7tdmiCpu<I> {
    pub fn new(bus: I, bios_loaded: bool) -> Self {
        let mut cpu = Arm7tdmiCpu {
            general_registers: [0; 16],
            banked_registers_fiq: [0; 7], //r8 to r14
            banked_registers_svc: [0; 2], //r13 to r14
            banked_registers_abt: [0; 2], //r13 to r14
            banked_registers_irq: [0; 2], //r13 to r14
            banked_registers_und: [0; 2], //r13 to r14
            spsrs: [ProgramStatusRegister::from_bits_with_defaults(0x13); 5],
            cpsr: ProgramStatusRegister::from_bits_with_defaults(0x13),
            pipeline: [NEVER_EXECUTED_OPCODE; 2],
            next_access_pattern: AccessPattern::Instruction | AccessPattern::NonSequential,
            bus,
            bios_loaded,
            tracer: None,
        };

        match bios_loaded {
            true => {
                cpu.cpsr.set_mode(CpuMode::Supervisor);
                cpu.cpsr.set_irq_disable(true);
                cpu.cpsr.set_fiq_disable(true);
            }
            false => {
                cpu.general_registers[SP] = 0x03007F00;
                cpu.general_registers[LR] = 0x08000000;
                cpu.general_registers[PC] = 0x08000000;
                cpu.banked_registers_svc[0] = 0x3007FE0;
                cpu.banked_registers_irq[0] = 0x3007FA0;
                cpu.cpsr.set_mode(CpuMode::System);
                cpu.cpsr.set_irq_disable(false);
            }
        }
        cpu
    }

    #[inline]
    pub fn is_condition_met(&self, condition: Condition) -> bool {
        use Condition::*;
        match condition {
            EQ => self.cpsr.zero(),
            NE => !self.cpsr.zero(),
            CS => self.cpsr.carry(),
            CC => !self.cpsr.carry(),
            MI => self.cpsr.negative(),
            PL => !self.cpsr.negative(),
            VS => self.cpsr.overflow(),
            VC => !self.cpsr.overflow(),
            HI => self.cpsr.carry() && !self.cpsr.zero(),
            LS => !self.cpsr.carry() || self.cpsr.zero(),
            GE => self.cpsr.negative() == self.cpsr.overflow(),
            LT => self.cpsr.negative() != self.cpsr.overflow(),
            GT => !self.cpsr.zero() && (self.cpsr.negative() == self.cpsr.overflow()),
            LE => self.cpsr.zero() || (self.cpsr.negative() != self.cpsr.overflow()),
            AL => true,
            NV => false,
        }
    }

    pub fn pc(&self) -> u32 {
        self.general_registers[PC]
    }

    pub fn set_pc(&mut self, value: u32) {
        self.general_registers[PC] = value;
    }

    pub fn advance_pc_thumb(&mut self) {
        self.general_registers[PC] = self.general_registers[PC].wrapping_add(2);
    }

    pub fn advance_pc_arm(&mut self) {
        self.general_registers[PC] = self.general_registers[PC].wrapping_add(4);
    }

    pub fn pipeline_flush(&mut self) {
        match self.cpsr.state() {
            CpuState::Arm => {
                self.pipeline[0] = self.load_32(
                    self.general_registers[PC],
                    AccessPattern::Instruction | AccessPattern::NonSequential,
                );
                self.advance_pc_arm();
                self.pipeline[1] = self.load_32(
                    self.general_registers[PC],
                    AccessPattern::Instruction | AccessPattern::Sequential,
                );
                self.advance_pc_arm();
                self.next_access_pattern = AccessPattern::Instruction | AccessPattern::Sequential;
            }
            CpuState::Thumb => {
                self.pipeline[0] = self.load_16(
                    self.general_registers[PC],
                    AccessPattern::Instruction | AccessPattern::NonSequential,
                );
                self.advance_pc_thumb();
                self.pipeline[1] = self.load_16(
                    self.general_registers[PC],
                    AccessPattern::Instruction | AccessPattern::Sequential,
                );
                self.advance_pc_thumb();
                self.next_access_pattern = AccessPattern::Instruction | AccessPattern::Sequential;
            }
        }
    }

    pub fn fetch_arm_instruction(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.bus.load_32(address, access_pattern)
    }

    pub fn fetch_thumb_instruction(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.bus.load_16(address, access_pattern)
    }

    pub fn register(&self, index: usize) -> u32 {
        match index {
            0..=7 | 15 => self.general_registers[index],
            8..=12 => match self.cpsr.mode() == CpuMode::Fiq {
                true => self.banked_registers_fiq[index - 8],
                false => self.general_registers[index],
            },
            13 | 14 => match self.cpsr.mode() {
                CpuMode::System | CpuMode::User => self.general_registers[index],
                CpuMode::Fiq => self.banked_registers_fiq[index - 8],
                CpuMode::Irq => self.banked_registers_irq[index - 13],
                CpuMode::Supervisor => self.banked_registers_svc[index - 13],
                CpuMode::Abort => self.banked_registers_abt[index - 13],
                CpuMode::Undefined => self.banked_registers_und[index - 13],
                CpuMode::Invalid => panic!("invalid mode"),
            },
            _ => panic!("Index out of range"),
        }
    }

    pub fn set_register(&mut self, index: usize, value: u32) {
        match index {
            0..=7 | 15 => self.general_registers[index] = value,
            8..=12 => match self.cpsr.mode() == CpuMode::Fiq {
                true => self.banked_registers_fiq[index - 8] = value,
                false => self.general_registers[index] = value,
            },
            13 | 14 => match self.cpsr.mode() {
                CpuMode::System | CpuMode::User => self.general_registers[index] = value,
                CpuMode::Fiq => self.banked_registers_fiq[index - 8] = value,
                CpuMode::Supervisor => self.banked_registers_svc[index - 13] = value,
                CpuMode::Abort => self.banked_registers_abt[index - 13] = value,
                CpuMode::Irq => self.banked_registers_irq[index - 13] = value,
                CpuMode::Undefined => self.banked_registers_und[index - 13] = value,
                CpuMode::Invalid => panic!("invalid mode"),
            },
            _ => panic!("Index out of range"),
        }
    }

    pub fn spsr(&self) -> ProgramStatusRegister {
        match self.cpsr.mode() {
            CpuMode::User | CpuMode::System => self.cpsr,
            CpuMode::Fiq => self.spsrs[0],
            CpuMode::Supervisor => self.spsrs[1],
            CpuMode::Abort => self.spsrs[2],
            CpuMode::Irq => self.spsrs[3],
            CpuMode::Undefined => self.spsrs[4],
            CpuMode::Invalid => panic!("invalid mode"),
        }
    }

    pub fn set_spsr(&mut self, spsr: ProgramStatusRegister) {
        match self.cpsr.mode() {
            CpuMode::User | CpuMode::System => self.cpsr = spsr,
            CpuMode::Fiq => self.spsrs[0] = spsr,
            CpuMode::Supervisor => self.spsrs[1] = spsr,
            CpuMode::Abort => self.spsrs[2] = spsr,
            CpuMode::Irq => self.spsrs[3] = spsr,
            CpuMode::Undefined => self.spsrs[4] = spsr,
            CpuMode::Invalid => panic!("invalid mode"),
        }
    }

    pub(crate) fn set_mode_spsr(&mut self, mode: CpuMode, spsr: ProgramStatusRegister) {
        match mode {
            CpuMode::User | CpuMode::System => self.cpsr = spsr,
            CpuMode::Fiq => self.spsrs[0] = spsr,
            CpuMode::Supervisor => self.spsrs[1] = spsr,
            CpuMode::Abort => self.spsrs[2] = spsr,
            CpuMode::Irq => self.spsrs[3] = spsr,
            CpuMode::Undefined => self.spsrs[4] = spsr,
            CpuMode::Invalid => panic!("invalid mode"),
        }
    }

    pub fn exception(&mut self, exception: Exception) {
        let (mode, disable_irq, disable_fiq) = match exception {
            Exception::Reset => (CpuMode::Supervisor, true, true),
            Exception::Undefined => (CpuMode::Undefined, true, false),
            Exception::SoftwareInterrupt => (CpuMode::Supervisor, true, false),
            Exception::Irq => (CpuMode::Irq, true, false),
            Exception::Fiq => (CpuMode::Fiq, true, true),
        };

        self.set_mode_spsr(mode, self.cpsr);
        self.cpsr.set_mode(mode);
        if disable_irq {
            self.cpsr.set_irq_disable(true);
        }
        if disable_fiq {
            self.cpsr.set_fiq_disable(true);
        }

        let return_pc = match (&exception, self.cpsr.state()) {
            (Exception::Irq | Exception::Fiq, CpuState::Thumb) => self.pc(),
            (_, CpuState::Arm) => self.pc() - 4,
            (_, CpuState::Thumb) => self.pc() - 2,
        };
        self.set_register(LR, return_pc);
        self.cpsr.set_state(CpuState::Arm);
        self.set_pc(exception as u32);
        self.pipeline_flush();
    }

    pub fn reset(&mut self) {
        self.exception(Exception::Reset);
    }

    pub fn irq(&mut self) {
        if !self.cpsr.irq_disable() {
            self.exception(Exception::Irq);
        }
    }

    pub fn bios_loaded(&self) -> bool {
        self.bios_loaded
    }

    pub fn bios_call(&mut self, function: u32) -> bool {
        match function {
            0x06 => self.bios_divide(),
            0x08 => self.bios_square_root(),
            _ => return false,
        }
        true
    }

    fn bios_divide(&mut self) {
        let numerator = self.register(0) as i32;
        let denominator = self.register(1) as i32;

        let (quotient, remainder, absolute_quotient) = match denominator {
            0 => match numerator < 0 {
                true => (-1, numerator, 1),
                false => (1, numerator, 1),
            },
            _ => {
                let quotient = numerator.wrapping_div(denominator);
                (quotient, numerator.wrapping_rem(denominator), quotient.wrapping_abs())
            }
        };

        self.set_register(0, quotient as u32);
        self.set_register(1, remainder as u32);
        self.set_register(3, absolute_quotient as u32);
    }

    fn bios_square_root(&mut self) {
        let value = self.register(0);
        self.set_register(0, (value as f64).sqrt() as u32);
    }

    pub fn start_tracer(&mut self) {
        self.tracer = Some(Tracer::new())
    }

    pub fn record_trace_line(&mut self, encoding: u32) {
        if self.tracer.is_none() {
            return;
        }

        let cpu_snapshot = self.save_state();
        let halted = self.halted();
        let timestamp = self.elapsed_cycles();
        let cpu_state = self.cpsr.state();

        if let Some(tracer) = &mut self.tracer {
            tracer.record(cpu_snapshot, cpu_state, encoding, halted, timestamp);
        }
    }

    fn record_idle_cycle(&mut self) {
        if let Some(tracer) = &mut self.tracer {
            tracer.append_idle_cycle();
        }
    }

    fn record_memory_access(&mut self, access: MemoryAccess) {
        if let Some(tracer) = &mut self.tracer {
            tracer.append_memory_access(access);
        }
    }
}

impl<I: MemoryInterface> Arm7tdmiCpu<I> {
    pub const fn general_register_offset(index: usize) -> usize {
        std::mem::offset_of!(Self, general_registers) + index * 4
    }

    pub const fn cpsr_offset() -> usize {
        std::mem::offset_of!(Self, cpsr)
    }
}

impl<I: MemoryInterface> SaveState for Arm7tdmiCpu<I> {
    type Snapshot = CpuSnapshot;

    fn save_state(&self) -> Self::Snapshot {
        CpuSnapshot {
            general_registers: self.general_registers,
            banked_registers_fiq: self.banked_registers_fiq,
            banked_registers_svc: self.banked_registers_svc,
            banked_registers_abt: self.banked_registers_abt,
            banked_registers_irq: self.banked_registers_irq,
            banked_registers_und: self.banked_registers_und,
            spsrs: self.spsrs.map(|spsr| spsr.into_bits()),
            cpsr: self.cpsr.into_bits(),
            pipeline: self.pipeline,
            next_access_pattern: self.next_access_pattern,
        }
    }

    fn load_state(&mut self, snapshot: Self::Snapshot) {
        let CpuSnapshot {
            general_registers,
            banked_registers_fiq,
            banked_registers_svc,
            banked_registers_abt,
            banked_registers_irq,
            banked_registers_und,
            spsrs,
            cpsr,
            pipeline,
            next_access_pattern,
        } = snapshot;

        self.general_registers = general_registers;
        self.banked_registers_fiq = banked_registers_fiq;
        self.banked_registers_svc = banked_registers_svc;
        self.banked_registers_abt = banked_registers_abt;
        self.banked_registers_irq = banked_registers_irq;
        self.banked_registers_und = banked_registers_und;
        self.spsrs = spsrs.map(ProgramStatusRegister::from_bits_with_defaults);
        self.cpsr = ProgramStatusRegister::from_bits_with_defaults(cpsr);
        self.pipeline = pipeline;
        self.next_access_pattern = next_access_pattern;
    }
}

#[cfg(test)]
mod tests {
    use ironboyadvance_common::save_state::SaveState;

    use crate::{
        cpu::{Arm7tdmiCpu, CpuSnapshot},
        testing::TestBus,
    };

    #[test]
    fn restore_and_save() {
        let snapshot = CpuSnapshot {
            general_registers: std::array::from_fn(|i| 0x100 + i as u32),
            banked_registers_fiq: std::array::from_fn(|i| 0x200 + i as u32),
            banked_registers_svc: [0x300, 0x301],
            banked_registers_abt: [0x400, 0x401],
            banked_registers_irq: [0x500, 0x501],
            banked_registers_und: [0x600, 0x601],
            spsrs: [0x80000010, 0x40000032, 0x2000009F, 0x10000057, 0x9000007B],
            cpsr: 0xF00000D1,
            pipeline: [0x700, 0x701],
            next_access_pattern: 0b01,
        };

        let mut cpu = Arm7tdmiCpu::new(TestBus::default(), false);
        cpu.load_state(snapshot);
        let new_snapshot = cpu.save_state();
        assert_eq!(snapshot, new_snapshot);
    }
}
