use crate::Execute;
use ironboyadvance_arm7tdmi::{
    CpuAction,
    barrel_shifter::{ShiftType, asr, lsl, lsr},
    cpu::Arm7tdmiCpu,
    memory::MemoryInterface,
    thumb::MoveShiftedRegister,
};
use ironboyadvance_common::memory::AccessPattern;

impl Execute for MoveShiftedRegister {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Arm7tdmiCpu<I>) -> CpuAction {
        let rd = self.rd() as usize;
        let rs = self.rs() as usize;
        let offset = self.offset() as u32;

        let value = cpu.register(rs);
        let mut carry = cpu.cpsr().carry();
        let result = match ShiftType::from(self.opcode()) {
            ShiftType::LSL => lsl(value, offset, &mut carry),
            ShiftType::LSR => lsr(value, offset, &mut carry, true),
            ShiftType::ASR => asr(value, offset, &mut carry, true),
            ShiftType::ROR => unimplemented!(),
        };

        cpu.cpsr_mut().set_negative(result >> 31 != 0);
        cpu.cpsr_mut().set_zero(result == 0);
        cpu.cpsr_mut().set_carry(carry);

        cpu.set_register(rd, result);
        CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential)
    }
}
