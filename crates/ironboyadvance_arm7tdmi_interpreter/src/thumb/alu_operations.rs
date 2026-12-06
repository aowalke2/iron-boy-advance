use crate::Execute;
use ironboyadvance_arm7tdmi::{
    AluOperationsOpcode, CpuAction,
    alu::*,
    barrel_shifter::{asr, lsl, lsr, ror},
    cpu::Arm7tdmiCpu,
    memory::MemoryInterface,
    thumb::AluOperations,
};
use ironboyadvance_common::memory::AccessPattern;

impl Execute for AluOperations {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Arm7tdmiCpu<I>) -> CpuAction {
        use AluOperationsOpcode::*;
        let rd = self.rd() as usize;
        let operand1 = cpu.register(rd);
        let mut operand2 = cpu.register(self.rs() as usize);
        let mut carry = cpu.cpsr().carry();
        let opcode: AluOperationsOpcode = self.opcode().into();
        let mut access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential);

        let result = match opcode {
            AND => and(cpu, true, operand1, operand2, carry),
            EOR => eor(cpu, true, operand1, operand2, carry),
            LSL => {
                operand2 &= 0xFF;
                let result = lsl(operand1, operand2, &mut carry);
                cpu.idle_cycle();
                access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential);

                cpu.cpsr_mut().set_negative(result >> 31 != 0);
                cpu.cpsr_mut().set_zero(result == 0);
                cpu.cpsr_mut().set_carry(carry);
                result
            }
            LSR => {
                operand2 &= 0xFF;
                let result = lsr(operand1, operand2, &mut carry, false);
                cpu.idle_cycle();
                access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential);

                cpu.cpsr_mut().set_negative(result >> 31 != 0);
                cpu.cpsr_mut().set_zero(result == 0);
                cpu.cpsr_mut().set_carry(carry);
                result
            }
            ASR => {
                operand2 &= 0xFF;
                let result = asr(operand1, operand2, &mut carry, false);
                cpu.idle_cycle();
                access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential);

                cpu.cpsr_mut().set_negative(result >> 31 != 0);
                cpu.cpsr_mut().set_zero(result == 0);
                cpu.cpsr_mut().set_carry(carry);
                result
            }
            ADC => adc(cpu, true, operand1, operand2),
            SBC => sbc(cpu, true, operand1, operand2),
            ROR => {
                operand2 &= 0xFF;
                let result = ror(operand1, operand2, &mut carry, false);
                cpu.idle_cycle();
                access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential);

                cpu.cpsr_mut().set_negative(result >> 31 != 0);
                cpu.cpsr_mut().set_zero(result == 0);
                cpu.cpsr_mut().set_carry(carry);
                result
            }
            TST => tst(cpu, true, operand1, operand2, carry),
            NEG => sub(cpu, true, 0, operand2),
            CMP => cmp(cpu, true, operand1, operand2),
            CMN => cmn(cpu, true, operand1, operand2),
            ORR => orr(cpu, true, operand1, operand2, carry),
            MUL => {
                let multiplier_cycles = multiplier_array_cycles(operand1);
                for _ in 0..multiplier_cycles {
                    cpu.idle_cycle();
                }
                access = CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential);

                let result = operand1.wrapping_mul(operand2);
                cpu.cpsr_mut().set_negative(result >> 31 != 0);
                cpu.cpsr_mut().set_zero(result == 0);
                result
            }
            BIC => bic(cpu, true, operand1, operand2, carry),
            MVN => mvn(cpu, true, operand2, carry),
        };

        if ![TST, CMP, CMN].contains(&opcode) {
            cpu.set_register(rd, result);
        }

        access
    }
}
