use ironboyadvance_common::bits::BitOps;

use crate::cpu::Sm83;
use crate::instruction::Instruction;
use crate::memory::MemoryInterface;
use crate::{BranchCondition, Condition};

const CALL_IMM16: u8 = 0xCD;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Call {
    condition: BranchCondition,
}

impl Call {
    pub(crate) fn new(opcode: u8) -> Self {
        Self {
            condition: match opcode {
                CALL_IMM16 => BranchCondition::Unconditional,
                _ => BranchCondition::Conditional(Condition::from(opcode.bits(3..=4))),
            },
        }
    }
}

impl Instruction for Call {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Sm83<I>) {
        let address = cpu.fetch_word();
        let taken = match self.condition {
            BranchCondition::Unconditional => true,
            BranchCondition::Conditional(condition) => cpu.is_condition_met(condition),
        };

        if taken {
            let return_address = cpu.pc();
            cpu.push_stack(return_address);
            cpu.set_pc(address);
        }
    }

    fn disassemble<I: MemoryInterface>(&self, cpu: &mut Sm83<I>) -> String {
        let value = cpu.fetch_word();
        match self.condition {
            BranchCondition::Unconditional => format!("CALL {:#04X}", value),
            BranchCondition::Conditional(condition) => format!("CALL {},{:#04X}", condition, value),
        }
    }
}
