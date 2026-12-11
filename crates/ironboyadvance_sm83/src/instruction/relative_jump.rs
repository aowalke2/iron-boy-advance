use ironboyadvance_common::bits::BitOps;

use crate::cpu::Sm83;
use crate::instruction::Instruction;
use crate::memory::MemoryInterface;
use crate::{BranchCondition, Condition};

#[derive(Debug, Clone, Copy)]
pub(crate) struct RelativeJump {
    condition: BranchCondition,
}

impl RelativeJump {
    pub(crate) fn new(opcode: u8) -> Self {
        Self {
            condition: match opcode.bit(5) {
                true => BranchCondition::Conditional(Condition::from(opcode.bits(3..=4))),
                false => BranchCondition::Unconditional,
            },
        }
    }
}

impl Instruction for RelativeJump {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Sm83<I>) {
        let offset = cpu.fetch_byte() as i8;

        let taken = match self.condition {
            BranchCondition::Unconditional => true,
            BranchCondition::Conditional(condition) => cpu.is_condition_met(condition),
        };

        if taken {
            let pc = ((cpu.pc() as i32) + (offset as i32)) as u16;
            cpu.set_pc(pc);
            cpu.bus_mut().idle_cycle();
        }
    }

    fn disassemble<I: MemoryInterface>(&self, cpu: &mut Sm83<I>) -> String {
        let value = cpu.fetch_byte();
        match self.condition {
            BranchCondition::Unconditional => format!("JR {:#04X}", value),
            BranchCondition::Conditional(condition) => format!("JR {},{:#04X}", condition, value),
        }
    }
}
