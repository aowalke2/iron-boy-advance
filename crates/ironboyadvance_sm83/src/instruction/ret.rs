use ironboyadvance_common::bits::BitOps;

use crate::cpu::Sm83;
use crate::instruction::Instruction;
use crate::memory::MemoryInterface;
use crate::{Condition, RetOpcode};

const RET: u8 = 0xC9;
const RETI: u8 = 0xD9;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Ret {
    opcode: RetOpcode,
}

impl Ret {
    pub(crate) fn new(opcode: u8) -> Self {
        Self {
            opcode: match opcode {
                RET => RetOpcode::Return,
                RETI => RetOpcode::ReturnFromInterrupt,
                _ => RetOpcode::Conditional(Condition::from(opcode.bits(3..=4))),
            },
        }
    }
}

impl Instruction for Ret {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Sm83<I>) {
        match self.opcode {
            RetOpcode::Return => return_to_caller(cpu),
            RetOpcode::ReturnFromInterrupt => {
                return_to_caller(cpu);
                cpu.set_interrupt_master_enable(true);
            }
            RetOpcode::Conditional(condition) => {
                cpu.bus_mut().idle_cycle();
                if cpu.is_condition_met(condition) {
                    return_to_caller(cpu);
                }
            }
        }
    }

    fn disassemble<I: MemoryInterface>(&self, _cpu: &mut Sm83<I>) -> String {
        match self.opcode {
            RetOpcode::Return => "RET".to_string(),
            RetOpcode::ReturnFromInterrupt => "RETI".to_string(),
            RetOpcode::Conditional(condition) => format!("RET {}", condition),
        }
    }
}

fn return_to_caller<I: MemoryInterface>(cpu: &mut Sm83<I>) {
    let address = cpu.pop_stack();
    cpu.set_pc(address);
    cpu.bus_mut().idle_cycle();
}
