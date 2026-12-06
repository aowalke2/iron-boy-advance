use ironboyadvance_arm7tdmi::{
    Condition, CpuAction, CpuState, ExecutionStrategy,
    cpu::{Arm7tdmiCpu, LastInstruction},
    memory::MemoryInterface,
};
use ironboyadvance_common::memory::AccessPattern;

use crate::{
    arm::{ArmInstructionFactory, generate_arm_lut},
    thumb::{ThumbInstructionFactory, generate_thumb_lut},
};

pub mod arm;
pub mod thumb;

pub trait Execute {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Arm7tdmiCpu<I>) -> CpuAction;
}

#[derive(Debug)]
pub struct Interpreter {
    arm_lut: [ArmInstructionFactory; 4096],
    thumb_lut: [ThumbInstructionFactory; 1024],
}

impl Interpreter {
    pub fn new() -> Self {
        Self {
            arm_lut: generate_arm_lut(),
            thumb_lut: generate_thumb_lut(),
        }
    }
}

impl Default for Interpreter {
    fn default() -> Self {
        Self::new()
    }
}

impl<I: MemoryInterface> ExecutionStrategy<I> for Interpreter {
    fn cycle(&mut self, cpu: &mut Arm7tdmiCpu<I>) {
        let pc = cpu.pc() & !0x1;
        let cpu_state = cpu.cpsr().state();

        match cpu_state {
            CpuState::Arm => {
                let pipeline = *cpu.pipeline();
                let encoding = pipeline[0];
                let next_access_pattern = *cpu.next_access_pattern();
                let next = cpu.load_32(pc, next_access_pattern);
                cpu.set_pipeline([pipeline[1], next]);

                let lut_index = ((encoding >> 16) & 0x0FF0) | ((encoding >> 4) & 0x000F);
                let instruction = (self.arm_lut[lut_index as usize])(encoding);
                cpu.set_last_instruction(Some(LastInstruction::Arm(instruction)));

                cpu.record_trace_line(encoding);

                let condition = instruction.cond();
                if condition != Condition::AL && !cpu.is_condition_met(condition) {
                    cpu.advance_pc_arm();
                    cpu.set_next_access_pattern(AccessPattern::Instruction | AccessPattern::Sequential);
                    return;
                }
                match instruction.execute(cpu) {
                    CpuAction::Advance(access_pattern) => {
                        cpu.advance_pc_arm();
                        cpu.set_next_access_pattern(access_pattern);
                    }
                    CpuAction::PipelineFlush => {}
                };
            }
            CpuState::Thumb => {
                let pipeline = *cpu.pipeline();
                let encoding = pipeline[0];
                let next_access_pattern = *cpu.next_access_pattern();
                let next = cpu.load_16(pc, next_access_pattern);
                cpu.set_pipeline([pipeline[1], next]);

                let lut_index = encoding as u16 >> 6;
                let instruction = (self.thumb_lut[lut_index as usize])(encoding as u16);
                cpu.set_last_instruction(Some(LastInstruction::Thumb(instruction)));

                cpu.record_trace_line(encoding);

                match instruction.execute(cpu) {
                    CpuAction::Advance(access_pattern) => {
                        cpu.advance_pc_thumb();
                        cpu.set_next_access_pattern(access_pattern);
                    }
                    CpuAction::PipelineFlush => {}
                };
            }
        }
    }
}
