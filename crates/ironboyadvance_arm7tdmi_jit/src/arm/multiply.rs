use dynasmrt::{Assembler, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, arm::Multiply, cpu::PC, memory::MemoryInterface};

use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_call, emit_register, emit_set_register, guest};

impl Compile for Multiply {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let rm = self.rm() as u32;
        let rd = self.rd() as u32;
        let rs = self.rs() as u32;
        let rn = self.rn() as u32;

        emit_register::<I>(assembler, rm, 20);
        if rm as usize == PC {
            dynasm! { assembler ; .arch aarch64 ; add w20, w20, #4 }
        }

        emit_register::<I>(assembler, rs, 21);
        if rs as usize == PC {
            dynasm! { assembler ; .arch aarch64 ; add w21, w21, #4 }
        }

        dynasm! { assembler
            ; .arch aarch64
            ; mul w20, w20, w21 // actual multiply
            ; mov x0, x19
            ; mov w1, w21
        }
        emit_call(assembler, guest::multiplier_array_cycles::<I> as *const ());

        if self.accumulate() {
            emit_register::<I>(assembler, rn, 22);
            if rn as usize == PC {
                dynasm! { assembler ; .arch aarch64 ; add w22, w22, #4 }
            }

            dynasm! { assembler
                ; .arch aarch64
                ; add w20, w20, w22 // add the accumulator
                ; mov x0, x19
            }
            emit_call(assembler, guest::idle_cycle::<I> as *const ());
        }

        if self.sets_flags() {
            dynasm! { assembler
                ; .arch aarch64
                ; mov x0, x19
                ; mov w1, w20
            }
            emit_call(assembler, guest::set_cpsr_negative::<I> as *const ());
            dynasm! { assembler
                ; .arch aarch64
                ; mov x0, x19
                ; mov w1, w20
            }
            emit_call(assembler, guest::set_cpsr_zero::<I> as *const ());
        }

        emit_set_register::<I>(assembler, rd, 20);
        dynasm! { assembler
            ; .arch aarch64
            ; mov x0, x19
        }

        match rd as usize == PC {
            true => {
                emit_call(assembler, guest::pipeline_flush::<I> as *const ());
                emit_action(assembler, CpuAction::PipelineFlush);
            }
            false => emit_action(
                assembler,
                CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential),
            ),
        }
    }

    fn ends_block(&self) -> bool {
        self.rd() as usize == PC
    }
}
