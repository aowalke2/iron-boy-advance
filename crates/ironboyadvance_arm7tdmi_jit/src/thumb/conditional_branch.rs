use dynasmrt::{Assembler, DynasmApi, DynasmLabelApi, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, cpu::PC, memory::MemoryInterface, thumb::ConditionalBranch};
use ironboyadvance_common::{bits::SignExtend, memory::AccessPattern};

use crate::{Compile, emit_action, emit_call, emit_immediate_32, emit_register, emit_set_register, guest};

impl Compile for ConditionalBranch {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let condition = self.cond() as u32;
        let offset = (self.offset().sign_extend(8) << 1) as u32;

        dynasm! { assembler
            ; .arch aarch64
            ; mov x0, x19
            ; mov w1, #condition
        }
        emit_call(assembler, guest::is_condition_met::<I> as *const ());
        dynasm! { assembler
            ; .arch aarch64
            ; tbnz w0, #0, >branch
        }
        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential),
        );

        dynasm! { assembler
            ; .arch aarch64
            ; b >end
            ; branch:
        }
        emit_register::<I>(assembler, PC as u32, 20);

        emit_immediate_32(assembler, 10, offset);
        dynasm! { assembler
            ; .arch aarch64
            ; add w20, w20, w10
        }
        emit_set_register::<I>(assembler, PC as u32, 20);
        dynasm! { assembler
            ; .arch aarch64
            ; mov x0, x19
        }
        emit_call(assembler, guest::pipeline_flush::<I> as *const ());
        emit_action(assembler, CpuAction::PipelineFlush);
        dynasm! { assembler
            ; .arch aarch64
            ; end:
        }
    }

    fn ends_block(&self) -> bool {
        true
    }
}
