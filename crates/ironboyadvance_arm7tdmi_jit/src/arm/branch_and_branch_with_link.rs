use dynasmrt::{Assembler, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{
    CpuAction,
    arm::BranchAndBranchWithLink,
    cpu::{LR, PC},
    memory::MemoryInterface,
};
use ironboyadvance_common::bits::SignExtend;

use crate::{Compile, emit_action, emit_call, emit_immediate_32, emit_register, emit_set_register, guest};

impl Compile for BranchAndBranchWithLink {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let offset = (self.offset().sign_extend(24) << 2) as u32;

        emit_register::<I>(assembler, PC as u32, 20);

        if self.link() {
            dynasm! { assembler
                ; .arch aarch64
                ; sub w21, w20, #4
            }
            emit_set_register::<I>(assembler, LR as u32, 21);
        }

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
    }

    fn ends_block(&self) -> bool {
        true
    }
}
