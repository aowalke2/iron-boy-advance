use dynasmrt::{Assembler, DynasmApi, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{
    CpuAction,
    cpu::{PC, SP},
    memory::MemoryInterface,
    thumb::LoadAddress,
};
use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_register, emit_set_register};

impl Compile for LoadAddress {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let rd = self.rd() as u32;
        let offset = (self.offset() * 4) as u32;

        match self.sp() {
            true => emit_register::<I>(assembler, SP as u32, 20),
            false => {
                emit_register::<I>(assembler, PC as u32, 20);
                dynasm! { assembler
                    ; .arch aarch64
                    ; and w20, w20, #0xfffffffd
                }
            }
        }

        dynasm! { assembler
            ; .arch aarch64
            ; add w20, w20, #offset
        }
        emit_set_register::<I>(assembler, rd, 20);

        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential),
        );
    }

    fn ends_block(&self) -> bool {
        false
    }
}
