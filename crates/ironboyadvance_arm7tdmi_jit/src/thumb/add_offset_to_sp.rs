use dynasmrt::{Assembler, DynasmApi, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, cpu::SP, memory::MemoryInterface, thumb::AddOffsetToSp};
use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_register, emit_set_register};

impl Compile for AddOffsetToSp {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let offset = (self.offset() * 4) as u32;

        emit_register::<I>(assembler, SP as u32, 20);

        match self.signed() {
            true => dynasm! { assembler
                ; .arch aarch64
                ; sub w20, w20, #offset
            },
            false => dynasm! { assembler
                ; .arch aarch64
                ; add w20, w20, #offset
            },
        }

        emit_set_register::<I>(assembler, SP as u32, 20);

        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential),
        );
    }

    fn ends_block(&self) -> bool {
        false
    }
}
