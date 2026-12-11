use dynasmrt::{Assembler, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, memory::MemoryInterface, thumb::AddSubtract};
use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_call, emit_immediate_32, emit_register, emit_set_register, guest};

impl Compile for AddSubtract {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let rd = self.rd() as u32;
        let rs = self.rs() as u32;
        let rn = self.rn() as u32;

        emit_register::<I>(assembler, rs, 20);

        match self.is_immediate() {
            true => emit_immediate_32(assembler, 21, self.offset() as u32),
            false => emit_register::<I>(assembler, rn, 21),
        }

        dynasm! { assembler
            ; .arch aarch64
            ; mov x0, x19
            ; mov w1, #1
            ; mov w2, w20
            ; mov w3, w21
        }
        match self.opcode() {
            true => emit_call(assembler, guest::sub::<I> as *const ()),
            false => emit_call(assembler, guest::add::<I> as *const ()),
        }
        emit_set_register::<I>(assembler, rd, 0);
        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::Sequential),
        );
    }

    fn ends_block(&self) -> bool {
        false
    }
}
