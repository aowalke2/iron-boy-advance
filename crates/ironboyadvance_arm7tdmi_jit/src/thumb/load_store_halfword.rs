use dynasmrt::{Assembler, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, memory::MemoryInterface, thumb::LoadStoreHalfword};
use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_call, emit_immediate_32, emit_register, emit_set_register, guest};

impl Compile for LoadStoreHalfword {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let immediate = self.offset() * 2;
        let rb = self.rb() as u32;
        let rd = self.rd() as u32;
        let load = self.load();

        emit_immediate_32(assembler, 20, immediate as u32);
        emit_register::<I>(assembler, rb, 21);
        dynasm! { assembler
            ; .arch aarch64
            ; add w20, w20, w21
        }

        match load {
            true => {
                dynasm! { assembler
                    ; .arch aarch64
                    ; mov x0, x19
                    ; mov w1, w20
                    ; mov w2, #0
                }
                emit_call(assembler, guest::load_rotated_16::<I> as *const ());
                emit_set_register::<I>(assembler, rd, 0);
                dynasm! { assembler
                    ; .arch aarch64
                    ; mov x0, x19
                }
                emit_call(assembler, guest::idle_cycle::<I> as *const ());
            }
            false => {
                emit_register::<I>(assembler, rd, 2);
                dynasm! { assembler
                    ; .arch aarch64
                    ; mov x0, x19
                    ; mov w1, w20
                    ; mov w3, #0
                }
                emit_call(assembler, guest::store_16::<I> as *const ());
            }
        }

        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential),
        );
    }

    fn ends_block(&self) -> bool {
        false
    }
}
