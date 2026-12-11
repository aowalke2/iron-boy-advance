use dynasmrt::{Assembler, DynasmApi, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, cpu::PC, memory::MemoryInterface, thumb::MultipleLoadStore};
use ironboyadvance_common::memory::AccessPattern;

use crate::{Compile, emit_action, emit_call, emit_register, emit_set_register, guest};

impl Compile for MultipleLoadStore {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>) {
        let rb = self.rb() as u32;
        let register_list_bits = self.register_list_bits();
        let register_list: Vec<u32> = (0..8).filter(|&i| (register_list_bits >> i) & 1 == 1).collect();

        emit_register::<I>(assembler, rb, 20);

        let mut access_pattern = AccessPattern::NonSequential;
        match self.load() {
            true => {
                if register_list.is_empty() {
                    dynasm! { assembler
                        ; .arch aarch64
                        ; mov x0, x19
                        ; mov w1, w20
                        ; mov w2, #access_pattern as u32
                    }
                    emit_call(assembler, guest::load_32::<I> as *const ());
                    emit_set_register::<I>(assembler, PC as u32, 0);
                    dynasm! { assembler
                        ; .arch aarch64
                        ; add w21, w20, #64
                    }
                    emit_set_register::<I>(assembler, rb, 21);
                    dynasm! { assembler
                        ; .arch aarch64
                        ; mov x0, x19
                    }
                    emit_call(assembler, guest::pipeline_flush::<I> as *const ());
                    emit_action(assembler, CpuAction::PipelineFlush);
                    return;
                }

                for register in register_list.iter() {
                    dynasm! { assembler
                        ; .arch aarch64
                        ; mov x0, x19
                        ; mov w1, w20
                        ; mov w2, #access_pattern as u32
                    }
                    emit_call(assembler, guest::load_32::<I> as *const ());
                    emit_set_register::<I>(assembler, *register, 0);
                    dynasm! { assembler
                        ; .arch aarch64
                        ; add w20, w20, #4
                    }
                    access_pattern = AccessPattern::Sequential;
                }

                dynasm! { assembler
                    ; .arch aarch64
                    ; mov x0, x19
                }
                emit_call(assembler, guest::idle_cycle::<I> as *const ());
                if !register_list.contains(&rb) {
                    emit_set_register::<I>(assembler, rb, 20);
                }
            }
            false => {
                if register_list.is_empty() {
                    emit_register::<I>(assembler, PC as u32, 2);
                    dynasm! { assembler
                        ; .arch aarch64
                        ; add w2, w2, #2
                        ; mov x0, x19
                        ; mov w1, w20
                        ; mov w3, #access_pattern as u32
                    }
                    emit_call(assembler, guest::store_32::<I> as *const ());
                    dynasm! { assembler
                        ; .arch aarch64
                        ; add w21, w20, #64
                    }
                    emit_set_register::<I>(assembler, rb, 21);
                    emit_action(
                        assembler,
                        CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential),
                    );
                    return;
                }

                let transfer_bytes = register_list.len() as u32 * 4;
                for (i, register) in register_list.iter().enumerate() {
                    emit_register::<I>(assembler, *register, 2);
                    dynasm! { assembler
                        ; .arch aarch64
                        ; mov x0, x19
                        ; mov w1, w20
                        ; mov w3, #access_pattern as u32
                    }
                    emit_call(assembler, guest::store_32::<I> as *const ());

                    if i == 0 {
                        dynasm! { assembler
                            ; .arch aarch64
                            ; add w21, w20, #transfer_bytes
                        }
                        emit_set_register::<I>(assembler, rb, 21);
                    }

                    dynasm! { assembler
                        ; .arch aarch64
                        ; add w20, w20, #4
                    }
                    access_pattern = AccessPattern::Sequential;
                }
            }
        }

        emit_action(
            assembler,
            CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential),
        );
    }

    fn ends_block(&self) -> bool {
        self.load() && self.register_list_bits() == 0
    }
}
