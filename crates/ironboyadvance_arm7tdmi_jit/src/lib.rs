use dynasmrt::{Assembler, AssemblyOffset, DynasmApi, Executor, aarch64::Aarch64Relocation, dynasm};
use ironboyadvance_arm7tdmi::{CpuAction, CpuState, ExecutionStrategy, cpu::Arm7tdmiCpu, memory::MemoryInterface};
use rustc_hash::FxHashMap;
use thiserror::Error;

use crate::{arm::compile_arm_block, thumb::compile_thumb_block};
pub use crate::{arm::decode_arm, thumb::decode_thumb};

mod arm;
mod guest;
mod testing;
mod thumb;

#[derive(Error, Debug)]
pub enum JitError {
    #[error("failed to allocate JIT executable memory: {0}")]
    Alloc(#[from] std::io::Error),
}

const PIPELINE_FLUSH: u32 = 0xFFFF_FFFF;
const MAX_BLOCK_INSTRUCTIONS: u32 = 32;
const MAX_CODE_BUFFER_SIZE: usize = 16 * 1024 * 1024;

#[derive(Debug, Clone, Copy)]
pub(crate) struct CompiledBlock {
    offset: AssemblyOffset,
    end_address: u32,
}

pub trait Compile {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>);

    fn ends_block(&self) -> bool;
}

pub trait JitInterface {
    fn peek_16(&mut self, address: u32) -> Option<u32>;

    fn peek_32(&mut self, address: u32) -> Option<u32>;

    fn watch_memory_range(&mut self, address: u32, length: u32);

    fn take_overwritten_addresses(&mut self) -> Vec<u32>;

    fn block_exit_pending(&mut self, irq_enabled: bool) -> bool;

    fn unmirrored_address(&self, address: u32) -> u32;
}

pub struct JitCompiler {
    assembler: Assembler<Aarch64Relocation>,
    executor: Executor,
    blocks: FxHashMap<(u32, CpuState), CompiledBlock>,
    buffer_start: Option<*const u8>,
    compiled_with_tracing: bool,
}

impl JitCompiler {
    pub fn new() -> Result<Self, JitError> {
        let assembler = Assembler::<Aarch64Relocation>::new()?;
        let executor = assembler.reader();
        Ok(Self {
            assembler,
            executor,
            blocks: FxHashMap::default(),
            buffer_start: None,
            compiled_with_tracing: false,
        })
    }

    fn run<I: MemoryInterface + JitInterface>(&mut self, cpu: &mut Arm7tdmiCpu<I>, block: CompiledBlock) -> CpuAction {
        let start = self.buffer_start.expect("block run before any code was compiled");
        let run_block: extern "C" fn(*mut Arm7tdmiCpu<I>) -> u32 = unsafe { std::mem::transmute(start.add(block.offset.0)) };
        let action = run_block(cpu as *mut _);

        match action {
            PIPELINE_FLUSH => CpuAction::PipelineFlush,
            access => CpuAction::Advance(access as u8),
        }
    }

    fn invalidate_overwritten_blocks<I: MemoryInterface + JitInterface>(&mut self, cpu: &mut Arm7tdmiCpu<I>) {
        for address in cpu.bus_mut().take_overwritten_addresses() {
            for index in 0..MAX_BLOCK_INSTRUCTIONS {
                let start_address = (address & !3).wrapping_sub(index * 4);
                let key = (start_address, CpuState::Arm);
                if let Some(block) = self.blocks.get(&key)
                    && address < block.end_address
                {
                    self.blocks.remove(&key);
                }
            }

            for index in 0..MAX_BLOCK_INSTRUCTIONS {
                let start_address = (address & !1).wrapping_sub(index * 2);
                let key = (start_address, CpuState::Thumb);
                if let Some(block) = self.blocks.get(&key)
                    && address < block.end_address
                {
                    self.blocks.remove(&key);
                }
            }
        }
    }

    pub fn flush_cache(&mut self) {
        self.blocks.clear();
    }

    fn reset(&mut self) {
        self.assembler = Assembler::<Aarch64Relocation>::new().expect("failed to allocate JIT executable memory");
        self.executor = self.assembler.reader();
        self.buffer_start = None;
    }
}

impl Default for JitCompiler {
    fn default() -> Self {
        Self::new().expect("failed to allocate JIT executable memory")
    }
}

impl<I: MemoryInterface + JitInterface> ExecutionStrategy<I> for JitCompiler {
    fn cycle(&mut self, cpu: &mut Arm7tdmiCpu<I>) {
        self.invalidate_overwritten_blocks(cpu);

        if self.assembler.offset().0 >= MAX_CODE_BUFFER_SIZE {
            self.flush_cache();
            self.reset();
        }

        let tracing = cpu.tracer().is_some();
        if tracing != self.compiled_with_tracing {
            self.flush_cache();
            self.compiled_with_tracing = tracing;
        }

        let pc = cpu.pc() & !0x1;
        let cpu_state = cpu.cpsr().state();

        match cpu_state {
            CpuState::Arm => {
                let pipeline = *cpu.pipeline();
                let encoding = pipeline[0];
                let next_access_pattern = *cpu.next_access_pattern();
                let next = cpu.fetch_arm_instruction(pc, next_access_pattern);
                cpu.set_pipeline([pipeline[1], next]);

                let start_address = cpu.bus().unmirrored_address(pc.wrapping_sub(8));
                let block = *self.blocks.entry((start_address, cpu_state)).or_insert_with(|| {
                    let block = compile_arm_block::<I>(&mut self.assembler, cpu, start_address, encoding);
                    self.buffer_start = Some(self.executor.lock().ptr(AssemblyOffset(0)));
                    block
                });

                match self.run(cpu, block) {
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
                let next = cpu.fetch_thumb_instruction(pc, next_access_pattern);
                cpu.set_pipeline([pipeline[1], next]);

                let start_address = cpu.bus().unmirrored_address(pc.wrapping_sub(4));
                let block = *self.blocks.entry((start_address, cpu_state)).or_insert_with(|| {
                    let block = compile_thumb_block(&mut self.assembler, cpu, start_address, encoding);
                    self.buffer_start = Some(self.executor.lock().ptr(AssemblyOffset(0)));
                    block
                });

                match self.run(cpu, block) {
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

fn emit_prologue(assembler: &mut Assembler<Aarch64Relocation>) {
    dynasm! { assembler
        ; .arch aarch64
        ; stp x24, x23, [sp, #-64]!
        ; stp x22, x21, [sp, #16]
        ; stp x20, x19, [sp, #32]
        ; str x30, [sp, #48]
        ; mov x19, x0
    }
}

fn emit_epilogue(assembler: &mut Assembler<Aarch64Relocation>) {
    dynasm! { assembler
        ; .arch aarch64
        ; ldr x30, [sp, #48]
        ; ldp x20, x19, [sp, #32]
        ; ldp x22, x21, [sp, #16]
        ; ldp x24, x23, [sp], #64
        ; ret
    }
}

fn emit_call(assembler: &mut Assembler<Aarch64Relocation>, target: *const ()) {
    let address = target as usize;

    let byte_0 = (address & 0xFFFF) as u32;
    let byte_1 = ((address >> 16) & 0xFFFF) as u32;
    let byte_2 = ((address >> 32) & 0xFFFF) as u32;
    let byte_3 = ((address >> 48) & 0xFFFF) as u32;
    // move address into x9 and then jump
    dynasm! { assembler
        ; .arch aarch64
        ; movz x9, #byte_0
        ; movk x9, #byte_1, lsl #16
        ; movk x9, #byte_2, lsl #32
        ; movk x9, #byte_3, lsl #48
        ; blr x9 // jump to the address
    }
}

fn emit_action(assembler: &mut Assembler<Aarch64Relocation>, action: CpuAction) {
    match action {
        CpuAction::PipelineFlush => dynasm! { assembler
            ; .arch aarch64
            ; movn w0, #0
        },
        CpuAction::Advance(access) => dynasm! { assembler
            ; .arch aarch64
            ; mov w0, #access as u32
        },
    }
}

#[allow(clippy::useless_conversion)]
fn emit_immediate_32(assembler: &mut Assembler<Aarch64Relocation>, register: u8, value: u32) {
    let low = value & 0xFFFF;
    let high = (value >> 16) & 0xFFFF;
    dynasm! { assembler
        ; .arch aarch64
        ; movz W(register), #low
        ; movk W(register), #high, lsl #16
    }
}

#[allow(clippy::useless_conversion)]
fn emit_register<I: MemoryInterface>(assembler: &mut Assembler<Aarch64Relocation>, guest_register: u32, destination: u8) {
    match guest_register {
        0..=7 | 15 => {
            let offset = Arm7tdmiCpu::<I>::general_register_offset(guest_register as usize) as u32;
            dynasm! { assembler
                ; .arch aarch64
                ; ldr W(destination), [x19, #offset]
            }
        }
        8..=14 => {
            dynasm! { assembler
                ; .arch aarch64
                ; mov x0, x19
                ; mov w1, #guest_register
            }
            emit_call(assembler, guest::register::<I> as *const ());
            dynasm! { assembler
                ; .arch aarch64
                ; mov W(destination), w0
            }
        }
        _ => panic!("register out of range"),
    }
}

#[allow(clippy::useless_conversion)]
fn emit_set_register<I: MemoryInterface>(assembler: &mut Assembler<Aarch64Relocation>, guest_register: u32, source: u8) {
    match guest_register {
        0..=7 | 15 => {
            let offset = Arm7tdmiCpu::<I>::general_register_offset(guest_register as usize) as u32;
            dynasm! { assembler
                ; .arch aarch64
                ; str W(source), [x19, #offset]
            }
        }
        8..=14 => {
            dynasm! { assembler
                ; .arch aarch64
                ; mov w2, W(source)
                ; mov x0, x19
                ; mov w1, #guest_register
            }
            emit_call(assembler, guest::set_register::<I> as *const ());
        }
        _ => panic!("register out of range"),
    }
}
