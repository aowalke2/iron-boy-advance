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
pub const WATCHED_MEMORY_CHUNK_SIZE: usize = 128;

pub trait Compile {
    fn compile<I: MemoryInterface>(&self, assembler: &mut Assembler<Aarch64Relocation>);

    fn ends_block(&self) -> bool;
}

pub trait JitInterface {
    fn peek_16(&mut self, address: u32) -> Option<u32>;

    fn peek_32(&mut self, address: u32) -> Option<u32>;

    fn watch_memory_range(&mut self, address: u32, length: u32);

    fn consume_watched_write(&mut self) -> bool;

    fn block_exit_pending(&mut self, irq_enabled: bool) -> bool;
}

pub struct JitCompiler {
    assembler: Assembler<Aarch64Relocation>,
    executor: Executor,
    blocks: FxHashMap<(u32, CpuState), AssemblyOffset>,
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

    fn run<I: MemoryInterface + JitInterface>(&mut self, cpu: &mut Arm7tdmiCpu<I>, offset: AssemblyOffset) -> CpuAction {
        let start = self.buffer_start.expect("block run before any code was compiled");
        let block: extern "C" fn(*mut Arm7tdmiCpu<I>) -> u32 = unsafe { std::mem::transmute(start.add(offset.0)) };
        let action = block(cpu as *mut _);

        if cpu.bus_mut().consume_watched_write() {
            self.flush_cache();
        }

        match action {
            PIPELINE_FLUSH => CpuAction::PipelineFlush,
            access => CpuAction::Advance(access as u8),
        }
    }

    pub fn flush_cache(&mut self) {
        self.assembler = Assembler::<Aarch64Relocation>::new().expect("failed to allocate JIT executable memory");
        self.executor = self.assembler.reader();
        self.buffer_start = None;
        self.blocks.clear();
    }
}

impl Default for JitCompiler {
    fn default() -> Self {
        Self::new().expect("failed to allocate JIT executable memory")
    }
}

impl<I: MemoryInterface + JitInterface> ExecutionStrategy<I> for JitCompiler {
    fn cycle(&mut self, cpu: &mut Arm7tdmiCpu<I>) {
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

                let address = pc.wrapping_sub(8);
                let offset = *self.blocks.entry((address, cpu_state)).or_insert_with(|| {
                    let offset = compile_arm_block::<I>(&mut self.assembler, cpu, address, encoding);
                    self.buffer_start = Some(self.executor.lock().ptr(AssemblyOffset(0)));
                    offset
                });

                match self.run(cpu, offset) {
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

                let address = pc.wrapping_sub(4);
                let offset = *self.blocks.entry((address, cpu_state)).or_insert_with(|| {
                    let offset = compile_thumb_block(&mut self.assembler, cpu, address, encoding);
                    self.buffer_start = Some(self.executor.lock().ptr(AssemblyOffset(0)));
                    offset
                });

                match self.run(cpu, offset) {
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
