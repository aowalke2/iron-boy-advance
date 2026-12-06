use ironboyadvance_arm7tdmi::{Exception, cpu::Arm7tdmiCpu, memory::MemoryInterface};
use ironboyadvance_common::memory::AccessPattern;

use crate::PIPELINE_FLUSH;

pub unsafe extern "C" fn undefined_exception<I: MemoryInterface>(cpu: *mut Arm7tdmiCpu<I>) {
    let cpu = unsafe { &mut *cpu };
    cpu.exception(Exception::Undefined);
}

pub unsafe extern "C" fn software_interrupt<I: MemoryInterface>(cpu: *mut Arm7tdmiCpu<I>, function: u32) -> u32 {
    let cpu = unsafe { &mut *cpu };
    match !cpu.bios_loaded() && cpu.bios_call(function) {
        true => (AccessPattern::Instruction | AccessPattern::Sequential) as u32,
        false => {
            cpu.exception(Exception::SoftwareInterrupt);
            PIPELINE_FLUSH
        }
    }
}
