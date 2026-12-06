use ironboyadvance_arm7tdmi::{cpu::Arm7tdmiCpu, memory::MemoryInterface};

pub unsafe extern "C" fn record_trace_line<I: MemoryInterface>(cpu: *mut Arm7tdmiCpu<I>, encoding: u32) {
    let cpu = unsafe { &mut *cpu };
    cpu.record_trace_line(encoding);
}
