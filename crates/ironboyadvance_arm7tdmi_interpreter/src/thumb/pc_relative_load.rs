use crate::Execute;
use ironboyadvance_arm7tdmi::{
    CpuAction,
    cpu::{Arm7tdmiCpu, PC},
    memory::MemoryInterface,
    thumb::PcRelativeLoad,
};
use ironboyadvance_common::memory::AccessPattern;

impl Execute for PcRelativeLoad {
    fn execute<I: MemoryInterface>(&self, cpu: &mut Arm7tdmiCpu<I>) -> CpuAction {
        let offset = (self.offset() << 2) as u32;
        let address = (cpu.register(PC) & !0x2).wrapping_add(offset);
        let value = cpu.load_32(address, AccessPattern::NonSequential as u8);
        cpu.set_register(self.rd() as usize, value);
        cpu.idle_cycle();
        CpuAction::Advance(AccessPattern::Instruction | AccessPattern::NonSequential)
    }
}
