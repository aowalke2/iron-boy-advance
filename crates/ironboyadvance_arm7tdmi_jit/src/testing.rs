use ironboyadvance_arm7tdmi::testing::TestBus;

use crate::JitInterface;

impl JitInterface for TestBus {
    fn peek_16(&mut self, _address: u32) -> Option<u32> {
        None
    }

    fn peek_32(&mut self, _address: u32) -> Option<u32> {
        None
    }

    fn watch_memory_range(&mut self, _address: u32, _length: u32) {}

    fn take_overwritten_addresses(&mut self) -> Vec<u32> {
        vec![]
    }

    fn block_exit_pending(&mut self, _irq_enabled: bool) -> bool {
        false
    }

    fn unmirrored_address(&self, address: u32) -> u32 {
        address
    }
}
