use getset::Getters;
use ironboyadvance_common::memory::{AccessKind, AccessWidth};

use crate::{
    CpuState,
    cpu::{CpuSnapshot, PC},
};

#[derive(Debug, Copy, Clone, PartialEq, Eq, Getters)]
#[getset(get = "pub")]
pub struct MemoryAccess {
    kind: AccessKind,
    address: u32,
    value: u32,
    width: AccessWidth,
    access_pattern: u8,
}

impl MemoryAccess {
    pub fn read(address: u32, value: u32, width: AccessWidth, access_pattern: u8) -> Self {
        Self {
            kind: AccessKind::Read,
            address,
            value,
            width,
            access_pattern,
        }
    }

    pub fn write(address: u32, value: u32, width: AccessWidth, access_pattern: u8) -> Self {
        Self {
            kind: AccessKind::Write,
            address,
            value,
            width,
            access_pattern,
        }
    }

    pub fn idle(previous: MemoryAccess) -> Self {
        Self {
            kind: AccessKind::Idle,
            ..previous
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Getters)]
#[getset(get = "pub")]
pub struct TraceLine {
    cpu_snapshot: CpuSnapshot,
    encoding: u32,
    halted: bool,
    timestamp: usize,
    accesses: Vec<MemoryAccess>,
}

pub struct Tracer {
    lines: Vec<TraceLine>,
}

impl Tracer {
    pub fn new() -> Self {
        Self { lines: Vec::new() }
    }

    pub fn record(&mut self, cpu_snapshot: CpuSnapshot, cpu_state: CpuState, encoding: u32, halted: bool, timestamp: usize) {
        let width = match cpu_state {
            CpuState::Arm => AccessWidth::Word,
            CpuState::Thumb => AccessWidth::HalfWord,
        };

        self.lines.push(TraceLine {
            cpu_snapshot,
            encoding,
            halted,
            timestamp,
            accesses: vec![MemoryAccess::read(
                cpu_snapshot.general_registers()[PC],
                cpu_snapshot.pipeline()[1],
                width,
                *cpu_snapshot.next_access_pattern(),
            )],
        });
    }

    pub fn append_memory_access(&mut self, access: MemoryAccess) {
        if let Some(line) = self.lines.last_mut() {
            line.accesses.push(access);
        }
    }

    pub fn append_idle_cycle(&mut self) {
        if let Some(line) = self.lines.last_mut() {
            let previous = *line.accesses.last().expect("Trace line always starts with an access");
            line.accesses.push(MemoryAccess::idle(previous));
        }
    }

    pub fn take_lines(&mut self) -> Vec<TraceLine> {
        std::mem::take(&mut self.lines)
    }
}

impl Default for Tracer {
    fn default() -> Self {
        Self::new()
    }
}
