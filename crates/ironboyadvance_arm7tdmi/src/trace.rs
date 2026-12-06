use getset::Getters;

use crate::cpu::CpuSnapshot;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Getters)]
#[getset(get = "pub")]
pub struct TraceLine {
    cpu_snapshot: CpuSnapshot,
    encoding: u32,
    halted: bool,
    timestamp: usize,
}

#[derive(Debug, Getters)]
pub struct Tracer {
    #[getset(get = "pub")]
    lines: Vec<TraceLine>,
}

impl Tracer {
    pub fn new() -> Self {
        Self { lines: Vec::new() }
    }

    pub fn record(&mut self, cpu_snapshot: CpuSnapshot, encoding: u32, halted: bool, timestamp: usize) {
        self.lines.push(TraceLine {
            cpu_snapshot,
            encoding,
            halted,
            timestamp,
        });
    }
}

impl Default for Tracer {
    fn default() -> Self {
        Self::new()
    }
}
