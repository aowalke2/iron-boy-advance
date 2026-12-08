use std::collections::{HashMap, VecDeque};
use std::fs;
use std::path::PathBuf;

use rayon::prelude::*;

use ironboyadvance_common::memory::{AccessPattern, AccessWidth, SystemMemoryAccess};

use crate::memory::MemoryInterface;
use crate::{CpuState, ExecutionStrategy, cpu::Arm7tdmiCpu, psr::ProgramStatusRegister};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum TransactionKind {
    InstructionRead = 0,
    GeneralRead,
    Write,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Size {
    Byte = 1,
    HalfWord = 2,
    Word = 4,
}

#[derive(Debug)]
#[allow(unused)]
enum Access {
    Nonsequential = 0b0,
    Sequential = 0b1,
    Code = 0b10,
    Dma = 0b100,
    Lock = 0b1000,
}

#[derive(Debug, Clone, Copy)]
#[allow(unused)]
struct Transaction {
    kind: TransactionKind,
    size: Size,
    addr: u32,
    data: u32,
    cycle: u8,
    access_pattern: u8,
}

#[derive(Debug)]
struct State {
    r: [u32; 16],
    r_fiq: [u32; 7],
    r_svc: [u32; 2],
    r_abt: [u32; 2],
    r_irq: [u32; 2],
    r_und: [u32; 2],
    cpsr: u32,
    spsr: [u32; 5],
    pipeline: [u32; 2],
    access_pattern: u32,
}

#[derive(Debug)]
struct Test {
    initial_state: State,
    final_state: State,
    transactions: VecDeque<Transaction>,
    opcode: u32,
    base_addr: [u32; 1],
}

#[allow(unused)]
#[derive(Default, Clone)]
pub struct TestBus {
    data: HashMap<u32, u8>,
    base_address: u32,
    opcode: u32,
    transactions: VecDeque<Transaction>,
}

impl TestBus {
    fn take_read_transaction(&mut self, address: u32, access_pattern: u8, width: AccessWidth) -> Transaction {
        let kind = match AccessPattern::Instruction.is_set(access_pattern) {
            true => TransactionKind::InstructionRead,
            false => TransactionKind::GeneralRead,
        };
        let transaction = self.transactions.pop_front().unwrap();
        assert_eq!(
            kind, transaction.kind,
            "read transaction kind doesn't match for opcode {:#010x}",
            self.opcode
        );
        let address = match (kind, width) {
            (TransactionKind::InstructionRead, AccessWidth::HalfWord) => address & !1,
            (TransactionKind::InstructionRead, AccessWidth::Word) => address & !3,
            _ => address,
        };
        assert_eq!(
            address, transaction.addr,
            "read address doesn't match for opcode {:#010x}",
            self.opcode
        );
        match width {
            AccessWidth::Byte => assert_eq!(
                transaction.size,
                Size::Byte,
                "read size doesn't match for opcode {:#010x}",
                self.opcode
            ),
            AccessWidth::HalfWord => {
                assert_eq!(
                    transaction.size,
                    Size::HalfWord,
                    "read size doesn't match for opcode {:#010x}",
                    self.opcode
                )
            }
            AccessWidth::Word => assert_eq!(
                transaction.size,
                Size::Word,
                "read size doesn't match for opcode {:#010x}",
                self.opcode
            ),
        }
        assert_eq!(
            access_pattern, transaction.access_pattern,
            "read access pattern doesn't match for opcode {:#010x}",
            self.opcode
        );
        transaction
    }

    fn take_write_transaction(&mut self, address: u32, value: u32, access_pattern: u8, width: AccessWidth) -> Transaction {
        let transaction = self.transactions.pop_front().unwrap();
        assert_eq!(
            TransactionKind::Write,
            transaction.kind,
            "write transaction kind doesn't match for opcode {:#010x}",
            self.opcode
        );
        assert_eq!(
            address, transaction.addr,
            "write address doesn't match for opcode {:#010x}",
            self.opcode
        );
        assert_eq!(
            value, transaction.data,
            "write data doesn't match for opcode {:#010x}",
            self.opcode
        );
        match width {
            AccessWidth::Byte => assert_eq!(
                transaction.size,
                Size::Byte,
                "write size doesn't match for opcode {:#010x}",
                self.opcode
            ),
            AccessWidth::HalfWord => {
                assert_eq!(
                    transaction.size,
                    Size::HalfWord,
                    "write size doesn't match for opcode {:#010x}",
                    self.opcode
                )
            }
            AccessWidth::Word => assert_eq!(
                transaction.size,
                Size::Word,
                "write size doesn't match for opcode {:#010x}",
                self.opcode
            ),
        }
        assert_eq!(
            access_pattern, transaction.access_pattern,
            "write access pattern doesn't match for opcode {:#010x}",
            self.opcode
        );
        transaction
    }
}

impl MemoryInterface for TestBus {
    fn load_8(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.take_read_transaction(address, access_pattern, AccessWidth::Byte).data
    }

    fn load_16(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.take_read_transaction(address, access_pattern, AccessWidth::HalfWord)
            .data
    }

    fn load_32(&mut self, address: u32, access_pattern: u8) -> u32 {
        self.take_read_transaction(address, access_pattern, AccessWidth::Word).data
    }

    fn store_8(&mut self, address: u32, value: u8, access_pattern: u8) {
        self.take_write_transaction(address, value as u32, access_pattern, AccessWidth::Byte);
    }

    fn store_16(&mut self, address: u32, value: u16, access_pattern: u8) {
        self.take_write_transaction(address, value as u32, access_pattern, AccessWidth::HalfWord);
    }

    fn store_32(&mut self, address: u32, value: u32, access_pattern: u8) {
        self.take_write_transaction(address, value, access_pattern, AccessWidth::Word);
    }

    fn idle_cycle(&mut self) {}

    fn halted(&self) -> bool {
        false
    }

    fn elapsed_cycles(&self) -> usize {
        0
    }
}

impl SystemMemoryAccess for TestBus {
    type Address = u32;

    fn read_8(&self, address: u32) -> u8 {
        match self.data.get(&address) {
            Some(value) => *value,
            None => 0,
        }
    }

    fn write_8(&mut self, address: u32, value: u8) {
        self.data.insert(address, value);
    }
}

impl TestBus {
    fn new(base_address: u32, opcode: u32, transactions: VecDeque<Transaction>) -> Self {
        TestBus {
            data: HashMap::new(),
            base_address,
            opcode,
            transactions,
        }
    }
}

fn read_u32(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}

fn parse_state(bytes: &[u8], ptr: usize) -> (State, usize) {
    let full_size = read_u32(bytes, ptr) as usize;
    let base = ptr + 8; // skip full_size(4) + pad(4)
    let v: Vec<u32> = (0..40).map(|i| read_u32(bytes, base + i * 4)).collect();
    let state = State {
        r: v[0..16].try_into().unwrap(),
        r_fiq: v[16..23].try_into().unwrap(),
        r_svc: v[23..25].try_into().unwrap(),
        r_abt: v[25..27].try_into().unwrap(),
        r_irq: v[27..29].try_into().unwrap(),
        r_und: v[29..31].try_into().unwrap(),
        cpsr: v[31],
        spsr: v[32..37].try_into().unwrap(),
        pipeline: v[37..39].try_into().unwrap(),
        access_pattern: v[39],
    };
    (state, full_size)
}

fn parse_transactions(bytes: &[u8], ptr: usize) -> (VecDeque<Transaction>, usize) {
    let full_size = read_u32(bytes, ptr) as usize;
    let num = read_u32(bytes, ptr + 8) as usize;
    let mut base = ptr + 12;
    let mut transactions = VecDeque::with_capacity(num);
    for _ in 0..num {
        let kind = match read_u32(bytes, base) {
            0 => TransactionKind::InstructionRead,
            1 => TransactionKind::GeneralRead,
            _ => TransactionKind::Write,
        };
        let size = match read_u32(bytes, base + 4) {
            1 => Size::Byte,
            2 => Size::HalfWord,
            _ => Size::Word,
        };
        transactions.push_back(Transaction {
            kind,
            size,
            addr: read_u32(bytes, base + 8),
            data: read_u32(bytes, base + 12),
            cycle: read_u32(bytes, base + 16) as u8,
            access_pattern: read_u32(bytes, base + 20) as u8,
        });
        base += 24;
    }
    (transactions, full_size)
}

fn parse_opcodes(bytes: &[u8], ptr: usize) -> (u32, usize) {
    let full_size = read_u32(bytes, ptr) as usize;
    // skip full_size(4) + pad(4) + opcode_raw(4) = offset 12
    let base_addr = read_u32(bytes, ptr + 12);
    (base_addr, full_size)
}

fn parse_bin_file(path: &PathBuf) -> Result<Vec<Test>, String> {
    let bytes = fs::read(path).map_err(|e| format!("Failed to read {:?}: {}", path, e))?;
    if read_u32(&bytes, 0) != 0xD33DBAE0 {
        return Err(format!("Bad magic in {:?}", path));
    }
    let num_tests = read_u32(&bytes, 4) as usize;
    let mut ptr = 8usize;
    let mut tests = Vec::with_capacity(num_tests);
    for _ in 0..num_tests {
        let full_size = read_u32(&bytes, ptr) as usize;
        ptr += 4;
        let (initial_state, size) = parse_state(&bytes, ptr);
        ptr += size;
        let opcode = initial_state.pipeline[0];
        let (final_state, size) = parse_state(&bytes, ptr);
        ptr += size;
        let (transactions, size) = parse_transactions(&bytes, ptr);
        ptr += size;
        let (base_addr, size) = parse_opcodes(&bytes, ptr);
        ptr += size;
        let _ = full_size; // used for documentation; ptr advances via sub-block sizes
        tests.push(Test {
            initial_state,
            final_state,
            transactions,
            opcode,
            base_addr: [base_addr],
        });
    }
    Ok(tests)
}

fn run_test_file<S: ExecutionStrategy<TestBus>>(
    strategy: &mut S,
    file_path: PathBuf,
    block_cache_flush: &impl Fn(&mut S),
) -> Result<(), String> {
    let tests = parse_bin_file(&file_path)?;

    let mut cpu = Arm7tdmiCpu::new(TestBus::default(), true);

    for test in tests {
        let opcode = test.opcode;
        let test_bus = TestBus::new(test.base_addr[0], test.opcode, test.transactions);
        cpu.set_bus(test_bus);

        let initial_state = test.initial_state;
        let final_state = test.final_state;

        cpu.set_general_registers(initial_state.r);
        cpu.set_banked_registers_fiq(initial_state.r_fiq);
        cpu.set_banked_registers_svc(initial_state.r_svc);
        cpu.set_banked_registers_abt(initial_state.r_abt);
        cpu.set_banked_registers_irq(initial_state.r_irq);
        cpu.set_banked_registers_und(initial_state.r_und);
        let initial_cpsr = ProgramStatusRegister::from_bits_with_defaults(initial_state.cpsr);
        let initial_cpu_state = initial_cpsr.state();
        cpu.set_cpsr(initial_cpsr);
        cpu.set_spsrs(initial_state.spsr.map(ProgramStatusRegister::from_bits_with_defaults));
        cpu.set_pipeline(initial_state.pipeline);
        cpu.set_next_access_pattern(initial_state.access_pattern as u8);

        block_cache_flush(strategy);
        strategy.cycle(&mut cpu);

        assert_eq!(
            cpu.general_registers(),
            &final_state.r,
            "general registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.banked_registers_fiq(),
            &final_state.r_fiq,
            "fiq registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.banked_registers_svc(),
            &final_state.r_svc,
            "svc registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.banked_registers_abt(),
            &final_state.r_abt,
            "abt registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.banked_registers_irq(),
            &final_state.r_irq,
            "irq registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.banked_registers_und(),
            &final_state.r_und,
            "und registers don't match for opcode {:#010x}",
            opcode
        );
        assert_eq!(
            cpu.spsrs().map(|x| x.into_bits()),
            final_state
                .spsr
                .map(|x| ProgramStatusRegister::from_bits_with_defaults(x).into_bits()),
            "spsrs don't match for opcode {:#010x}",
            opcode
        );

        let expected = ProgramStatusRegister::from_bits_with_defaults(final_state.cpsr);

        // The booth multiplication sets the carry. data sheet says its set to a meaningless value. Will ignore result
        let is_mutliply = match initial_cpu_state {
            CpuState::Arm => (opcode & 0x0FC000F0) == 0x00000090 || (opcode & 0x0F8000F0) == 0x00800090,
            CpuState::Thumb => (opcode & 0xFFC0) == 0x4340,
        };

        let actual = cpu.cpsr_mut();
        if is_mutliply {
            actual.set_carry(expected.carry());
        }
        assert_eq!(
            expected.into_bits(),
            actual.into_bits(),
            "cpsr doesn't match for opcode {:#010x}",
            opcode
        );

        assert_eq!(
            cpu.pipeline(),
            &final_state.pipeline,
            "pipeline doesn't match for opcode {:#010x}",
            opcode
        );

        assert!(
            cpu.bus().transactions.is_empty(),
            "expected transactions left unused for opcode {:#010x}",
            opcode
        )
    }

    Ok(())
}

pub fn run_single_step_tests<S: ExecutionStrategy<TestBus> + Default + Sync>(block_cache_flush: impl Fn(&mut S) + Sync) {
    let directory_path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../external/arm7tdmi/v1");
    let directory = fs::read_dir(&directory_path).expect("Unable to access directory");
    let file_paths: Vec<PathBuf> = directory
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.path())
        .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("bin"))
        .collect();

    file_paths
        .par_iter()
        .try_for_each(|path| {
            let mut strategy = S::default();
            run_test_file(&mut strategy, path.clone(), &block_cache_flush).map_err(|e| {
                eprintln!("Test failed in file {:?}: {}", path, e);
                e
            })
        })
        .expect("Test failures occurred");
}
