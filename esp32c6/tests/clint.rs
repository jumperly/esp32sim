//! Jumperly patch J70: the machine software interrupt of the core local interrupts (CLINT).
//! ESP32-C6 TRM v1.2: 1.7.3 (MSIP raises it, `mie.MSIE` lets it through), 1.6.2 (the threshold
//! does not mask it), 1.7.1 (ID 3; a pending external interrupt comes first), Register 1.25
//! (bit 0, R/W, reset 0). esp-rtos switches its threads with it (esp-hal 1.3.0
//! src/interrupt/__rtos_implementation.rs, `context_switch_source = "clint"`).
use emu_core::{Bus, Core};
use esp32c6::{bus::SRAM_LOW, periph::src, Machine};

const MSIP: u32 = 0x2000_1800;
const THRESHOLD: u32 = 0x2000_1090;
const FROM_CPU0: u32 = 0x600c_5090;
const LINE: u32 = 5;

const REQUEST: u32 = SRAM_LOW;
const UNMASK: u32 = SRAM_LOW + 0x10;
const SLEEP: u32 = SRAM_LOW + 0x20;
const SPIN: u32 = SRAM_LOW + 0x30;
const VECTORS: u32 = SRAM_LOW + 0x100;
const LOCAL: u32 = SRAM_LOW + 0x200;
const EXTERNAL: u32 = SRAM_LOW + 0x240;
/// Registers: what the handlers and the programs leave behind.
const LOCAL_CAUSE: usize = 8;
const WENT_ON: usize = 9;
const LOCALS: usize = 18;
const LOCAL_MEPC: usize = 19;
const EXTERNAL_CAUSE: usize = 20;
/// 1 + the local interrupts taken before the external one.
const EXTERNAL_TURN: usize = 22;
const MSIE: u32 = 1 << 3;

fn jal(from: u32, to: u32) -> u32 {
    let o = to.wrapping_sub(from);
    0x6f | (o & 0xff000) | ((o >> 11 & 1) << 20) | ((o >> 1 & 0x3ff) << 21) | ((o >> 20 & 1) << 31)
}

fn machine(entry: u32, mie: u32, blocks: bool) -> Machine {
    let mut m = esp32c6::machine([0; 6], 1024);
    let mut put = |at: u32, words: &[u32]| {
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        m.bus.load_bytes(at, &bytes).unwrap();
    };
    put(REQUEST, &[0x0062_a023, 0x0014_8493, 0x0000_006f]);   // sw t1,0(t0); addi s1,s1,1; j .
    put(UNMASK, &[0x3044_6073, 0x0014_8493, 0x0000_006f]);    // csrsi mie,8; addi s1,s1,1; j .
    put(SLEEP, &[0x1050_0073, 0x0014_8493, 0x0000_006f]);     // wfi; addi s1,s1,1; j .
    put(SPIN, &[0x0000_006f]);
    put(VECTORS + 4 * 3, &[jal(VECTORS + 4 * 3, LOCAL)]);
    put(VECTORS + 4 * LINE, &[jal(VECTORS + 4 * LINE, EXTERNAL)]);
    // csrr s0,mcause; csrr s3,mepc; sw zero,0(t0); addi s2,s2,1; mret
    put(LOCAL, &[0x3420_2473, 0x3410_29f3, 0x0002_a023, 0x0019_0913, 0x3020_0073]);
    // csrr s4,mcause; addi s6,s2,1; sw zero,0(t2); mret
    put(EXTERNAL, &[0x3420_2a73, 0x0019_0b13, 0x0003_a023, 0x3020_0073]);
    let cpu = &mut m.cores[0];
    cpu.set_jit(blocks);
    cpu.pc = entry;
    cpu.mtvec = VECTORS | 1;
    cpu.mstatus |= 8;
    cpu.mie = mie;
    (cpu.x[5], cpu.x[6], cpu.x[7]) = (MSIP, 1, FROM_CPU0);
    m.max_cycles = 1024;
    m
}

#[test]
fn a_write_to_msip_interrupts_once_and_the_program_goes_on() {
    for blocks in [true, false] {
        let mut m = machine(REQUEST, MSIE, blocks);
        m.run(256);
        let x = &m.cores[0].x;
        assert_eq!((x[LOCALS], x[LOCAL_CAUSE], x[LOCAL_MEPC]), (1, 0x8000_0003, REQUEST + 4), "blocks {blocks}");
        assert_eq!(x[WENT_ON], 1);
        assert_eq!(m.bus.read32(MSIP), Ok(0));
    }
}

#[test]
fn it_waits_for_its_bit_in_mie() {
    for blocks in [true, false] {
        let mut m = machine(SPIN, !MSIE, blocks);
        m.bus.write32(MSIP, 1).unwrap();
        m.run(256);
        assert_eq!((m.cores[0].x[LOCALS], m.bus.read32(MSIP)), (0, Ok(1)), "blocks {blocks}");
        m.cores[0].pc = UNMASK;
        m.max_cycles += 1024;
        m.run(256);
        let x = &m.cores[0].x;
        assert_eq!((x[LOCALS], x[LOCAL_MEPC], x[WENT_ON]), (1, UNMASK + 4, 1), "blocks {blocks}");
    }
}

/// The privileged ISA's WFI resumes for an interrupt enabled in `mie`, taken or not.
#[test]
fn only_an_enabled_one_ends_a_wfi() {
    for (mie, woken) in [(MSIE, 1), (!MSIE, 0)] {
        let mut m = machine(SLEEP, mie, true);
        m.cores[0].mstatus &= !8;
        m.bus.write32(MSIP, 1).unwrap();
        m.run(256);
        assert_eq!((m.cores[0].x[WENT_ON], m.cores[0].x[LOCALS]), (woken, 0), "mie {mie:#x}");
        assert_eq!(m.cores[0].waiting, woken == 0);
    }
}

#[test]
fn a_pending_external_interrupt_comes_first() {
    for (threshold, external) in [(0, 1), (2, 0)] {
        let mut m = machine(SPIN, u32::MAX, true);
        m.bus.periph.intmtx.map[src::FROM_CPU0] = LINE;
        m.bus.periph.intc.lines.enable = 1 << LINE;
        m.bus.periph.intc.lines.pri[LINE as usize] = 1;
        m.bus.write32(THRESHOLD, threshold).unwrap();
        m.bus.write32(MSIP, 1).unwrap();
        m.bus.write32(FROM_CPU0, 1).unwrap();
        m.run(256);
        let x = &m.cores[0].x;
        assert_eq!(x[LOCALS], 1, "the threshold {threshold} masks external lines alone");
        assert_eq!(x[EXTERNAL_TURN], external);
        if external == 1 { assert_eq!(x[EXTERNAL_CAUSE], 0x8000_0000 | LINE); }
    }
}

#[test]
fn msip_is_one_bit() {
    let mut m = machine(SPIN, 0, true);
    assert_eq!(m.bus.read32(MSIP), Ok(0));
    m.bus.write32(MSIP, u32::MAX).unwrap();
    assert_eq!(m.bus.read32(MSIP), Ok(1));
    m.bus.write32(MSIP, !1).unwrap();
    assert_eq!(m.bus.read32(MSIP), Ok(0));
}
