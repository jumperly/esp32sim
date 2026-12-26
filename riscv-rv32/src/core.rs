//! `emu_core::Core` for the RV32 cores (C3, C6, P4, S31): one instruction per `step`; `run` runs
//! decoded blocks (`block`, EX265) on a bus that versions its code (`Bus::page_versions`), and
//! otherwise loops `step`, stopping where a block would. The interrupt input is
//! the one line the SoC's interrupt controller has already arbitrated; on a CLIC core (the P4) it
//! also carries the level and the vectoring attribute (`exec::clic_take`).
use crate::bus::Bus;
use crate::exec::Trap;
use crate::state::Cpu;
use emu_core::StepOutcome;

const X: [&str; 32] = ["zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3", "a4", "a5",
                       "a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4", "t5", "t6"];

impl emu_core::Core for Cpu {
    type Irq = Option<u32>;
    fn reset(&mut self) { Cpu::reset(self) }
    fn pc(&self) -> u32 { self.pc }
    fn set_pc(&mut self, pc: u32) { self.pc = pc; }
    fn waiting(&self) -> bool { self.waiting }
    fn insn_count(&self) -> u64 { self.insn_count }
    fn executed(&self) -> u64 { self.insn_count - self.idle_count }   // Jumperly patch J69
    fn set_irq(&mut self, line: Option<u32>) { self.irq = line; }
    /// A CLIC core in CLINT mode takes nothing the SoC presents (`exec::step_outcome`).
    fn irq_pending(&self) -> bool { self.irq.is_some_and(|line| self.clic || !self.local_masked(line)) }   // CLINT mode on a CLIC core delivers too (exec.rs)
    fn irq_bits(irq: &Option<u32>) -> u32 { irq.map_or(0, |l| 1 << (l & 31)) }
    fn advance_cycles(&mut self, cycles: u32) { self.cycle_count += cycles as u64; }
    fn idle_advance(&mut self, cycles: u32) { self.insn_count += cycles as u64; self.idle_count += cycles as u64; self.cycle_count += cycles as u64; }
    /// The price goes into what the guest reads (`Cpu::cycles`); the count so far stays.
    fn set_approximate_cpi(&mut self, cycles: u32) {
        self.cycle_count = self.cycles();
        self.priced_from = self.insn_count - self.idle_count;
        self.approximate_cpi = cycles.max(1);
    }
    fn step_charges_cpi(&self) -> bool { true }
    fn step<B: Bus>(&mut self, bus: &mut B) -> StepOutcome { crate::exec::step_outcome(self, bus) }
    fn set_boundaries(&mut self, bloom: u64) { if bloom != self.boundary_bloom { self.blocks.flush(); } self.boundary_bloom = bloom; }
    fn flush_caches(&mut self) { self.blocks.flush(); }
    /// `--no-jit`: the interpreter alone, the oracle for the blocks.
    fn set_jit(&mut self, on: bool) { self.blocks.on = on; self.blocks.flush(); }
    fn code_cache_stats(&self) -> Option<(u64, u64, u64, usize)> { Some((self.blocks.builds, self.blocks.flushes, self.blocks.compiled(), self.blocks.code_bytes())) }
    /// One instruction at a time, but like a block: stop when the bus reports that an interrupt
    /// line may have moved, so the machine re-derives the core's input before the next instruction,
    /// and at a pc the machine wants to see first (a stub or a probe), so it is exact there too.
    fn run<B: Bus>(&mut self, bus: &mut B, budget: u32) -> (u32, Option<Trap>) {
        if self.blocks.on && !bus.page_versions().is_empty() { return crate::block::run(self, bus, budget); }
        for i in 0..budget {
            if let Err(t) = crate::exec::step(self, bus) { return (i + 1, Some(t)); }
            if bus.block_break() || (self.boundary_bloom != 0 && self.boundary_bloom & emu_core::core::pc_bit(self.pc) != 0) { return (i + 1, None); }
        }
        (budget, None)
    }
    fn regs(&self, out: &mut Vec<(&'static str, u32)>) { for (&name, &value) in X[1..].iter().zip(&self.x[1..]) { out.push((name, value)); } out.push(("mstatus", self.mstatus)); }
    fn arg<B: emu_core::Bus>(&self, _bus: &mut B, n: usize) -> u32 { self.x[10 + n] }
    fn return_from_stub<B: emu_core::Bus>(&mut self, _bus: &mut B, v: u32) { self.x[10] = v; self.pc = self.x[1]; self.insn_count += 1; self.retired_count += 1; self.cycle_count += 1; }
    fn disasm(&self, pc: u32, bytes: [u8; 4]) -> String { crate::disasm::format_for(self.misa, &crate::decode::decode_for(self.isa(), pc, bytes)).replace('\t', " ") }
    fn insn_len(bytes: [u8; 4]) -> u32 { crate::decode::decode(0, bytes).len as u32 }
    const TRACE_WIDTH: usize = 28;
    fn trace_regs(&self) -> String { format!("ra={:08x} sp={:08x} a0={:08x} a1={:08x}", self.x[1], self.x[2], self.x[10], self.x[11]) }
    fn regtrace_line(&self, pc: u32) -> String {
        let mut s = format!("{:08x}", pc);
        for value in &self.x[1..] { s += &format!(" {:08x}", value); }
        s += &format!(" {:08x}", self.mstatus);
        s
    }
    fn dump(&self, core: usize, sym: &dyn Fn(u32) -> String) -> String {
        format!("core{}: pc={:#010x} {}  mtvec={:#010x} mcause={:#010x} mepc={:#010x} mstatus={:#010x} insns={}\n", core, self.pc, sym(self.pc), self.mtvec, self.mcause, self.mepc, self.mstatus, self.insn_count)
    }
    fn has_trap_handler(&self) -> bool { self.mtvec != 0 }
    fn probe_args<B: emu_core::Bus>(&self, _bus: &mut B) -> String { format!("a0={:#x} a1={:#x} a2={:#x}", self.x[10], self.x[11], self.x[12]) }
    fn return_address<B: emu_core::Bus>(&self, _bus: &mut B) -> u32 { self.x[1] }
}

#[cfg(test)]
mod tests {
    use emu_core::{CacheOperation, ControlEventKind, Core, FlatRam, StepKind, Trap};
    use crate::state::{csr, mstatus};
    /// `addi x1, x0, 5; j .` through the trait.
    #[test]
    fn core_runs_steps() {
        let mut ram = FlatRam::new(0x4038_0000, 64);
        ram.mem[..8].copy_from_slice(&[0x93, 0x00, 0x50, 0x00, 0x6f, 0x00, 0x00, 0x00]);   // addi ra,zero,5 ; j 0
        let mut cpu = crate::Cpu::new(); cpu.pc = 0x4038_0000;
        let (used, trap) = cpu.run(&mut ram, 4);
        assert_eq!((used, trap), (4, None)); assert_eq!(cpu.x[1], 5); assert_eq!(Core::pc(&cpu), 0x4038_0004);
        let mut r = Vec::new(); cpu.regs(&mut r); assert_eq!(r[0], ("ra", 5));
    }

    #[test]
    fn step_facts_keep_compressed_and_full_fetch_windows() {
        let base = 0x4038_0000;
        let mut ram = FlatRam::new(base, 64);
        ram.mem[..4].copy_from_slice(&[0x21, 0x43, 0xaa, 0xbb]); // c.li t1, 8
        let mut cpu = crate::Cpu::new(); cpu.pc = base;
        let compressed = cpu.step(&mut ram);
        assert_eq!((compressed.pc, compressed.next_pc, compressed.bytes, compressed.length, compressed.kind),
            (base, base + 2, Some([0x21, 0x43, 0xaa, 0xbb]), 2, StepKind::Retired));

        let mut ram = FlatRam::new(base, 64);
        ram.mem[..4].copy_from_slice(&[0xb7, 0x02, 0x38, 0x40]); // lui t0, 0x40380
        let mut cpu = crate::Cpu::new(); cpu.pc = base;
        let full = cpu.step(&mut ram);
        assert_eq!((full.bytes, full.length, full.kind), (Some([0xb7, 0x02, 0x38, 0x40]), 4, StepKind::Retired));
    }

    #[test]
    fn step_facts_distinguish_interrupts_and_trapping_instructions() {
        let base = 0x4038_0000;
        let mut ram = FlatRam::new(base, 64);
        ram.mem[..4].copy_from_slice(&[0x73, 0, 0, 0]); // ecall
        let mut cpu = crate::Cpu::new(); cpu.pc = base; cpu.mtvec = base + 0x20;
        cpu.mstatus |= mstatus::MIE; cpu.irq = Some(3);
        let interrupt = cpu.step(&mut ram);
        assert_eq!(interrupt.bytes, None);
        assert_eq!(interrupt.kind, StepKind::TrapBefore(Trap::Interrupt(3)));
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (1, 0, 1));

        cpu.pc = base; cpu.irq = None;
        let ecall = cpu.step(&mut ram);
        assert_eq!((ecall.bytes, ecall.length), (Some([0x73, 0, 0, 0]), 4));
        assert_eq!(ecall.kind, StepKind::TrapDuring(Trap::Exception(11)));
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (2, 0, 2));
    }

    #[test]
    fn timing_only_advance_separates_cycles_from_retirement() {
        let base = 0x4038_0000;
        let mut ram = FlatRam::new(base, 64);
        ram.mem[..8].copy_from_slice(&[0x93, 0x00, 0x50, 0x00, 0x73, 0, 0, 0]); // addi ra,zero,5; ecall
        let mut cpu = crate::Cpu::new(); cpu.pc = base; cpu.mtvec = base + 0x20;
        assert_eq!(cpu.step(&mut ram).kind, StepKind::Retired);
        cpu.advance_cycles(9);
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (1, 1, 10));
        let instret = cpu.read_csr(csr::MINSTRET); let cycles = cpu.read_csr(csr::MCYCLE);
        assert_eq!((instret, cycles), (1, 10));
        cpu.idle_advance(4);
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (5, 1, 14));
        assert!(matches!(cpu.step(&mut ram).kind, StepKind::TrapDuring(Trap::Exception(11))));
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (6, 1, 15));
        let instret = cpu.read_csr(csr::MINSTRET); let cycles = cpu.read_csr(csr::MCYCLE);
        assert_eq!((instret, cycles), (1, 15));
    }

    /// A loop that polls the cycle counter reads the time of its own instructions at the
    /// approximate CPI, whether it is stepped or runs as a block, across idle time and a reset.
    #[test]
    fn approximate_cpi_prices_the_guest_cycle_counter() {
        let base = 0x4038_0000;
        // csrr a0, mpccr; addi a1, a1, 1; j .-8
        let code: [u32; 3] = [0x7e20_2573, 0x0015_8593, 0xff9f_f06f];
        for blocks in [false, true] {
            let mut ram = FlatRam::new(base, 64);
            for (k, w) in code.iter().enumerate() { ram.mem[k * 4..k * 4 + 4].copy_from_slice(&w.to_le_bytes()); }
            let mut cpu = crate::Cpu::new(); cpu.pc = base;
            cpu.set_jit(blocks);
            let (used, trap) = cpu.run(&mut ram, 9);
            assert_eq!((used, trap, cpu.x[10]), (9, None, 7), "one cycle an instruction, blocks={blocks}");
            cpu.set_approximate_cpi(4);
            assert_eq!(cpu.cycles(), 9, "the change of the price moves nothing");
            let (used, _) = cpu.run(&mut ram, 9);
            // the poll of the third pass is the seventh of these nine instructions
            assert_eq!((used, cpu.x[10]), (9, 9 + 7 * 4), "blocks={blocks}");
            assert_eq!((cpu.cycles(), cpu.insn_count), (9 + 36, 18));
            cpu.idle_advance(100);
            assert_eq!(cpu.cycles(), 145, "idle time is in cycles already");
            cpu.reset(); cpu.pc = base;
            assert_eq!(cpu.read_csr(csr::MCYCLE), 0);
            cpu.run(&mut ram, 3);
            assert_eq!(cpu.read_csr(csr::MCYCLE), 12, "a reset keeps the price");
        }
    }

    #[test]
    fn fence_i_is_an_explicit_cache_control_event() {
        let base = 0x4038_0000;
        let mut ram = FlatRam::new(base, 64);
        ram.mem[..4].copy_from_slice(&[0x0f, 0x10, 0, 0]);
        let mut cpu = crate::Cpu::new(); cpu.pc = base;
        let event = cpu.step(&mut ram).control.unwrap();
        assert_eq!(event.kind, ControlEventKind::Cache(CacheOperation::FenceInstruction));
        assert_eq!(event.address, 0);
    }

    #[test]
    fn stub_return_preserves_guest_counter_accounting() {
        let mut ram = FlatRam::new(0x4038_0000, 64);
        let mut cpu = crate::Cpu::new();
        cpu.x[1] = 0x4038_0100;
        cpu.return_from_stub(&mut ram, 7);
        assert_eq!((cpu.pc, cpu.x[10]), (0x4038_0100, 7));
        assert_eq!((cpu.insn_count, cpu.retired_count, cpu.cycle_count), (1, 1, 1));
        let instret = cpu.read_csr(csr::MINSTRET); let cycles = cpu.read_csr(csr::MCYCLE);
        assert_eq!((instret, cycles), (1, 1));
    }

    #[test]
    fn counter_writes_wrap_without_debug_overflow() {
        let mut cpu = crate::Cpu::new();
        cpu.write_csr(csr::MCYCLE, 0xffff_fff0);
        cpu.write_csr(csr::MCYCLEH, 0x8000_0000);
        assert_eq!(cpu.read_csr(csr::MCYCLE), 0xffff_fff0);
        assert_eq!(cpu.read_csr(csr::MCYCLEH), 0x8000_0000);
        cpu.write_csr(csr::MINSTRET, 0xffff_ffe0);
        cpu.write_csr(csr::MINSTRETH, 0x9000_0000);
        assert_eq!(cpu.read_csr(csr::MINSTRET), 0xffff_ffe0);
        assert_eq!(cpu.read_csr(csr::MINSTRETH), 0x9000_0000);
    }
}
