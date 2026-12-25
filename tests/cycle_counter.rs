// The cycle counter an RV32 guest polls keeps the pace of the machine clock under the approximate
// scheduler, on every path that runs the code. Included by the C3 and C6 tests, which name the
// machine (`machine!`) and an address in its RAM (`ENTRY`).
use esp_soc::SocBus as _;

/// Runs `code` from RAM at `cpi` cycles an instruction. `steps` takes the slow path, one
/// instruction at a time, as a run with a debugger or a probe does.
fn paced(code: &[u32], cpi: u32, steps: bool, entry: u32) -> (u64, u64, u64, u32) {
    let mut m = machine!();
    let bytes: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.bus.load_bytes(entry, &bytes).unwrap();
    m.cores[0].pc = entry;
    m.set_approximate_jit_timing(cpi, 256 / cpi).unwrap();
    if steps { m.add_observer(Box::new(esp_soc::observers::Breakpoints { pcs: vec![1] })); }
    assert!(matches!(m.run(3000), esp_soc::Stop::MaxInsns));
    let core = &m.cores[0];
    (core.insn_count, core.cycles(), m.bus.cycles(), core.x[10])
}

/// `pulseIn` of Arduino-ESP32 3.3.12 (cores/esp32/wiring_pulse.c) measures a pulse with
/// `esp_cpu_get_cycle_count`, which reads MPCCR (CSR 0x7e2) on these chips.
#[test]
fn a_polled_cycle_counter_reads_the_machine_clock() {
    // csrr a0, mpccr; addi a1, a1, 1; j .-8
    let poll = [0x7e20_2573, 0x0015_8593, 0xff9f_f06f];
    for steps in [false, true] {
        for cpi in [1, 2, 4] {
            let (insns, counter, clock, polled) = paced(&poll, cpi, steps, ENTRY);
            let label = format!("cpi={cpi} steps={steps}");
            assert_eq!(clock, insns * u64::from(cpi), "machine clock: {label}");
            assert_eq!(counter, clock, "cycle counter: {label}");
            let age = clock - u64::from(polled);
            assert!((1..=3 * u64::from(cpi)).contains(&age), "the last poll is one pass old at most, not {age}: {label}");
        }
    }
}

/// Time a sleeping core skips is in cycles already.
#[test]
fn sleep_is_not_priced_twice() {
    // wfi; j .-4
    let sleep = [0x1050_0073, 0xffdf_f06f];
    for steps in [false, true] {
        for cpi in [1, 4] {
            let (_, counter, clock, _) = paced(&sleep, cpi, steps, ENTRY);
            assert_eq!(counter, clock, "cpi={cpi} steps={steps}");
        }
    }
}
