// Jumperly patch J58: the scheduler around a pin change the host watches (`SocBus::round_cut`): the
// round, and with it the slice, ends right after the instruction that made it, so the circuit
// answers before the program's next one; the edge carries that instruction's cycle; and no core
// gains or loses time by it. Each chip's `tests/pin_answer.rs` defines `chip` and includes this file.
use emu_core::Bus;
use esp_soc::{Observer, Soc, SocBus, Stop, Wants};

const OUT_W1TS: u32 = 0x8;
const OUT_W1TC: u32 = 0xc;
const ENABLE_W1TS: u32 = 0x24;
/// The pin the program drives, and the one a wire of the circuit ties to it.
const DRIVEN: u8 = 4;
const WIRED: u8 = 5;

/// How the machine runs the cores: the paths of `Machine::run` a pin change can end a round on.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Way {
    /// one scheduling round at a time, whole blocks
    Rounds,
    /// virtual quanta and batched rounds, where the bus can defer (`ESP32SIM_VQ_NATIVE`)
    Batches,
    /// instruction by instruction, for an observer
    Steps,
    /// `set_approximate_jit_timing` with this many cycles per instruction
    Priced(u32),
}

/// An observer that sees every instruction and does nothing.
struct Every;
impl<S: Soc> Observer<S> for Every {
    fn name(&self) -> &'static str { "every" }
    fn wants(&self) -> Wants { Wants::INSN }
}

/// Every way, both quanta, each core driving the pin, the other one asleep or busy, and the instructions
/// between two edges: 61 and 253 more make exactly one quantum of them, 300 more than that.
fn cases() -> Vec<(Way, u64, usize, bool, usize)> {
    let mut all = Vec::new();
    for way in [Way::Rounds, Way::Batches, Way::Steps, Way::Priced(1), Way::Priced(2)] {
        for quantum in [64, 256] {
            for core in 0..chip::Chip::CORES {
                for peer_busy in [false, true] {
                    if peer_busy && chip::Chip::CORES == 1 { continue; }
                    for pause in [0, 61, 253, 300] { all.push((way, quantum, core, peer_busy, pause)); }
                }
            }
        }
    }
    all
}

/// The machine with `core` at the start of `chip::program`, the driven pin an output, both watched.
fn machine(way: Way, quantum: u64, core: usize, peer_busy: bool, pause: usize) -> chip::Machine {
    let mut m = chip::machine();
    m.console.capture = true;
    if let Way::Priced(cpi) = way { m.set_approximate_jit_timing(cpi, quantum as u32).unwrap(); }
    chip::start(&mut m, core, peer_busy, pause);
    m.quantum = quantum;
    if way == Way::Batches {
        // a deferral on the host is only sound with the interpreter
        for c in &mut m.cores { emu_core::Core::set_jit(c, false); }
        (m.vq_max, m.bb_max) = (1024, 128);
    } else { (m.vq_max, m.bb_max) = (1, 1); }
    if way == Way::Steps { m.add_observer(Box::new(Every)); }
    m.bus.write32(chip::GPIO + ENABLE_W1TS, 1 << DRIVEN).unwrap();
    m.bus.pin_watch = Some(chip::PinWatch::new(&m.bus.periph, 1 << DRIVEN | 1 << WIRED));
    m.bus.gpio_set_input(WIRED, false);
    m
}

/// What the host does after a slice: take the edges, move the wired pin with the driven one.
fn answer(m: &mut chip::Machine, edges: &mut Vec<(u64, bool)>) {
    for (cycle, pin, s) in std::mem::take(&mut m.bus.pin_watch.as_mut().unwrap().events) {
        assert_eq!(pin, DRIVEN);
        let level = s & chip::state::OUT != 0;
        edges.push((cycle, level));
        m.bus.gpio_set_input(WIRED, level);
    }
}

/// How far each core's own clock is from the machine's, both counted from the start.
fn leads(m: &chip::Machine, from: &(u64, Vec<u64>)) -> Vec<i64> {
    let spent = m.bus.cycles() - from.0;
    from.1.iter().enumerate().map(|(i, at)| chip::clock(m, i).wrapping_sub(*at) as u32 as i64 - spent as i64).collect()
}

#[test]
fn the_circuit_answers_a_pin_change_before_the_next_instruction() {
    for (way, quantum, core, peer_busy, pause) in cases() {
        let label = format!("{way:?}, quantum {quantum}, core {core}, the other busy: {peer_busy}, pause {pause}");
        let mut m = machine(way, quantum, core, peer_busy, pause);
        let from = (m.bus.cycles(), (0..chip::Chip::CORES).map(|i| chip::clock(&m, i)).collect::<Vec<_>>());
        let steps = m.run_steps();
        let cpi = if let Way::Priced(n) = way { u64::from(n) } else { 1 };
        let mut edges = Vec::new();
        while edges.len() < 80 {
            assert!(matches!(m.run(u64::MAX), Stop::Halted), "{label}");
            answer(&mut m, &mut edges);
            let leads = leads(&m, &from);
            assert_eq!(leads[core], 0, "{label}: the slice ends at the program's own time");
            for lead in leads { assert!((0..(quantum * cpi) as i64).contains(&lead), "{label}: a core is {lead} cycles off"); }
        }
        // the program: high, read, keep, the pause, low, read, keep, the pause, next, back
        let pause = pause as u64;
        let round = 8 + 2 * pause;
        let want: Vec<_> = (0..40).flat_map(|i| [(from.0 + (round * i + 1) * cpi, true), (from.0 + (round * i + 4 + pause) * cpi, false)]).collect();
        assert_eq!(edges, want, "{label}: every edge at its own instruction");
        let read: Vec<bool> = (0..78).map(|i| m.bus.read32(chip::DATA + 4 * i).unwrap() & 1 << WIRED != 0).collect();
        let want: Vec<bool> = (0..78).map(|i| i % 2 == 0).collect();
        assert_eq!(read, want, "{label}: a read sees the level the program has just written");
        // asleep, the cores meet at the machine's time again
        for i in 0..chip::Chip::CORES { chip::sleep(&mut m, i); }
        m.max_cycles = m.bus.cycles() + 4 * quantum * cpi;
        assert!(matches!(m.run(u64::MAX), Stop::Halted), "{label}");
        assert_eq!(m.bus.cycles(), m.max_cycles, "{label}");
        assert_eq!(leads(&m, &from), vec![0; chip::Chip::CORES], "{label}: no time is lost or won");
        if cpi == 1 { assert_eq!(m.run_steps() - steps, m.bus.cycles() - from.0, "{label}: nor a scheduling step"); }
        // on the S3 with ESP32SIM_VQ_NATIVE: long pauses do run in virtual quanta and batches
        if way == Way::Batches && pause == 300 && m.bus.can_defer() {
            assert!(if peer_busy { m.bb_stats[2] } else { m.vq_stats[2] } > 0, "{label}: {:?} {:?}", m.vq_stats, m.bb_stats);
        }
    }
}

/// Two programs at once, one per core, on the same two pins of their own.
#[test]
fn both_cores_may_drive_pins() {
    if chip::Chip::CORES < 2 { return; }
    for way in [Way::Rounds, Way::Batches, Way::Steps, Way::Priced(1)] {
        for quantum in [64, 256] {
            let label = format!("{way:?}, quantum {quantum}");
            let mut m = machine(way, quantum, 0, true, 0);
            // core 1 runs the same program with the pins two higher and its own buffer
            chip::drive(&mut m, 1, DRIVEN + 2, chip::DATA + 0x800);
            m.bus.write32(chip::GPIO + ENABLE_W1TS, 1 << (DRIVEN + 2)).unwrap();
            m.bus.gpio_set_input(WIRED + 2, false);
            m.bus.pin_watch = Some(chip::PinWatch::new(&m.bus.periph, 0xf << DRIVEN));
            let from = (m.bus.cycles(), (0..2).map(|i| chip::clock(&m, i)).collect::<Vec<_>>());
            let mut count = [0; 2];
            while count.iter().any(|&n| n < 80) {
                assert!(matches!(m.run(u64::MAX), Stop::Halted), "{label}");
                for (_, pin, s) in std::mem::take(&mut m.bus.pin_watch.as_mut().unwrap().events) {
                    count[usize::from(pin - DRIVEN) / 2] += 1;
                    m.bus.gpio_set_input(pin + 1, s & chip::state::OUT != 0);
                }
                for lead in leads(&m, &from) { assert!((0..quantum as i64).contains(&lead), "{label}: a core is {lead} cycles off"); }
            }
            for (core, at) in [(0u8, chip::DATA), (1, chip::DATA + 0x800)] {
                let bit = 1 << (WIRED + 2 * core);
                let read: Vec<bool> = (0..78).map(|i| m.bus.read32(at + 4 * i).unwrap() & bit != 0).collect();
                assert_eq!(read, (0..78).map(|i| i % 2 == 0).collect::<Vec<_>>(), "{label}: core {core} reads what it wrote");
            }
        }
    }
}

/// A core asleep takes its own timer's interrupt at the same time whether the other one's pin changes cut
/// its rounds or nobody watches the pins.
#[test]
fn a_sleeping_core_wakes_on_its_own_timer_in_time() {
    if chip::Chip::CORES < 2 { return; }
    for way in [Way::Rounds, Way::Batches, Way::Steps, Way::Priced(1)] {
        for after in [1, 63, 64, 65, 500, 1000, 1001, 5000] {
            for pause in [0, 61, 300] {
                let mut arrived = Vec::new();
                for watched in [false, true] {
                    let mut m = machine(way, 64, 1, false, pause);
                    if !watched { m.bus.pin_watch = None; }
                    let armed = chip::arm_timer(&mut m, 0, after);
                    m.max_cycles = m.bus.cycles() + 8000;
                    while m.bus.cycles() < m.max_cycles { assert!(matches!(m.run(u64::MAX), Stop::Halted)); }
                    arrived.push(chip::timer_taken(&m, 0).wrapping_sub(armed));
                }
                assert_eq!(arrived[0], arrived[1], "{way:?}, {after} cycles, pause {pause}");
                assert!((after..after + 20).contains(&arrived[0]), "{way:?}, {after} cycles, pause {pause}: {arrived:?}");
            }
        }
    }
}

/// Only a change that an instruction of a round makes on a watched pin ends the round.
#[test]
fn a_round_is_cut_by_its_own_watched_pin_change_only() {
    let mut m = chip::machine();
    let b = &mut m.bus;
    b.pin_watch = Some(chip::PinWatch::new(&b.periph, 1 << DRIVEN));
    b.write32(chip::GPIO + ENABLE_W1TS, 1 << DRIVEN).unwrap();
    assert!(!b.round_cut(), "outside a round");
    b.tick(100);
    chip::Chip::select_core(b, 0);
    b.irq_dirty = false;
    b.write32(chip::GPIO + OUT_W1TC, 1 << DRIVEN).unwrap();
    assert!(!b.round_cut(), "the pin is low already");
    b.write32(chip::GPIO + ENABLE_W1TS, 1 << WIRED).unwrap();
    assert!(!b.round_cut(), "nobody watches this pin");
    b.write32(chip::GPIO + OUT_W1TS, 1 << DRIVEN).unwrap();
    b.irq_dirty = false;
    assert!(b.round_cut() && b.block_break(), "the dispatch and the round end here");
    b.round_cut_taken();
    b.irq_dirty = false;
    assert!(!b.round_cut() && !b.block_break(), "the cores after this one run up to there");
    b.tick(7);
    chip::Chip::select_core(b, 0);
    assert!(!b.round_cut());
    b.write32(chip::GPIO + OUT_W1TC, 1 << DRIVEN).unwrap();
    assert!(b.round_cut());
    b.tick(50);
    assert!(!b.round_cut(), "a round's end clears it, on a path that does not cut rounds too");
    let start = b.pin_watch.as_ref().unwrap().events[0].0;
    let events: Vec<_> = b.pin_watch.as_ref().unwrap().events.iter().map(|e| (e.0 - start, e.2 & (chip::state::OUT | chip::state::ENABLE))).collect();
    let (out, enable) = (chip::state::OUT, chip::state::ENABLE);
    // the cut round's edge at its end, the other one where the round that was not cut started
    assert_eq!(events, [(0, enable), (107, out | enable), (107, enable)]);
}
