// Jumperly patch J69: the time with the radio's power on and in deep sleep (`esp_soc::power::PowerUse`),
// and the pads of a chip that sleeps or holds them (`esp_soc::power::Pad`). Each chip's
// `tests/power_use.rs` defines `chip` and includes this file.
use emu_core::Bus;
use esp_soc::{SocBus, Stop};

/// The write-1 registers of the GPIO block, for the pads 0..31 and 32..63.
const OUT_W1TS: [u32; 2] = [0x8, 0x14];
const OUT_W1TC: [u32; 2] = [0xc, 0x18];
const ENABLE_W1TS: [u32; 2] = [0x24, 0x30];
/// The drive of a pad: high, low, let go of.
const HIGH: u32 = chip::state::OUT | chip::state::ENABLE;
const LOW: u32 = chip::state::ENABLE;
const OFF: u32 = 0;
const PADS: [u8; 2] = [chip::RTC_PAD, chip::DIGITAL_PAD];

/// The cycles with the radio on and asleep so far.
fn used(m: &chip::Machine) -> (u64, u64) { m.bus.power.so_far(m.bus.cycles()) }

/// Run for `cycles` and a bit more: how many passed.
fn run(m: &mut chip::Machine, cycles: u64) -> u64 {
    let from = m.bus.cycles();
    while m.bus.cycles() < from + cycles { assert!(matches!(m.run(1000), Stop::MaxInsns)); }
    m.bus.cycles() - from
}

/// The share of the next `cycles` core 0 works, by the CPU's clock.
fn working(m: &mut chip::Machine, cycles: u64) -> f64 {
    let from = m.core_work(0);
    let us = run(m, cycles) as f64 / chip::BUS_MHZ;
    (m.core_work(0) - from) as f64 / (us * f64::from(chip::cpu_mhz(m)))
}

/// Sleep on, and boot after the wake.
fn wake(m: &mut chip::Machine) {
    for _ in 0..1000 {
        if matches!(m.run(10_000), Stop::SwReset) { m.reboot(); return; }
    }
    panic!("the timer never woke the chip");
}

fn gpio(m: &mut chip::Machine, reg: [u32; 2], pad: u8) {
    m.bus.write32(chip::GPIO + reg[usize::from(pad / 32)], 1 << (pad % 32)).unwrap();
}

/// A machine whose program drives both pads high, with the changes from here on watched.
fn driving() -> chip::Machine {
    let mut m = chip::machine();
    for pad in PADS {
        gpio(&mut m, OUT_W1TS, pad);
        gpio(&mut m, ENABLE_W1TS, pad);
    }
    m.bus.pin_watch = Some(chip::PinWatch::new(&m.bus.periph, 1 << PADS[0] | 1 << PADS[1]));
    m
}

/// The pads' changes since the last call: the pad, its state.
fn states(m: &mut chip::Machine) -> Vec<(u8, u32)> {
    std::mem::take(&mut m.bus.pin_watch.as_mut().unwrap().events).into_iter().map(|(_, pin, s)| (pin, s)).collect()
}

/// The same with no more than the drive.
fn changes(m: &mut chip::Machine) -> Vec<(u8, u32)> { states(m).into_iter().map(|(pin, s)| (pin, s & HIGH)).collect() }

/// `ledcWrite`: `duty` of 256 on channel 0 of the LEDC.
fn duty(m: &mut chip::Machine, duty: u32) {
    for (off, v) in [(0x8, duty << 4), (0xc, 1 << 31), (0, 1 << 2 | 1 << 4)] { m.bus.write32(chip::LEDC + off, v).unwrap(); }
}

#[test]
fn the_radio_counts_while_its_power_is_on() {
    let mut m = chip::machine();
    let (reg, on, off) = chip::RADIO;
    run(&mut m, 5000);
    assert_eq!(used(&m), (0, 0));
    m.bus.write32(reg, on).unwrap();
    let first = run(&mut m, 5000);
    assert_eq!(used(&m), (first, 0));
    m.bus.write32(reg, off).unwrap();
    run(&mut m, 5000);
    assert_eq!(used(&m), (first, 0), "off between two beacons");
    m.bus.write32(reg, on).unwrap();
    let second = run(&mut m, 3000);
    assert_eq!(used(&m), (first + second, 0));
    // a software reset ends it
    m.bus.request_reset(12);
    m.reboot();
    run(&mut m, 5000);
    assert_eq!(used(&m), (first + second, 0));
    // the start of the next program changes other bits of the register (`rtc_init`)
    let v = m.bus.read32(reg).unwrap();
    m.bus.write32(reg, v ^ 1 << 22).unwrap();
    run(&mut m, 5000);
    assert_eq!(used(&m), (first + second, 0), "a crash with the radio on leaves its switches off");
}

#[test]
fn deep_sleep_counts_until_the_wake_and_ends_the_radio() {
    let mut m = chip::machine();
    m.bus.write32(chip::RADIO.0, chip::RADIO.1).unwrap();
    let radio = run(&mut m, 5000);
    chip::sleep(&mut m, 50, 0);
    let from = m.bus.cycles();
    let slept = run(&mut m, 5000);
    assert_eq!(used(&m), (radio, slept));
    wake(&mut m);
    let slept = m.bus.cycles() - from;
    run(&mut m, 5000);
    assert_eq!(used(&m), (radio, slept));
}

/// A watchdog's or a debugger's reset in deep sleep: awake, the request to sleep gone, for the next program sets
/// other bits of that register.
#[test]
fn a_reset_ends_deep_sleep_and_its_request() {
    let mut m = chip::machine();
    chip::sleep(&mut m, 1 << 30, 0);
    m.bus.request_reset(16);
    m.reboot();
    let v = m.bus.read32(chip::SLEEP).unwrap();
    assert_eq!(v & 1 << 31, 0);
    let (_, slept) = used(&m);
    run(&mut m, 5000);
    assert_eq!(used(&m), (0, slept));
}

#[test]
fn a_sleeping_chip_lets_go_of_its_pads() {
    let mut m = driving();
    chip::sleep(&mut m, 50, 0);
    assert_eq!(changes(&mut m), [(PADS[0], OFF), (PADS[1], OFF)]);
    wake(&mut m);
    assert!(changes(&mut m).is_empty(), "the reset leaves them so");
    gpio(&mut m, OUT_W1TS, PADS[0]);
    gpio(&mut m, ENABLE_W1TS, PADS[0]);
    assert_eq!(changes(&mut m).last(), Some(&(PADS[0], HIGH)), "the next program drives again");
}

/// `gpio_hold_en`: what the program writes later does not reach the pad until `gpio_hold_dis`.
#[test]
fn a_held_pad_keeps_its_state() {
    for pad in PADS {
        let mut m = driving();
        chip::hold(&mut m, pad, true);
        gpio(&mut m, OUT_W1TC, pad);
        assert!(changes(&mut m).is_empty(), "GPIO{pad}");
        chip::hold(&mut m, pad, false);
        assert_eq!(changes(&mut m), [(pad, LOW)], "GPIO{pad}");
    }
}

/// A PWM output on a pad with a hold (`ledcAttach`, `gpio_hold_en`): the latch keeps the level of its moment, the one
/// the wave has for longer here, so the host hears of a plain pad. Neither a new duty nor deep sleep, which ends
/// the PWM, moves it.
#[test]
fn a_held_pwm_pad_keeps_a_level() {
    let pad = PADS[0];
    let carrying = |states: Vec<(u8, u32)>| states.last().is_some_and(|&(p, s)| p == pad && s >> 16 == chip::PWM_SIGNAL);
    for (share, level) in [(256, HIGH), (192, HIGH), (64, LOW), (0, LOW)] {
        let mut m = driving();
        m.bus.pwm_tap = Some(Default::default());
        for &(reg, v) in chip::LEDC_TIMER { m.bus.write32(reg, v).unwrap(); }
        duty(&mut m, share);
        m.bus.write32(chip::OUT_SEL + 4 * u32::from(pad), chip::PWM_SIGNAL).unwrap();
        assert!(carrying(states(&mut m)), "duty {share}");
        chip::hold(&mut m, pad, true);
        let held = (pad, esp_soc::power::LET_GO | level);
        assert_eq!(states(&mut m), [held], "duty {share}");
        duty(&mut m, 256 - share);
        assert!(states(&mut m).is_empty());
        chip::hold(&mut m, pad, false);
        assert!(carrying(states(&mut m)), "the pad is the wave's again");
        duty(&mut m, share);
        chip::hold(&mut m, pad, true);
        assert_eq!(states(&mut m), [held], "duty {share}");
        chip::sleep(&mut m, 50, 0);
        wake(&mut m);
        assert_eq!(states(&mut m), [(PADS[1], esp_soc::power::LET_GO)], "asleep and after the wake");
        chip::hold(&mut m, pad, false);
        assert_eq!(states(&mut m), [(pad, esp_soc::power::LET_GO)]);
    }
}

/// An RTC pad (on the C6 every pad) holds through deep sleep and the reset after it; a digital one
/// only with `gpio_deep_sleep_hold_en`, otherwise it is let go of and stays so.
#[test]
fn a_held_pad_in_deep_sleep() {
    for (autohold, digital_holds) in [(false, chip::DIGITAL_HOLDS_ASLEEP), (true, true)] {
        let mut m = driving();
        for pad in PADS { chip::hold(&mut m, pad, true); }
        if autohold { chip::autohold(&mut m); }
        chip::sleep(&mut m, 50, 0);
        let off = (PADS[1], OFF);
        assert_eq!(changes(&mut m), if digital_holds { vec![] } else { vec![off] }, "autohold {autohold}");
        wake(&mut m);
        assert!(changes(&mut m).is_empty(), "still held after the wake");
        for pad in PADS { chip::hold(&mut m, pad, false); }
        let released: Vec<_> = PADS[..if digital_holds { 2 } else { 1 }].iter().map(|&pad| (pad, OFF)).collect();
        assert_eq!(changes(&mut m), released, "autohold {autohold}: the reset state shows");
    }
}

/// The host hears of a sleep the model lacks: a deep one with a wake source besides the timer, a light one.
#[test]
fn a_sleep_the_model_lacks_is_told() {
    let mut m = chip::machine();
    chip::sleep(&mut m, 50, 0);
    assert!(chip::notes(&mut m).is_empty(), "the timer wakes the chip");
    wake(&mut m);
    chip::sleep(&mut m, 50, chip::OTHER_WAKE);
    let told = chip::notes(&mut m);
    assert!(told.len() == 1 && told[0].starts_with("[emu] deep sleep"), "{told:?}");
    let mut m = chip::machine();
    chip::light_sleep(&mut m);
    assert_eq!(chip::notes(&mut m), [esp_soc::power::SleepNotes::LIGHT]);
    run(&mut m, 5000);
    assert_eq!(used(&m), (0, 0), "no deep sleep");
}

/// A core works while it runs and not while it waits for an interrupt (`waiti`, `wfi`), also at the price the
/// host's speed limit puts on an instruction (`set_approximate_jit_timing`).
#[test]
fn a_core_works_while_it_runs() {
    for price in [1, 6] {
        let mut m = chip::loaded();
        if price > 1 { m.set_approximate_jit_timing(price, 64).unwrap(); }
        for &(reg, v) in chip::FULL_SPEED { m.bus.write32(reg, v).unwrap(); }
        let share = working(&mut m, 100_000);
        assert!((0.99..=1.01).contains(&share), "price {price}: {share}");
        m.cores[0].pc = chip::WAIT;
        run(&mut m, 1000);
        assert_eq!(working(&mut m, 100_000), 0.0, "price {price}: waiting");
        assert_eq!((m.core_work(1), m.core_work(9)), (0, 0), "a core that never started, one the chip lacks");
    }
}

/// The CPU's clock as ESP-IDF's driver reads it back from the registers (`rtc_clk_cpu_freq_get_config`), for
/// the sources and dividers `setCpuFrequencyMhz` sets.
#[test]
fn the_clock_of_the_cpu_goes_by_its_registers() {
    let mut m = chip::machine();
    for &(writes, mhz) in chip::CLOCKS {
        for &(reg, v) in writes { m.bus.write32(reg, v).unwrap(); }
        assert_eq!(chip::cpu_mhz(&m), mhz, "{writes:x?}");
    }
}

/// The board's reset (EN): the whole chip starts again, its RTC domain among it.
#[test]
fn a_hold_ends_with_a_chip_reset() {
    let mut m = driving();
    for pad in PADS { chip::hold(&mut m, pad, true); }
    chip::chip_reset(&mut m);
    m.reboot();
    assert_eq!(changes(&mut m), [(PADS[0], OFF), (PADS[1], OFF)]);
    assert_eq!(m.bus.reset_cause(), 1, "POWERON");
}
