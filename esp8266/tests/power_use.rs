//! Jumperly patch J75: what a host that models the supply of a module needs of its ESP8266: the time with the
//! radio's power on and in deep sleep (`esp_soc::power::PowerUse`), the clock, and pads that let go of their
//! nets in deep sleep. On the registers, with the values the SDK writes under the sketch `esp8266-sleeper`.
use emu_core::Bus;
use esp8266::jumperly::{cpu_mhz, state, PinWatch};
use esp8266::rom::boot;
use esp8266::Machine;
use esp_soc::power::LET_GO;
use esp_soc::{SocBus, Stop};

const GPIO: u32 = 0x6000_0300;
const OUT_W1TS: u32 = GPIO + 0x04;
const ENABLE_W1TS: u32 = GPIO + 0x10;
const RTC: u32 = 0x6000_0700;
const RTC_SLEEP_TARGET: u32 = RTC + 0x04;
const RTC_SLEEP: u32 = RTC + 0x08;
const RTC_ANA: u32 = RTC + 0x10;
const RTC_WAKE_ENABLE: u32 = RTC + 0x18;
const RTC_COUNTER: u32 = RTC + 0x1c;
const RTC_POWER_DOWN: u32 = RTC + 0x40;
const GP16_OUT: u32 = RTC + 0x68;
const GP16_ENABLE: u32 = RTC + 0x74;
const DPORT_CPU2X: u32 = 0x3ff0_0014;
/// GPIO2's pad and its pull-up (esp8266_peri.h:116-120).
const MUX_GPIO2: u32 = 0x6000_0838;
const PULL_UP: u32 = 1 << 7;

/// The radio in use, and off as `WiFi.forceSleepBegin()` and the start of a sketch without Wi-Fi leave it.
const RADIO_ON: u32 = 0xfe00_0000;
const RADIO_OFF: u32 = 0xd600_0000;

const HIGH: u32 = state::OUT | state::ENABLE;
const LOW: u32 = state::ENABLE;

/// A machine that runs `j .` with nothing on its pins, also after a reset: the ROM finds it at flash 0 as an image
/// of one segment, with the checksum in the last byte of 16.
fn machine() -> Machine {
    let code = [0x06, 0xff, 0xff, 0];
    let mut image = vec![0xe9, 1, 3, 0x20];
    for word in [0x4010_0000, 0x4010_0000, code.len() as u32] { image.extend(word.to_le_bytes()); }
    image.extend(code);
    image.resize(31, 0);
    image.push(code.iter().fold(0xef, |sum, b| sum ^ b));
    let mut m = esp8266::machine([0; 6], 4 << 20);
    m.write_flash(0, &image).unwrap();
    m.boot_rom();
    m.run(1000);
    m
}

/// Run for `cycles` and a bit more: how many passed.
fn run(m: &mut Machine, cycles: u64) -> u64 {
    let from = m.bus.cycles;
    while m.bus.cycles < from + cycles {
        // `Halted` is a slice that a watched pin ended
        let stop = m.run(1000);
        assert!(matches!(stop, Stop::MaxInsns | Stop::Halted), "{stop:?}");
    }
    m.bus.cycles - from
}

/// The cycles with the radio on and asleep so far.
fn used(m: &Machine) -> (u64, u64) { m.bus.power.so_far(m.bus.cycles) }

/// `ESP.deepSleep()` for `ticks` of the RTC's clock, as the SDK ends it.
fn sleep(m: &mut Machine, ticks: u32) {
    let now = m.bus.read32(RTC_COUNTER).unwrap();
    for (reg, v) in [(RTC_ANA, 0), (RTC_WAKE_ENABLE, 1 << 3), (RTC_POWER_DOWN, u32::MAX), (RTC_SLEEP_TARGET, now + ticks), (RTC_SLEEP, 1 << 20)] {
        m.bus.write32(reg, v).unwrap();
    }
    assert!(m.bus.deep_sleep());
}

/// GPIO16 at RST.
fn wake(m: &mut Machine) {
    m.bus.request_reset(boot::RST_EXT);
    m.reboot();
    assert!(!m.bus.deep_sleep());
}

#[test]
fn the_radio_counts_while_its_power_is_on() {
    let mut m = machine();
    run(&mut m, 5000);
    assert_eq!(used(&m), (0, 0));
    // the ROM's loader and the SDK's start pass through states in which it has no power yet
    for v in [0, 0xf000_0000, 0xf200_0000] {
        m.bus.write32(RTC_ANA, v).unwrap();
        run(&mut m, 5000);
        assert_eq!(used(&m), (0, 0), "{v:#x}");
    }
    m.bus.write32(RTC_ANA, RADIO_ON).unwrap();
    let first = run(&mut m, 5000);
    assert_eq!(used(&m), (first, 0));
    m.bus.write32(RTC_ANA, RADIO_OFF).unwrap();
    run(&mut m, 5000);
    assert_eq!(used(&m), (first, 0), "modem sleep");
    m.bus.write32(RTC_ANA, RADIO_ON).unwrap();
    let second = run(&mut m, 3000);
    // a reset ends it
    m.bus.request_reset(boot::RST_EXT);
    m.reboot();
    run(&mut m, 5000);
    assert_eq!(used(&m), (first + second, 0));
}

#[test]
fn deep_sleep_counts_until_the_reset_and_ends_the_radio() {
    let mut m = machine();
    m.bus.write32(RTC_ANA, RADIO_ON).unwrap();
    let radio = run(&mut m, 5000);
    sleep(&mut m, 50);
    // past the end of the timer: without a wire to RST the chip sleeps on
    let slept = run(&mut m, 100_000);
    assert_eq!(used(&m), (radio, slept));
    wake(&mut m);
    run(&mut m, 5000);
    assert_eq!(used(&m), (radio, slept));
}

/// The pads GPIO0..15 have no power in deep sleep: what the program drove or pulled lets go of its net, so an
/// LED on it goes out. GPIO16 is the RTC's (XPD_DCDC), high until the timer runs out.
#[test]
fn a_sleeping_chip_lets_go_of_its_pads() {
    let mut m = machine();
    m.bus.write32(OUT_W1TS, 1 << 4).unwrap();
    m.bus.write32(ENABLE_W1TS, 1 << 4 | 1 << 5).unwrap();
    m.bus.write32(MUX_GPIO2, PULL_UP).unwrap();
    m.bus.write32(GP16_OUT, 0).unwrap();
    m.bus.write32(GP16_ENABLE, 1).unwrap();
    m.bus.pin_watch = Some(PinWatch::new(&m.bus.periph, 1 << 2 | 1 << 4 | 1 << 5 | 1 << 16));
    m.bus.observe_gpio(true);
    m.bus.take_gpio_events();
    sleep(&mut m, 50);
    let taken = |m: &mut Machine| -> Vec<(u8, u32)> {
        std::mem::take(&mut m.bus.pin_watch.as_mut().unwrap().events).into_iter().map(|(_, pin, s)| (pin, s)).collect()
    };
    let changes = taken(&mut m);
    assert_eq!(changes[..3], [(2, LET_GO), (4, LET_GO), (5, LET_GO)]);
    assert_eq!((changes[3].0, changes[3].1 & HIGH, changes.len()), (16, HIGH, 4));
    let edges: Vec<(u8, bool)> = m.bus.take_gpio_events().iter().map(|e| (e.1, e.2)).collect();
    assert_eq!(edges, [(4, false), (16, true)]);
    run(&mut m, 100_000);
    let changes = taken(&mut m);
    assert_eq!((changes.len(), changes[0].0, changes[0].1 & HIGH), (1, 16, LOW), "the wake");
    wake(&mut m);
    // the next program drives again
    m.bus.write32(OUT_W1TS, 1 << 4).unwrap();
    m.bus.write32(ENABLE_W1TS, 1 << 4).unwrap();
    assert_eq!(taken(&mut m).last().map(|&(pin, s)| (pin, s & HIGH)), Some((4, HIGH)));
}

/// `system_update_cpu_freq(160)`: DPORT 0x14 bit 0. The core's work goes by its own clock, twice as fast as the bus's.
#[test]
fn the_clock_is_the_one_the_sketch_set() {
    let mut m = machine();
    for (cpu2x, mhz, per_cycle) in [(0, 80, 1.0), (1, 160, 2.0)] {
        m.bus.write32(DPORT_CPU2X, cpu2x).unwrap();
        assert_eq!(cpu_mhz(&m.bus.periph), mhz);
        let worked = m.core_work(0);
        let cycles = run(&mut m, 80_000);
        let share = (m.core_work(0) - worked) as f64 / cycles as f64;
        assert!((share - per_cycle).abs() < 0.01, "a loop without a pause at {mhz} MHz: {share}");
    }
}
