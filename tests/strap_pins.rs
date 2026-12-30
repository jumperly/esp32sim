// Jumperly patch J76: the strapping pins follow the circuit of the host (`esp_soc::strap`). Each chip's
// `tests/strap_pins.rs` defines `chip` and includes this file.
use emu_core::Bus;
use esp_soc::strap::StrapBus;
use esp_soc::SocBus;

/// A chip in Jumperly mode that has not run yet.
fn watched() -> chip::Machine {
    let mut m = chip::machine();
    m.bus.reset_straps(true);
    m.bus.pin_watch = Some(chip::PinWatch::new(&m.bus.periph, chip::VALID));
    m
}

fn strap(m: &mut chip::Machine) -> u32 { m.bus.read32(chip::STRAP).unwrap() }

/// The chip resets for `cause`: 1 is the EN pin and the supply, the others are the program's and the chip's own.
fn reset(m: &mut chip::Machine, cause: u32) {
    m.bus.request_reset(cause);
    m.reboot();
}

fn pulls(m: &chip::Machine, pin: u8) -> u32 {
    chip::pin_state(&m.bus.periph, usize::from(pin)) & (chip::state::PULL_UP | chip::state::PULL_DOWN)
}

#[test]
fn an_empty_circuit_straps_as_a_real_board() {
    let mut m = watched();
    assert_eq!(strap(&mut m), chip::REAL);
    for &(pin, _) in chip::PADS { m.bus.gpio_float_input(pin); }
    assert_eq!(strap(&mut m), chip::REAL, "floating nets");
    m.bus.cycles = 1;
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), chip::REAL, "and at a reset");
}

#[test]
fn every_pad_has_its_bit() {
    for &(pin, bit) in chip::PADS {
        for level in [false, true] {
            let mut m = watched();
            m.bus.gpio_set_input(pin, level);
            assert_eq!(strap(&mut m), chip::REAL & !(1 << bit) | u32::from(level) << bit, "GPIO{pin} {level}");
        }
    }
}

/// BOOT held while the board gets its power: the loader. The ROM reads the strap with its first instructions, so
/// what the circuit does later is for the next reset.
#[test]
fn the_power_on_strap_follows_the_circuit_until_the_chip_runs() {
    let mut m = watched();
    m.bus.gpio_set_input(chip::BOOT, false);
    assert_eq!(strap(&mut m), chip::REAL & !(1 << 3));
    m.bus.gpio_float_input(chip::BOOT);
    assert_eq!(strap(&mut m), chip::REAL);
    m.bus.cycles = 1;
    m.bus.gpio_set_input(chip::BOOT, false);
    assert_eq!(strap(&mut m), chip::REAL, "running");
}

/// The latches sample at a Chip Reset alone: a program that restarts, crashes or wakes with BOOT held starts again.
#[test]
fn only_a_chip_reset_samples_the_strapping_pins() {
    let mut m = watched();
    m.bus.cycles = 1;
    m.bus.gpio_set_input(chip::BOOT, false);
    for cause in [3, 5, 9, 12, 13, 16] {
        reset(&mut m, cause);
        assert_eq!(strap(&mut m), chip::REAL, "cause {cause}");
    }
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), chip::REAL & !(1 << 3), "EN: the loader");
    m.bus.gpio_float_input(chip::BOOT);
    reset(&mut m, 12);
    assert_eq!(strap(&mut m), chip::REAL & !(1 << 3), "and it stays there without another one");
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), chip::REAL);
}

#[test]
fn a_floating_pad_reads_low_and_stays_floating_across_a_reset() {
    let mut m = watched();
    m.bus.cycles = 1;
    m.bus.gpio_float_input(chip::BOOT);
    for _ in 0..2 {
        assert_eq!(m.bus.gpio_input() & 1 << chip::BOOT, 0);
        reset(&mut m, 1);
        assert_eq!(strap(&mut m), chip::REAL);
    }
    m.bus.gpio_set_input(chip::BOOT, false);
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), chip::REAL & !(1 << 3), "driven again");
}

/// The pull of a strapping pin is on from the reset until the program sets the pad.
#[test]
fn a_reset_turns_the_pulls_of_the_strapping_pins_on() {
    let mut m = watched();
    let ends = |m: &chip::Machine| {
        for pin in (0..64).filter(|pin| chip::VALID >> pin & 1 != 0) {
            let want = chip::PULLS.iter().find(|&&(p, _)| p == pin)
                .map_or(0, |&(_, up)| if up { chip::state::PULL_UP } else { chip::state::PULL_DOWN });
            assert_eq!(pulls(m, pin), want, "GPIO{pin}");
        }
    };
    ends(&m);
    m.bus.cycles = 1;
    for cause in [1, 12, 5] {
        for &(pin, _) in chip::PULLS {
            m.bus.write32(chip::IO_MUX + 4 + 4 * u32::from(pin), 1 << 9).unwrap();     // pinMode(pin, INPUT)
            assert_eq!(pulls(&m, pin), 0);
        }
        m.bus.pin_watch.as_mut().unwrap().events.clear();
        reset(&mut m, cause);
        ends(&m);
        let told: Vec<u8> = m.bus.pin_watch.as_ref().unwrap().events.iter().map(|&(_, pin, _)| pin).collect();
        for &(pin, _) in chip::PULLS { assert!(told.contains(&pin), "cause {cause}: the host hears of GPIO{pin}"); }
    }
}

/// Upstream's strap is the board's wiring: no input changes it, and a reset keeps it and every pad as they were.
#[test]
fn without_the_host_the_strap_is_the_wiring_of_the_board() {
    let mut m = chip::machine();
    m.bus.gpio_set_input(chip::BOOT, false);
    assert_eq!(strap(&mut m), 0x0f);
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), 0x0f);
    for &(pin, _) in chip::PULLS { assert_eq!(pulls(&m, pin), 0); }
    m.bus.set_strap(0x2b);
    reset(&mut m, 1);
    assert_eq!(strap(&mut m), 0x2b);
}
