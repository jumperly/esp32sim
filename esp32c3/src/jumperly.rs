//! Jumperly patch J9: the pin view a circuit simulator needs, for the ESP32-C3 (the S3 twin is
//! `esp32s3::jumperly`, patch J2). For every watched pin the bus records its drive state (GPIO
//! out/enable, IO_MUX pulls and input enable, open drain, matrix signal) with the cycle it changed
//! at, and asks `Machine::run` to end the slice so the host can answer before the guest reads the
//! pin again. The state word has the S3 layout, so the host reads both chips the same way.
use crate::periph::Peripherals;
use crate::pwm::PwmTap;
use esp_soc::power::{system_cpu_mhz, latched, Pad, Pads, LET_GO};

/// GPIO0..GPIO21 (GPIO12..17 are the flash pins and stay inside the module).
pub const PINS: usize = 22;

/// Bits of a pin state word: the same as `esp32s3::jumperly::state`.
pub mod state {
    pub const OUT: u32 = 1 << 0;
    pub const ENABLE: u32 = 1 << 1;
    pub const PULL_UP: u32 = 1 << 2;
    pub const PULL_DOWN: u32 = 1 << 3;
    pub const OPEN_DRAIN: u32 = 1 << 4;
    pub const INPUT_ENABLE: u32 = 1 << 5;
    /// GPIO matrix output signal in bits 16..24; `PLAIN_GPIO` = the pad's own GPIO registers.
    pub const SIGNAL_SHIFT: u32 = 16;
    /// The value the host expects for a plain GPIO (the S3's `0x100`).
    pub const PLAIN_GPIO: u32 = 0x100;
}

/// `GPIO_FUNCn_OUT_SEL_CFG.OUT_SEL` of a plain GPIO on the C3 (8 bits wide).
const C3_PLAIN_GPIO: u32 = 128;

/// IO_MUX MCU_SEL, the pad's function: 1 is the GPIO matrix.
const MCU_SEL: u32 = 7 << 12;

/// The drive state of `pin`.
pub fn pin_state(p: &Peripherals, pin: usize) -> u32 {
    let g = &p.gpio;
    let bit = 1u64 << pin;
    let mux = p.io_mux.read(0x4 + 4 * pin as u32);          // IO_MUX_GPIOn_REG
    let sel = g.func_out_sel[pin] & 0xff;
    let routes = esp_soc::pins::ChipPins::C3.routes(g, &p.io_mux);
    // OUT / ENABLE as on the S3: the GPIO function and the plain-GPIO selector (128) report the
    // drive `PinRoutes::software_output` resolves (enable and output inversion).
    // Jumperly patch J56: a chip select of SPI2 reports the controller's own level, as TWAI TX does.
    let select = if sel != C3_PLAIN_GPIO || mux & MCU_SEL > 1 << 12 { p.chip_select(pin) } else { None };
    let (out, enable) = if let Some((_, level)) = select {
        (level, true)
    } else if sel == C3_PLAIN_GPIO && routes.function(pin, 1) {
        routes.software_output(pin as u8).map_or((g.out & bit != 0, false), |level| (level, true))
    } else { (g.out & bit != 0, g.enable & bit != 0) };
    let mut s = 0;
    if out { s |= state::OUT; }
    if enable { s |= state::ENABLE; }
    if mux & (1 << 8) != 0 { s |= state::PULL_UP; }        // FUN_WPU
    if mux & (1 << 7) != 0 { s |= state::PULL_DOWN; }      // FUN_WPD
    if mux & (1 << 9) != 0 { s |= state::INPUT_ENABLE; }   // FUN_IE
    if g.pin[pin] & (1 << 2) != 0 { s |= state::OPEN_DRAIN; } // GPIO_PINn.PAD_DRIVER
    let signal = if let Some((signal, _)) = select { signal } else if sel == C3_PLAIN_GPIO { state::PLAIN_GPIO } else { sel };
    s | (signal << state::SIGNAL_SHIFT)
}

/// Jumperly patch J56: a pin state that carries a chip select of SPI2, FSPICS0..5
/// (soc/esp32c3/include/soc/gpio_sig_map.h).
fn is_select(state: u32) -> bool { (68..=73).contains(&(state >> state::SIGNAL_SHIFT)) }

/// Jumperly patch J69: the CPU's clock, MHz.
pub fn cpu_mhz(p: &Peripherals) -> u32 { system_cpu_mhz(p.system.ram.read(0x58), p.system.ram.read(0x08)) }

/// Jumperly patch J69: the pads whose hold latch is set (`gpio_hold_en`): RTC_CNTL_PAD_HOLD_REG (+0xd0) for
/// GPIO0..5, RTC_CNTL_DIG_PAD_HOLD_REG (+0xd4) for the others, a pad at the bit of its number (IDF v5.5.5
/// soc/esp32c3/register/soc/rtc_cntl_reg.h; hal/esp32c3/include/hal/gpio_ll.h). In deep sleep the digital ones
/// work only with the autohold of RTC_CNTL_DIG_ISO_REG (+0x8c, `gpio_deep_sleep_hold_en`; driver/gpio.h).
pub fn holds(p: &Peripherals, asleep: bool) -> u64 {
    let r = &p.rtc.ram;
    let digital = if asleep && !Pad::autohold(r.read(0x8c)) { 0 } else { r.read(0xd4) & !0x3f };
    u64::from(r.read(0xd0) & 0x3f | digital)
}

/// Last reported state of every pin and the changes not yet taken by the host.
pub struct PinWatch {
    pub mask: u64,
    last: [u32; PINS],
    /// (cycle, pin, state) in the order they happened
    pub events: Vec<(u64, u8, u32)>,
    /// Jumperly patch J56: the pads that carry a chip select of a GP-SPI
    selects: u64,
    /// Jumperly patch J57: the pads of a software I2C transaction with a target of the circuit, and
    /// the state each shows meanwhile (`SoftPads::hidden`)
    pub hidden: Vec<(u8, u32)>,
    /// Jumperly patch J69: the pads a hold latch keeps, and all of them in deep sleep (`set_pads`)
    pads: Pads,
}

impl PinWatch {
    pub fn new(p: &Peripherals, mask: u64) -> Self {
        let mut last = [0; PINS];
        for (pin, s) in last.iter_mut().enumerate() { *s = pin_state(p, pin); }
        let selects = (0..PINS).filter(|&pin| is_select(last[pin])).fold(0, |m, pin| m | 1 << pin);
        PinWatch { mask, last, events: Vec::new(), selects, hidden: Vec::new(), pads: Pads { held: holds(p, false), asleep: false } }
    }

    /// Record every watched pin whose state changed since the last check; true if any did.
    pub fn check(&mut self, p: &Peripherals, cycle: u64) -> bool { self.check_pads(p, cycle, u64::MAX) }

    /// Jumperly patch J56: the same after a GP-SPI transfer started or ended, which moves nothing but
    /// its chip select.
    pub fn check_selects(&mut self, p: &Peripherals, cycle: u64) -> bool {
        self.selects != 0 && self.check_pads(p, cycle, self.selects)
    }

    /// Jumperly patch J69: the hold latches changed, or the power of the digital domain; true if a watched pad did
    /// with them. A latch keeps the state of this moment, which for a pad that nobody watches is looked up now, and of
    /// a PWM output (`tap`) its level.
    pub fn set_pads(&mut self, p: &Peripherals, pads: Pads, tap: Option<&PwmTap>, cycle: u64) -> bool {
        let mut changed = false;
        for pin in (0..PINS).filter(|&pin| pads.held & !self.pads.held & 1 << pin != 0) {
            let watched = self.mask & 1 << pin != 0;
            let was = if watched { self.last[pin] } else { pin_state(p, pin) };
            let s = tap.and_then(|tap| tap.level(was >> state::SIGNAL_SHIFT)).map_or(was, |high| latched(was, high));
            if watched && s != was { self.events.push((cycle, pin as u8, s)); changed = true; }
            self.last[pin] = s;
        }
        self.pads = pads;
        changed
    }

    /// Jumperly patch J69: the hold latches and the power as they were given last.
    pub fn pads(&self) -> Pads { self.pads }

    /// Jumperly patch J69: what `pin` shows the circuit, whatever its registers say.
    pub fn shown(&self, p: &Peripherals, pin: usize) -> u32 {
        match self.pads.of(pin) { Pad::Live => pin_state(p, pin), Pad::Held => self.last[pin], Pad::Off => LET_GO }
    }

    fn check_pads(&mut self, p: &Peripherals, cycle: u64, pads: u64) -> bool {
        let mut changed = false;
        for pin in 0..PINS {
            if self.mask & pads & (1u64 << pin) == 0 { continue; }
            let hidden = self.hidden.iter().find(|h| usize::from(h.0) == pin);
            let s = match self.pads.of(pin) {   // Jumperly patch J69
                Pad::Held => continue,
                Pad::Off => LET_GO,
                Pad::Live => hidden.map_or_else(|| pin_state(p, pin), |h| h.1),
            };
            if s != self.last[pin] {
                self.last[pin] = s;
                self.selects = self.selects & !(1 << pin) | u64::from(is_select(s)) << pin;
                self.events.push((cycle, pin as u8, s));
                changed = true;
            }
        }
        changed
    }
}

/// Jumperly patch J76: the strapping pins follow the circuit (`esp_soc::strap`).
impl esp_soc::strap::StrapBus for crate::bus::SocBus {
    const STRAPS: esp_soc::strap::StrapPins = esp_soc::strap::StrapPins::C3;
    fn strap_pads(&mut self) -> (&mut esp_periph::Gpio, &mut esp_periph::RegRam) { (&mut self.periph.gpio, &mut self.periph.io_mux) }
    fn has_circuit(&self) -> bool { self.pin_watch.is_some() }
}

/// Jumperly patch J57: software I2C on the pads (`esp_soc::soft_i2c`).
impl esp_soc::soft_i2c::SoftI2cBus for crate::bus::SocBus {
    const SOFT_PADS: u64 = esp_soc::pins::ChipPins::C3.valid;
    fn soft_pads(&mut self) -> &mut Option<esp_soc::soft_i2c::SoftPads> { &mut self.soft_i2c }
    fn pad_state(&self, pin: u8) -> u32 { pin_state(&self.periph, usize::from(pin)) }
    fn hide_pads(&mut self, pads: Vec<(u8, u32)>) {
        if let Some(w) = &mut self.pin_watch { w.hidden = pads; }
        self.slice_yield = true;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn periph() -> Peripherals { Peripherals::new([0; 6]) }

    #[test]
    fn pin_state_reflects_gpio_iomux_and_matrix() {
        let mut p = periph();
        assert_eq!(pin_state(&p, 2), state::PLAIN_GPIO << state::SIGNAL_SHIFT);   // reset: plain GPIO, input, no pulls
        p.gpio.write(0x24, 1 << 2);                                      // ENABLE_W1TS
        p.gpio.write(0x8, 1 << 2);                                       // OUT_W1TS
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE);
        p.io_mux.write(0x4 + 4 * 4, (1 << 8) | (1 << 9));                // GPIO4: FUN_WPU | FUN_IE
        assert_eq!(pin_state(&p, 4) & 0xffff, state::PULL_UP | state::INPUT_ENABLE);
        p.io_mux.write(0x4 + 4 * 5, 1 << 7);                             // GPIO5: FUN_WPD
        assert_eq!(pin_state(&p, 5) & 0xffff, state::PULL_DOWN);
        p.gpio.write(0x74 + 4 * 6, 1 << 2);                              // GPIO_PIN6.PAD_DRIVER
        assert_eq!(pin_state(&p, 6) & 0xffff, state::OPEN_DRAIN);
        p.gpio.write(0x554 + 4 * 8, 51);                                 // GPIO8 <- matrix signal 51 (RMT out 0)
        assert_eq!(pin_state(&p, 8) >> state::SIGNAL_SHIFT, 51);
        p.gpio.write(0x554 + 4 * 8, 128);                                // back to the GPIO registers
        assert_eq!(pin_state(&p, 8) >> state::SIGNAL_SHIFT, state::PLAIN_GPIO);
    }

    /// As on the S3: a pad on the GPIO function reports the drive `PinRoutes::software_output`
    /// resolves, OUT_INV_SEL bit 8 and OEN_INV_SEL bit 10 here (IDF v5.5.4
    /// components/soc/esp32c3/register/soc/gpio_reg.h:3883-3906); off the GPIO function the raw latch.
    #[test]
    fn a_gpio_function_pad_reports_the_inverted_drive() {
        let mut p = periph();
        p.gpio.write(0x24, 1 << 2);                                      // ENABLE_W1TS
        p.gpio.write(0x8, 1 << 2);                                       // OUT_W1TS
        p.gpio.write(0x554 + 4 * 2, 128 | (1 << 8));                     // GPIO2: plain GPIO, OUT_INV_SEL
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "MCU_SEL 0: the raw latch");
        p.io_mux.write(0x4 + 4 * 2, 1 << 12);                            // MCU_SEL 1: GPIO
        assert_eq!(pin_state(&p, 2) & 0xffff, state::ENABLE, "OUT_INV_SEL: driven low");
        p.gpio.write(0x554 + 4 * 2, 128 | (1 << 10));                    // OEN_INV_SEL
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT, "OEN_INV_SEL with ENABLE: not driven");
        p.gpio.write(0x28, 1 << 2);                                      // ENABLE_W1TC
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "OEN_INV_SEL without ENABLE: driven high");
        assert_eq!(pin_state(&p, 2) >> state::SIGNAL_SHIFT, state::PLAIN_GPIO);
    }

    #[test]
    fn pin_watch_records_changes_of_watched_pins_only() {
        let mut p = periph();
        let mut w = PinWatch::new(&p, (1 << 2) | (1 << 4));
        assert!(!w.check(&p, 10));                                       // nothing changed yet
        p.gpio.write(0x24, (1 << 2) | (1 << 3));                         // enable GPIO2 and (unwatched) GPIO3
        assert!(w.check(&p, 20));
        assert_eq!(w.events, vec![(20, 2, state::ENABLE | (state::PLAIN_GPIO << state::SIGNAL_SHIFT))]);
        w.events.clear();
        // releasing the line keeps the visible level (out = 0) but must still be reported
        p.gpio.write(0x28, 1 << 2);                                      // ENABLE_W1TC
        p.io_mux.write(0x4 + 4 * 2, 1 << 8);                             // pull-up on
        assert!(w.check(&p, 30));
        assert_eq!(w.events, vec![(30, 2, state::PULL_UP | (state::PLAIN_GPIO << state::SIGNAL_SHIFT))]);
        assert!(!w.check(&p, 40));
    }
}
