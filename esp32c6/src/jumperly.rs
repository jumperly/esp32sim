//! Jumperly patch J37: the pin view a circuit simulator needs, for the ESP32-C6 (the C3 twin is
//! `esp32c3::jumperly`, patch J9). For every watched pin the bus records its drive state (GPIO
//! out/enable, IO_MUX pulls and input enable, open drain, matrix signal) with the cycle it changed
//! at, and asks `Machine::run` to end the slice so the host can answer before the guest reads the
//! pin again. The state word has the S3 layout, so the host reads every chip the same way.
//!
//! Register facts: ESP-IDF 5.5.5 as the Arduino-ESP32 3.3.12 core ships it
//! (`tools/esp32c6-libs/3.3.12/include/soc/esp32c6/`), files named below.
use crate::periph::Peripherals;
use esp_soc::pins::ChipPins;

/// GPIO0..GPIO30 (SOC_GPIO_PIN_COUNT 31, include/soc/soc_caps.h:191).
pub const PINS: usize = 31;

/// Bits of a pin state word: the same as `esp32s3::jumperly::state` and `esp32c3::jumperly::state`.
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

/// `GPIO_FUNCn_OUT_SEL_CFG.OUT_SEL` of a plain GPIO: SIG_GPIO_OUT_IDX 128
/// (include/soc/gpio_sig_map.h:255); OUT_SEL is 8 bits wide (register/soc/gpio_reg.h:4998-5001).
const C6_PLAIN_GPIO: u32 = 128;
/// IO_MUX_GPIOn_REG (register/soc/io_mux_reg.h): FUN_PD bit 7 (:42-45), FUN_PU bit 8 (:47-50),
/// FUN_IE bit 9 (:52-55). Every pad's pulls are here (SOC_GPIO_SUPPORT_RTC_INDEPENDENT,
/// include/soc/soc_caps.h:200), the LP pads GPIO0..7 included.
const FUN_PD: u32 = 1 << 7;
const FUN_PU: u32 = 1 << 8;
const FUN_IE: u32 = 1 << 9;
/// GPIO_PINn_PAD_DRIVER: open drain (register/soc/gpio_reg.h:377-380).
const PAD_DRIVER: u32 = 1 << 2;

/// The drive state of `pin`; 0 past GPIO30.
pub fn pin_state(p: &Peripherals, pin: usize) -> u32 {
    if pin >= PINS { return 0; }
    let g = &p.gpio;
    let bit = 1u64 << pin;
    let mux = p.io_mux.read(0x4 + 4 * pin as u32);          // IO_MUX_GPIOn_REG (io_mux_reg.h:174)
    let sel = g.func_out_sel[pin] & 0xff;
    let routes = ChipPins::C6.routes(g, &p.io_mux);
    // OUT / ENABLE as on the S3 and the C3: the GPIO function (MCU_SEL 1) with the plain-GPIO
    // selector reports the drive `PinRoutes::software_output` resolves (OUT_INV_SEL bit 8,
    // OEN_INV_SEL bit 10: gpio_reg.h:5008, :5023).
    let (out, enable) = if sel == C6_PLAIN_GPIO && routes.function(pin, 1) {
        routes.software_output(pin as u8).map_or((g.out & bit != 0, false), |level| (level, true))
    } else { (g.out & bit != 0, g.enable & bit != 0) };
    let mut s = 0;
    if out { s |= state::OUT; }
    if enable { s |= state::ENABLE; }
    if mux & FUN_PU != 0 { s |= state::PULL_UP; }
    if mux & FUN_PD != 0 { s |= state::PULL_DOWN; }
    if mux & FUN_IE != 0 { s |= state::INPUT_ENABLE; }
    if g.pin[pin] & PAD_DRIVER != 0 { s |= state::OPEN_DRAIN; }
    let signal = if sel == C6_PLAIN_GPIO { state::PLAIN_GPIO } else { sel };
    s | (signal << state::SIGNAL_SHIFT)
}

/// Last reported state of every pin and the changes not yet taken by the host.
pub struct PinWatch {
    pub mask: u64,
    last: [u32; PINS],
    /// (cycle, pin, state) in the order they happened
    pub events: Vec<(u64, u8, u32)>,
}

impl PinWatch {
    pub fn new(p: &Peripherals, mask: u64) -> Self {
        let mut last = [0; PINS];
        for (pin, s) in last.iter_mut().enumerate() { *s = pin_state(p, pin); }
        PinWatch { mask, last, events: Vec::new() }
    }

    /// Record every watched pin whose state changed since the last check; true if any did.
    pub fn check(&mut self, p: &Peripherals, cycle: u64) -> bool {
        let mut changed = false;
        for pin in 0..PINS {
            if self.mask & (1u64 << pin) == 0 { continue; }
            let s = pin_state(p, pin);
            if s != self.last[pin] {
                self.last[pin] = s;
                self.events.push((cycle, pin as u8, s));
                changed = true;
            }
        }
        changed
    }
}

/// Jumperly patch J37: the C6's UARTs for the host, from upstream's route (`UartPins::C6`), as the
/// C3's J19 / J21. Two HP UARTs (SOC_UART_HP_NUM 2, include/soc/soc_caps.h:511); the LP UART is
/// not a console port.
impl Peripherals {
    /// The (TX, RX) pads of UART `port` (0, 1).
    pub fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>) {
        if port > 1 { return (None, None); }
        let r = self.uart_route(port as usize);
        ((r.tx_pins != 0).then(|| r.tx_pins.trailing_zeros() as u8), r.rx_pin)
    }
    /// The baud UART `port` (0, 1) is set to, if its clock and divider are.
    pub fn uart_baud(&self, port: u8) -> Option<u32> {
        if port > 1 { return None; }
        self.uart_route(port as usize).baud
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn periph() -> Peripherals { Peripherals::new([0; 6]) }

    /// GPIO registers: OUT_W1TS 0x8 (gpio_reg.h:41), ENABLE_W1TS 0x24 (:125), PIN0 0x74 (:365),
    /// FUNC0_OUT_SEL_CFG 0x554 (:4992). IO_MUX_GPIOn at 0x4 + 4n.
    #[test]
    fn pin_state_reflects_gpio_iomux_and_matrix() {
        let mut p = periph();
        assert_eq!(pin_state(&p, 2), state::PLAIN_GPIO << state::SIGNAL_SHIFT);   // reset: plain GPIO, input, no pulls
        p.gpio.write(0x24, 1 << 2);
        p.gpio.write(0x8, 1 << 2);
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE);
        p.io_mux.write(0x4 + 4 * 4, FUN_PU | FUN_IE);
        assert_eq!(pin_state(&p, 4) & 0xffff, state::PULL_UP | state::INPUT_ENABLE);
        p.io_mux.write(0x4 + 4 * 5, FUN_PD);
        assert_eq!(pin_state(&p, 5) & 0xffff, state::PULL_DOWN);
        p.gpio.write(0x74 + 4 * 21, PAD_DRIVER);
        assert_eq!(pin_state(&p, 21) & 0xffff, state::OPEN_DRAIN);
        p.gpio.write(0x554 + 4 * 19, 0);                                 // GPIO19 <- LEDC_LS_SIG_OUT0 (gpio_sig_map.h:10)
        assert_eq!(pin_state(&p, 19) >> state::SIGNAL_SHIFT, 0);
        p.gpio.write(0x554 + 4 * 19, C6_PLAIN_GPIO);                     // back to the GPIO registers
        assert_eq!(pin_state(&p, 19) >> state::SIGNAL_SHIFT, state::PLAIN_GPIO);
        assert_eq!(pin_state(&p, PINS), 0, "GPIO31 does not exist");
    }

    /// As on the C3: a pad on the GPIO function (MCU_SEL [14:12] = 1, io_mux_reg.h:62-65) reports
    /// the drive with OUT_INV_SEL (bit 8) and OEN_INV_SEL (bit 10) applied; off it the raw latch.
    #[test]
    fn a_gpio_function_pad_reports_the_inverted_drive() {
        let mut p = periph();
        p.gpio.write(0x24, 1 << 2);
        p.gpio.write(0x8, 1 << 2);
        p.gpio.write(0x554 + 4 * 2, C6_PLAIN_GPIO | (1 << 8));
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "MCU_SEL 0: the raw latch");
        p.io_mux.write(0x4 + 4 * 2, 1 << 12);
        assert_eq!(pin_state(&p, 2) & 0xffff, state::ENABLE, "OUT_INV_SEL: driven low");
        p.gpio.write(0x554 + 4 * 2, C6_PLAIN_GPIO | (1 << 10));
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT, "OEN_INV_SEL with ENABLE: not driven");
        p.gpio.write(0x28, 1 << 2);                                      // ENABLE_W1TC (gpio_reg.h:137)
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "OEN_INV_SEL without ENABLE: driven high");
    }

    #[test]
    fn pin_watch_records_changes_of_watched_pins_only() {
        let mut p = periph();
        let mut w = PinWatch::new(&p, (1 << 15) | (1 << 30));
        assert!(!w.check(&p, 10));
        p.gpio.write(0x24, (1 << 15) | (1 << 3));                        // enable GPIO15 and (unwatched) GPIO3
        assert!(w.check(&p, 20));
        assert_eq!(w.events, vec![(20, 15, state::ENABLE | (state::PLAIN_GPIO << state::SIGNAL_SHIFT))]);
        w.events.clear();
        p.io_mux.write(0x4 + 4 * 30, FUN_PU);
        assert!(w.check(&p, 30));
        assert_eq!(w.events, vec![(30, 30, state::PULL_UP | (state::PLAIN_GPIO << state::SIGNAL_SHIFT))]);
        assert!(!w.check(&p, 40));
    }

    #[test]
    fn uart_ports_past_the_two_hp_uarts_have_no_pins() {
        let p = periph();
        assert_eq!(p.uart_pins(2), (None, None));
        assert_eq!(p.uart_baud(2), None);
        assert_eq!(p.uart_pins(255), (None, None));
    }
}
