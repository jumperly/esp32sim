//! Jumperly patch J37: the pin view a circuit simulator needs, for the ESP32-C6 (the C3 twin is
//! `esp32c3::jumperly`, patch J9). For every watched pin the bus records its drive state (GPIO
//! out/enable, IO_MUX pulls and input enable, open drain, matrix signal) with the cycle it changed
//! at, and asks `Machine::run` to end the slice so the host can answer before the guest reads the
//! pin again. The state word has the S3 layout, so the host reads every chip the same way.
//!
//! Register facts: ESP-IDF 5.5.5 as the Arduino-ESP32 3.3.12 core ships it
//! (`tools/esp32c6-libs/3.3.12/include/soc/esp32c6/`), files named below.
use crate::periph::Peripherals;
use esp_soc::pins::{ChipPins, NativeSpi};
use crate::pwm::PwmTap;
use esp_soc::power::{latched, Pad, Pads, LET_GO, RC_FAST_MHZ, XTAL_MHZ};

/// CLK, MISO, MOSI, CS0..5 of SPI2 in the GPIO matrix (IDF v5.5.4
/// components/soc/esp32c6/include/soc/gpio_sig_map.h:115-126,197-209) and its IO_MUX set, function
/// 2 (register/soc/io_mux_reg.h:182-209,243-272).
pub(crate) const SPI2_SIGNALS: [u32; 9] = [63, 64, 65, 68, 101, 102, 103, 104, 105];
pub(crate) const SPI2_NATIVE: &NativeSpi = &[(2, 6, 7, 2, &[16, 17, 18, 19, 20, 21])];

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
/// IO_MUX MCU_SEL, the pad's function: 1 is the GPIO matrix (register/soc/io_mux_reg.h).
const MCU_SEL: u32 = 7 << 12;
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
    // OEN_INV_SEL bit 10: gpio_reg.h:5005, :5020).
    // Jumperly patch J56: a chip select of SPI2 reports the controller's own level, as TWAI TX does.
    let select = if sel != C6_PLAIN_GPIO || mux & MCU_SEL > 1 << 12 { p.chip_select(pin) } else { None };
    let (out, enable) = if let Some((_, level)) = select {
        (level, true)
    } else if sel == C6_PLAIN_GPIO && routes.function(pin, 1) {
        routes.software_output(pin as u8).map_or((g.out & bit != 0, false), |level| (level, true))
    } else { (g.out & bit != 0, g.enable & bit != 0) };
    let mut s = 0;
    if out { s |= state::OUT; }
    if enable { s |= state::ENABLE; }
    if mux & FUN_PU != 0 { s |= state::PULL_UP; }
    if mux & FUN_PD != 0 { s |= state::PULL_DOWN; }
    if mux & FUN_IE != 0 { s |= state::INPUT_ENABLE; }
    if g.pin[pin] & PAD_DRIVER != 0 { s |= state::OPEN_DRAIN; }
    let signal = if let Some((signal, _)) = select { signal } else if sel == C6_PLAIN_GPIO { state::PLAIN_GPIO } else { sel };
    s | (signal << state::SIGNAL_SHIFT)
}

/// Jumperly patch J56: a pin state that carries a chip select of SPI2, FSPICS0..5.
fn is_select(state: u32) -> bool { SPI2_SIGNALS[3..].contains(&(state >> state::SIGNAL_SHIFT)) }

/// Jumperly patch J69: the CPU's clock, MHz, by PCR_SYSCLK_CONF_REG (+0x110), SOC_CLK_SEL in bits 16-17, and
/// PCR_CPU_FREQ_CONF_REG (+0x118): the dividers of the slow sources in bits 0-7 and of the PLL's 160 MHz in
/// bits 8-15, CPU_HS_120M_FORCE bit 16 (`clk_ll_cpu_get_src`, `clk_ll_cpu_get_hs_divider`,
/// `clk_ll_cpu_get_ls_divider`, IDF v5.5.5 hal/esp32c6/include/hal/clk_tree_ll.h).
pub fn cpu_mhz(p: &Peripherals) -> u32 {
    let freq = p.pcr.read(0x118);
    let (slow, fast) = ((freq & 0xff) + 1, (freq >> 8 & 0xff) + 1);
    match p.pcr.read(0x110) >> 16 & 3 {
        1 if fast == 1 && freq & 1 << 16 != 0 => 120,
        1 => 160 / fast,
        2 => RC_FAST_MHZ / slow,
        _ => XTAL_MHZ / slow,
    }
}

/// Jumperly patch J69: the pads whose hold latch is set (`gpio_hold_en`), LP_AON_GPIO_HOLD0_REG at 0x600B_102C
/// for all of them (IDF v5.5.5 soc/esp32c6/register/soc/lp_aon_reg.h; hal/esp32c6/include/hal/gpio_ll.h). They
/// hold in deep sleep too (SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP).
pub fn holds(p: &Peripherals, _asleep: bool) -> u64 { u64::from(p.lpsys.ram.read(crate::periph::LpSys::AON + 0x2c)) }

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

/// Jumperly patch J37: the host log line when the guest first writes a TWAI controller, which
/// upstream has only as register RAM (`Peripherals::block_name`).
pub const TWAI_NOTE: &str = "[emu] twai: the ESP32-C6 TWAI controller is not modelled: no frame is sent or received";
/// Jumperly patch J39: the host log line when the guest first uses the LP UART, Arduino's `Serial2` on
/// the C6, which Jumperly mode has only as a port with nothing connected (`periph::LpUart`).
pub const LP_UART_NOTE: &str = "[emu] lp-uart: the ESP32-C6 LP UART (Serial2) is not modelled: nothing is sent or received";
/// Jumperly patch J40: the host log line when the image's own Bluetooth controller starts, which it
/// does only when the host gave the native transport no ELF symbols (`esp32sim_ble_virtual`). Jumperly
/// mode lets its start finish (`periph::BleAes`), but it has no radio.
pub const BLE_RADIO_NOTE: &str = "[emu] bluetooth: the ESP32-C6 Bluetooth controller has no radio without the application ELF: nothing is sent or received";

/// The 4 KB blocks of TWAI0 and TWAI1: DR_REG_TWAI0_BASE 0x6000B000, DR_REG_TWAI1_BASE 0x6000D000
/// (register/soc/reg_base.h:24, :26); SOC_TWAI_CONTROLLER_NUM 2 (include/soc/soc_caps.h:470).
const TWAI0_BLOCK: u32 = 0x6000B;
const TWAI1_BLOCK: u32 = 0x6000D;
/// LP_UART_REG_UPDATE_REG, DR_REG_LP_UART_BASE 0x600B1400 + 0x98, with LP_UART_REG_UPDATE at bit 0
/// (register/soc/lp_uart_reg.h:1315-1322; register/soc/reg_base.h:66). Jumperly patch J39 notes the
/// LP UART here, not at its block's first write: a power-on boot writes the block too, clearing
/// LP_UART_CLK_CONF's TX_SCLK_EN and RX_SCLK_EN (+0x88, bits 24 / 25, lp_uart_reg.h:1237-1251) in
/// `esp_perip_clk_init` (`lp_uart_ll_sclk_disable`, hal/esp32c6/include/hal/uart_ll.h:214-219;
/// esp32c6-libs/3.3.12 lib/libesp_system.a, .text.esp_perip_clk_init +0x262..+0x27c, run for the
/// reset reasons 0x01 CHIP_POWER_ON, 0x10 SYS_RTC_WDT and 0x12 SYS_SUPER_WDT, +0x3e..+0x4a and
/// +0x23c..+0x24a; include/soc/reset_reasons.h:30, :42, :44). That register is the only one of the
/// block 3 s runs of `c6-blink`, `c6-serial1`, `c6-wifi` and `c6-sleep` write, and the only one
/// `c6-lp-checks` writes before `Serial2.begin()` (`esp32sim --log-periph`). The driver ends each
/// configuration of the port with this sync (`uart_ll_update`, uart_ll.h:102-106), `Serial2.begin()`
/// within its first few register writes (after INT_ENA, INT_CLR and TOUT_CONF).
const LP_UART_REG_UPDATE: u32 = 0x600B_1498;
/// The start register (+0x04, bit 0) of the Bluetooth controller's AES block (`periph::BleAes`), which
/// `r_ble_hw_encrypt_block` writes for each block it encrypts. Jumperly patch J40 notes the controller
/// there: in the esp32c6-libs 3.3.12 libraries no other function stores to that register
/// (lib/libble_app.a ble_hw.c.o, `r_ble_hw_encrypt_block` +0xc4), and with the 3.3.12 `BLE` library
/// the first encryption comes with the NimBLE host's start, before any advertising, scan or
/// connection (`r_ble_ll_resolv_list_add`). A host that starts without an encryption gets no note.
const BLE_AES_START: u32 = 0x600A_9404;

/// Jumperly patch J40: J26's air between the boards of a project on the C6's native NimBLE
/// transport, as on the S3 / C3 / classic VHCI controller: the same session and log, enabled when
/// `--ble` (`esp32sim_ble_virtual`) found the image's controller symbols.
impl esp_soc::ble::peer::AirPort for crate::ble::Ble {
    fn air_parts(&mut self) -> (&mut esp_soc::ble::peer::Session, &mut esp_soc::ble::log::BleLog, bool) {
        (&mut self.session, &mut self.lines, !self.hooks.is_empty())
    }
}

/// Jumperly patch J37: the emulator notes of one run, for the host log (`take`): what the guest
/// started that the model lacks, each note at most once, also across chip resets (the bus keeps
/// this, not the peripherals). They only watch the guest's register writes; what the guest reads
/// and does is upstream's.
#[derive(Default)]
pub struct Notes { twai: bool, lp_uart: bool, ble_radio: bool, lines: Vec<&'static str> }

impl Notes {
    /// The guest wrote `v` (the whole word) to the register at `addr`.
    #[inline]
    pub fn check(&mut self, addr: u32, v: u32) {
        if matches!(addr >> 12, TWAI0_BLOCK | TWAI1_BLOCK) && !self.twai {
            self.twai = true;
            self.lines.push(TWAI_NOTE);
        }
        if addr == LP_UART_REG_UPDATE && v & 1 != 0 && !self.lp_uart {   // Jumperly patch J39
            self.lp_uart = true;
            self.lines.push(LP_UART_NOTE);
        }
        if addr == BLE_AES_START && v & 1 != 0 && !self.ble_radio {   // Jumperly patch J40
            self.ble_radio = true;
            self.lines.push(BLE_RADIO_NOTE);
        }
    }

    /// The notes since the last call.
    pub fn take(&mut self) -> Vec<String> { self.lines.drain(..).map(String::from).collect() }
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
    /// Jumperly patch J56: the chip select SPI2 drives on `pin`: its matrix signal, on an IO_MUX pad
    /// too, and its level.
    fn chip_select(&self, pin: usize) -> Option<(u32, bool)> {
        ChipPins::C6.routes(&self.gpio, &self.io_mux).spi_select(pin, &SPI2_SIGNALS[3..], SPI2_NATIVE)
            .map(|n| (SPI2_SIGNALS[3 + n], self.spi2.cs_level(n)))
    }
    /// Jumperly patch J56: the (CLK, MOSI, MISO) pads of SPI2.
    pub fn spi_pads(&self) -> [Option<u8>; 3] {
        ChipPins::C6.routes(&self.gpio, &self.io_mux).spi_pads([SPI2_SIGNALS[0], SPI2_SIGNALS[1], SPI2_SIGNALS[2]], SPI2_NATIVE)
    }
}

/// Jumperly patch J76: the strapping pins follow the circuit (`esp_soc::strap`).
impl esp_soc::strap::StrapBus for crate::bus::SocBus {
    const STRAPS: esp_soc::strap::StrapPins = esp_soc::strap::StrapPins::C6;
    fn strap_pads(&mut self) -> (&mut esp_periph::Gpio, &mut esp_periph::RegRam) { (&mut self.periph.gpio, &mut self.periph.io_mux) }
    fn has_circuit(&self) -> bool { self.pin_watch.is_some() }
}

/// Jumperly patch J57: software I2C on the pads (`esp_soc::soft_i2c`).
impl esp_soc::soft_i2c::SoftI2cBus for crate::bus::SocBus {
    const SOFT_PADS: u64 = esp_soc::pins::ChipPins::C6.valid;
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

    /// The TWAI note at any write into TWAI0 (0x6000_B000) or TWAI1 (0x6000_D000), once a run.
    #[test]
    fn a_note_comes_once_from_a_twai_write() {
        let mut n = Notes::default();
        n.check(0x6000_C000, 1);                                         // I2S, between the TWAI blocks
        n.check(0x6000_E058, 1);                                         // APB_SARADC
        assert!(n.take().is_empty());
        n.check(0x6000_DFFC, 0);                                         // TWAI1's last word
        n.check(0x6000_B000, 1);                                         // TWAI0
        assert_eq!(n.take(), vec![TWAI_NOTE.to_string()]);
        n.check(0x6000_B000, 1);
        assert!(n.take().is_empty(), "once a run");
    }

    /// The bus hands its register writes to the notes in Jumperly mode only, and the registers
    /// (upstream's RAM behind the TWAI blocks) read back what was written either way.
    #[test]
    fn the_note_hook_only_observes() {
        use riscv_rv32::bus::Bus;
        for on in [false, true] {
            let mut bus = crate::bus::SocBus::new(1024, [0; 6]);
            if on { bus.notes = Some(Notes::default()); }
            bus.write32(0x6000_D008, 0x5a).unwrap();
            assert_eq!(bus.read32(0x6000_D008).unwrap(), 0x5a);
            assert_eq!(bus.notes.as_mut().map(Notes::take).unwrap_or_default().len(), usize::from(on));
        }
    }

    /// Jumperly patch J38: a read control word ([7:0] block, [15:8] register, bit 24 clear) of the RF
    /// PLL block 0x62 gets register 7 bit 1 and register 14 bit 7 in its data byte ([23:16]) once
    /// `rf_pll_done` is on, on either control register (I2C_ANA_MST_I2C0_CTRL / _I2C1_CTRL, +0x0 /
    /// +0x4: the ROM reads through host 1), over what was written there; nothing else changes. The
    /// ROM's 0x04000762 carries bit 26 as `rom_chip_i2c_readReg_org` sets it (0x40003da2).
    #[test]
    fn rf_pll_done_bits_read_set_only_in_jumperly_mode() {
        use esp_periph::Device;
        let read = |a: &mut crate::periph::AnaMst, off: u32, ctrl: u32| { a.write(off, ctrl); a.read(off) };
        let mut a = crate::periph::AnaMst::new();
        assert!(!a.rf_pll_done, "off by default: upstream's model");
        assert_eq!(read(&mut a, 0x4, 0x0400_0762), 0x0400_0762, "never written: 0, as upstream");
        assert_eq!(read(&mut a, 0x4, 0x0400_0e62), 0x0400_0e62);
        a.rf_pll_done = true;
        assert_eq!(read(&mut a, 0x4, 0x0400_0762), 0x0402_0762, "pll_cal done");
        assert_eq!(read(&mut a, 0x0, 0x0000_0762), 0x0002_0762, "through host 0 as well");
        assert_eq!(read(&mut a, 0x4, 0x0400_0e62), 0x0480_0e62, "chgp_cal done");
        assert_eq!(read(&mut a, 0x4, 0x0400_0562), 0x0400_0562, "another RF PLL register");
        assert_eq!(read(&mut a, 0x4, 0x0400_0063), 0x045b_0063, "the RF block's modulator status, as before");
        assert_eq!(read(&mut a, 0x4, 0x0400_0769), 0x0400_0769, "register 7 of another block");
        assert_eq!(read(&mut a, 0x4, 0x0504_0762), 0x0504_0762, "a write reads back its own control word");
        assert_eq!(read(&mut a, 0x4, 0x0400_0762), 0x0406_0762, "the written bits stay beside bit 1");
    }

    /// Jumperly patch J38: the switch is the analog master's, which a chip reset re-creates; the
    /// bus carries it over (`SocBus::reboot`), as it does the J37 state.
    #[test]
    fn rf_pll_done_survives_a_chip_reset() {
        for on in [false, true] {
            let mut bus = crate::bus::SocBus::new(1024, [0; 6]);
            bus.periph.ana_mst.rf_pll_done = on;
            esp_soc::SocBus::reboot(&mut bus, [0; 6]);
            assert_eq!(bus.periph.ana_mst.rf_pll_done, on);
        }
    }

    /// Jumperly patch J39: the LP UART block (0x600B_1400..0x600B_17FF) is upstream's register RAM
    /// while `unconnected` is off: REG_UPDATE (+0x98) keeps the bit the driver set, the FIFO (+0x00)
    /// reads back its last write, no interrupt. On: REG_UPDATE reads clear, FIFO writes vanish and it
    /// reads 0, INT_RAW (+0x04) has TXFIFO_EMPTY and TX_DONE (0x4002), INT_ST (+0x08) and source 16
    /// (ETS_LP_UART_INTR_SOURCE) follow INT_ENA (+0x0c), STATUS (+0x1c) has no FIFO counts and the
    /// lines' reset levels, FSM_STATUS (+0x70) is idle; configuration (CONF0_SYNC +0x20, CLKDIV_SYNC
    /// +0x14) reads back. Its neighbours LP_AON (below) and LP_I2C (0x600B_1800, register RAM) are not
    /// touched either way.
    #[test]
    fn lp_uart_is_register_ram_until_unconnected() {
        const LP_UART: u32 = 0x600B_1400;
        let src16 = |p: &Peripherals| p.source_status()[0] & (1 << crate::periph::src::LP_UART) != 0;
        let mut p = periph();
        assert!(!p.lp_uart.unconnected, "off by default: upstream's model");
        for (off, v) in [(0x98, 1), (0x00, 0x41), (0x1c, 0x5a), (0x70, 0x30), (0x04, 0), (0x0c, 0x2)] {
            p.write32(LP_UART + off, v);
        }
        for (off, v) in [(0x98, 1), (0x00, 0x41), (0x1c, 0x5a), (0x70, 0x30), (0x04, 0), (0x08, 0)] {
            assert_eq!(p.read32(LP_UART + off), v, "off: +{off:#x} reads back");
        }
        assert!(!src16(&p), "off: no interrupt");
        let mut p = periph();
        p.lp_uart.unconnected = true;
        p.write32(LP_UART + 0x98, 1);
        assert_eq!(p.read32(LP_UART + 0x98), 0, "REG_UPDATE clears itself");
        p.write32(LP_UART, 0x41);
        assert_eq!(p.read32(LP_UART), 0, "nothing received; the byte went nowhere");
        p.write32(LP_UART + 0x1c, 0xffff_ffff);
        p.write32(LP_UART + 0x70, 0xff);
        assert_eq!((p.read32(LP_UART + 0x1c), p.read32(LP_UART + 0x70)), (0xe000_c000, 0), "idle, empty FIFOs");
        p.write32(LP_UART + 0x10, 0x7ffff);                                   // INT_CLR: the TX bits stay
        assert_eq!((p.read32(LP_UART + 0x04), p.read32(LP_UART + 0x08)), (0x4002, 0));
        assert!(!src16(&p));
        p.write32(LP_UART + 0x0c, 0x2);                                       // TXFIFO_EMPTY_INT_ENA
        assert_eq!(p.read32(LP_UART + 0x08), 0x2);
        assert!(src16(&p), "the driver's TX interrupt comes");
        p.write32(LP_UART + 0x0c, 0x1 | 0x100);                               // RXFIFO_FULL, RXFIFO_TOUT
        assert!(!src16(&p) && p.read32(LP_UART + 0x08) == 0, "nothing received, no RX interrupt");
        p.write32(LP_UART + 0x20, 0x1c);
        p.write32(LP_UART + 0x14, 0x7d0);
        assert_eq!((p.read32(LP_UART + 0x20), p.read32(LP_UART + 0x14)), (0x1c, 0x7d0), "configuration reads back");
        p.write32(0x600B_1898, 1);                                            // LP_I2C's +0x98
        assert_eq!(p.read32(0x600B_1898), 1, "LP_I2C stays register RAM");
        p.write32(0x600B_1024, 0x1234);                                       // LP_AON_STORE9 (register/soc/lp_aon_reg.h:125)
        assert_eq!(p.read32(0x600B_1024), 0x1234);
    }

    /// Jumperly patch J39: the bus carries `unconnected` across a chip reset (`SocBus::reboot`), as it
    /// does J38's switch; the registers start again from reset, as upstream's RAM behind them did.
    #[test]
    fn lp_uart_unconnected_survives_a_chip_reset() {
        for on in [false, true] {
            let mut bus = crate::bus::SocBus::new(1024, [0; 6]);
            bus.periph.lp_uart.unconnected = on;
            bus.periph.write32(0x600B_140C, 0x2);
            esp_soc::SocBus::reboot(&mut bus, [0; 6]);
            assert_eq!(bus.periph.lp_uart.unconnected, on);
            assert_eq!(bus.periph.read32(0x600B_140C), 0, "INT_ENA from reset");
        }
    }

    /// Jumperly patch J39: the LP UART note at the first write of LP_UART_REG_UPDATE (0x600B_1498) with
    /// bit 0, once a run. Not at the write of LP_UART_CLK_CONF (0x600B_1488) every power-on boot makes,
    /// not at REG_UPDATE written 0, not at the other LP_UART registers a configuration writes before it
    /// (INT_ENA, INT_CLR, TOUT_CONF), not at LP_I2C's REG_UPDATE (0x600B_1898).
    #[test]
    fn the_lp_uart_note_comes_once_from_its_register_sync() {
        let mut n = Notes::default();
        n.check(0x600B_1488, 0);
        n.check(0x600B_1498, 0);
        n.check(0x600B_1498, 0xffff_fffe);
        n.check(0x600B_140C, 0);
        n.check(0x600B_1410, 0x7ffff);
        n.check(0x600B_1464, 0x118);
        n.check(0x600B_1898, 1);
        assert!(n.take().is_empty());
        n.check(0x600B_1498, 1);
        n.check(0x600B_1498, 1);
        assert_eq!(n.take(), vec![LP_UART_NOTE.to_string()]);
        n.check(0x600B_1498, 1);
        assert!(n.take().is_empty(), "once a run");
    }

    /// Jumperly patch J40: the BLE AES block (0x600A_9400..0x600A_94FF) is upstream's register RAM while
    /// `done_at_once` is off: the done register (+0xc4) reads 0 after a start (+0x04 = 1) and reads back
    /// its own last write. On: it reads 1, before and after a start, whatever was written there; the
    /// other registers (key +0x10, length +0x0c, +0xb8) read back. MODEM_SYSCON above (0x600A_9800) and
    /// the rest of the block below (0x600A_93FC) stay register RAM either way.
    #[test]
    fn ble_aes_is_register_ram_until_done_at_once() {
        const BLE_AES: u32 = 0x600A_9400;
        for on in [false, true] {
            let mut p = periph();
            assert!(!p.ble_aes.done_at_once, "off by default: upstream's model");
            p.ble_aes.done_at_once = on;
            assert_eq!(p.read32(BLE_AES + 0xc4), on as u32, "on {on}: before a start");
            for (off, v) in [(0x10, 0x0302_0100), (0x0c, 16), (0xb8, 3), (0x04, 1)] { p.write32(BLE_AES + off, v); }
            assert_eq!(p.read32(BLE_AES + 0xc4), on as u32, "on {on}: after a start");
            for (off, v) in [(0x10, 0x0302_0100), (0x0c, 16), (0xb8, 3), (0x04, 1)] {
                assert_eq!(p.read32(BLE_AES + off), v, "on {on}: +{off:#x} reads back");
            }
            p.write32(BLE_AES + 0xc4, 0x5a);
            assert_eq!(p.read32(BLE_AES + 0xc4), if on { 1 } else { 0x5a }, "on {on}: a write to the done register");
            for addr in [0x600A_9800, 0x600A_93FC, 0x600A_9500] {
                p.write32(addr, 0x1234);
                assert_eq!(p.read32(addr), 0x1234, "on {on}: {addr:#x} stays register RAM");
            }
        }
    }

    /// Jumperly patch J40: the bus carries `done_at_once` across a chip reset (`SocBus::reboot`), as it
    /// does J39's switch; the registers start again from reset.
    #[test]
    fn ble_aes_done_at_once_survives_a_chip_reset() {
        for on in [false, true] {
            let mut bus = crate::bus::SocBus::new(1024, [0; 6]);
            bus.periph.ble_aes.done_at_once = on;
            bus.periph.write32(0x600A_940C, 16);
            esp_soc::SocBus::reboot(&mut bus, [0; 6]);
            assert_eq!(bus.periph.ble_aes.done_at_once, on);
            assert_eq!(bus.periph.read32(0x600A_940C), 0, "the length register from reset");
        }
    }

    /// Jumperly patch J40: the Bluetooth note at the first write of the BLE AES start register
    /// (0x600A_9404) with bit 0, once a run. Not at that register written 0, not at the block's other
    /// registers `r_ble_hw_encrypt_block` writes first (key +0x10, +0x08, +0xb8, length +0x0c), not at
    /// `r_ble_phy_init_registers`'s +0x00, not at MODEM_SYSCON's +0x04 (0x600A_9804).
    #[test]
    fn the_bluetooth_note_comes_once_from_the_aes_start() {
        let mut n = Notes::default();
        n.check(0x600A_9404, 0);
        n.check(0x600A_9404, 0xffff_fffe);
        for addr in [0x600A_9410, 0x600A_9408, 0x600A_94B8, 0x600A_940C, 0x600A_9400, 0x600A_9804] { n.check(addr, 1); }
        assert!(n.take().is_empty());
        n.check(0x600A_9404, 1);
        n.check(0x600A_9404, 1);
        assert_eq!(n.take(), vec![BLE_RADIO_NOTE.to_string()]);
        n.check(0x600A_9404, 1);
        assert!(n.take().is_empty(), "once a run");
    }

    #[test]
    fn uart_ports_past_the_two_hp_uarts_have_no_pins() {
        let p = periph();
        assert_eq!(p.uart_pins(2), (None, None));
        assert_eq!(p.uart_baud(2), None);
        assert_eq!(p.uart_pins(255), (None, None));
    }
}
