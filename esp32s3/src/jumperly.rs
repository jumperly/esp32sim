//! Jumperly patch J2: the pin view a circuit simulator needs. For every watched pin the bus records
//! its drive state (GPIO out/enable, IO_MUX pulls and input enable, open drain, matrix signal) with
//! the cycle it changed at, and asks `Machine::run` to end the slice so the host can answer before
//! the guest reads the pin again.
use crate::periph::Peripherals;
use crate::pwm::PwmTap;
use esp_soc::power::{system_cpu_mhz, latched, Pad, Pads, LET_GO};

pub const PINS: usize = 49;

/// Bits of a pin state word.
pub mod state {
    pub const OUT: u32 = 1 << 0;
    pub const ENABLE: u32 = 1 << 1;
    pub const PULL_UP: u32 = 1 << 2;
    pub const PULL_DOWN: u32 = 1 << 3;
    pub const OPEN_DRAIN: u32 = 1 << 4;
    pub const INPUT_ENABLE: u32 = 1 << 5;
    /// GPIO matrix output signal (`func_out_sel & 0x1ff`, 0x100 = plain GPIO) in bits 16..24.
    pub const SIGNAL_SHIFT: u32 = 16;
}

/// IO_MUX MCU_SEL, the pad's function: 1 is the GPIO matrix.
const MCU_SEL: u32 = 7 << 12;

/// The drive state of `pin`.
pub fn pin_state(p: &Peripherals, pin: usize) -> u32 {
    let g = &p.gpio;
    let bit = 1u64 << pin;
    let mux = p.io_mux.read(0x4 + 4 * pin as u32);          // IO_MUX_GPIOn_REG
    let signal = g.func_out_sel[pin] & 0x1ff;
    // A pad on the GPIO function (IO_MUX MCU_SEL 1) and the plain-GPIO selector (0x100) reports
    // the drive upstream's `PinRoutes::software_output` resolves: the output enable and its
    // inversion, the output inversion; undriven, it keeps its latch in OUT (the host reads OUT
    // only with ENABLE). Any other pad reports the raw latch and enable, as the IO_MUX reset value
    // is not modelled (0) and IDF's `gpio_set_direction` enables an output without touching it.
    let routes = esp_soc::pins::ChipPins::S3.routes(g, &p.io_mux);
    // Jumperly patch J56: a chip select of a GP-SPI reports the controller's own level.
    let select = if signal != 0x100 || mux & MCU_SEL > 1 << 12 { p.chip_select(pin) } else { None };
    let (out, enable) = if let Some((out, enable)) = p.twai_output_state(pin) {
        (out, enable)
    } else if let Some((_, level)) = select {
        (level, true)
    } else if signal == 0x100 && routes.function(pin, 1) {
        routes.software_output(pin as u8).map_or((g.out & bit != 0, false), |level| (level, true))
    } else { (g.out & bit != 0, g.enable & bit != 0) };
    let mut s = 0;
    if out { s |= state::OUT; }
    if enable { s |= state::ENABLE; }
    if mux & (1 << 8) != 0 { s |= state::PULL_UP; }        // FUN_PU
    if mux & (1 << 7) != 0 { s |= state::PULL_DOWN; }      // FUN_PD
    if mux & (1 << 9) != 0 { s |= state::INPUT_ENABLE; }   // FUN_IE
    if g.pin[pin] & (1 << 2) != 0 { s |= state::OPEN_DRAIN; } // GPIO_PINn.PAD_DRIVER
    s | (select.map_or(signal, |(signal, _)| signal) << state::SIGNAL_SHIFT)
}

/// Jumperly patch J56: a pin state that carries a chip select of SPI2 (FSPICS0..5) or SPI3
/// (SPI3_CS0..2; soc/esp32s3/include/soc/gpio_sig_map.h).
fn is_select(state: u32) -> bool { matches!(state >> state::SIGNAL_SHIFT, 110..=115 | 71 | 72 | 127) }

/// Jumperly patch J69: the CPU's clock, MHz.
pub fn cpu_mhz(p: &Peripherals) -> u32 { system_cpu_mhz(p.system.ram.read(0x60), p.system.ram.read(0x10)) }

/// Jumperly patch J69: the pads whose hold latch is set (`gpio_hold_en`): RTC_CNTL_PAD_HOLD_REG (+0xd8) for
/// GPIO0..21, RTC_CNTL_DIG_PAD_HOLD_REG (+0xdc) from GPIO21 at bit 0 (IDF v5.5.5
/// soc/esp32s3/register/soc/rtc_cntl_reg.h; hal/esp32s3/include/hal/gpio_ll.h). In deep sleep the digital ones
/// work only with the autohold of RTC_CNTL_DIG_ISO_REG (+0x94, `gpio_deep_sleep_hold_en`; driver/gpio.h).
pub fn holds(p: &Peripherals, asleep: bool) -> u64 {
    let r = &p.rtc.ram;
    let digital = if asleep && !Pad::autohold(r.read(0x94)) { 0 } else { u64::from(r.read(0xdc)) << 21 };
    u64::from(r.read(0xd8) & 0x3f_ffff) | digital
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
    const STRAPS: esp_soc::strap::StrapPins = esp_soc::strap::StrapPins::S3;
    fn strap_pads(&mut self) -> (&mut esp_periph::Gpio, &mut esp_periph::RegRam) { (&mut self.periph.gpio, &mut self.periph.io_mux) }
    fn has_circuit(&self) -> bool { self.pin_watch.is_some() }
}

/// Jumperly patch J57: software I2C on the pads (`esp_soc::soft_i2c`).
impl esp_soc::soft_i2c::SoftI2cBus for crate::bus::SocBus {
    const SOFT_PADS: u64 = esp_soc::pins::ChipPins::S3.valid;
    fn soft_pads(&mut self) -> &mut Option<esp_soc::soft_i2c::SoftPads> { &mut self.soft_i2c }
    fn pad_state(&self, pin: u8) -> u32 { pin_state(&self.periph, usize::from(pin)) }
    fn hide_pads(&mut self, pads: Vec<(u8, u32)>) {
        if let Some(w) = &mut self.pin_watch { w.hidden = pads; }
        self.slice_yield = true;
    }
}

/// Jumperly patch J66: the computer at the board's USB socket (`cdc_host`). The internal PHY behind
/// the socket belongs to USB-Serial/JTAG until a program gives it to the OTG core, as TinyUSB does.
impl crate::bus::SocBus {
    /// Between two slices: what the firmware has written to its serial port on the OTG core. The cable
    /// is plugged in once that core has the PHY: a program that stays on USB-Serial/JTAG pays nothing.
    pub fn poll_cdc_host(&mut self) -> Vec<u8> {
        use esp_soc::SocBus as _;
        let Some(mut host) = self.cdc_host.take() else { return Vec::new() };
        if !self.usb_host && self.periph.usb_phy_to_otg() { self.attach_usb_host(Default::default()).expect("the S3 has an OTG port"); }
        let read = if self.usb_host { self.usb_link().map(|link| host.poll(link)) } else { None };
        self.cdc_host = Some(host);
        read.unwrap_or_default()
    }

    /// Bytes typed at the computer, for the serial port of the OTG core; false while the PHY is
    /// USB-Serial/JTAG's, which takes them then.
    pub fn type_to_cdc(&mut self, data: &[u8]) -> bool {
        let Some(host) = self.cdc_host.as_mut().filter(|_| self.periph.usb_phy_to_otg()) else { return false };
        host.send(data);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::periph::Peripherals;

    /// Jumperly patch J66.
    #[test]
    fn the_computer_at_the_socket_talks_to_the_core_that_has_the_phy() {
        use emu_core::Bus as _;
        use esp_soc::SocBus as _;
        let mut b = crate::bus::SocBus::new(1 << 16, 0, [0; 6]);
        assert!(b.poll_cdc_host().is_empty() && !b.type_to_cdc(b"a"), "no computer outside Jumperly mode");
        b.cdc_host = Some(Default::default());
        b.poll_cdc_host();
        assert!(!b.type_to_cdc(b"a") && b.usb_link().is_none(), "USB-Serial/JTAG has the PHY at reset");
        b.write32(0x6000_8120, 3 << 19).unwrap();                        // RTC_CNTL_USB_CONF: SW_HW_USB_PHY_SEL, SW_USB_PHY_SEL
        assert!(b.type_to_cdc(b"b"));
        for _ in 0..2 { b.poll_cdc_host(); b.tick(240_000); }
        assert!(b.usb_link().is_some_and(|l| l.port().power && !l.port().connected), "the socket has its VBUS, the core no pull-up yet");
        b.write32(0x6000_8120, 1 << 20).unwrap();
        assert!(!b.type_to_cdc(b"c"), "back at USB-Serial/JTAG");
    }

    /// Jumperly patch J67: the FIFO windows of the OTG core from 0x60081000, and its interrupt
    /// after the reads and the writes that change it without a register of the core being written.
    #[test]
    fn the_otg_core_is_driven_through_its_fifo_windows() {
        use crate::periph::{SRC_USB_OTG, USB_OTG_BLOCK};
        use emu_core::Bus as _;
        use esp_periph::usb_otg::{DmaMemory, InReply, UsbFunction};
        use esp_periph::Dispatch as _;
        struct NoDma;
        impl DmaMemory for NoDma {
            fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), emu_core::Fault> { panic!("DMA") }
            fn write(&mut self, _: u32, _: &[u8]) -> Result<(), emu_core::Fault> { panic!("DMA") }
        }
        const OTG: u32 = 0x6008_0000;
        let mut b = crate::bus::SocBus::new(1 << 16, 0, [0; 6]);
        let asserted = |b: &crate::bus::SocBus| b.periph.source_status()[SRC_USB_OTG / 32] >> (SRC_USB_OTG % 32) & 1 == 1;
        b.write32(OTG + 0x08, 1 << 7 | 1).unwrap();                      // GAHBCFG: the interrupt, TXFE for an empty FIFO, no DMA
        b.write32(OTG + 0x18, 1 << 4 | 1 << 18 | 1 << 19).unwrap();      // GINTMSK: RXFLVL, IEPINT, OEPINT
        b.write32(OTG + 0x81c, 1 << 16 | 3).unwrap();                    // DAINTMSK: OUT 0, IN 0 and 1
        b.write32(OTG + 0x814, 1 << 3).unwrap();                         // DOEPMSK: SETUP
        b.periph.usb_otg.setup(&mut NoDma, [0x80, 6, 0, 1, 0, 0, 18, 0]);
        assert_eq!(b.periph.usb_otg.token_in(&mut NoDma, 0, 64), InReply::Nak);
        b.periph.refresh_optional(USB_OTG_BLOCK);                        // as after the cable's work
        assert!(asserted(&b), "RXFLVL");
        assert_eq!(b.read32(OTG + 0x20).unwrap(), 6 << 17 | 8 << 4, "GRXSTSP: the SETUP");
        assert_eq!((b.read32(OTG + 0x1000).unwrap(), b.read32(OTG + 0x1ffc).unwrap()), (0x0100_0680, 0x0012_0000), "any address of a window");
        assert_eq!(b.read32(OTG + 0x20).unwrap(), 4 << 17, "the end of the setup phase");
        assert!(asserted(&b), "its pop raised DOEPINT0.SETUP");
        b.write32(OTG + 0xb08, 1 << 3).unwrap();
        assert!(!asserted(&b), "the FIFO is empty and the interrupt cleared");
        for (ep, window) in [(0, 0x1000), (1, 0x2000)] {
            b.write32(OTG + 0x910 + 0x20 * ep, 1 << 19 | 4).unwrap();    // DIEPTSIZn: one packet of 4 bytes
            if ep == 1 { b.write32(OTG + 0x920, 1 << 22 | 2 << 18 | 1 << 15 | 64).unwrap(); }
            let ctl = b.read32(OTG + 0x900 + 0x20 * ep).unwrap();
            b.write32(OTG + 0x900 + 0x20 * ep, ctl | 1 << 31 | 1 << 26).unwrap();
            b.write32(OTG + 0x834, 1 << ep).unwrap();                    // DIEPEMPMSK
            assert!(asserted(&b), "TXFE of IN{ep}");
            b.write32(OTG + window, 0x0403_0201 + ep).unwrap();
            assert!(!asserted(&b), "the FIFO of IN{ep} holds the packet");
            let InReply::Data(data, _) = b.periph.usb_otg.token_in(&mut NoDma, ep as u8, 64) else { panic!("IN{ep} NAKs") };
            assert_eq!(data, [1 + ep as u8, 2, 3, 4]);
        }
        // the last endpoint of the core has the last window
        b.periph.usb_otg.setup(&mut NoDma, [1, 2, 3, 4, 5, 6, 7, 8]);
        b.read32(OTG + 0x20).unwrap();
        assert_eq!(b.read32(OTG + 0x7000).unwrap(), 0x0403_0201);
    }

    fn periph() -> Peripherals { Peripherals::new([0; 6]) }

    #[test]
    fn pin_state_reflects_gpio_iomux_and_matrix() {
        let mut p = periph();
        assert_eq!(pin_state(&p, 2), 0x100 << state::SIGNAL_SHIFT);     // reset: plain GPIO, input, no pulls
        p.gpio.write(0x24, 1 << 2);                                      // ENABLE_W1TS
        p.gpio.write(0x8, 1 << 2);                                       // OUT_W1TS
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE);
        p.io_mux.write(0x4 + 4 * 4, (1 << 8) | (1 << 9));                // GPIO4: FUN_PU | FUN_IE
        assert_eq!(pin_state(&p, 4) & 0xffff, state::PULL_UP | state::INPUT_ENABLE);
        p.io_mux.write(0x4 + 4 * 5, 1 << 7);                             // GPIO5: FUN_PD
        assert_eq!(pin_state(&p, 5) & 0xffff, state::PULL_DOWN);
        p.gpio.write(0x74 + 4 * 6, 1 << 2);                              // GPIO_PIN6.PAD_DRIVER
        assert_eq!(pin_state(&p, 6) & 0xffff, state::OPEN_DRAIN);
        p.gpio.write(0x554 + 4 * 48, 81);                                // GPIO48 <- matrix signal 81
        assert_eq!(pin_state(&p, 48) >> state::SIGNAL_SHIFT, 81);
    }

    /// A pad on the GPIO function reports the drive `PinRoutes::software_output` resolves:
    /// OUT_INV_SEL (bit 9) inverts the level, OEN_INV_SEL (bit 11) the enable (IDF v5.5.4
    /// components/soc/esp32s3/register/soc/gpio_reg.h:7790-7813); off the GPIO function the raw latch.
    #[test]
    fn a_gpio_function_pad_reports_the_inverted_drive() {
        let mut p = periph();
        p.gpio.write(0x24, 1 << 2);                                      // ENABLE_W1TS
        p.gpio.write(0x8, 1 << 2);                                       // OUT_W1TS
        p.gpio.write(0x554 + 4 * 2, 0x100 | (1 << 9));                   // GPIO2: plain GPIO, OUT_INV_SEL
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "MCU_SEL 0: the raw latch");
        p.io_mux.write(0x4 + 4 * 2, 1 << 12);                            // MCU_SEL 1: GPIO
        assert_eq!(pin_state(&p, 2) & 0xffff, state::ENABLE, "OUT_INV_SEL: driven low");
        p.gpio.write(0x554 + 4 * 2, 0x100 | (1 << 11));                  // OEN_INV_SEL
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT, "OEN_INV_SEL with ENABLE: not driven");
        p.gpio.write(0x28, 1 << 2);                                      // ENABLE_W1TC
        assert_eq!(pin_state(&p, 2) & 0xffff, state::OUT | state::ENABLE, "OEN_INV_SEL without ENABLE: driven high");
        assert_eq!(pin_state(&p, 2) >> state::SIGNAL_SHIFT, 0x100);
    }

    #[test]
    fn pin_watch_records_changes_of_watched_pins_only() {
        let mut p = periph();
        let mut w = PinWatch::new(&p, (1 << 2) | (1 << 4));
        assert!(!w.check(&p, 10));                                       // nothing changed yet
        p.gpio.write(0x24, (1 << 2) | (1 << 3));                         // enable GPIO2 and (unwatched) GPIO3
        assert!(w.check(&p, 20));
        assert_eq!(w.events, vec![(20, 2, state::ENABLE | (0x100 << state::SIGNAL_SHIFT))]);
        w.events.clear();
        // releasing the line keeps the visible level (out = 0) but must still be reported
        p.gpio.write(0x28, 1 << 2);                                      // ENABLE_W1TC
        p.io_mux.write(0x4 + 4 * 2, 1 << 8);                             // pull-up on
        assert!(w.check(&p, 30));
        assert_eq!(w.events, vec![(30, 2, state::PULL_UP | (0x100 << state::SIGNAL_SHIFT))]);
        assert!(!w.check(&p, 40));
    }
}
