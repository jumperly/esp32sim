//! Jumperly patch J76: the strapping pins of the S3, the C3 and the C6, read from the circuit of the host.
//!
//! A Chip Reset (the supply, the EN pin) latches the levels of these pads into GPIO_STRAPPING, by which the mask ROM
//! picks the boot mode; "the states of latches cannot be changed in any other way", so a program that restarts itself
//! with BOOT held starts again (Technical Reference Manuals, S3 v1.8 chapter 8, C3 v1.4 chapter 7, C6 v1.2 chapter 9,
//! and the reset sources in the chapter before). The classic ESP32 has its own: `esp32::periph::strap_from_pads` (J28).
use esp_periph::{Gpio, RegRam};

/// A pad that a Chip Reset reads into a bit of GPIO_STRAPPING. `alone` is its level with nothing connected: by the
/// pull the reset turns on (`pulled`), or, where the pad floats, as the real board named at `StrapPins` read it.
struct Strap { pin: u8, bit: u8, alone: bool, pulled: bool }
const fn pulled(pin: u8, bit: u8, up: bool) -> Strap { Strap { pin, bit, alone: up, pulled: true } }
const fn floating(pin: u8, bit: u8, alone: bool) -> Strap { Strap { pin, bit, alone, pulled: false } }

/// The strapping pins of a chip: the bits by GPIO_STRAP_REG of the manuals, the pulls by their tables "Default
/// Configuration of Strapping Pins" and by IO_MUX of an S3 at reset (hw/reset-regs.txt: GPIO0 0xb00, GPIO45 and
/// GPIO46 0xa80).
pub struct StrapPins { pads: &'static [Strap], fixed: u32 }
impl StrapPins {
    /// Bits 0 and 1 are GPIO2 and GPIO1: SPI Download Boot wants GPIO1 high and GPIO2 low (table 8.2-1), and the ROM
    /// takes the word 6 for it. Alone 0x08: docs/evidence/ccount-reset/s3-hello-reboot.txt.
    pub const S3: Self = Self {
        pads: &[floating(2, 0, false), floating(1, 1, false), pulled(46, 2, false), pulled(0, 3, true), pulled(45, 4, false), floating(3, 5, false)],
        fixed: 0,
    };
    /// Bit 1 is GPIO3, in the same way (table 7.2-1 and the ROM's word 1). Alone 0x0d: hw/c3-hello-world-real.txt.
    pub const C3: Self = Self { pads: &[floating(2, 0, true), floating(3, 1, false), floating(8, 2, true), pulled(9, 3, true)], fixed: 0 };
    /// MTMS is GPIO4 and MTDI GPIO5. The manual tells nothing of bits 0 and 1. Alone 0x6e: hw/c6-hello-world-real.txt.
    pub const C6: Self = Self {
        pads: &[floating(8, 2, true), pulled(9, 3, true), floating(15, 4, false), floating(4, 5, true), floating(5, 6, true)],
        fixed: 0b10,
    };

    /// GPIO_STRAP_REG as the latches take it from the pads now.
    fn sample(&self, gpio: &Gpio) -> u32 {
        self.pads.iter().fold(self.fixed, |word, p| word | u32::from(gpio.driven(p.pin).unwrap_or(p.alone)) << p.bit)
    }

    /// The pads after a reset: their pulls (IO_MUX FUN_WPU bit 8, FUN_WPD bit 7) are on until the program sets the
    /// pad. `chip_reset`: the latches sample too.
    pub fn reset(&self, gpio: &mut Gpio, io_mux: &mut RegRam, chip_reset: bool) {
        for p in self.pads.iter().filter(|p| p.pulled) {
            let pull = if p.alone { 1 << 8 } else { 1 << 7 };
            io_mux.write(4 + 4 * u32::from(p.pin), pull);
            gpio.set_pad(p.pin, pull);
        }
        gpio.input_changes.clear();
        if chip_reset { gpio.strap = self.sample(gpio); }
    }
}

/// The bus of a chip whose strapping pins follow the circuit in Jumperly mode.
pub trait StrapBus: crate::SocBus {
    const STRAPS: StrapPins;
    /// The GPIO block and IO_MUX.
    fn strap_pads(&mut self) -> (&mut Gpio, &mut RegRam);
    /// Jumperly mode: the host gives the pads the levels of its circuit.
    fn has_circuit(&self) -> bool;

    fn reset_straps(&mut self, chip_reset: bool) {
        let (gpio, io_mux) = self.strap_pads();
        Self::STRAPS.reset(gpio, io_mux, chip_reset);
    }

    /// The power-on reset: until the first instruction runs, the strap follows what the host puts on the pads.
    fn power_on_strap(&mut self) {
        if self.cycles() != 0 || !self.has_circuit() { return; }
        let (gpio, _) = self.strap_pads();
        gpio.strap = Self::STRAPS.sample(gpio);
    }

    /// Nothing in the circuit drives `pin`. The program reads 0 there, as from a level 0; the strap is what the pad
    /// shows alone.
    fn gpio_float_input(&mut self, pin: u8) {
        self.gpio_set_input(pin, false);
        self.strap_pads().0.float(pin);
        self.power_on_strap();
    }
}
