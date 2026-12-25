use crate::periph::Peripherals;
use esp_soc::{board::SpiPins, pins::{ChipPins, NativeSpi}};

/// CLK, MISO, MOSI, CS0..5 of SPI2 in the GPIO matrix, and its two IO_MUX sets.
const SPI2_SIGNALS: [u32; 9] = [101, 102, 103, 110, 111, 112, 113, 114, 115];
const SPI2_NATIVE: &NativeSpi = &[(4, 12, 11, 13, &[10]), (2, 36, 35, 37, &[34])];
const NO_SIGNAL: u32 = u32::MAX;
/// SPI3 has no IO_MUX pins on the S3, only the matrix: SPI3_CLK 66, SPI3_Q 67, SPI3_D 68,
/// SPI3_CS0..2 71, 72, 127 (IDF v5.5.5 components/soc/esp32s3/include/soc/gpio_sig_map.h:136-147,
/// :226; v4.4.8 :144-155, :234 the same). The controller's CS3..5 enables select nothing.
const SPI3_SIGNALS: [u32; 9] = [66, 67, 68, 71, 72, 127, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL];

impl Peripherals {
    pub(crate) fn i2c_pin(&self, signal: usize) -> Option<u8> { ChipPins::S3.routes(&self.gpio, &self.io_mux).i2c_pin(signal) }
    pub(crate) fn spi2_pins(&self) -> SpiPins {
        ChipPins::S3.routes(&self.gpio, &self.io_mux).spi_pins(&self.spi2, SPI2_SIGNALS, 256, SPI2_NATIVE)
    }
    pub(crate) fn spi3_pins(&self) -> SpiPins {
        ChipPins::S3.routes(&self.gpio, &self.io_mux).spi_pins(&self.spi3, SPI3_SIGNALS, 256, &[])
    }
    /// Jumperly patch J56: the (CLK, MOSI, MISO) pads of GP-SPI `host` 2 or 3.
    pub fn spi_pads(&self, host: u8) -> [Option<u8>; 3] {
        let routes = ChipPins::S3.routes(&self.gpio, &self.io_mux);
        match host {
            2 => routes.spi_pads([SPI2_SIGNALS[0], SPI2_SIGNALS[1], SPI2_SIGNALS[2]], SPI2_NATIVE),
            3 => routes.spi_pads([SPI3_SIGNALS[0], SPI3_SIGNALS[1], SPI3_SIGNALS[2]], &[]),
            _ => [None; 3],
        }
    }
    /// Jumperly patch J56: the chip select a GP-SPI drives on `pin`: its matrix signal, on an IO_MUX
    /// pad too, and its level.
    pub(crate) fn chip_select(&self, pin: usize) -> Option<(u32, bool)> {
        let routes = ChipPins::S3.routes(&self.gpio, &self.io_mux);
        if let Some(n) = routes.spi_select(pin, &SPI2_SIGNALS[3..], SPI2_NATIVE) {
            return Some((SPI2_SIGNALS[3 + n], self.spi2.cs_level(n)));
        }
        routes.spi_select(pin, &SPI3_SIGNALS[3..6], &[]).map(|n| (SPI3_SIGNALS[3 + n], self.spi3.cs_level(n)))
    }
    /// Jumperly patches J19 / J21: the (TX, RX) pads of UART `port` (0..2) from upstream's route
    /// (the GPIO matrix or the UART's IO_MUX pads; the lowest TX pad when it fans out).
    pub fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>) {
        if port > 2 { return (None, None); }
        let r = self.uart_route(port as usize);
        ((r.tx_pins != 0).then(|| r.tx_pins.trailing_zeros() as u8), r.rx_pin)
    }
    /// Jumperly patch J21: the baud UART `port` (0..2) is set to, if its clock and divider are.
    pub fn uart_baud(&self, port: u8) -> Option<u32> {
        if port > 2 { return None; }
        self.uart_route(port as usize).baud
    }
    /// GP-SPI `host` 2 (SPI2, FSPI) or 3 (SPI3, HSPI).
    pub fn gpspi(&self, host: u8) -> &esp_periph::GpSpi { if host == 3 { &self.spi3 } else { &self.spi2 } }
    pub fn gpspi_mut(&mut self, host: u8) -> &mut esp_periph::GpSpi { if host == 3 { &mut self.spi3 } else { &mut self.spi2 } }
}
