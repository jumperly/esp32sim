//! Jumperly patch J28: the ESP32-C3 behind the Jumperly ABI (the bodies of the C3 branches of the
//! J9 exports): two UARTs and USB-Serial/JTAG, PWM from LEDC, one I2C controller and the SPI2
//! bridge; no host I2S, no octal flash (the trait's defaults).
use crate::chip::{host_transfer, read_flash, soft_i2c_host, write_efuse_mac, HostI2c, JumperlyChip, PwmEvent};
use esp_soc::soft_i2c::SoftI2cBus;
use esp_soc::strap::StrapBus;
use esp_soc::SocBus;
use esp32c3::jumperly::{pin_state, PinWatch, PINS};

/// Jumperly patch J9: the C3 has two UARTs; its USB-Serial/JTAG keeps the port number 3.
const C3_UARTS: u32 = 2;
const C3_ALL_PINS: u64 = (1u64 << PINS) - 1;

impl JumperlyChip for esp32c3::Machine {
    fn pins(&self) -> u32 { PINS as u32 }
    fn console_ports(&self) -> u32 { C3_UARTS }
    fn cpu_hz(&self) -> u64 { esp32c3::periph::CPU_HZ }
    fn booted_console(&mut self) -> &mut esp_soc::Console { &mut self.console }

    /// J9: the S3's Jumperly mode. Jumperly patch J50: the SAR ADC reads like a typical chip, as without it.
    fn jumperly_mode(&mut self) {
        self.web = None;
        self.console.raw = Some(Default::default());
        self.bus.reset_straps(true);   // Jumperly patch J76: before the pin watch looks at the pads
        self.bus.pin_watch = Some(PinWatch::new(&self.bus.periph, C3_ALL_PINS));
        self.bus.rmt_tap = Some(Vec::new());
        self.bus.periph.rmt.rmt.timing = Some(Box::default()); // Jumperly patch J78
        self.bus.pwm_tap = Some(Default::default());   // Jumperly patch J4
        self.bus.periph.adc.chip_temp.on = true; // Jumperly patch J30: 25 °C until the host sets another
    }

    fn set_pin_watch(&mut self, mask: u64) -> bool {
        let Some(w) = &mut self.bus.pin_watch else { return false };
        w.mask = mask & C3_ALL_PINS;
        true
    }

    fn pin_state(&self, pin: u32) -> u32 {
        let (p, pin) = (&self.bus.periph, pin as usize);
        self.bus.pin_watch.as_ref().map_or_else(|| pin_state(p, pin), |w| w.shown(p, pin))   // Jumperly patch J69
    }

    fn take_pin_events(&mut self) -> Vec<(u64, u8, u32)> {
        self.bus.pin_watch.as_mut().map(|w| std::mem::take(&mut w.events)).unwrap_or_default()
    }

    fn gpio_set_input(&mut self, pin: u8, level: Option<bool>) {
        match self.bus.soft_i2c_input(pin, level == Some(true)).or(level) {   // Jumperly patch J57
            Some(level) => self.bus.gpio_set_input(pin, level),
            None => self.bus.gpio_float_input(pin),   // Jumperly patch J76
        }
    }

    /// Jumperly patch J57.
    fn soft_i2c(&mut self, sda: u8, scl: u8, on: bool) -> bool { self.bus.set_soft_i2c(sda, scl, on) }

    /// Jumperly patch J19: the C3 has SIG_IN_SEL at bit 6 and the pad in bits 0..4 (the S3: 7, 0..5).
    fn gpio_in_pin(&self, signal: u32) -> u32 {
        match self.bus.periph.gpio.func_in_sel.get(signal as usize).copied() { Some(sel) if sel & 0x40 != 0 => sel & 0x1f, _ => 255 }
    }

    fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>) { self.bus.periph.uart_pins(port) }
    fn spi_pads(&self, host: u8) -> [Option<u8>; 3] { if host == 2 { self.bus.periph.spi_pads() } else { [None; 3] } }
    // Jumperly patch J77: I2S0 provides serial TX slots without a host PCM receiver.
    fn i2s_wire(&mut self, port: u32) -> Option<&mut esp_periph::i2s::TxWire> {
        (port == 0).then_some(&mut self.bus.periph.i2s0.wire)
    }
    // Jumperly patch J77: serial output format and clock (see esp32sim_uart_format, esp32sim_spi_hz).
    fn spi_clock(&mut self, host: u32) -> Option<(u32, u32)> {
        (host == 2).then(|| (self.bus.periph.spi2.read(0x0c), 15))
    }
    fn spi_reverse(&mut self, host: u32) -> bool {
        host == 2 && self.bus.periph.spi2.read(0x08) & (1 << 26) != 0
    }
    fn uart_conf(&mut self, port: u32) -> Option<(u32, u32)> {
        self.bus.periph.uart.get_mut(port as usize).map(|u| (u.read(0x20), 22))
    }
    fn uart_baud(&self, port: u8) -> Option<u32> { self.bus.periph.uart_baud(port) }

    fn uart_in(&mut self, port: u32, data: &[u8]) -> Option<u32> {
        match port {
            p if p < C3_UARTS => {
                let n = data.len().min(self.bus.periph.uart[p as usize].rx_free());
                if n > 0 { self.bus.uart_input(p as usize, &data[..n]); }
                Some(n as u32)
            }
            crate::jumperly::USB_PORT => { self.bus.serial_input(data); Some(data.len() as u32) }
            _ => None,
        }
    }

    // Jumperly patch J78. Mirror the TX routing in deliver_rmt_frames.
    fn rmt_active(&self, pin: u8) -> bool {
        let p = &self.bus.periph;
        let pins = esp_soc::pins::ChipPins::C3.routes(&p.gpio, &p.io_mux);
        (0..2).any(|ch| p.rmt.rmt.transmitting(ch) &&
            pins.output_pins(51 + ch as u32).any(|output| output == pin))
    }

    // Jumperly patch J78. Optional timings in the order of the RMT tap.
    fn take_rmt_timing(&mut self) -> Vec<std::sync::Arc<[u16]>> {
        self.bus.periph.rmt.rmt.timing.as_mut().map(|t| t.take()).unwrap_or_default()
    }

    fn take_rmt(&mut self) -> Vec<(u64, u8, Vec<bool>)> {
        self.bus.rmt_tap.as_mut().map(std::mem::take).unwrap_or_default()
    }

    fn take_pwm(&mut self) -> Vec<PwmEvent> {
        let Some(tap) = self.bus.pwm_tap.as_mut() else { return Vec::new() };
        std::mem::take(&mut tap.events).into_iter()
            .map(|(cycle, o)| PwmEvent { cycle, signal: o.signal, enabled: o.enabled, idle_high: o.idle_high, freq: o.freq, duty: o.duty })
            .collect()
    }

    /// GPIO0..4 = ADC1 CH0..4, GPIO5 = ADC2 CH0.
    fn adc_set(&mut self, gpio: u32, mv: u32) -> bool {
        if !(0..=5).contains(&gpio) { return false; }
        if self.bus.pin_watch.is_none() { return false; }
        self.bus.periph.adc.analog.set(gpio as u8, esp_periph::AnalogSource::Const(mv as f32 / 1000.0));
        true
    }

    /// EN (CHIP_PU) low resets the whole chip, as on the C6 (J37): Jumperly patch J69 starts the RTC domain
    /// again too, so the ROM finds the power-on cause and the pads lose their holds.
    fn reset(&mut self) {
        self.bus.periph.rtc.chip_reset();
        crate::machine::reboot(self);
    }

    /// Jumperly patch J69.
    fn power(&self) -> [f64; 5] { crate::chip::power_of(self, &self.bus.power, esp32c3::jumperly::cpu_mhz(&self.bus.periph)) }

    /// Jumperly patch J69, in Jumperly mode only.
    fn take_notes(&mut self) -> Vec<String> { if self.bus.pin_watch.is_some() { self.bus.sleep_notes.take() } else { Vec::new() } }

    /// One I2C controller and SPI2.
    fn bus_host(&mut self, i2c: bool, spi: bool) {
        self.bus.i2c_host = i2c;
        self.bus.set_soft_i2c_host(i2c.then(soft_i2c_host));   // Jumperly patch J57
        let mut finished = self.bus.periph.i2c.set_defer(i2c);
        self.bus.spi_host = spi;
        if !spi { finished |= self.bus.finish_spi_host(&[]); }
        if finished { self.bus.irq_dirty = true; }
    }

    fn bus_pending(&self) -> bool {
        self.bus.periph.i2c.is_deferred() || self.bus.periph.spi2.host_wait.is_some()
    }

    fn bus_service(&mut self) -> u32 {
        let mut n = 0;
        let mut host = HostI2c { bus: 0 };
        if self.bus.periph.i2c.service(&mut host) { n += 1; }
        if let Some(t) = &self.bus.periph.spi2.host_wait {
            let rx = host_transfer(2, &t.phases.wire(&t.tx, t.rx_len));
            self.bus.finish_spi_host(&rx);
            n += 1;
        }
        if n > 0 { self.bus.irq_dirty = true; }
        n
    }

    fn flush_ticks(&mut self) -> u64 {
        esp_soc::SocBus::flush_ticks(&mut self.bus);
        self.bus.cycles
    }

    fn wifi_link(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.bus.periph.wifi.link) }

    fn set_mac(&mut self, mac: [u8; 6]) -> bool {
        self.mac = mac;
        write_efuse_mac(&mut self.bus.periph.efuse, mac);
        true
    }

    fn ble(&mut self) -> Option<&mut dyn esp_soc::ble::peer::AirPort> { Some(&mut self.bus.ble) }

    /// Jumperly patch J30: APB_SARADC_APB_TSENS_CTRL's TSENS_OUT.
    fn chip_temp_set(&mut self, centi: i32) -> bool { self.bus.periph.adc.chip_temp.set(centi) }

    /// Jumperly patch J44: the flash array and SPI1's changed sectors (marked in SPI1 apart from
    /// the dirty ranges `run_spi` clears); the VHCI hook's bytes read as the original.
    fn flash_len(&self) -> usize { self.bus.flash.len() }
    fn flash_read(&self, off: usize, out: &mut [u8]) -> bool { read_flash(&self.bus.flash, self.bus.ble.original_flash.as_ref(), off, out) }
    fn take_flash_sectors(&mut self) -> Vec<u32> { self.bus.periph.spi1.flash_sectors.take() }
}
