//! Jumperly patch J37: the ESP32-C6 behind the Jumperly ABI. Part 1: pins, the GPIO inputs, two
//! UARTs and USB-Serial/JTAG, the linear ADC, the LEDC tap, the host reset and the slice yield
//! (the C3's J9 / J19 / J21 / J5 / J4 / J8 / J1-J2). Part 2: the I2C0 and SPI2 host bridges (J6 /
//! J7), RMT frames (J2), the Wi-Fi station link with the LAN and the MAC (J11 / J13 / J14), the
//! temperature sensor (J30) and the host log notes for sleep and TWAI. Not yet: BLE (None), host
//! I2S, octal flash (the trait's defaults); the MCPWM is not tapped.
//!
//! Register facts: ESP-IDF 5.5.5 as the Arduino-ESP32 3.3.12 core ships it
//! (`tools/esp32c6-libs/3.3.12/include/soc/esp32c6/`).
use crate::chip::{host_transfer, write_efuse_mac, HostI2c, JumperlyChip, PwmEvent};
use esp_periph::Dispatch;
use esp_soc::SocBus;
use esp32c6::jumperly::{pin_state, PinWatch, PINS};

/// Two HP UARTs (SOC_UART_HP_NUM 2, include/soc/soc_caps.h:511); USB-Serial/JTAG keeps port 3.
const C6_UARTS: u32 = 2;
const C6_ALL_PINS: u64 = (1u64 << PINS) - 1;
/// ADC1 CH0..6 = GPIO0..6 (include/soc/adc_channel.h:10-28; SOC_ADC_CHANNEL_NUM 7, soc_caps.h:104).
const C6_ADC_PINS: std::ops::RangeInclusive<u32> = 0..=6;
/// GPIO_FUNCn_IN_SEL_CFG: SIG_IN_SEL bit 7, IN_SEL [5:0] (register/soc/gpio_reg.h:2459-2476).
const SIG_IN_SEL: u32 = 1 << 7;
const IN_SEL: u32 = 0x3f;
/// I2C0's block in the C6's peripheral table, an optional device there (`Peripherals`'s
/// `device_set!`): after a host change its interrupt source and clock activity are re-read.
const I2C0_BLOCK: u32 = 0x04;

impl JumperlyChip for esp32c6::Machine {
    fn pins(&self) -> u32 { PINS as u32 }
    fn console_ports(&self) -> u32 { C6_UARTS }
    fn cpu_hz(&self) -> u64 { esp32c6::periph::CPU_HZ }
    fn booted_console(&mut self) -> &mut esp_soc::Console { &mut self.console }

    /// The C3's Jumperly mode, and the host log notes.
    fn jumperly_mode(&mut self) {
        self.web = None;
        self.console.raw = Some(Default::default());
        self.bus.pin_watch = Some(PinWatch::new(&self.bus.periph, C6_ALL_PINS));
        self.bus.rmt_tap = Some(Vec::new());
        self.bus.pwm_tap = Some(Default::default());
        self.bus.periph.adc.adc_linear = true;
        self.bus.periph.adc.chip_temp.on = true;   // J30: 25 °C until the host sets another
        self.bus.notes = Some(Default::default());
    }

    fn set_pin_watch(&mut self, mask: u64) -> bool {
        let Some(w) = &mut self.bus.pin_watch else { return false };
        w.mask = mask & C6_ALL_PINS;
        true
    }

    fn pin_state(&self, pin: u32) -> u32 { pin_state(&self.bus.periph, pin as usize) }

    fn take_pin_events(&mut self) -> Vec<(u64, u8, u32)> {
        self.bus.pin_watch.as_mut().map(|w| std::mem::take(&mut w.events)).unwrap_or_default()
    }

    /// A floating net reads low, as on the C3 (the export's contract).
    fn gpio_set_input(&mut self, pin: u8, level: Option<bool>) { self.bus.gpio_set_input(pin, level.unwrap_or(false)); }

    /// The pad a matrix input reads; 255 for none, and for the constant inputs past GPIO30.
    fn gpio_in_pin(&self, signal: u32) -> u32 {
        match self.bus.periph.gpio.func_in_sel.get(signal as usize).copied() {
            Some(sel) if sel & SIG_IN_SEL != 0 && (sel & IN_SEL) < PINS as u32 => sel & IN_SEL,
            _ => 255,
        }
    }

    fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>) { self.bus.periph.uart_pins(port) }
    fn uart_baud(&self, port: u8) -> Option<u32> { self.bus.periph.uart_baud(port) }

    fn uart_in(&mut self, port: u32, data: &[u8]) -> Option<u32> {
        match port {
            p if p < C6_UARTS => {
                let n = data.len().min(self.bus.periph.uart[p as usize].rx_free());
                if n > 0 { self.bus.uart_input(p as usize, &data[..n]); }
                Some(n as u32)
            }
            crate::jumperly::USB_PORT => { self.bus.serial_input(data); Some(data.len() as u32) }
            _ => None,
        }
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

    fn adc_set(&mut self, gpio: u32, mv: u32) -> bool {
        if !C6_ADC_PINS.contains(&gpio) { return false; }
        if self.bus.pin_watch.is_none() { return false; }
        self.bus.analog_set(gpio as u8, esp_periph::AnalogSource::Const(mv as f32 / 1000.0));
        true
    }

    fn reset(&mut self) { crate::machine::reboot(self); }

    /// One I2C controller (SOC_HP_I2C_NUM 1, include/soc/soc_caps.h:246) and SPI2, the one general
    /// purpose SPI (SOC_SPI_PERIPH_NUM 2 with SPI1 for the flash, soc_caps.h:400), as on the C3.
    fn bus_host(&mut self, i2c: bool, spi: bool) {
        self.bus.i2c_host = i2c;
        let mut finished = self.bus.periph.i2c.set_defer(i2c);
        if finished { self.bus.periph.refresh_optional(I2C0_BLOCK); }
        self.bus.spi_host = spi;
        if !spi {
            if let Some(t) = self.bus.periph.spi2.host_wait.take() { self.bus.periph.spi2.finish_transfer(t, &[]); finished = true; }
        }
        if finished { self.bus.irq_dirty = true; }
    }

    fn bus_pending(&self) -> bool {
        self.bus.periph.i2c.is_deferred() || self.bus.periph.spi2.host_wait.is_some()
    }

    fn bus_service(&mut self) -> u32 {
        let mut n = 0;
        let mut host = HostI2c { bus: 0 };
        if self.bus.periph.i2c.service(&mut host) {
            self.bus.periph.refresh_optional(I2C0_BLOCK);
            n += 1;
        }
        if let Some(t) = self.bus.periph.spi2.host_wait.take() {
            let rx = host_transfer(2, &t.tx, t.rx_len);
            self.bus.periph.spi2.finish_transfer(t, &rx);
            n += 1;
        }
        if n > 0 { self.bus.irq_dirty = true; }
        n
    }

    fn flush_ticks(&mut self) -> u64 {
        esp_soc::SocBus::flush_ticks(&mut self.bus);
        self.bus.cycles
    }

    fn wifi_link(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.bus.periph.wifi_mac.link) }

    /// The C6's BLOCK1 has the C3's MAC layout: EFUSE_RD_MAC_SPI_SYS_0_REG (0x44) MAC_0, the low 32
    /// bits, and EFUSE_RD_MAC_SPI_SYS_1_REG (0x48) MAC_1 in bits 15:0 below MAC_EXT
    /// (register/soc/efuse_reg.h:618-647). The eFuse survives a chip reset (`reboot`).
    fn set_mac(&mut self, mac: [u8; 6]) -> bool {
        self.mac = mac;
        write_efuse_mac(&mut self.bus.periph.efuse, mac);
        true
    }

    /// BLE on the C6 is a later task.
    fn ble(&mut self) -> Option<&mut esp_soc::ble::vhci::Ble> { None }

    /// J30: TSENS_OUT of APB_SARADC_APB_TSENS_CTRL_REG (register/soc/apb_saradc_reg.h:733-743), its
    /// range from the analog register before each read (`esp32c6::periph`'s `tsens_range`).
    fn chip_temp_set(&mut self, centi: i32) -> bool { self.bus.periph.adc.chip_temp.set(centi) }

    fn take_notes(&mut self) -> Vec<String> { self.bus.notes.as_mut().map(esp32c6::jumperly::Notes::take).unwrap_or_default() }
}
