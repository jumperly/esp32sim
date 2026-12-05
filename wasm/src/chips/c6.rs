//! Jumperly patch J37: the ESP32-C6 behind the Jumperly ABI, part 1: pins, the GPIO inputs, two
//! UARTs and USB-Serial/JTAG, the linear ADC, the LEDC tap, the host reset and the slice yield
//! (the C3's J9 / J19 / J21 / J5 / J4 / J8 / J1-J2). Not yet: the I2C / SPI bridges, RMT frames,
//! the Wi-Fi link and MAC, the temperature sensor and BLE (the trait's defaults or None).
//!
//! Register facts: ESP-IDF 5.5.5 as the Arduino-ESP32 3.3.12 core ships it
//! (`tools/esp32c6-libs/3.3.12/include/soc/esp32c6/`).
use crate::chip::{JumperlyChip, PwmEvent};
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

impl JumperlyChip for esp32c6::Machine {
    fn pins(&self) -> u32 { PINS as u32 }
    fn console_ports(&self) -> u32 { C6_UARTS }
    fn cpu_hz(&self) -> u64 { esp32c6::periph::CPU_HZ }
    fn booted_console(&mut self) -> &mut esp_soc::Console { &mut self.console }

    /// The C3's Jumperly mode without the RMT tap and the temperature sensor (part 2).
    fn jumperly_mode(&mut self) {
        self.web = None;
        self.console.raw = Some(Default::default());
        self.bus.pin_watch = Some(PinWatch::new(&self.bus.periph, C6_ALL_PINS));
        self.bus.pwm_tap = Some(Default::default());
        self.bus.periph.adc.adc_linear = true;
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

    /// RMT frames are part 2.
    fn take_rmt(&mut self) -> Vec<(u64, u8, Vec<bool>)> { Vec::new() }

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

    /// The bus bridges are part 2: nothing waits for the host.
    fn bus_host(&mut self, i2c: bool, spi: bool) { let _ = (i2c, spi); }
    fn bus_service(&mut self) -> u32 { 0 }

    fn flush_ticks(&mut self) -> u64 {
        esp_soc::SocBus::flush_ticks(&mut self.bus);
        self.bus.cycles
    }

    /// The station link is part 2: the Wi-Fi exports answer as without an access point.
    fn wifi_link(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { None }

    /// BLE on the C6 is a later task.
    fn ble(&mut self) -> Option<&mut esp_soc::ble::vhci::Ble> { None }
}
