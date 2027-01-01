//! Jumperly patch J37: the ESP32-C6 behind the Jumperly ABI. Part 1: pins, the GPIO inputs, two
//! UARTs and USB-Serial/JTAG, the ADC pads, the LEDC tap, the host reset (a chip reset: the
//! power-on cause and the LP domain anew) and the slice yield (the C3's J9 / J19 / J21 / J5 / J4 /
//! J8 / J1-J2). Part 2: the I2C0 and SPI2 host bridges (J6 / J7), RMT frames (J2), the Wi-Fi
//! station link with the LAN and the MAC (J11 / J13 / J14), the temperature sensor (J30) and the
//! host log notes for sleep and TWAI. J39: the LP UART (`Serial2`) as a port with nothing
//! connected, and its note. J40: the BLE air between boards (J26) on the native NimBLE transport;
//! without the ELF the controller's AES block ends each encryption at once, with the `bluetooth`
//! note. Not yet: host I2S, octal flash (the trait's defaults); the MCPWM is not tapped.
//!
//! Register facts: ESP-IDF 5.5.5 as the Arduino-ESP32 3.3.12 core ships it
//! (`tools/esp32c6-libs/3.3.12/include/soc/esp32c6/`).
use crate::chip::{host_transfer, read_flash, soft_i2c_host, write_efuse_mac, HostI2c, JumperlyChip, PwmEvent};
use esp_periph::Dispatch;
use esp_soc::soft_i2c::SoftI2cBus;
use esp_soc::strap::StrapBus;
use esp_soc::SocBus;
use esp32c6::jumperly::{pin_state, PinWatch, PINS};

/// Two HP UARTs (SOC_UART_HP_NUM 2, include/soc/soc_caps.h:511); USB-Serial/JTAG keeps port 3.
const C6_UARTS: u32 = 2;
const C6_ALL_PINS: u64 = (1u64 << PINS) - 1;
/// ADC1 CH0..6 = GPIO0..6 (include/soc/adc_channel.h:10-28; SOC_ADC_CHANNEL_NUM 7, soc_caps.h:104).
const C6_ADC_PINS: std::ops::RangeInclusive<u32> = 0..=6;
/// GPIO_FUNCn_IN_SEL_CFG: SIG_IN_SEL bit 7, IN_SEL [5:0] (register/soc/gpio_reg.h:2459, :2473).
/// IN_SEL 0x38 and 0x3C are no pads but the constant one and zero inputs
/// (GPIO_MATRIX_CONST_ONE_INPUT / _ZERO_INPUT, include/soc/gpio_pins.h:13-14; gpio_reg.h:2455-2457).
const SIG_IN_SEL: u32 = 1 << 7;
const IN_SEL: u32 = 0x3f;
/// I2C0's block in the C6's peripheral table, an optional device there: `0x04 "I2C0" optional`
/// in `esp32c6::periph`'s `device_set!` (esp32c6/src/periph.rs:386), the 4 KB block at
/// DR_REG_I2C_EXT_BASE 0x6000_4000 (register/soc/reg_base.h:17). After a host change its
/// interrupt source and clock activity are re-read.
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
        self.bus.reset_straps(true);   // Jumperly patch J76: before the pin watch looks at the pads
        self.bus.pin_watch = Some(PinWatch::new(&self.bus.periph, C6_ALL_PINS));
        self.bus.rmt_tap = Some(Vec::new());
        self.bus.periph.rmt.rmt.timing = Some(Box::default()); // Jumperly patch J78
        self.bus.pwm_tap = Some(Default::default());
        // Jumperly patch J50: the SAR ADC reads like a typical chip, as without Jumperly mode.
        self.bus.periph.adc.chip_temp.on = true;   // J30: 25 °C until the host sets another
        self.bus.notes = Some(Default::default());
        // Jumperly patch J38: the RF PLL's calibrations end at once, so a radio start logs no
        // `error: pll_cal exceeds 2ms!!!` from the mask ROM (`esp32c6::periph::AnaMst`).
        self.bus.periph.ana_mst.rf_pll_done = true;
        // Jumperly patch J39: the LP UART (`Serial2`) is a port with nothing connected, so its driver's
        // waits end (`esp32c6::periph::LpUart`); the first use gets the `lp-uart` note.
        self.bus.periph.lp_uart.unconnected = true;
        // Jumperly patch J40: without the ELF symbols the image's own Bluetooth controller runs, and its
        // AES block ends each encryption at once (`esp32c6::periph::BleAes`): the controller's start
        // returns instead of asserting and restarting the chip; the first one gets the `bluetooth` note.
        self.bus.periph.ble_aes.done_at_once = true;
    }

    fn set_pin_watch(&mut self, mask: u64) -> bool {
        let Some(w) = &mut self.bus.pin_watch else { return false };
        w.mask = mask & C6_ALL_PINS;
        true
    }

    fn pin_state(&self, pin: u32) -> u32 {
        let (p, pin) = (&self.bus.periph, pin as usize);
        self.bus.pin_watch.as_ref().map_or_else(|| pin_state(p, pin), |w| w.shown(p, pin))   // Jumperly patch J69
    }

    fn take_pin_events(&mut self) -> Vec<(u64, u8, u32)> {
        self.bus.pin_watch.as_mut().map(|w| std::mem::take(&mut w.events)).unwrap_or_default()
    }

    /// A floating net reads low, as on the C3 (the export's contract).
    fn gpio_set_input(&mut self, pin: u8, level: Option<bool>) {
        match self.bus.soft_i2c_input(pin, level == Some(true)).or(level) {   // Jumperly patch J57
            Some(level) => self.bus.gpio_set_input(pin, level),
            None => self.bus.gpio_float_input(pin),   // Jumperly patch J76
        }
    }

    /// Jumperly patch J57.
    fn soft_i2c(&mut self, sda: u8, scl: u8, on: bool) -> bool { self.bus.set_soft_i2c(sda, scl, on) }

    /// The pad a matrix input reads; 255 for a bypassed signal (SIG_IN_SEL clear) and for an IN_SEL
    /// past GPIO30, which takes the constant inputs 0x38 and 0x3C.
    fn gpio_in_pin(&self, signal: u32) -> u32 {
        match self.bus.periph.gpio.func_in_sel.get(signal as usize).copied() {
            Some(sel) if sel & SIG_IN_SEL != 0 && (sel & IN_SEL) < PINS as u32 => sel & IN_SEL,
            _ => 255,
        }
    }

    fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>) { self.bus.periph.uart_pins(port) }
    fn spi_pads(&self, host: u8) -> [Option<u8>; 3] { if host == 2 { self.bus.periph.spi_pads() } else { [None; 3] } }
    // Jumperly patch J77: I2S0 provides serial TX slots without a host PCM receiver.
    fn i2s_wire(&mut self, port: u32) -> Option<&mut esp_periph::i2s::TxWire> {
        (port == 0).then_some(&mut self.bus.periph.optional.i2s0.wire)
    }
    // Jumperly patch J77: serial output format and clock (see esp32sim_uart_format, esp32sim_spi_hz).
    // IDF 5.5.5 pcr_reg.h:1222-1237. The C6 defaults to XTAL, not PLL_F80M.
    fn spi_source(&mut self) -> u32 {
        match (self.bus.periph.pcr.read(0xc4) >> 20) & 3 { 0 => 40_000_000, 1 => 80_000_000, _ => 0 }
    }
    fn spi_clock(&mut self, host: u32) -> Option<(u32, u32)> {
        (host == 2).then(|| (self.bus.periph.spi2.read(0x0c), 15))
    }
    fn spi_reverse(&mut self, host: u32) -> bool {
        host == 2 && self.bus.periph.spi2.read(0x08) & (1 << 25) != 0
    }
    fn uart_conf(&mut self, port: u32) -> Option<(u32, u32)> {
        self.bus.periph.uart.get_mut(port as usize).map(|u| (u.read(0x20), 16))
    }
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

    // Jumperly patch J78. Mirror the TX routing in deliver_rmt_frames.
    fn rmt_active(&self, pin: u8) -> bool {
        let p = &self.bus.periph;
        let pins = esp_soc::pins::ChipPins::C6.routes(&p.gpio, &p.io_mux);
        (0..2).any(|ch| p.rmt.rmt.transmitting(ch) &&
            pins.output_pins(esp32c6::bus::RMT_SIG_OUT0 + ch as u32).any(|output| output == pin))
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

    fn adc_set(&mut self, gpio: u32, mv: u32) -> bool {
        if !C6_ADC_PINS.contains(&gpio) { return false; }
        if self.bus.pin_watch.is_none() { return false; }
        self.bus.analog_set(gpio as u8, esp_periph::AnalogSource::Const(mv as f32 / 1000.0));
        true
    }

    /// The board's RESET button pulls EN (CHIP_PU) low: a chip reset, "the whole chip, including
    /// the analog part" (include/soc/reset_reasons.h:17), and of the C6's reset causes only 0x01
    /// RESET_REASON_CHIP_POWER_ON is a chip reset; none names an external pin (:29-49). So the
    /// host's reset gives the guest 0x01, whatever its own last reset was. The ROM's
    /// `rtc_get_reset_reason` (0x40019680, which ESP-IDF calls as `esp_rom_get_reset_reason`:
    /// ld/esp32c6.rom.api.ld:52) reads it from LP_CLKRST_RESET_CAUSE (0x600B_0410 [4:0]) for its
    /// `rst:` line, and `esp_reset_reason_init` maps 0x01 to ESP_RST_POWERON whatever reset hint
    /// LP_AON_STORE6 holds, then clears the hint (esp32c6-libs 3.3.12 lib/libesp_system.a
    /// reset_reason.c.obj, `.text.startup.esp_reset_reason_init` +0x40..+0x48, +0xc4..+0xc8). The
    /// LP domain starts again as at power-on (`LpSys::new`): the STORE registers and the RTC timer.
    /// The wall clock is the boot time in LP_AON_STORE2 / 3
    /// (esp_rom/esp32c6/include/esp32c6/rom/rtc.h:61-62, read by libnewlib.a esp_time_impl.c.obj
    /// `esp_time_impl_get_boot_time` +0x18..+0x1e) plus the RTC time `esp_set_time_from_rtc`
    /// takes, so `time()` starts again as after power-on. And ASSIST_DEBUG_CORE_0_RCD_PDEBUGPC has
    /// its reset value 0 (register/soc/assist_debug_reg.h:547-552) instead of the PC the reset
    /// stopped (`AssistDebug::saved_pc`): the ROM prints `Saved PC` only for a nonzero one
    /// (0x40018ac2..0x40018ada), and not after power-on. A guest's reset (software, watchdog, deep
    /// sleep) keeps all of it and its cause (`SocBus::reboot`). The SRAMs keep their bytes either
    /// way, which EN low does not promise: a board may lose them.
    fn reset(&mut self) {
        self.bus.periph.lpsys = esp32c6::periph::LpSys::new();
        crate::machine::reboot(self);
        self.bus.periph.assist_debug.saved_pc = 0;
    }

    /// Jumperly patch J69.
    fn power(&self) -> [f64; 5] { crate::chip::power_of(self, &self.bus.power, esp32c6::jumperly::cpu_mhz(&self.bus.periph)) }

    /// One I2C controller (SOC_HP_I2C_NUM 1, include/soc/soc_caps.h:246) and SPI2, the one general
    /// purpose SPI (SOC_SPI_PERIPH_NUM 2 with SPI1 for the flash, soc_caps.h:400), as on the C3.
    fn bus_host(&mut self, i2c: bool, spi: bool) {
        self.bus.i2c_host = i2c;
        self.bus.set_soft_i2c_host(i2c.then(soft_i2c_host));   // Jumperly patch J57
        let mut finished = self.bus.periph.i2c.set_defer(i2c);
        if finished { self.bus.periph.refresh_optional(I2C0_BLOCK); }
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
        if self.bus.periph.i2c.service(&mut host) {
            self.bus.periph.refresh_optional(I2C0_BLOCK);
            n += 1;
        }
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

    fn wifi_link(&mut self) -> Option<&mut esp_soc::wifi::StationLink> { Some(&mut self.bus.periph.wifi_mac.link) }

    /// The C6's BLOCK1 has the C3's MAC layout: EFUSE_RD_MAC_SPI_SYS_0_REG (0x44) MAC_0, the low 32
    /// bits, and EFUSE_RD_MAC_SPI_SYS_1_REG (0x48) MAC_1 in bits 15:0 below MAC_EXT
    /// (register/soc/efuse_reg.h:618-647). The eFuse survives a chip reset (`reboot`).
    fn set_mac(&mut self, mac: [u8; 6]) -> bool {
        self.mac = mac;
        write_efuse_mac(&mut self.bus.periph.efuse, mac);
        true
    }

    /// Jumperly patch J40: the native NimBLE transport's air (`esp32c6::jumperly`'s `AirPort`).
    fn ble(&mut self) -> Option<&mut dyn esp_soc::ble::peer::AirPort> { Some(&mut self.bus.ble) }

    /// J30: TSENS_OUT of APB_SARADC_APB_TSENS_CTRL_REG (register/soc/apb_saradc_reg.h:733-743), its
    /// range from the analog register before each read (`esp32c6::periph`'s `tsens_range`).
    fn chip_temp_set(&mut self, centi: i32) -> bool { self.bus.periph.adc.chip_temp.set(centi) }

    fn take_notes(&mut self) -> Vec<String> {
        let mut lines = self.bus.notes.as_mut().map(esp32c6::jumperly::Notes::take).unwrap_or_default();
        if self.bus.pin_watch.is_some() { lines.extend(self.bus.sleep_notes.take()); }   // Jumperly patch J69
        lines
    }

    /// Jumperly patch J44: the flash array and SPI1's changed sectors (marked in SPI1 apart from
    /// the dirty ranges `run_spi` clears); the NimBLE init hook's bytes read as the original.
    fn flash_len(&self) -> usize { self.bus.flash.len() }
    fn flash_read(&self, off: usize, out: &mut [u8]) -> bool { read_flash(&self.bus.flash, self.bus.ble.original_flash(), off, out) }
    fn take_flash_sectors(&mut self) -> Vec<u32> { self.bus.periph.spi1.0.flash_sectors.take() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::MachineKind;
    use crate::{esp32sim_delete, esp32sim_new};

    /// Jumperly patch J37: `gpio_in_pin` decodes GPIO_FUNCn_IN_SEL_CFG (0x154 + 4n,
    /// register/soc/gpio_reg.h:2454): a pad for SIG_IN_SEL with IN_SEL 0..30, 255 for the constant
    /// one and zero inputs (IN_SEL 0x38 / 0x3C, include/soc/gpio_pins.h:13-14), for an IN_SEL past
    /// GPIO30 and for a bypassed signal. Signal 9 is U1RXD_IN (include/soc/gpio_sig_map.h:22).
    #[test]
    fn gpio_in_pin_reads_no_pad_for_the_constant_inputs() {
        const U1RXD_IN: u32 = 9;
        let board = "esp32c6";
        // SAFETY: the board name is readable for the call.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        {
            // SAFETY: the test owns the live emulator until it deletes it.
            let MachineKind::C6(m) = &mut unsafe { &mut *e }.m else { panic!("not a bare C6") };
            for (sel, pad) in [(SIG_IN_SEL | 0x38, 255), (SIG_IN_SEL | 0x3c, 255), (SIG_IN_SEL | 30, 30), (SIG_IN_SEL | 1, 1), (SIG_IN_SEL | 31, 255), (0x38, 255), (1, 255)] {
                m.bus.periph.gpio.write(0x154 + 4 * U1RXD_IN, sel);
                assert_eq!(m.gpio_in_pin(U1RXD_IN), pad, "IN_SEL_CFG {sel:#x}");
            }
        }
        // SAFETY: as above; nothing borrows it any more.
        unsafe { esp32sim_delete(e) };
    }

    /// Jumperly patch J37: the host's reset is a chip reset. LP_CLKRST_RESET_CAUSE (0x600B_0410
    /// [4:0], register/soc/lp_clkrst_reg.h:170-174) reads 0x01 after it, whatever the guest's
    /// last reset was, the log line says so, and the LP domain starts again: LP_AON_STORE0..9
    /// (0x600B_1000 to 0x600B_1024, register/soc/lp_aon_reg.h:17-125; the reset hint in STORE6,
    /// the boot time in STORE2 / 3) read 0 and the RTC timer counts from 0;
    /// ASSIST_DEBUG_CORE_0_RCD_PDEBUGPC (0x600C_2048, register/soc/assist_debug_reg.h:547) reads
    /// 0, so the ROM prints no `Saved PC`. A guest's software CPU reset (LP_AON_CPUCORE0_CFG_REG
    /// 0x600B_1038 bit 28, lp_aon_reg.h:192-203) keeps all of the LP domain and the cause 0x0C,
    /// and the PC is the one the reset stopped.
    #[test]
    fn a_host_reset_is_a_chip_reset_of_the_lp_domain() {
        const CAUSE: u32 = 0x600B_0410;
        const STORE0: u32 = 0x600B_1000;
        const SAVED_PC: u32 = 0x600C_2048;
        let board = "esp32c6";
        // SAFETY: the board name is readable for the call.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        crate::take_native_log();
        let lp = |m: &mut esp32c6::Machine| {
            let p = &mut m.bus.periph;
            let stores: Vec<u32> = (0..10).map(|n| p.read32(STORE0 + 4 * n)).collect();
            (p.read32(CAUSE) & 0x1f, stores, p.lpsys.slow_ticks)
        };
        let saved_pc = |m: &mut esp32c6::Machine| m.bus.periph.read32(SAVED_PC);
        let stored: Vec<u32> = (0..10).map(|n| 0x5a00 + n).collect();
        {
            // SAFETY: the test owns the live emulator until it deletes it.
            let MachineKind::C6(m) = &mut unsafe { &mut *e }.m else { panic!("not a bare C6") };
            assert_eq!((lp(m), saved_pc(m)), ((0x01, vec![0; 10], 0), 0), "power-on");
            for (n, &v) in stored.iter().enumerate() {
                m.bus.periph.write32(STORE0 + 4 * n as u32, v);
            }
            m.bus.periph.lpsys.slow_ticks = 1234;
            m.bus.periph.write32(0x600B_1038, 1 << 28);
            let pc = m.cores[0].pc;
            crate::machine::reboot(m.as_mut()); // the guest's reset path
            let kept = ((0x0c, stored.clone(), 1234), pc);
            assert_eq!((lp(m), saved_pc(m)), kept, "a software reset keeps the LP domain");
            assert_ne!(pc, 0);
        }
        // SAFETY: as above.
        unsafe { &mut *e }.m.chip_mut().unwrap().reset();
        {
            // SAFETY: as above.
            let MachineKind::C6(m) = &mut unsafe { &mut *e }.m else { panic!("not a bare C6") };
            assert_eq!((lp(m), saved_pc(m)), ((0x01, vec![0; 10], 0), 0), "the host's reset");
        }
        let log = crate::take_native_log();
        assert_eq!(log.len(), 2, "{log:?}");
        assert!(log[0].ends_with(": cause 0xc (RTC_SW_CPU_RESET)"), "{log:?}");
        assert!(log[1].ends_with(": cause 0x1 (POWERON)"), "{log:?}");
        // SAFETY: as above; nothing borrows it any more.
        unsafe { esp32sim_delete(e) };
    }
}
