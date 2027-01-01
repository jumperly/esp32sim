//! Jumperly patch J28: one chip interface behind the Jumperly ABI. The exports of `jumperly.rs` and
//! `net_host.rs` dispatch once (`MachineKind::chip_mut`) and call `JumperlyChip`; `chips/*.rs`
//! implement it for each chip with a host ABI. Also the host imports of the bus bridges (J6/J7/J18).

/// One PWM output change as the host sees it (the S3, C3 and classic `PwmOut` have these fields).
pub(crate) struct PwmEvent { pub cycle: u64, pub signal: u32, pub enabled: bool, pub idle_high: bool, pub freq: f64, pub duty: f64 }

/// Jumperly patch J28: what every chip with a host ABI provides; `wasm/src/chips/*.rs` implement it.
/// Methods a chip lacks keep the defaults (`None` / `false` / 0); the export maps them to the same
/// return code and log line as for a chip without the ABI.
pub(crate) trait JumperlyChip {
    /// The pins `esp32sim_pin_state` / `esp32sim_gpio_set_input` take (GPIO0..pins-1).
    fn pins(&self) -> u32;
    /// The UART console ports (0..console_ports-1); the USB-Serial/JTAG port is 3 after them.
    fn console_ports(&self) -> u32;
    /// The CPU clock the BLE controller's time is counted in.
    fn cpu_hz(&self) -> u64;
    /// The machine's console (`Console::raw` holds the bytes per port in Jumperly mode).
    fn booted_console(&mut self) -> &mut esp_soc::Console;
    /// Switch to Jumperly mode (no JSON outbox, raw console bytes, every pin watched, RMT and PWM
    /// taps, J30's temperature sensor). The export checks that the chip has not booted.
    fn jumperly_mode(&mut self);
    /// Watch only the pins in `mask`; false outside Jumperly mode.
    fn set_pin_watch(&mut self, mask: u64) -> bool;
    /// The state word of `pin` (< `pins()`).
    fn pin_state(&self, pin: u32) -> u32;
    /// The pin changes since the last call (cycle, pin, state); empty outside Jumperly mode.
    fn take_pin_events(&mut self) -> Vec<(u64, u8, u32)>;
    /// The level the circuit applies to `pin`'s input (`pin` < `pins()`); None when nothing drives
    /// the net (floating): the pad reads low as before, and on the classic it is no driven pad for
    /// the strap at a reset.
    fn gpio_set_input(&mut self, pin: u8, level: Option<bool>);
    /// The pin matrix input `signal` reads, 255 if none.
    fn gpio_in_pin(&self, signal: u32) -> u32;
    /// UART `port`'s pads (tx, rx).
    fn uart_pins(&self, port: u8) -> (Option<u8>, Option<u8>);
    /// Jumperly patch J56: the (CLK, MOSI, MISO) pads of GP-SPI `host` as `host_spi_bus` numbers it.
    fn spi_pads(&self, host: u8) -> [Option<u8>; 3];
    /// UART `port`'s baud, None when not configured or no such port.
    /// Jumperly patch J77: GP-SPI CLOCK and prescaler mask, UART CONF0 and its TXD_INV position.
    fn spi_clock(&mut self, host: u32) -> Option<(u32, u32)>;
    fn spi_source(&mut self) -> u32 { 80_000_000 }
    // ESP8266 already hands the host bytes in wire order.
    fn spi_reverse(&mut self, _host: u32) -> bool { false }
    fn uart_conf(&mut self, port: u32) -> Option<(u32, u32)>;
    fn uart_baud(&self, port: u8) -> Option<u32>;
    /// Bytes from the host into console `port`'s receive side: the number taken, None for a port
    /// the chip does not have (a UART takes what fits in its receive FIFO).
    fn uart_in(&mut self, port: u32, data: &[u8]) -> Option<u32>;
    /// Jumperly patch J66: what the host around the chip does when a slice has ended (the S3: the
    /// computer at its USB socket talks to the OTG core).
    fn after_slice(&mut self) {}
    /// The RMT frames since the last call (cycle, pin, bits); empty outside Jumperly mode.
    fn take_rmt(&mut self) -> Vec<(u64, u8, Vec<bool>)>;
    /// Jumperly patch J78. Empty on chips without an RMT host tap.
    fn rmt_active(&self, _pin: u8) -> bool { false }
    fn take_rmt_timing(&mut self) -> Vec<std::sync::Arc<[u16]>> { Vec::new() }
    /// The PWM output changes since the last call; empty outside Jumperly mode.
    fn take_pwm(&mut self) -> Vec<PwmEvent>;
    /// The pad voltage of ADC pin `gpio`; false for another pin or outside Jumperly mode.
    fn adc_set(&mut self, gpio: u32, mv: u32) -> bool;
    /// Restart the chip from the host (RESET / EN): a chip reset, with the power-on cause and the RTC
    /// domain as at power-on (Jumperly patch J37 on the C6, J69 on the S3, C3 and classic).
    fn reset(&mut self);
    /// Jumperly patch J29: restart the chip from the host with the ROM's reset cause `cause`;
    /// false, and nothing done, for a cause the chip does not take (only `reset` by default).
    fn reset_with_cause(&mut self, cause: u32) -> bool { let _ = cause; false }
    /// Turn the I2C / SPI host bridges on or off, finishing what still waits without the host.
    fn bus_host(&mut self, i2c: bool, spi: bool);
    /// Run the waiting bus transactions through the host imports: how many ran.
    fn bus_service(&mut self) -> u32;
    /// Jumperly patch J31: whether a transaction waits for `bus_service` (what it would run).
    fn bus_pending(&self) -> bool { false }
    /// Jumperly patch J77: two unscaled I2S TX slots per frame. TX can exist without host RX.
    fn i2s_wire(&mut self, port: u32) -> Option<&mut esp_periph::i2s::TxWire> {
        self.i2s(port).map(|i| &mut i.wire)
    }
    /// I2S controller `port` for the host's receive side (J17), None when the chip has no host I2S.
    fn i2s(&mut self, port: u32) -> Option<&mut esp_periph::I2s> { let _ = port; None }
    /// Jumperly patch J69, J75: what the supply current depends on, by the `which` of `esp32sim_power` (`power_of`).
    fn power(&self) -> [f64; 5];
    /// Elapsed cycles the device models have not seen yet.
    fn pending_cycles(&self) -> u64 { 0 }
    /// Deliver the bus's deferred device time; the cycle count after it.
    fn flush_ticks(&mut self) -> u64;
    /// The station's Wi-Fi link (no deferred time delivered: see `flush_ticks`); None for a chip
    /// whose radio is not modelled (Jumperly patch J29: the ESP8266), so the Wi-Fi exports answer
    /// as without an access point.
    fn wifi_link(&mut self) -> Option<&mut esp_soc::wifi::StationLink>;
    /// The station's MAC (efuse and machine); false when the chip cannot take one.
    fn set_mac(&mut self, mac: [u8; 6]) -> bool { let _ = mac; false }
    /// The virtual BLE controller's air (J26), whatever its HCI transport (J40: the S3, C3 and classic
    /// VHCI glue, the C6's native NimBLE transport); None for a chip without Bluetooth (J29: the ESP8266).
    fn ble(&mut self) -> Option<&mut dyn esp_soc::ble::peer::AirPort>;
    /// Octal SPI flash (J16) when `on`; false when the chip has no octal flash.
    fn flash_octal(&mut self, on: bool) -> bool { let _ = on; false }
    /// Jumperly patch J68: the module's PSRAM is octal (`on`) or quad; false for a chip whose PSRAM
    /// has one kind, or none.
    fn psram_octal(&mut self, on: bool) -> bool { let _ = on; false }
    /// The DAC output changes since the last call: (GPIO, mV) for an enabled output, (GPIO,
    /// `u32::MAX`) once when it turns off; empty for a chip without a DAC.
    fn take_dac(&mut self) -> Vec<(u8, u32)> { Vec::new() }
    /// Whether the finger is on touch pad `gpio`; false for another pin or a chip without touch pads.
    fn touch_set(&mut self, gpio: u32, touched: bool) -> bool { let _ = (gpio, touched); false }
    /// The `[emu]` lines the chip has for the host log since the last call (after each slice).
    /// Jumperly patch J29: owned lines (the ESP8266's ROM model formats its own).
    fn take_notes(&mut self) -> Vec<String> { Vec::new() }
    /// Jumperly patch J29: the chip stopped and stays stopped until a reset (the ESP8266's
    /// modelled ROM stopped it): `esp32sim_run` returns stop code 8 instead of 0.
    fn halted(&self) -> bool { false }
    /// Jumperly patch J29, J57: decode a software I2C master on GPIO `sda` / `scl` (`on`) or stop; the
    /// chip plays the circuit's targets through `host_i2c` itself while `bus_host` has I2C on. False
    /// for pins it cannot take.
    fn soft_i2c(&mut self, sda: u8, scl: u8, on: bool) -> bool;
    /// Jumperly patch J30: the die temperature the internal temperature sensor reports, in
    /// hundredths of a degree Celsius (25.00 until set), turning the sensor model on as Jumperly
    /// mode does; false, and nothing changed, outside -40.00..=125.00 or for a chip without the
    /// sensor (the ESP8266).
    fn chip_temp_set(&mut self, centi: i32) -> bool { let _ = centi; false }
    /// Jumperly patch J44: the flash chip's size in bytes; 0 for a chip without the flash ABI,
    /// whose `flash_read` refuses everything (every chip here has it since J45 gave the ESP8266 its own).
    fn flash_len(&self) -> usize { 0 }
    /// Jumperly patch J44: the physical flash bytes at `off` into `out` (`read_flash`); false, and
    /// `out` untouched, past the end or for a chip without the flash ABI.
    fn flash_read(&self, off: usize, out: &mut [u8]) -> bool { let _ = (off, out); false }
    /// Jumperly patch J44: the 4 KiB sectors the guest programmed or erased since the last call,
    /// ascending (`esp_periph::SectorSet`); a chip reset keeps those not taken yet. Empty for a chip
    /// without the flash ABI.
    fn take_flash_sectors(&mut self) -> Vec<u32> { Vec::new() }
}

/// Jumperly patch J44: `flash[off..off + out.len()]` into `out`, the bytes a BLE controller hook
/// replaced (`patched`: offset and original bytes, `esp_soc::ble::restore_patched_flash` puts them
/// back at a chip reset) as the original ones: the chip's own flash holds those, the hook lives in
/// the emulator only. False, and `out` untouched, when the range passes the end of `flash`.
pub(crate) fn read_flash(flash: &[u8], patched: Option<&(usize, Vec<u8>)>, off: usize, out: &mut [u8]) -> bool {
    let Some(end) = off.checked_add(out.len()) else { return false };
    let Some(bytes) = flash.get(off..end) else { return false };
    out.copy_from_slice(bytes);
    if let Some((at, original)) = patched {
        let (lo, hi) = (off.max(*at), end.min(at + original.len()));
        if lo < hi { out[lo - off..hi - off].copy_from_slice(&original[lo - at..hi - at]); }
    }
    true
}

/// The station's MAC in efuse BLK1 words 0 and 1, as `Efuse::new` lays them out; the rest of
/// word 1 is the chip's (Jumperly patch J14; the S3 and the C3 share the efuse model).
pub(crate) fn write_efuse_mac(efuse: &mut esp_periph::Efuse, mac: [u8; 6]) {
    efuse.write(0x44, u32::from_be_bytes([mac[2], mac[3], mac[4], mac[5]]));
    let high = efuse.read(0x48) & !0xffff;
    efuse.write(0x48, high | (u32::from(mac[0]) << 8) | u32::from(mac[1]));
}

// ------------------------------------------------------------------ Jumperly patch J6/J7/J18: bus bridges

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "env")]
extern "C" {
    /// Jumperly patch J6: op 0 start (arg = addr << 1 | read) → ACK, 1 write (arg = byte) → ACK, 2 read → byte, 3 stop.
    fn host_i2c(bus: u32, op: u32, arg: u32) -> u32;
    /// Jumperly patch J7 / J18: one full-duplex transfer of GP-SPI controller `host` (2 = SPI2 / FSPI,
    /// 3 = SPI3 / HSPI); the host writes `rx_len` MISO bytes to `rx`. Replaces J7's `host_spi`
    /// (the same call without `host`, SPI2 only). Jumperly patch J56: `tx` is the whole wire, every
    /// phase of the transfer, and `rx_len` is `tx_len`, or 0 when the controller receives nothing.
    fn host_spi_bus(host: u32, tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize);
}

#[cfg(not(target_arch = "wasm32"))]
type NativeI2c = std::cell::RefCell<Option<Box<dyn FnMut(u32, u32, u32) -> u32>>>;
#[cfg(not(target_arch = "wasm32"))]
type NativeSpi = std::cell::RefCell<Option<Box<dyn FnMut(u32, &[u8], &mut [u8])>>>;
#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    static NATIVE_I2C: NativeI2c = std::cell::RefCell::new(None);
    static NATIVE_SPI: NativeSpi = std::cell::RefCell::new(None);
}
/// Native builds (tests): answer the bus bridges with closures; WASM uses the host imports. The SPI
/// closure gets the controller (2 or 3) first, like `host_spi_bus`.
#[cfg(not(target_arch = "wasm32"))]
pub fn set_native_bus_host(i2c: impl FnMut(u32, u32, u32) -> u32 + 'static, spi: impl FnMut(u32, &[u8], &mut [u8]) + 'static) {
    NATIVE_I2C.with(|h| *h.borrow_mut() = Some(Box::new(i2c)));
    NATIVE_SPI.with(|h| *h.borrow_mut() = Some(Box::new(spi)));
}
#[cfg(not(target_arch = "wasm32"))]
unsafe fn host_i2c(bus: u32, op: u32, arg: u32) -> u32 {
    NATIVE_I2C.with(|h| h.borrow_mut().as_mut().map_or(0, |f| f(bus, op, arg)))
}
#[cfg(not(target_arch = "wasm32"))]
unsafe fn host_spi_bus(host: u32, tx: *const u8, tx_len: usize, rx: *mut u8, rx_len: usize) {
    // SAFETY: the caller passes the buffers of a live transfer for the duration of this call.
    let (tx, rx) = unsafe { (std::slice::from_raw_parts(tx, tx_len), std::slice::from_raw_parts_mut(rx, rx_len)) };
    NATIVE_SPI.with(|h| if let Some(f) = h.borrow_mut().as_mut() { f(host, tx, rx) });
}

/// Jumperly patch J69: `JumperlyChip::power` of a machine that counts its `used` times, with its CPU at `mhz`.
pub(crate) fn power_of<S: esp_soc::Soc>(m: &esp_soc::Machine<S>, used: &esp_soc::power::PowerUse, mhz: u32) -> [f64; 5] {
    let (radio, asleep) = used.so_far(esp_soc::SocBus::cycles(&m.bus));
    [radio as f64, asleep as f64, m.core_work(0) as f64, m.core_work(1) as f64, f64::from(mhz)]
}

/// Hand one waiting GP-SPI transfer of controller `host` to the host and return the bytes of its MISO
/// phase (Jumperly patch J56: the host answers for the whole wire).
pub(crate) fn host_transfer(host: u32, wire: &esp_periph::SpiWire) -> Vec<u8> {
    let mut rx = vec![0xffu8; if wire.miso.is_empty() { 0 } else { wire.mosi.len() }];
    // SAFETY: both buffers live for the call; the host only writes `rx.len()` bytes to `rx`.
    unsafe { host_spi_bus(host, wire.mosi.as_ptr(), wire.mosi.len(), rx.as_mut_ptr(), rx.len()) };
    rx.get(wire.miso.clone()).map_or_else(Vec::new, <[u8]>::to_vec)
}

/// I2C controller `bus`'s transactions for addresses no attached device answers, through `host_i2c`.
pub(crate) struct HostI2c { pub bus: u32 }
impl esp_periph::i2c::I2cHost for HostI2c {
    fn start(&mut self, addr: u8, read: bool) -> bool { unsafe { host_i2c(self.bus, 0, (u32::from(addr) << 1) | u32::from(read)) != 0 } }
    fn write(&mut self, b: u8) -> bool { unsafe { host_i2c(self.bus, 1, u32::from(b)) != 0 } }
    fn read(&mut self) -> u8 { unsafe { host_i2c(self.bus, 2, 0) as u8 } }
    fn stop(&mut self) { unsafe { host_i2c(self.bus, 3, 0); } }
}

/// The soft I2C decoders' targets (Jumperly patch J29, J57): `host_i2c` with the pair as the bus
/// (`esp_soc::soft_i2c::Pair::bus`).
pub(crate) fn soft_i2c_host() -> esp_soc::soft_i2c::HostFn { Box::new(|bus, op, arg| unsafe { host_i2c(bus, op, arg) }) }

#[cfg(test)]
mod tests {
    use crate::{esp32sim_delete, esp32sim_new, Emu};

    fn new(board: &str) -> *mut Emu {
        // SAFETY: the board name is readable for the call.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null(), "{board}");
        e
    }

    /// Jumperly patch J28: the chips with a host ABI and what each has; the defaults hold for what a
    /// chip lacks (the C3: no host I2S, no octal flash, no DAC or touch; the classic: no octal flash).
    #[test]
    fn chips_report_their_shape_and_keep_the_defaults_for_what_they_lack() {
        let s3 = new("none");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *s3 }.m.chip_mut().expect("the S3 has a host ABI");
        assert_eq!((c.pins(), c.console_ports(), c.cpu_hz()), (49, 3, 240_000_000));
        assert!(c.i2s(0).is_some() && c.i2s(1).is_some() && c.i2s(2).is_none());
        assert!(c.take_pin_events().is_empty() && c.take_rmt().is_empty() && c.take_pwm().is_empty());
        assert!(!c.set_pin_watch(1), "outside Jumperly mode");
        assert!(!c.adc_set(1, 1000), "outside Jumperly mode");
        unsafe { esp32sim_delete(s3) };

        let c3 = new("esp32c3");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *c3 }.m.chip_mut().expect("the C3 has a host ABI");
        assert_eq!((c.pins(), c.console_ports(), c.cpu_hz()), (22, 2, 160_000_000));
        assert!(c.i2s(0).is_none());
        assert_eq!(c.pending_cycles(), 0);
        assert!(!c.flash_octal(true));
        assert_eq!(c.uart_in(2, b"x"), None, "the C3 has two UARTs");
        assert_eq!(c.gpio_in_pin(9999), 255);
        assert!(!c.touch_set(4, true) && c.take_dac().is_empty(), "no touch pads, no DAC");
        unsafe { esp32sim_delete(c3) };

        let classic = new("esp32");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *classic }.m.chip_mut().expect("the classic ESP32 has a host ABI");
        assert_eq!((c.pins(), c.console_ports(), c.cpu_hz()), (40, 3, 240_000_000));
        assert!(c.i2s(0).is_some() && c.i2s(1).is_some() && c.i2s(2).is_none());
        assert!(!c.flash_octal(true));
        assert_eq!(c.uart_in(3, b"x"), None, "the classic has no USB-Serial/JTAG");
        assert!(c.touch_set(4, true) && !c.touch_set(5, true));
        assert!(c.take_dac().is_empty());
        unsafe { esp32sim_delete(classic) };

        // Jumperly patch J30: the S3, C3, classic and (J37) C6 take a die temperature in
        // -40.00..=125.00 °C, before boot too; the ESP8266 has no sensor
        for board in ["none", "esp32c3", "esp32", "esp32c6"] {
            let e = new(board);
            // SAFETY: the test owns the live emulator until it deletes it.
            let c = unsafe { &mut *e }.m.chip_mut().expect("a host ABI");
            assert!(c.chip_temp_set(-4000) && c.chip_temp_set(12500) && c.chip_temp_set(2500), "{board}");
            assert!(!c.chip_temp_set(-4001) && !c.chip_temp_set(12501), "{board}");
            unsafe { esp32sim_delete(e) };
        }

        // Jumperly patch J29: the ESP8266 has two UARTs (UART1 transmits only), no matrix, no
        // radio, the soft I2C decoder instead of controllers
        let esp8266 = new("esp8266");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *esp8266 }.m.chip_mut().expect("the ESP8266 has a host ABI");
        assert_eq!((c.pins(), c.console_ports(), c.cpu_hz()), (17, 2, 80_000_000));
        assert!(c.i2s(0).is_none() && !c.flash_octal(true) && c.take_dac().is_empty());
        assert!(c.wifi_link().is_none() && c.ble().is_none());
        assert_eq!((c.uart_in(1, b"x"), c.uart_in(2, b"x")), (Some(0), None));
        assert_eq!(c.gpio_in_pin(0), 255);
        assert!(c.soft_i2c(4, 5, true) && !c.soft_i2c(16, 5, true));
        assert!(!c.soft_i2c(36, 5, true) && !c.soft_i2c(36, 5, false), "refused, no panic");
        assert!(!c.adc_set(17, 500), "outside Jumperly mode");
        assert!(!c.chip_temp_set(2500), "the ESP8266 has no temperature sensor");
        unsafe { esp32sim_delete(esp8266) };
        for name in ["esp12f", "esp-12f"] {
            let e = new(name);
            // SAFETY: the test owns the live emulator until it deletes it.
            assert_eq!(unsafe { &*e }.m.chip(), "esp8266");
            unsafe { esp32sim_delete(e) };
        }
        let s3 = new("none");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *s3 }.m.chip_mut().unwrap();
        assert!(c.soft_i2c(4, 5, true) && !c.soft_i2c(23, 5, true) && !c.soft_i2c(60, 5, false), "J57: beside its controllers");
        unsafe { esp32sim_delete(s3) };

        let c6 = new("esp32c6");
        // SAFETY: the test owns the live emulator until it deletes it.
        assert!(unsafe { &mut *c6 }.m.chip_mut().is_some(), "the C6 has a host ABI (Jumperly patch J37)");
        unsafe { esp32sim_delete(c6) };
        for board in ["esp32p4", "esp32p4+c6"] {
            let p4 = new(board);
            // SAFETY: the test owns the live emulator until it deletes it.
            assert!(unsafe { &mut *p4 }.m.chip_mut().is_none(), "the P4 has no host ABI, nor its C6 co-processor: {board}");
            unsafe { esp32sim_delete(p4) };
        }
    }

    /// Jumperly patch J37: the ESP32-C6 has the host ABI: GPIO0..30 (SOC_GPIO_PIN_COUNT 31, ESP-IDF
    /// 5.5 soc/esp32c6/include/soc/soc_caps.h:191), two HP UARTs (SOC_UART_HP_NUM 2, :511) and
    /// USB-Serial/JTAG as on the C3, the 160 MHz clock; since part 2 the station link, the MAC and
    /// the temperature sensor (which `chips_report_their_shape...` checks with the others); since
    /// J40 the BLE air, refused until `--ble` found the controller symbols; no notes outside Jumperly
    /// mode.
    #[test]
    fn c6_has_host_abi() {
        let c6 = new("esp32c6");
        // SAFETY: the test owns the live emulator until it deletes it.
        let c = unsafe { &mut *c6 }.m.chip_mut().expect("the C6 has a host ABI");
        assert_eq!((c.pins(), c.console_ports(), c.cpu_hz()), (31, 2, 160_000_000));
        assert!(c.take_pin_events().is_empty() && c.take_rmt().is_empty() && c.take_pwm().is_empty());
        assert!(!c.set_pin_watch(1), "outside Jumperly mode");
        assert!(!c.adc_set(0, 1000), "outside Jumperly mode");
        assert!(c.i2s(0).is_none() && !c.flash_octal(true), "no host I2S, no octal flash");
        assert!(!c.touch_set(4, true) && c.take_dac().is_empty(), "no touch pads, no DAC");
        assert_eq!(c.uart_in(2, b"x"), None, "the C6 has two HP UARTs");
        assert_eq!(c.gpio_in_pin(9999), 255);
        assert!(c.wifi_link().is_some(), "the station link");
        let air = c.ble().expect("J40: the C6 has the BLE air");
        assert_eq!(air.enable_air([2, 0, 0, 0, 0, 1]).unwrap_err(), "BLE requires --ble and the application ELF");
        assert!(c.set_mac([2, 0, 0, 0, 0, 1]), "eFuse BLK1 MAC_0 / MAC_1");
        assert!(c.take_notes().is_empty(), "no notes outside Jumperly mode");
        assert!(!c.bus_pending() && c.bus_service() == 0, "nothing waits for the host");
        c.jumperly_mode();
        assert!(c.set_pin_watch(u64::MAX));
        assert!(c.adc_set(0, 1000) && c.adc_set(6, 1000) && !c.adc_set(7, 1000), "ADC1 CH0..6 = GPIO0..6");
        unsafe { esp32sim_delete(c6) };
    }

    /// The guest's bus of a chip with the host ABI.
    fn bus(e: *mut Emu) -> &'static mut dyn xtensa_lx7::Bus {
        use crate::machine::MachineKind;
        // SAFETY: the test owns the live emulator and drops the reference before it deletes it.
        match &mut unsafe { &mut *e }.m {
            MachineKind::S3(m) => &mut m.bus,
            MachineKind::C3(m) => &mut m.bus,
            MachineKind::C6(m) => &mut m.bus,
            MachineKind::Esp32(m) => &mut m.bus,
            _ => unreachable!(),
        }
    }

    /// Jumperly patch J69: the lines about a sleep the model lacks are for the host in Jumperly mode; outside it
    /// the log is upstream's.
    #[test]
    fn a_light_sleep_is_told_in_jumperly_mode_only() {
        for (board, reg) in [("none", 0x6000_8018), ("esp32c3", 0x6000_8018), ("esp32c6", 0x600b_0120), ("esp32", 0x3ff4_8018)] {
            for jumperly in [false, true] {
                let e = new(board);
                // SAFETY: the test owns the live emulator until it deletes it.
                if jumperly { unsafe { &mut *e }.m.chip_mut().unwrap().jumperly_mode(); }
                bus(e).write32(reg, 1 << 31).unwrap();
                // SAFETY: as above.
                let c = unsafe { &mut *e }.m.chip_mut().unwrap();
                let told: &[&str] = if jumperly { &[esp_soc::power::SleepNotes::LIGHT] } else { &[] };
                assert_eq!(c.take_notes(), told, "{board}");
                assert!(c.take_notes().is_empty(), "{board}: once");
                unsafe { esp32sim_delete(e) };
            }
        }
    }

    /// Jumperly patch J57: MicroPython's `SoftI2C.readfrom_mem(0x76, 0xd0, 1)` by the registers it
    /// writes (ports/esp32/mphalport.h: `gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD)`, then
    /// `gpio_set_level`), on every chip with I2C controllers: the host answers as on their bridge, the
    /// pads read the target's bits, and only the address shows on the nets.
    #[test]
    fn software_i2c_on_the_pads_reaches_the_host() {
        use crate::jumperly::{esp32sim_bus_host, esp32sim_gpio_set_input, esp32sim_jumperly_mode, esp32sim_soft_i2c};
        use crate::machine::MachineKind;
        use std::{cell::{Cell, RefCell}, rc::Rc};
        const OUT_W1TS: u32 = 0x8;
        const OUT_W1TC: u32 = 0xc;
        const ENABLE_W1TS: u32 = 0x24;
        const IN: u32 = 0x3c;
        fn yields(e: *mut Emu) -> bool {
            use esp_soc::SocBus;
            // SAFETY: as above.
            match &mut unsafe { &mut *e }.m {
                MachineKind::S3(m) => m.bus.take_slice_yield(),
                MachineKind::C3(m) => m.bus.take_slice_yield(),
                MachineKind::C6(m) => m.bus.take_slice_yield(),
                MachineKind::Esp32(m) => m.bus.take_slice_yield(),
                _ => unreachable!(),
            }
        }
        /// IDF v5.5.4 soc/<chip>: the board, GPIO, GPIO_PINn_REG, the pads' IO_MUX registers,
        /// PIN_FUNC_GPIO, SDA and SCL.
        type Chip = (&'static str, u32, u32, [u32; 2], u32, [u32; 2]);
        let chips: [Chip; 4] = [
            ("none", 0x6000_4000, 0x74, [0x6000_9004 + 4 * 8, 0x6000_9004 + 4 * 9], 1, [8, 9]),
            ("esp32c3", 0x6000_4000, 0x74, [0x6000_9004 + 4 * 8, 0x6000_9004 + 4 * 9], 1, [8, 9]),
            ("esp32c6", 0x6009_1000, 0x74, [0x6009_0004 + 4 * 22, 0x6009_0004 + 4 * 23], 1, [22, 23]),
            ("esp32", 0x3ff4_4000, 0x88, [0x3ff4_907c, 0x3ff4_9080], 2, [21, 22]),
        ];
        for (board, gpio, pin_reg, mux, function, [sda, scl]) in chips {
            let log = Rc::new(RefCell::new(Vec::new()));
            let alone = Rc::new(Cell::new(false));
            let (l, a) = (log.clone(), alone.clone());
            crate::set_native_bus_host(move |bus, op, arg| {
                l.borrow_mut().push((bus, op, arg));
                match op { 0 => u32::from(arg >> 1 == 0x76), 1 => 1, 2 => 0x58, 4 => u32::from(a.get()), _ => 0 }
            }, |_, _, _| {});
            let e = new(board);
            // SAFETY: the test owns the live emulator until it deletes it.
            unsafe {
                assert_eq!(esp32sim_jumperly_mode(e), 0);
                assert_eq!(esp32sim_soft_i2c(e, sda, scl, 1), 0, "{board}");
                assert_eq!(esp32sim_soft_i2c(e, scl, 0, 1), 1, "{board}: SCL is SCL");
                assert_eq!(esp32sim_bus_host(e, 1, 0), 0);
                for pin in [sda, scl] { assert_eq!(esp32sim_gpio_set_input(e, pin, 1), 0); }
            }
            let b = bus(e);
            for (i, pin) in [sda, scl].into_iter().enumerate() {
                b.write32(mux[i], function << 12 | 1 << 9).unwrap();
                b.write32(gpio + OUT_W1TS, 1 << pin).unwrap();
                b.write32(gpio + pin_reg + 4 * pin, 1 << 2).unwrap();       // PAD_DRIVER: open drain
                b.write32(gpio + ENABLE_W1TS, 1 << pin).unwrap();
            }
            let events = || {
                // SAFETY: as above.
                let c = unsafe { &mut *e }.m.chip_mut().unwrap();
                c.take_pin_events().into_iter().map(|(_, pin, s)| (u32::from(pin), s & 3 == 3 || s & 2 == 0)).collect::<Vec<_>>()
            };
            events();
            let line = |pin: u32, high: bool| bus(e).write32(gpio + if high { OUT_W1TS } else { OUT_W1TC }, 1 << pin).unwrap();
            let reads = || bus(e).read32(gpio + IN).unwrap() >> sda & 1 != 0;
            let start = || { line(sda, true); line(scl, true); line(sda, false); line(scl, false); };
            let write = |byte: u32| {
                for i in (0..8).rev() { line(sda, byte >> i & 1 != 0); line(scl, true); line(scl, false); }
                line(sda, true);
                line(scl, true);
                let ack = !reads();
                line(scl, false);
                ack
            };
            start();
            assert_eq!(events(), [(sda, false), (scl, false)], "{board}: START on the nets");
            assert!(write(0xec), "{board}: acknowledged");
            // 1, 1, 1, 0, 1, 1, 0, 0: SDA moves four times, seven clocks and the last rise
            let seen = events();
            assert_eq!(seen.iter().filter(|e| e.0 == sda).map(|e| e.1).collect::<Vec<_>>(), [true, false, true, false, true], "{board}");
            assert_eq!(seen.iter().filter(|e| e.0 == scl).count(), 15, "{board}: {seen:?}");
            assert!(write(0xd0));
            start();
            assert!(write(0xed));
            let mut byte = 0;
            for _ in 0..8 { line(scl, true); byte = byte << 1 | u32::from(reads()); line(scl, false); }
            assert_eq!(byte, 0x58, "{board}: the target's bits on SDA");
            line(sda, true);
            line(scl, true);
            line(scl, false);
            line(sda, false);
            line(scl, true);
            line(sda, true);
            assert!(events().is_empty(), "{board}: between the target and the chip");
            let bus = sda | scl << 8 | 1 << 16;
            let want = [(4, 0), (0, 0xec), (1, 0xd0), (4, 0), (0, 0xed), (2, 0), (3, 0)];
            assert_eq!(*log.borrow(), want.map(|(op, arg)| (bus, op, arg)), "{board}");
            // An address nobody has: every edge on the nets, as before the patch.
            start();
            assert!(!write(0x3c << 1), "{board}");
            assert_eq!(events().iter().filter(|e| e.0 == scl).count(), 1 + 18, "{board}");
            let stop = || { line(sda, false); line(scl, true); line(sda, true); };
            stop();
            events();
            // Only I2C targets hear the lines: no edge at all, the slice ends at START and at STOP.
            alone.set(true);
            for (addr, ack) in [(0xec, true), (0x3c << 1, false)] {
                line(sda, true);
                line(scl, true);
                yields(e);
                line(sda, false);
                assert!(yields(e), "{board}: START");
                line(scl, false);
                assert_eq!(write(addr), ack, "{board}");
                assert!(!yields(e), "{board}: on the way");
                stop();
                assert!(yields(e) && events().is_empty(), "{board}: STOP");
            }
            unsafe { esp32sim_delete(e) };
        }
    }

    /// Jumperly patch J44: the flash read gives the original bytes where a BLE controller hook
    /// replaced some (a read across either end of the patch, inside it, beside it), the bytes as
    /// they are elsewhere, and refuses a range past the end without touching the output.
    #[test]
    fn flash_read_shows_the_original_bytes_under_a_ble_hook() {
        use super::read_flash;
        let mut flash: Vec<u8> = (0..64u8).collect();
        flash[16..20].copy_from_slice(&[0xee; 4]);                 // the hook
        let patched = (16usize, vec![0xa0, 0xa1, 0xa2, 0xa3]);   // what was there before it
        let read = |off: usize, len: usize| {
            let mut out = vec![0x5a; len];
            read_flash(&flash, Some(&patched), off, &mut out).then_some(out)
        };
        assert_eq!(read(14, 4), Some(vec![14, 15, 0xa0, 0xa1]), "across the start");
        assert_eq!(read(18, 4), Some(vec![0xa2, 0xa3, 20, 21]), "across the end");
        assert_eq!(read(17, 2), Some(vec![0xa1, 0xa2]), "inside");
        assert_eq!(read(12, 12), Some(vec![12, 13, 14, 15, 0xa0, 0xa1, 0xa2, 0xa3, 20, 21, 22, 23]), "over it");
        assert_eq!(read(20, 4), Some(vec![20, 21, 22, 23]), "beside it");
        assert_eq!(read(64, 0), Some(vec![]), "an empty read at the end");
        assert_eq!(read(62, 4), None, "past the end");
        assert_eq!(read(usize::MAX, 2), None, "an overflowing end");
        let mut out = [0u8; 4];
        assert!(read_flash(&flash, None, 16, &mut out) && out == [0xee; 4], "no hook: the bytes as they are");
    }
}
