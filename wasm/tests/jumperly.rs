//! Jumperly ABI (patches J1–J4) on real Arduino firmware: pin states with cycles, the slice yield,
//! GPIO input, raw UART, RMT frames, PWM outputs. Firmware: `emulator/fixtures/bin`, or `bin/` of
//! `JUMPERLY_FIXTURES_DIR` (a checkout of jumperly/fixtures, as in CI); ROMs: `ESP32SIM_ROM_DIR` when
//! it has the file, else `emulator/rom`.
use esp32sim_wasm::*;
use std::path::PathBuf;

const MHZ: u64 = 240; // cycles per microsecond
const OUT: u32 = 1;
const ENABLE: u32 = 2;
const PULL_UP: u32 = 4;

fn emulator_dir() -> PathBuf { PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..") }
/// `fixtures/…` and `rom/…` as the monorepo's `emulator/` lays them out, or from the directories
/// the environment names (the fork's CI has no monorepo around it).
fn path(rel: &str) -> PathBuf {
    if let (Some(rest), Some(dir)) = (rel.strip_prefix("fixtures/"), std::env::var_os("JUMPERLY_FIXTURES_DIR")) {
        return PathBuf::from(dir).join(rest);
    }
    if let (Some(name), Some(dir)) = (rel.strip_prefix("rom/"), std::env::var_os("ESP32SIM_ROM_DIR")) {
        let rom = PathBuf::from(dir).join(name);
        if rom.exists() { return rom; }
    }
    emulator_dir().join(rel)
}
fn read(rel: &str) -> Vec<u8> {
    let path = path(rel);
    std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}
/// Pin events, RMT frames and UART text of a C3 run (`Emu::run_c3`).
type C3Run = (Vec<(u64, u8, u32)>, Vec<(u64, u32, Vec<bool>)>, String);
/// A merged image of `flash_mb`; a sketch built with FQBN options may have its own bootloader and
/// partition table (`fixtures/bin/<app>.bootloader.bin`, emulator/fixtures/build.sh).
fn merged_sized(app: &str, flash_mb: usize) -> Vec<u8> {
    let mut flash = vec![0xffu8; flash_mb << 20];
    let own = |f: &str| if path(&format!("fixtures/bin/{app}.{f}")).exists() { format!("fixtures/bin/{app}.{f}") } else { format!("fixtures/bin/{f}") };
    for (off, file) in [(0x0, own("bootloader.bin")), (0x8000, own("partitions.bin")), (0x10000, format!("fixtures/bin/{app}.bin"))] {
        let d = read(&file);
        flash[off..off + d.len()].copy_from_slice(&d);
    }
    flash
}

struct Emu(*mut esp32sim_wasm::Emu);
impl Emu {
    fn boot(app: &str) -> Emu { Emu::boot_with(app, |_| {}) }
    /// Boot `app`, calling `setup` on the emulator after the images are loaded and before boot.
    fn boot_with(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu { Emu::boot_sized(app, 4, 0, setup) }
    /// `boot_with` on a chip with `flash_mb` of flash (the image padded to it) and `psram_mb` of PSRAM.
    fn boot_sized(app: &str, flash_mb: u32, psram_mb: u32, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        let board = "none";
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), flash_mb, psram_mb) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let (rom, flash) = (read("rom/esp32s3_rev0_rom.elf"), merged_sized(app, flash_mb as usize));
        // SAFETY: `e` is live and exclusively ours; the buffers are readable for each call.
        unsafe {
            assert_eq!(esp32sim_jumperly_mode(e), 0);
            assert_eq!(esp32sim_load(e, 0, rom.as_ptr(), rom.len()), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    fn run(&mut self, cycles: u32) -> u32 { unsafe { esp32sim_run(self.0, cycles, 0.0) } }
    fn cycles(&self) -> u64 { (unsafe { esp32sim_cycles(self.0) }) as u64 }
    fn buf(&self, len: usize) -> Vec<u8> { unsafe { std::slice::from_raw_parts(esp32sim_buf_ptr(self.0), len).to_vec() } }
    fn pin_events(&mut self) -> Vec<(u64, u8, u32)> {
        let n = unsafe { esp32sim_pin_events_take(self.0) } as usize;
        let b = self.buf(n * 16);
        (0..n).map(|i| {
            let c = &b[i * 16..i * 16 + 16];
            (f64::from_le_bytes(c[0..8].try_into().unwrap()) as u64, u32::from_le_bytes(c[8..12].try_into().unwrap()) as u8, u32::from_le_bytes(c[12..16].try_into().unwrap()))
        }).collect()
    }
    fn uart(&mut self, port: u32) -> String {
        let n = unsafe { esp32sim_uart_take(self.0, port) } as usize;
        String::from_utf8_lossy(&self.buf(n)).into_owned()
    }
    /// Run `cycles` more device cycles (possibly in several yielded slices), collecting pin events and UART0 text.
    fn run_for(&mut self, cycles: u64) -> (Vec<(u64, u8, u32)>, String) {
        let end = self.cycles() + cycles;
        let (mut ev, mut text) = (Vec::new(), String::new());
        while self.cycles() < end {
            let left = (end - self.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(self.run(left), 0);
            ev.extend(self.pin_events());
            text += &self.uart(0);
        }
        (ev, text)
    }
}
impl Drop for Emu {
    fn drop(&mut self) { unsafe { esp32sim_delete(self.0) } }
}

/// (cycle, visible level) of `pin` whenever its driven level changes.
fn level_changes(ev: &[(u64, u8, u32)], pin: u8) -> Vec<(u64, bool)> {
    let mut out = Vec::new();
    let mut last = None;
    for &(c, p, s) in ev {
        if p != pin { continue; }
        let level = s & OUT != 0 && s & ENABLE != 0;
        if last != Some(level) { out.push((c, level)); last = Some(level); }
    }
    out
}

#[test]
fn blink_reports_gpio2_edges_one_second_apart_and_prints() {
    let mut e = Emu::boot("blink");
    let (ev, text) = e.run_for(2_200_000 * MHZ);
    assert!(text.contains("Ready") && text.contains("led=1"), "{text}");
    let highs: Vec<u64> = level_changes(&ev, 2).into_iter().filter(|&(_, l)| l).map(|(c, _)| c).collect();
    assert!(highs.len() >= 2, "{ev:?}");
    let period_us = (highs[1] - highs[0]) / MHZ;
    assert!((999_000..=1_001_000).contains(&period_us), "period {period_us} us");
}

#[test]
fn a_pin_change_ends_the_slice_early() {
    let mut e = Emu::boot("blink");
    e.run_for(1_000_000 * MHZ);
    let start = e.cycles();
    assert_eq!(e.run((1_000_000 * MHZ) as u32), 0);              // asked for a full second ...
    let ran = e.cycles() - start;
    let ev = e.pin_events();
    assert!(!ev.is_empty(), "no pin event");
    assert!(ran < 600_000 * MHZ, "ran {} us", ran / MHZ);        // ... but the next edge (≤ 500 ms) handed control back
    let last = ev.last().unwrap().0;
    assert!(e.cycles() - last <= 2 * 256, "yielded {} cycles after the event", e.cycles() - last);
}

#[test]
fn input_pullup_shows_as_a_pull_and_gpio_input_reaches_the_sketch() {
    let mut e = Emu::boot("button");
    let (ev, text) = e.run_for(300_000 * MHZ);
    assert!(text.contains("Ready"), "{text}");
    let s4 = ev.iter().rev().find(|x| x.1 == 4).expect("no GPIO4 state").2;
    assert!(s4 & PULL_UP != 0 && s4 & ENABLE == 0, "GPIO4 state {s4:#x}");
    unsafe { assert_eq!(esp32sim_gpio_set_input(e.0, 4, 1), 0) };   // released
    e.run_for(20_000 * MHZ);
    unsafe { assert_eq!(esp32sim_gpio_set_input(e.0, 4, 0), 0) };   // pressed
    let (ev, _) = e.run_for(20_000 * MHZ);
    assert_eq!(level_changes(&ev, 2).last().map(|x| x.1), Some(true), "{ev:?}");
}

#[test]
fn uart0_bytes_in_and_out() {
    let mut e = Emu::boot("echo");
    let (_, text) = e.run_for(300_000 * MHZ);
    assert!(text.contains("Ready"), "{text}");
    let msg = b"ping\n";
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 0, msg.as_ptr(), msg.len()) }, 5);   // all accepted
    let (_, text) = e.run_for(50_000 * MHZ);
    assert!(text.contains("ping"), "{text}");
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 9, msg.as_ptr(), msg.len()) }, 0);   // no such port
}

#[test]
fn uart_in_accepts_what_fits_in_the_rx_fifo() {
    let mut e = Emu::boot("echo");
    e.run_for(300_000 * MHZ);
    let big = [b'x'; 300];
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 0, big.as_ptr(), big.len()) }, 128);   // the 128-byte RX FIFO
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 0, big.as_ptr(), big.len()) }, 0);     // still full: nothing dropped, nothing taken
    let (_, text) = e.run_for(20_000 * MHZ);
    assert_eq!(text.len(), 128, "{text}");
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 0, big.as_ptr(), big.len()) }, 128);   // drained by the sketch: room again
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 3, big.as_ptr(), big.len()) }, 300);   // USB-Serial/JTAG queues everything
}

#[test]
fn a_chip_reset_keeps_the_circuit_inputs_and_releases_the_pins() {
    let mut e = Emu::boot("restart");
    unsafe { assert_eq!(esp32sim_gpio_set_input(e.0, 4, 0), 0) };   // the circuit holds GPIO4 low throughout
    let (ev, text) = e.run_for(350_000 * MHZ);
    assert!(text.matches("boot in4=0").count() >= 2, "{text}");
    assert!(!text.contains("boot in4=1"), "{text}");
    let s2: Vec<u32> = ev.iter().filter(|x| x.1 == 2).map(|x| x.2).collect();
    let driven_high = |s: &u32| s & ENABLE != 0 && s & OUT != 0;
    let first_high = s2.iter().position(driven_high).expect("GPIO2 never driven high");
    let released = first_high + s2[first_high..].iter().position(|s| s & ENABLE == 0).expect("GPIO2 not released by the reset");
    assert!(s2[released..].iter().any(driven_high), "GPIO2 not driven high again after the reset: {s2:x?}");
}

/// Jumperly patch J8: the host restarts the chip (the RESET button); device time keeps going.
#[test]
fn a_host_reset_reboots_the_chip_and_keeps_the_clock() {
    let mut e = Emu::boot("blink");
    let (_, text) = e.run_for(600_000 * MHZ);
    assert_eq!(text.matches("Ready").count(), 1, "{text}");
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    assert!(e.cycles() >= before, "cycles went back: {} < {before}", e.cycles());
    let (_, text) = e.run_for(600_000 * MHZ);
    assert_eq!(text.matches("Ready").count(), 1, "{text}");
    assert!(e.cycles() >= before + 600_000 * MHZ);
}

#[test]
fn rgb_led_write_produces_an_rmt_frame_on_gpio48() {
    let mut e = Emu::boot("rgb");
    e.run_for(300_000 * MHZ);
    let n = unsafe { esp32sim_rmt_take(e.0) } as usize;
    assert!(n >= 1, "no RMT frame");
    let b = e.buf(16 + 4);
    assert_eq!(u32::from_le_bytes(b[8..12].try_into().unwrap()), 48);
    assert!(u32::from_le_bytes(b[12..16].try_into().unwrap()) >= 24);
    assert_eq!(&b[16..19], &[20, 10, 30]);                       // GRB of rgbLedWrite(48, 10, 20, 30)
}

/// Jumperly patch J37: the C6 takes Jumperly mode now; the P4 (whose co-processor is a C6) does not.
#[test]
fn jumperly_mode_is_refused_on_the_p4() {
    for (board, refused) in [("esp32p4", 1), ("esp32p4+c6", 1), ("esp32c6", 0)] {
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        assert_eq!(unsafe { esp32sim_jumperly_mode(e) }, refused, "{board}");
        unsafe { esp32sim_delete(e) };
    }
}

/// (cycle, signal, enabled, freq, duty) from esp32sim_pwm_take.
fn pwm_events(e: &mut Emu) -> Vec<(u64, u32, bool, f64, f64)> {
    let n = unsafe { esp32sim_pwm_take(e.0) } as usize;
    let b = e.buf(n * 32);
    (0..n).map(|i| {
        let c = &b[i * 32..i * 32 + 32];
        (f64::from_le_bytes(c[0..8].try_into().unwrap()) as u64, u32::from_le_bytes(c[8..12].try_into().unwrap()),
         u32::from_le_bytes(c[12..16].try_into().unwrap()) & 1 != 0, f64::from_le_bytes(c[16..24].try_into().unwrap()),
         f64::from_le_bytes(c[24..32].try_into().unwrap()))
    }).collect()
}
/// The last PWM state of the matrix signal currently routed to `pin`.
fn pwm_on_pin(e: &mut Emu, ev: &[(u64, u32, bool, f64, f64)], pin: u32) -> (bool, f64, f64) {
    let signal = unsafe { esp32sim_pin_state(e.0, pin) } >> 16 & 0x1ff;
    let (_, _, en, f, d) = *ev.iter().rev().find(|x| x.1 == signal).unwrap_or_else(|| panic!("no PWM on pin {pin} (signal {signal})"));
    (en, f, d)
}

#[test]
fn ledc_analog_write_ledc_write_and_tone() {
    let mut e = Emu::boot("pwm");
    let (_, text) = e.run_for(300_000 * MHZ);
    assert!(text.contains("Ready"), "{text}");
    let ev = pwm_events(&mut e);
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 5);
    assert!(en && (f - 1000.0).abs() < 1.0 && (d - 0.25).abs() < 1e-6, "pin 5: {en} {f} {d}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 6);
    assert!(en && (f - 5000.0).abs() < 1.0 && (d - 0.25).abs() < 1e-6, "pin 6: {en} {f} {d}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 7);
    assert!(en && (f - 440.0).abs() < 1.0 && (d - 511.0 / 1024.0).abs() < 1e-3, "pin 7: {en} {f} {d}");
}

#[test]
fn servo_uses_mcpwm_at_50_hz_with_the_pulse_as_duty() {
    let mut e = Emu::boot("servo");
    let mut duties = Vec::new();
    for _ in 0..40 {
        e.run_for(10_000 * MHZ);
        for (_, s, en, f, d) in pwm_events(&mut e) {
            if (160..=171).contains(&s) && en {
                assert!((f - 50.0).abs() < 0.01, "freq {f}");
                if duties.last() != Some(&d) { duties.push(d); }
            }
        }
    }
    // ESP32Servo: us = map(angle, 0, 180, 544, 2400), ticks = us / 19.53125, duty = ticks / 1024
    for want in [27.0 / 1024.0, 75.0 / 1024.0, 122.0 / 1024.0] {
        assert!(duties.iter().any(|d| (d - want).abs() < 0.002), "no duty near {want}: {duties:?}");
    }
    let signal = unsafe { esp32sim_pin_state(e.0, 18) } >> 16 & 0x1ff;
    assert!((160..=171).contains(&signal), "GPIO18 routed to signal {signal}");
}

/// Jumperly patch J50: the code a chip reads for `mv` at the core's 12 dB outside Jumperly mode:
/// the same `voltage_code` the SENS (S3), APB SAR (C3, C6) and classic SENS models call, which
/// `cli/tests/adc.rs` and the chips' own tests drive without Jumperly mode.
fn chip_code(mv: u32, calibration: esp_periph::sar_adc::Calibration) -> u32 {
    esp_periph::sar_adc::voltage_code(mv as f32 / 1000.0, 3, calibration)
}

/// Jumperly patch J50 (was J5's straight line): Jumperly mode reads the code of a typical S3 at
/// 12 dB, the one the chip reads without it: 1.55 V is 1670 on ADC1 (ESP-IDF 5.5.5's curve fitting
/// at zero eFuse differences, `esp_periph::sar_adc::calibration_tests`), 3.3 V is above ADC2's curve
/// (it tops at 3188 mV) and reads 4095.
#[test]
fn analog_read_follows_the_pad_voltage() {
    use esp_periph::sar_adc::Calibration::{S3Adc1, S3Adc2};
    let mut e = Emu::boot("adc");
    unsafe {
        assert_eq!(esp32sim_adc_set(e.0, 1, 1550), 0);
        assert_eq!(esp32sim_adc_set(e.0, 11, 3300), 0);
        assert_eq!(esp32sim_adc_set(e.0, 21, 100), 1);
    }
    let (_, text) = e.run_for(400_000 * MHZ);
    let line = text.lines().rev().find(|l| l.starts_with("a1=")).unwrap_or_else(|| panic!("no reading: {text}"));
    assert_eq!((chip_code(1550, S3Adc1), chip_code(3300, S3Adc2)), (1670, 4095), "without Jumperly mode");
    assert_eq!(line.trim(), "a1=1670 a11=4095");
    unsafe { esp32sim_adc_set(e.0, 1, 0) };
    let (_, text) = e.run_for(100_000 * MHZ);
    assert!(text.lines().rev().find(|l| l.starts_with("a1=")).is_some_and(|l| l.starts_with("a1=0 ")), "{text}");
}

#[test]
fn wire_scan_write_and_read_through_the_host_bridge() {
    use std::{cell::RefCell, rc::Rc};
    let mem = Rc::new(RefCell::new(([0u8; 256], 0usize, false)));            // (registers, pointer, expect register)
    let m = mem.clone();
    set_native_bus_host(move |_bus, op, arg| {
        let mut s = m.borrow_mut();
        match op {
            0 => { if arg >> 1 != 0x50 { return 0; } s.2 = arg & 1 == 0; 1 }
            1 => { if s.2 { s.1 = arg as usize; s.2 = false; } else { let p = s.1; s.0[p & 255] = arg as u8; s.1 += 1; } 1 }
            2 => { let p = s.1; s.1 += 1; u32::from(s.0[p & 255]) }
            _ => 0,
        }
    }, |_host, _tx, _rx| {});
    let mut e = Emu::boot("i2c");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 1, 0) }, 0);
    let text = run_with_bus_service(&mut e, "rd=");
    assert!(text.contains("found 0x50"), "{text}");
    assert_eq!(text.matches("found").count(), 1, "{text}");                  // every other address NACKs
    assert!(text.contains("rd=66"), "{text}");                               // 0x42
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 90) }, 8);                 // SDA input on GPIO8
}

#[test]
fn spi_transfer_through_the_host_bridge() {
    set_native_bus_host(|_, _, _| 0, |host, tx, rx| { assert_eq!(host, 2); for (r, t) in rx.iter_mut().zip(tx) { *r = !t; } });
    let mut e = Emu::boot("spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    let text = run_with_bus_service(&mut e, "spi=");
    assert!(text.contains("spi=5a edcb"), "{text}");
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 102) }, 13);               // MISO on GPIO13
}

/// Jumperly patch J18: the `spi3` fixture drives an ILI9341 on SPI2 (FSPI) and a microSD on SPI3
/// (`SPIClass(HSPI)`, MISO on GPIO16). Nothing answers, so the card never mounts, but its CMD0 reaches
/// the host as a controller-3 transfer and the TFT's traffic as controller-2 transfers.
#[test]
fn spi3_transfers_reach_the_host_as_controller_3() {
    use std::{cell::RefCell, rc::Rc};
    let seen = Rc::new(RefCell::new((Vec::new(), Vec::new())));               // (SPI2 bytes, SPI3 bytes)
    let s = seen.clone();
    set_native_bus_host(|_, _, _| 0, move |host, tx, _rx| {
        let mut s = s.borrow_mut();
        match host { 2 => s.0.extend_from_slice(tx), 3 => s.1.extend_from_slice(tx), _ => panic!("controller {host}") }
    });
    let mut e = Emu::boot("spi3");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    let text = run_with_bus_service(&mut e, "mount failed");
    assert!(text.contains("tft ready") && text.contains("mount failed"), "{text}");
    let cmd0 = [0x40u8, 0, 0, 0, 0, 0x95];
    let (spi2, spi3) = &*seen.borrow();
    assert!(spi3.windows(6).any(|w| w == cmd0), "CMD0 on SPI3");
    assert!(!spi2.windows(6).any(|w| w == cmd0), "no CMD0 on SPI2");
    assert!(spi2.len() > 16, "the TFT's init went over SPI2");
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 67) }, 16);                // SPI3_Q on GPIO16
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 102) }, 13);               // FSPIQ on GPIO13
}

/// Jumperly patch J31: a transfer for the host ends the slice and shows in `esp32sim_bus_pending`
/// until `esp32sim_bus_service` runs it; a slice without one reports nothing to serve.
#[test]
fn bus_pending_shows_a_waiting_transfer_until_bus_service() {
    set_native_bus_host(|_, _, _| 0, |_host, tx, rx| { for (r, t) in rx.iter_mut().zip(tx) { *r = !t; } });
    let mut e = Emu::boot("spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
    let end = e.cycles() + 3_000_000 * MHZ;
    let (mut waited, mut text) = (0, String::new());
    while e.cycles() < end && !text.contains("spi=") {
        assert_eq!(e.run((1_000 * MHZ) as u32), 0);
        let pending = unsafe { esp32sim_bus_pending(e.0) };
        assert_eq!(unsafe { esp32sim_bus_service(e.0) }, pending);
        assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
        waited += pending;
        text += &e.uart(0);
    }
    assert!(text.contains("spi=5a edcb"), "{text}");
    assert!(waited >= 2, "{waited} transfers waited");
}

/// Run in ≤ 1 ms slices, serving the bus bridges after every return (a deferred transaction ends the
/// slice early), until UART0 shows `until` or 3 s of device time pass. Returns the UART0 text.
fn run_with_bus_service(e: &mut Emu, until: &str) -> String {
    let end = e.cycles() + 3_000_000 * MHZ;
    let mut text = String::new();
    while e.cycles() < end && !text.contains(until) {
        assert_eq!(e.run((1_000 * MHZ) as u32), 0);
        unsafe { esp32sim_bus_service(e.0) };
        text += &e.uart(0);
    }
    text
}

// ------------------------------------------------------------------ Jumperly patch J9: ESP32-C3

const C3_MHZ: u64 = 160;
const C3_RMT_SIGNAL: u32 = 51;

/// The C3 fixture as a whole-flash image: its own bootloader and partitions, the app at 0x10000.
fn merged_c3(app: &str) -> Vec<u8> {
    let mut flash = vec![0xffu8; 4 << 20];
    for (off, file) in [(0x0, format!("fixtures/bin/{app}.bootloader.bin")), (0x8000, format!("fixtures/bin/{app}.partitions.bin")), (0x10000, format!("fixtures/bin/{app}.bin"))] {
        let d = read(&file);
        flash[off..off + d.len()].copy_from_slice(&d);
    }
    flash
}

impl Emu {
    fn boot_c3(app: &str) -> Emu { Emu::boot_c3_with(app, |_| {}) }
    /// `boot_c3`, calling `setup` after the images are loaded and before boot.
    fn boot_c3_with(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        let board = "esp32c3";
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let (rom, flash) = (read("rom/esp32c3_rev3_rom.elf"), merged_c3(app));
        // SAFETY: `e` is live and exclusively ours; the buffers are readable for each call.
        unsafe {
            assert_eq!(esp32sim_jumperly_mode(e), 0);
            assert_eq!(esp32sim_load(e, 0, rom.as_ptr(), rom.len()), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    /// The RMT frames since the last call: (cycle, pin, bits).
    fn rmt_frames(&mut self) -> Vec<(u64, u32, Vec<bool>)> {
        let n = unsafe { esp32sim_rmt_take(self.0) } as usize;
        let b = self.buf(n * 20);                                 // the fixtures send 24-bit frames: 16 + 4 bytes each
        let mut at = 0;
        let mut out = Vec::new();
        for _ in 0..n {
            let cycle = f64::from_le_bytes(b[at..at + 8].try_into().unwrap()) as u64;
            let pin = u32::from_le_bytes(b[at + 8..at + 12].try_into().unwrap());
            let count = u32::from_le_bytes(b[at + 12..at + 16].try_into().unwrap()) as usize;
            assert_eq!(count, 24, "only 24-bit frames are expected here");
            let packed = &b[at + 16..at + 16 + count.div_ceil(8).next_multiple_of(4)];
            out.push((cycle, pin, (0..count).map(|i| packed[i / 8] & (0x80 >> (i % 8)) != 0).collect()));
            at += 16 + packed.len();
        }
        out
    }
    /// Like `run_for`, but also collecting the RMT frames, at the C3 clock.
    fn run_c3(&mut self, us: u64) -> C3Run {
        let end = self.cycles() + us * C3_MHZ;
        let (mut ev, mut frames, mut text) = (Vec::new(), Vec::new(), String::new());
        while self.cycles() < end {
            let left = (end - self.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(self.run(left), 0);
            ev.extend(self.pin_events());
            frames.extend(self.rmt_frames());
            text += &self.uart(0);
        }
        (ev, frames, text)
    }
}

#[test]
fn c3_blink_prints_on_uart0_and_drives_the_rgb_led_through_rmt_on_gpio8() {
    let mut e = Emu::boot_c3("c3-blink");
    let (ev, frames, text) = e.run_c3(2_200_000);
    assert!(text.contains("Ready") && text.contains("led=1") && text.contains("led=0"), "{text}");
    // Every digitalWrite(LED_BUILTIN) is one 24-bit WS2812 frame on GPIO8: lit, then dark, 500 ms apart.
    assert!(frames.len() >= 4, "{} frames", frames.len());
    assert!(frames.iter().all(|f| f.1 == 8 && f.2.len() == 24), "{frames:?}");
    let lit = |f: &(u64, u32, Vec<bool>)| f.2.iter().any(|&b| b);
    assert!(lit(&frames[0]) && !lit(&frames[1]) && lit(&frames[2]), "{frames:?}");
    let period_us = (frames[2].0 - frames[0].0) / C3_MHZ;
    assert!((999_000..=1_001_000).contains(&period_us), "period {period_us} us");
    // GPIO8 is routed to the RMT output signal; the C3 reports it in the S3 state-word layout.
    let s8 = ev.iter().rev().find(|x| x.1 == 8).expect("no GPIO8 state").2;
    assert_eq!(s8 >> 16, C3_RMT_SIGNAL, "GPIO8 state {s8:#x}");
}

#[test]
fn c3_an_rmt_frame_ends_the_slice_early() {
    let mut e = Emu::boot_c3("c3-blink");
    e.run_c3(1_000_000);
    let start = e.cycles();
    assert_eq!(e.run((1_000_000 * C3_MHZ) as u32), 0);
    let ran = e.cycles() - start;
    assert!(!e.rmt_frames().is_empty(), "no RMT frame");
    assert!(ran < 600_000 * C3_MHZ, "ran {} us", ran / C3_MHZ);
}

#[test]
fn c3_pin_ranges_and_console_ports() {
    let mut e = Emu::boot_c3("c3-blink");
    e.run_c3(300_000);
    unsafe {
        assert_eq!(esp32sim_gpio_set_input(e.0, 21, 1), 0);
        assert_eq!(esp32sim_gpio_set_input(e.0, 22, 1), 1);          // the C3 has GPIO0..21
        assert_eq!(esp32sim_pin_state(e.0, 22), 0);
        assert_eq!(esp32sim_pin_watch(e.0, 0x3f, 0), 0);
        assert_eq!(esp32sim_uart_take(e.0, 2), 0);                   // no third UART
        let msg = b"x";
        assert_eq!(esp32sim_uart_in(e.0, 1, msg.as_ptr(), 1), 1);    // UART1 exists
        assert_eq!(esp32sim_uart_in(e.0, 2, msg.as_ptr(), 1), 0);
    }
}

#[test]
fn c3_a_host_reset_reboots_the_chip_and_keeps_the_clock() {
    let mut e = Emu::boot_c3("c3-blink");
    let (_, _, text) = e.run_c3(600_000);
    assert_eq!(text.matches("Ready").count(), 1, "{text}");
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let (_, _, text) = e.run_c3(600_000);
    assert_eq!(text.matches("Ready").count(), 1, "{text}");
    assert!(e.cycles() >= before + 600_000 * C3_MHZ);
}

// ------------------------------------------------------------------ Jumperly patch J19: UART pins

/// The matrix output signal in a pin state word (bits 16..24).
fn signal_of(e: &Emu, pin: u32) -> u32 { (unsafe { esp32sim_pin_state(e.0, pin) } >> 16) & 0x1ff }

/// `esp32sim_uart_pins` as (TX, RX), 255 for none.
fn uart_pins(e: &Emu, port: u32) -> (u32, u32) {
    let v = unsafe { esp32sim_uart_pins(e.0, port) };
    (v & 0xff, v >> 8 & 0xff)
}

/// `serial12` runs Serial1 (RX 16, TX 17) and Serial2 (RX 4, TX 5): what they send comes out of
/// console ports 1 and 2, and lines the host puts in come back on UART0. GPIO17 is UART1's own
/// IO_MUX TX pad, so U1TXD leaves there without the matrix; RX on GPIO16 and all of UART2 go through
/// the matrix (U1RXD 15, U2TXD / U2RXD 18).
#[test]
fn serial1_and_serial2_on_matrix_pins() {
    let mut e = Emu::boot("serial12");
    let (_, text) = e.run_for(400_000 * MHZ);
    assert!(text.contains("Ready"), "{text}");
    let (one, two) = (e.uart(1), e.uart(2));
    assert!(one.contains("one 0
") && one.contains("one 2
"), "{one}");
    assert!(two.contains("two 0
") && !two.contains("one"), "{two}");
    assert_eq!(signal_of(&e, 5), 18);                                      // U2TXD_OUT on the matrix
    assert_eq!(unsafe { (esp32sim_gpio_in_pin(e.0, 15), esp32sim_gpio_in_pin(e.0, 18)) }, (16, 4));
    assert_eq!(uart_pins(&e, 0), (43, 44));                                // UART0 on its IO_MUX pads
    assert_eq!(uart_pins(&e, 1), (17, 16));
    assert_eq!(uart_pins(&e, 2), (5, 4));
    assert_eq!(uart_pins(&e, 3), (255, 255));
    // J21: the baud each port is set to (Serial1 / Serial2 at 115200 in the sketch), 0 for none.
    for port in 0..3 {
        let baud = unsafe { esp32sim_uart_baud(e.0, port) };
        assert!(baud.abs_diff(115_200) * 100 <= 115_200 * 3, "port {port}: {baud}");
    }
    assert_eq!(unsafe { esp32sim_uart_baud(e.0, 3) }, 0);
    unsafe {
        assert_eq!(esp32sim_uart_in(e.0, 1, b"hi
".as_ptr(), 3), 3);
        assert_eq!(esp32sim_uart_in(e.0, 2, b"yo
".as_ptr(), 3), 3);
    }
    let (_, text) = e.run_for(50_000 * MHZ);
    assert!(text.contains("rx1=hi") && text.contains("rx2=yo"), "{text}");
}

/// The C3's input selection has SIG_IN_SEL at bit 6 and the pad in bits 0..4 (the S3: bit 7, 0..5).
/// `c3-serial1` runs Serial1 on RX 3, TX 4.
#[test]
fn c3_serial1_on_matrix_pins() {
    let mut e = Emu::boot_c3("c3-serial1");
    let (_, _, text) = e.run_c3(400_000);
    assert!(text.contains("Ready"), "{text}");
    let one = e.uart(1);
    assert!(one.contains("one 0\n") && one.contains("one 2\n"), "{one}");
    assert_eq!(signal_of(&e, 4), 9);                                       // U1TXD_OUT
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 9) }, 3);                // U1RXD_IN reads GPIO3
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 6) }, 255);              // UART0 RX on its IO_MUX pad
    assert_eq!(uart_pins(&e, 0), (21, 20));
    assert_eq!(uart_pins(&e, 1), (4, 3));
    assert_eq!(uart_pins(&e, 2), (255, 255));
    let baud = unsafe { esp32sim_uart_baud(e.0, 1) };
    assert!(baud.abs_diff(115_200) * 100 <= 115_200 * 3, "{baud}");
    assert_eq!(unsafe { esp32sim_uart_in(e.0, 1, b"hi\n".as_ptr(), 3) }, 3);
    let (_, _, text) = e.run_c3(50_000);
    assert!(text.contains("rx1=hi"), "{text}");
}

/// Jumperly patches J66 and J67: `Serial` of a build with USBMode=default is the CDC port of TinyUSB
/// on the OTG core, whose data FIFOs the driver reads and writes itself. Console port 3 is the
/// computer at the socket: it opens the port, types and reads, and opens it again after a restart by
/// the program and one by the RESET button.
#[test]
fn s3_serial_on_the_otg_core() {
    fn typed(e: &mut Emu, line: &str) { assert_eq!(unsafe { esp32sim_uart_in(e.0, 3, line.as_ptr(), line.len()) }, line.len() as u32) }
    fn until(e: &mut Emu, text: &str) -> String {
        let mut out = String::new();
        for _ in 0..600 {                                                 // 3 s of device time
            e.run_for(5_000 * MHZ);
            out += &e.uart(3);
            if out.contains(text) { return out; }
        }
        panic!("no {text:?} on port 3: {out:?}");
    }
    let mut e = Emu::boot("s3-otg-cdc");
    until(&mut e, "Ready 115200\n");                                      // DTR, and the baud of the line coding
    let long = "x".repeat(200);
    typed(&mut e, &format!("{long}\n"));                                  // four packets
    until(&mut e, &format!("200 {long}\n"));
    typed(&mut e, "long\n");                                              // 4100 bytes back, more than the FIFOs hold
    let out = until(&mut e, "099 0123456789abcdefghijklmnopqrstuvwxyz\n");
    assert_eq!(out, (0..100).map(|i| format!("{i:03} 0123456789abcdefghijklmnopqrstuvwxyz\n")).collect::<String>());
    typed(&mut e, "restart\n");
    until(&mut e, "Ready 115200\n");
    typed(&mut e, "again\n");
    until(&mut e, "5 again\n");
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);                        // the RESET button of the board
    until(&mut e, "Ready 115200\n");
    typed(&mut e, "once more\n");
    until(&mut e, "9 once more\n");
}

// ------------------------------------------------------------------ Jumperly patch J11: Wi-Fi

/// Attach the virtual AP from fields (`esp32sim_wifi_ap`); returns its result code.
fn wifi_ap(e: *mut esp32sim_wasm::Emu, ssid: &str, psk: &str, channel: u32) -> u32 {
    // SAFETY: `e` is live and exclusively ours; the strings are readable for the call.
    unsafe { esp32sim_wifi_ap(e, ssid.as_ptr(), ssid.len(), psk.as_ptr(), psk.len(), channel) }
}

/// The SSID `esp32sim_wifi_probe_take` hands over, if any.
fn probed(e: &mut Emu) -> Option<String> {
    let n = unsafe { esp32sim_wifi_probe_take(e.0) } as usize;
    (n > 0).then(|| String::from_utf8_lossy(&e.buf(n)).into_owned())
}

/// Run until UART0 shows `text`, at most `max_us` of device time; the probed SSIDs on the way.
fn run_until(e: &mut Emu, text: &str, max_us: u64) -> (String, Vec<String>) {
    let (mut out, mut ssids) = (String::new(), Vec::new());
    let end = e.cycles() + max_us * MHZ;
    while e.cycles() < end && !out.contains(text) {
        let (_, t) = e.run_for(10_000 * MHZ);
        out += &t;
        ssids.extend(probed(e));
    }
    (out, ssids)
}

#[test]
fn wifi_ap_rejects_bad_fields_before_anything_is_attached() {
    let board = "none";
    let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert!(!e.is_null());
    assert_eq!(wifi_ap(e, "", "", 6), 1);
    assert_eq!(wifi_ap(e, "Jumperly", "short", 6), 1);
    assert_eq!(wifi_ap(e, "Jumperly", "", 15), 1);
    assert_eq!(wifi_ap(e, "a,b=c", "pass,word=1", 1), 0);
    assert_eq!(unsafe { esp32sim_wifi_probe_take(e) }, 0, "nothing probed yet");
    unsafe { esp32sim_delete(e) };
}

#[test]
fn a_sketch_joining_another_network_shows_its_ssid_and_joins_once_the_ap_matches() {
    let mut e = Emu::boot_with("wifi-home", |e| assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0));
    let (_, ssids) = run_until(&mut e, "connected", 4_000_000);
    assert!(ssids.iter().any(|s| s == "Home"), "probed {ssids:?}");
    assert!(ssids.iter().all(|s| s == "Home"), "probed {ssids:?}");
    drop(e);
    let mut e = Emu::boot_with("wifi-home", |e| assert_eq!(wifi_ap(e, "Home", "home-pass-123", 6), 0));
    let (text, ssids) = run_until(&mut e, "connected ip=10.0.2.15", 8_000_000);
    assert!(text.contains("connected ip=10.0.2.15"), "{text}");
    assert!(ssids.is_empty(), "probed {ssids:?}");
}

// ------------------------------------------------------------------ Jumperly patch J13: the host's network

/// One record of `esp32sim_nat_take`: (op, flags, port, id, data).
type NetOp = (u8, u8, u16, u32, Vec<u8>);

fn net_take(e: &mut Emu) -> Vec<NetOp> {
    // SAFETY: `e` is live and exclusively ours; the bytes are copied before the next call.
    let b = unsafe { let n = esp32sim_nat_take(e.0); std::slice::from_raw_parts(esp32sim_nat_ptr(e.0), n).to_vec() };
    let (mut out, mut at) = (Vec::new(), 0);
    while at < b.len() {
        let r = &b[at..];
        let len = u32::from_le_bytes(r[8..12].try_into().unwrap()) as usize;
        out.push((r[0], r[1], u16::from_le_bytes([r[2], r[3]]), u32::from_le_bytes(r[4..8].try_into().unwrap()), r[12..12 + len].to_vec()));
        at += (12 + len).next_multiple_of(4);
    }
    assert_eq!(at, b.len());
    out
}

fn net_event(e: &mut Emu, kind: u32, id: u32, arg: u32, data: &[u8]) -> u32 {
    // SAFETY: `e` is live and exclusively ours; `data` is readable for the call.
    unsafe { esp32sim_nat_event(e.0, kind, id, arg, data.as_ptr(), data.len()) }
}

/// A scripted internet: names resolve (example.com to 93.184.215.14, mcu1.jumperly.internal to the
/// first board, AAAA to nothing), every TCP
/// connection opens, and a request is answered `HTTP/1.0 200 OK` with `hi`, then EOF.
#[derive(Default)]
struct ScriptedHost { ops: Vec<NetOp>, requests: std::collections::HashMap<u32, Vec<u8>> }
const HTTP_REPLY: &[u8] = b"HTTP/1.0 200 OK\r\nContent-Type: text/plain\r\n\r\nhi";

impl ScriptedHost {
    fn serve(&mut self, e: &mut Emu) {
        for op in net_take(e) {
            let (kind, _, port, id, data) = op.clone();
            match kind {
                1 => assert_eq!(net_event(e, 1, id, 65536, &[]), 1),
                2 => {
                    let req = self.requests.entry(id).or_default();
                    let complete = req.windows(4).any(|w| w == b"\r\n\r\n");
                    req.extend_from_slice(&data);
                    if !complete && req.windows(4).any(|w| w == b"\r\n\r\n") {
                        assert_eq!(net_event(e, 3, id, 0, HTTP_REPLY), HTTP_REPLY.len() as u32);
                        assert_eq!(net_event(e, 4, id, 0, &[]), 1);
                    }
                }
                8 => {
                    let name = String::from_utf8(data).unwrap();
                    let addrs: &[u8] = match (name.as_str(), port) { (_, 28) => &[], ("example.com", _) => &[93, 184, 215, 14], ("mcu1.jumperly.internal", _) => &[10, 0, 2, 15], _ => &[203, 0, 113, 7] };
                    assert_eq!(net_event(e, 8, id, 60, addrs), 1);
                }
                _ => {}
            }
            self.ops.push(op);
        }
    }
}

#[test]
fn net_host_needs_an_access_point_and_without_it_nothing_is_queued() {
    let board = "none";
    let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert!(!e.is_null());
    assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 1);
    assert_eq!(unsafe { esp32sim_nat_take(e) }, 0);
    assert_eq!(unsafe { esp32sim_nat_event(e, 1, 1, 0, std::ptr::null(), 0) }, 0);
    assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
    assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    assert_eq!(unsafe { esp32sim_wifi_stat(e, 0) }, 0.0);
    assert_eq!(unsafe { esp32sim_nat_event(e, 99, 1, 0, std::ptr::null(), 0) }, 0, "unknown kind");
    // a live relay takes a flow the host opens (J15) and counts it; a new access point ends the relay
    let peer = [203u8, 0, 113, 9, 0x50, 0xc3];
    assert_eq!(unsafe { esp32sim_nat_event(e, 10, 0x8000_0001, 80, peer.as_ptr(), peer.len()) }, 1);
    assert_eq!(unsafe { esp32sim_wifi_stat(e, 2) }, 1.0);
    assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
    assert_eq!(unsafe { esp32sim_nat_event(e, 10, 0x8000_0002, 80, peer.as_ptr(), peer.len()) }, 0, "a new access point ends the relay");
    assert_eq!(unsafe { esp32sim_wifi_stat(e, 2) }, 0.0, "and its flows are not counted");
    assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    assert_eq!(unsafe { esp32sim_nat_event(e, 10, 0x8000_0002, 80, peer.as_ptr(), peer.len()) }, 1, "a new relay after it");
    unsafe { esp32sim_delete(e) };
}

/// J22 over upstream's `esp32sim_wifi_nearby` and the fork's access point (`esp32sim_wifi_ap`):
/// networks around the user are heard by a scan with their own channel, signal and security; one
/// with the access point's own SSID is that AP; bad specs are refused and change nothing.
#[test]
fn a_scan_lists_the_networks_around_with_their_channel_signal_and_security() {
    let specs = "ssid=Home,chan=11,rssi=-55,secure=1,bssid=02:00:00:00:00:11
        ssid=Cafe,chan=1,rssi=-72,secure=0,bssid=02:00:00:00:00:22
        ssid=Jumperly,chan=3,rssi=-30,secure=0,bssid=02:00:00:00:00:33";
    let mut e = Emu::boot_with("wifi-net", |e| {
        let nearby = |s: &str| unsafe { esp32sim_wifi_nearby(e, s.as_ptr(), s.len()) };
        assert_eq!(nearby(specs), 1, "no access point yet");
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(nearby(specs), 0);
        assert_eq!(nearby("ssid=x,chan=15"), 1, "channel 15");
        assert_eq!(nearby("ssid=a,bssid=02:00:00:00:00:44
ssid=b,bssid=02:00:00:00:00:44"), 1, "one BSSID twice");
    });
    let (_, text) = e.run_for(8_000_000 * MHZ);
    assert!(text.contains("scan: 3 network(s)"), "{text}");
    assert!(text.contains("Jumperly rssi=-40 ch=6 open"), "{text}");
    assert!(text.contains("Home rssi=-55 ch=11 secured"), "{text}");
    assert!(text.contains("Cafe rssi=-72 ch=1 open"), "{text}");
}

#[test]
fn wifi_net_reaches_a_scripted_internet_through_the_host() {
    let mut e = Emu::boot_with("wifi-net", |e| {
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    });
    let mut host = ScriptedHost::default();
    let mut text = String::new();
    let end = e.cycles() + 30_000_000 * MHZ;
    while e.cycles() < end && !text.contains("http GET") {
        let (_, t) = e.run_for(10_000 * MHZ);
        text += &t;
        host.serve(&mut e);
    }
    assert!(text.contains("ip=10.0.2.15 gw=10.0.2.2 dns=10.0.2.3"), "{text}");
    assert!(text.contains("dns: example.com -> 93.184.215.14"), "{text}");
    assert!(text.contains("time: 20"), "SNTP answered locally: {text}");
    assert!(text.contains("http GET http://example.com/ -> 200"), "{text}");
    let kinds: Vec<u8> = host.ops.iter().map(|o| o.0).collect();
    assert!(!kinds.contains(&5), "no UDP through the host (DNS by RESOLVE, SNTP local): {kinds:?}");
    let connect = host.ops.iter().find(|o| o.0 == 1).expect("no TCP_CONNECT").clone();
    assert_eq!((connect.2, connect.4.as_slice()), (80, &[93, 184, 215, 14][..]));
    let request = String::from_utf8_lossy(&host.requests[&connect.3]).into_owned();
    assert!(request.starts_with("GET / HTTP/1.1\r\n") && request.contains("Host: example.com"), "{request}");
    let raw = e.0;
    let stat = |which| unsafe { esp32sim_wifi_stat(raw, which) };
    assert_eq!((stat(0), stat(1)), (1.0, 1.0), "joined, leased");
    assert_eq!(stat(3), request.len() as f64);
    assert_eq!(stat(4), HTTP_REPLY.len() as f64);
    assert!(stat(6) >= 2.0, "example.com and pool.ntp.org");
    assert_eq!(stat(5), 0.0);
    // http.end() closes the flow: the guest's FIN, then the NAT forgets it.
    for _ in 0..100 {
        if host.ops.iter().any(|o| o.0 == 4 && o.3 == connect.3) { break; }
        e.run_for(10_000 * MHZ);
        host.serve(&mut e);
    }
    let closes: Vec<_> = host.ops.iter().filter(|o| o.3 == connect.3 && matches!(o.0, 3 | 4)).map(|o| (o.0, o.1)).collect();
    assert_eq!(closes, vec![(3, 0), (4, 0)], "shutdown, then a graceful close");
    assert_eq!(stat(2), 0.0);
}

// ------------------------------------------------------------------ Jumperly patch J14: the LAN between boards

const LAN_LATENCY_US: u64 = 500;

fn set_mac(e: *mut esp32sim_wasm::Emu, mac: [u8; 6]) -> u32 { unsafe { esp32sim_set_mac(e, mac.as_ptr()) } }

/// The packets of `esp32sim_lan_take`: (device µs, IPv4 packet).
fn lan_take(e: &mut Emu) -> Vec<(f64, Vec<u8>)> {
    let n = unsafe { esp32sim_lan_take(e.0) } as usize;
    let b = e.buf(unsafe { esp32sim_buf_len(e.0) });
    let (mut out, mut at) = (Vec::new(), 0);
    for _ in 0..n {
        let t = f64::from_le_bytes(b[at..at + 8].try_into().unwrap());
        let len = u32::from_le_bytes(b[at + 8..at + 12].try_into().unwrap()) as usize;
        out.push((t, b[at + 12..at + 12 + len].to_vec()));
        at += (12 + len).next_multiple_of(4);
    }
    assert_eq!(at, b.len());
    out
}

/// A board of the test network and the packets due to it: (device µs, packet). `mhz` and `port`:
/// its clock and the console port its sketch prints on (Jumperly patch J37: the C6's 160 MHz and
/// USB-Serial/JTAG beside the S3's 240 MHz and UART0).
struct Board { e: Emu, ip: [u8; 4], inbox: Vec<(u64, Vec<u8>)>, text: String, host: Option<ScriptedHost>, mhz: u64, port: u32 }
impl Board {
    fn now_us(&self) -> u64 { self.e.cycles() / self.mhz }
}

fn group(ip: &[u8]) -> bool { ip == [10, 0, 2, 255] || ip == [255; 4] || ip[0] & 0xf0 == 224 }

/// Run every board to `until_us` in lockstep slices of `slice_us`, a packet reaching its peers
/// `LAN_LATENCY_US` after it was sent, by their own clocks, until `done` holds.
fn run_lan(boards: &mut [Board], slice_us: u64, until_us: u64, done: impl Fn(&[Board]) -> bool) {
    let mut t = boards.iter().map(Board::now_us).max().unwrap();
    while t < until_us && !done(boards) {
        t += slice_us;
        for i in 0..boards.len() {
            loop {
                let b = &mut boards[i];
                let target = b.inbox.iter().map(|p| p.0).min().map_or(t, |due| due.min(t));
                let start = b.now_us();
                if start < target {
                    let left = (target * b.mhz).saturating_sub(b.e.cycles()).min(u32::MAX as u64) as u32;
                    assert_eq!(b.e.run(left.max(1)), 0);
                    b.text += &b.e.uart(b.port);
                    b.e.pin_events();
                    if let Some(h) = &mut b.host { h.serve(&mut b.e); }
                }
                let now = b.e.cycles() as f64 / b.mhz as f64;
                let sent = lan_take(&mut boards[i].e);
                for (stamp, packet) in sent {
                    assert!(stamp >= start as f64 - 1.0 && stamp <= now + 1.0, "stamp {stamp} outside {start}..{now}");
                    for (j, peer) in boards.iter_mut().enumerate() {
                        if j == i || !(packet[16..20] == peer.ip || group(&packet[16..20])) { continue; }
                        let due = stamp as u64 + LAN_LATENCY_US;
                        assert!(due >= peer.now_us(), "a packet due at {due} reaches a board already at {}", peer.now_us());
                        peer.inbox.push((due, packet.clone()));
                    }
                }
                let b = &mut boards[i];
                let now = b.now_us();
                let (due, later): (Vec<_>, Vec<_>) = std::mem::take(&mut b.inbox).into_iter().partition(|p| p.0 <= now);
                b.inbox = later;
                for (_, packet) in due {
                    assert_eq!(unsafe { esp32sim_lan_receive(b.e.0, packet.as_ptr(), packet.len()) }, 0);
                }
                if now >= t { break; }
            }
        }
    }
}

/// A board's place on the test network, before boot: its MAC, the access point, its address, its
/// peers and (`host`) the page's relay.
fn lan_setup(e: *mut esp32sim_wasm::Emu, ip: [u8; 4], mac_last: u8, peers: &[[u8; 4]], host: bool) {
    assert_eq!(set_mac(e, [0x44, 0x1b, 0xf6, 0x75, 0xdc, mac_last]), 0);
    assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
    assert_eq!(unsafe { esp32sim_net_station(e, ip.as_ptr()) }, 0);
    let flat: Vec<u8> = peers.concat();
    assert_eq!(unsafe { esp32sim_lan_peers(e, flat.as_ptr(), peers.len() as u32) }, 0);
    if host { assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0); }
}

fn lan_board(app: &str, ip: [u8; 4], mac_last: u8, peers: &[[u8; 4]], host: bool, cpi: u32) -> Board {
    let e = Emu::boot_with(app, |e| {
        if cpi > 1 { assert_eq!(unsafe { esp32sim_set_approximate_jit_timing(e, cpi, 256 / cpi) }, 0); }
        lan_setup(e, ip, mac_last, peers, host);
    });
    Board { e, ip, inbox: Vec::new(), text: String::new(), host: host.then(ScriptedHost::default), mhz: MHZ, port: 0 }
}

#[test]
fn two_boards_talk_tcp_and_udp_over_the_lan() {
    let (server_ip, client_ip) = ([10, 0, 2, 15], [10, 0, 2, 16]);
    let mut boards = [
        lan_board("lan-server", server_ip, 0xe0, &[client_ip], false, 1),
        // the client resolves names through the host and runs at a 80 MHz CPU limit (CPI 3)
        lan_board("lan-client", client_ip, 0xe4, &[server_ip], true, 3),
    ];
    run_lan(&mut boards, 250, 20_000_000, |b| b[1].text.contains("done") && b[0].text.contains("udp: hello"));
    let (server, client) = (&boards[0], &boards[1]);
    assert!(server.text.contains("server ip=10.0.2.15 port=7000"), "{}", server.text);
    assert!(client.text.contains("wifi: connected to Jumperly ip=10.0.2.16"), "{}", client.text);
    assert_eq!(client.text.matches("lan: pong from 10.0.2.15").count(), 2, "by name and by address: {}", client.text);
    assert_eq!(server.text.matches("lan: ping from 10.0.2.16").count(), 2, "{}", server.text);
    assert!(client.text.contains("udp: hello to 10.0.2.255:7001 sent"), "{}", client.text);
    assert!(server.text.contains("udp: hello from 10.0.2.16"), "the broadcast reached the server: {}", server.text);
    // the name went to the host, the connections did not: the LAN comes before the NAT
    let ops = &client.host.as_ref().unwrap().ops;
    assert!(ops.iter().any(|o| o.0 == 8 && o.4 == b"mcu1.jumperly.internal"), "no RESOLVE");
    assert!(!ops.iter().any(|o| o.0 == 1), "a TCP_CONNECT reached the host");
    for b in &boards {
        let stat = |which| unsafe { esp32sim_wifi_stat(b.e.0, which) };
        assert!(stat(7) > 0.0 && stat(8) > 0.0, "LAN packets out {} in {}", stat(7), stat(8));
    }
}

#[test]
fn the_station_mac_reaches_the_firmware_and_is_fixed_at_boot() {
    let mut e = Emu::boot_with("net-mqtt", |e| {
        assert_eq!(set_mac(e, [0x44, 0x1b, 0xf6, 0x75, 0xdc, 0xe8]), 0);
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_net_station(e, [10, 0, 2, 17].as_ptr()) }, 0);
    });
    let (text, _) = run_until(&mut e, "mqtt: connecting", 8_000_000);
    assert!(text.contains("ip=10.0.2.17"), "{text}");
    assert!(text.contains("as jumperly-75dce8"), "{text}");
    assert_eq!(set_mac(e.0, [2; 6]), 1, "after boot");
    assert_eq!(unsafe { esp32sim_net_station(e.0, [10, 0, 2, 18].as_ptr()) }, 1, "after boot");
    let board = "none";
    let fresh = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert_eq!(unsafe { esp32sim_net_station(fresh, [10, 0, 2, 18].as_ptr()) }, 1, "no access point");
    assert_eq!(unsafe { esp32sim_lan_peers(fresh, [10, 0, 2, 18].as_ptr(), 1) }, 1, "no access point");
    assert_eq!(unsafe { esp32sim_lan_take(fresh) }, 0);
    assert_eq!(unsafe { esp32sim_lan_receive(fresh, [0u8; 20].as_ptr(), 20) }, 1);
    unsafe { esp32sim_delete(fresh) };
}

// ------------------------------------------------------------------ Jumperly patch J15: the host connects to the guest

#[test]
fn the_host_connects_to_a_guest_server_and_a_closed_port_refuses() {
    let mut e = Emu::boot_with("lan-server", |e| {
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    });
    let (mut text, _) = run_until(&mut e, "server ip=", 10_000_000);
    assert!(text.contains("server ip=10.0.2.15 port=7000"), "{text}");
    const REFUSED: u32 = 0x8000_0001;
    const ID: u32 = 0x8000_0002;
    let from = [203, 0, 113, 9, 0x50, 0xc3]; // 203.0.113.9:50000, port little-endian
    assert_eq!(net_event(&mut e, 10, REFUSED, 81, &from), 1, "nobody listens on 81");
    assert_eq!(net_event(&mut e, 10, ID, 7000, &from), 1);
    assert_eq!(net_event(&mut e, 10, ID, 7000, &from), 0, "the id is taken");
    assert_eq!(net_event(&mut e, 10, ID + 1, 7000, &from[..4]), 0, "short data");
    let mut ops: Vec<NetOp> = Vec::new();
    let step = |e: &mut Emu, ops: &mut Vec<NetOp>, text: &mut String| {
        let (_, t) = e.run_for(10_000 * MHZ);
        *text += &t;
        ops.extend(net_take(e));
    };
    for _ in 0..200 {
        if ops.iter().filter(|o| o.0 == 9).count() == 2 { break; }
        step(&mut e, &mut ops, &mut text);
    }
    assert!(ops.contains(&(9, 0, 0, REFUSED, vec![])), "{ops:?}");
    assert!(ops.contains(&(9, 1, 0, ID, vec![])), "{ops:?}");
    assert_eq!(unsafe { esp32sim_wifi_stat(e.0, 2) }, 1.0, "one flow open");
    assert_eq!(net_event(&mut e, 3, ID, 0, b"ping\n"), 5);
    for _ in 0..300 {
        if ops.iter().any(|o| o.0 == 2 && o.3 == ID) { break; }
        step(&mut e, &mut ops, &mut text);
    }
    assert_eq!(net_event(&mut e, 4, ID, 0, &[]), 1, "the host is done");
    for _ in 0..300 {
        if ops.iter().any(|o| o.0 == 4 && o.3 == ID) { break; }
        step(&mut e, &mut ops, &mut text);
    }
    let flow: Vec<_> = ops.iter().filter(|o| o.3 == ID).map(|o| (o.0, o.1, o.4.clone())).collect();
    assert_eq!(flow, vec![(9, 1, vec![]), (2, 0, b"pong\n".to_vec()), (3, 0, vec![]), (4, 0, vec![])], "accepted, the answer, shutdown, close");
    assert!(!ops.iter().any(|o| o.3 == REFUSED && o.0 != 9), "nothing follows a refusal: {ops:?}");
    assert!(text.contains("lan: client 10.0.2.2"), "the guest sees the gateway: {text}");
    assert!(text.contains("lan: ping from 10.0.2.2"), "{text}");
    let stat = |which| unsafe { esp32sim_wifi_stat(e.0, which) };
    assert_eq!((stat(2), stat(3), stat(4)), (0.0, 5.0, 5.0));
}

// ------------------------------------------------------------------ Jumperly patch J13: bulk TCP through the host

/// What `bulk_transfer` measured: bytes per device second and per wall second, each way.
#[derive(Debug)]
struct Bulk { down_dev: f64, down_wall: f64, up_dev: f64, up_wall: f64 }

/// `net-bulk` against a host that streams `down` bytes (i % 251) to port 9001 as fast as the
/// emulator takes them, then EOF, and takes everything uploaded to port 9002 at once (credit back
/// for every byte). The download's device time is the sketch's own `millis()` until it read the
/// last byte; the upload's runs from the connect to the host's last byte.
fn bulk_transfer(down: u32, cpi: u32) -> Bulk {
    let mut e = Emu::boot_with("net-bulk", |e| {
        if cpi > 1 { assert_eq!(unsafe { esp32sim_set_approximate_jit_timing(e, cpi, 256 / cpi) }, 0); }
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    });
    let (mut text, _) = run_until(&mut e, "wifi: connected", 20_000_000);
    let (mut down_id, mut up_id, mut sent, mut eof, mut got) = (None, None, 0u32, false, 0u32);
    let (mut down_wall, mut up_wall) = (None::<std::time::Instant>, None::<std::time::Instant>);
    let (mut down_secs, mut up_secs, mut up_from, mut up_us) = (0.0, 0.0, 0u64, 0u64);
    let chunk: Vec<u8> = (0..16384u32).map(|i| (i % 251) as u8).collect();
    let end = e.cycles() + 600_000_000 * MHZ;
    while e.cycles() < end && !(text.contains("done") && got >= 262_144) {
        let (_, t) = e.run_for(1_000 * MHZ);
        text += &t;
        if text.contains("down: ") && down_secs == 0.0 { down_secs = down_wall.map_or(0.0, |w| w.elapsed().as_secs_f64()); }
        for (kind, _, port, id, data) in net_take(&mut e) {
            match (kind, port) {
                (1, 9001) => { down_id = Some(id); down_wall = Some(std::time::Instant::now()); assert_eq!(net_event(&mut e, 1, id, 65536, &[]), 1); }
                (1, 9002) => { up_id = Some(id); up_from = e.cycles(); up_wall = Some(std::time::Instant::now()); assert_eq!(net_event(&mut e, 1, id, 65536, &[]), 1); }
                (2, _) if Some(id) == up_id => {
                    for (i, b) in data.iter().enumerate() { assert_eq!(*b, ((got as usize + i) % 251) as u8, "upload byte {}", got as usize + i); }
                    got += data.len() as u32;
                    if got == 262_144 { up_us = (e.cycles() - up_from) / MHZ; up_secs = up_wall.unwrap().elapsed().as_secs_f64(); }
                    assert_eq!(net_event(&mut e, 6, id, data.len() as u32, &[]), 1);
                }
                _ => {}
            }
        }
        if let Some(id) = down_id {
            while sent < down {
                let at = (sent % 251) as usize;
                let n = (down - sent).min(16384 - 251) as usize;
                let taken = net_event(&mut e, 3, id, 0, &chunk[at..at + n]);
                sent += taken;
                if (taken as usize) < n { break; }
            }
            if sent == down && !eof { eof = true; assert_eq!(net_event(&mut e, 4, id, 0, &[]), 1); }
        }
    }
    let line = |prefix: &str| text.lines().find(|l| l.starts_with(prefix)).unwrap_or_else(|| panic!("no `{prefix}` in {text}")).to_string();
    let field = |l: &str, after: &str| -> f64 { l.split(after).nth(1).unwrap().split_whitespace().next().unwrap().parse().unwrap() };
    let (d, u) = (line("down: "), line("up: "));
    assert_eq!(d, format!("down: {down} bytes in {} ms bad=0", field(&d, " in ")), "{text}");
    assert_eq!((field(&u, "up: ") as u32, got), (262_144, 262_144), "{text}");
    Bulk {
        down_dev: f64::from(down) / (field(&d, " in ") / 1e3), down_wall: f64::from(down) / down_secs,
        up_dev: f64::from(got) / (up_us as f64 / 1e6), up_wall: f64::from(got) / up_secs,
    }
}

/// The NAT and the queue are not what limits a sketch's throughput: measured 2026-10-07 (release)
/// 2.5 MB/s down and 0.68 MB/s up at 240 MHz, 0.8 and 0.33 MB/s at 40 MHz (CPI 6).
#[test]
fn bulk_tcp_through_the_host_both_ways() {
    for cpi in [1, 6] {
        let b = bulk_transfer(262_144, cpi);
        assert!(b.down_dev > 100e3 && b.up_dev > 100e3, "{b:?}");
        eprintln!("net-bulk at {} MHz: down {:.0} KB/s device, {:.0} KB/s wall; up {:.0} KB/s device, {:.0} KB/s wall",
            240 / cpi, b.down_dev / 1e3, b.down_wall / 1e3, b.up_dev / 1e3, b.up_wall / 1e3);
    }
}

/// Jumperly patch J16: ESP32-S3-WROOM-2 firmware (core 3.3.12, FlashMode=opi, PSRAM=opi; the
/// octal16 / octal32 fixtures) on an octal flash. The bootloader and the app take the octal path
/// (efuse FLASH_TYPE, Macronix ID, WRCR2 to DTR OPI) and the sketch sees the module's flash and
/// PSRAM: the ID and sizes, a PSRAM fill-and-check of the whole heap block (16 MB with no wrap at
/// 8 MB), erase / program / read at the chip's last sector (past 16 MB on 32 MB) and in the spiffs
/// partition (read back through the cache too). It restarts once: the ROM resets the flash out of
/// DTR OPI and the second boot passes the same checks.
#[test]
fn octal_flash_modules_run_opi_firmware() {
    for (app, flash_mb, psram_mb, id) in [("octal16", 16, 8, "c28038"), ("octal32", 32, 16, "c28039")] {
        let mut emu = Emu::boot_sized(app, flash_mb, psram_mb, |e| assert_eq!(unsafe { esp32sim_flash_octal(e, 1) }, 0));
        let mut text = String::new();
        for _ in 0..40 {
            text += &emu.run_for(50_000 * MHZ).1;
            if text.matches("done").count() == 2 { break; }
        }
        let (flash, psram) = ((flash_mb as usize) << 20, (psram_mb as usize) << 20);
        let what = format!("{app} with {psram_mb} MB PSRAM: {text}");
        assert_eq!(text.matches("done").count(), 2, "{what}");
        assert!(text.contains("Octal Flash Mode Enabled"), "the ROM sees the efuse: {what}");
        for again in [0, 1] {
            let boot = text.split(&format!("boot again={again}")).nth(1).unwrap_or_else(|| panic!("boot {again}: {what}"));
            let boot = boot.split("done").next().unwrap();
            assert!(boot.contains(&format!("flash id={id} chip={flash} physical={flash}")), "{what}");
            assert!(boot.contains(&format!("psram size={psram} heap={psram}")), "{what}");
            assert!(boot.contains("bad=0"), "{what}");
            for ok in ["flash end=ok", "flash spiffs=ok", "app magic=e9"] { assert!(boot.contains(ok), "{ok}: {what}"); }
        }
    }
    // The same octal16 image on the quad flash model: ESP-IDF's flash mode auto-detection
    // (CONFIG_ESPTOOLPY_FLASH_MODE_AUTO_DETECT) falls back to DIO, so it runs, as a quad module.
    let mut emu = Emu::boot_sized("octal16", 16, 8, |_| {});
    let text = emu.run_for(300_000 * MHZ).1;
    assert!(text.contains("flash id=204018 chip=16777216") && text.contains("done") && !text.contains("Octal Flash Mode"), "{text}");
}

/// Jumperly patch J16: octal flash is set before boot, on the ESP32-S3 only.
#[test]
fn flash_octal_is_refused_after_boot() {
    let emu = Emu::boot("blink");
    assert_eq!(unsafe { esp32sim_flash_octal(emu.0, 1) }, 1);
}

/// Jumperly patch J68: the PSRAM of a module has one bus. The same sketch built for a quad
/// (`PSRAM=enabled`, module-n16r2) and for an octal one (`PSRAM=opi`, module-n16r16va) finds the
/// memory of its own kind alone, and starts without it on a module with the other.
#[test]
fn firmware_finds_the_psram_of_its_own_bus_alone() {
    for (app, octal_build, own_mb) in [("module-n16r2", false, 2), ("module-n16r16va", true, 16)] {
        for octal_chip in [false, true] {
            let mb = if octal_chip == octal_build { own_mb } else { 8 };
            let mut emu = Emu::boot_sized(app, 16, mb, |e| assert_eq!(unsafe { esp32sim_psram_octal(e, u32::from(octal_chip)) }, 0));
            let mut text = String::new();
            for _ in 0..40 {
                text += &emu.run_for(50_000 * MHZ).1;
                if text.contains("done") { break; }
            }
            let found = if octal_chip == octal_build { (own_mb as usize) << 20 } else { 0 };
            assert!(text.contains(&format!("psram size={found} heap={found}")), "{app}, octal chip {octal_chip}: {text}");
            assert!(text.contains("done"), "{app}, octal chip {octal_chip}: {text}");
        }
    }
}

/// Jumperly patch J68: the bus of the PSRAM is said before boot.
#[test]
fn psram_octal_is_refused_after_boot() {
    let emu = Emu::boot("blink");
    assert_eq!(unsafe { esp32sim_psram_octal(emu.0, 1) }, 1);
}

// ------------------------------------------------------------------ Jumperly patch J17: I2S RX

/// The I2S RX format `esp32sim_i2s_rx_need` reports: (frames needed, the eight u32 of the buffer).
fn i2s_need(e: &mut Emu, port: u32, cycles: u32) -> (u32, [u32; 8]) {
    let n = unsafe { esp32sim_i2s_rx_need(e.0, port, cycles) };
    let b = e.buf(I2S_RX_INFO_BYTES);
    (n, std::array::from_fn(|i| u32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())))
}

/// Run the `i2s-mic` fixture (ESP_I2S, RX master on GPIO4/5/6, 16 kHz, 32-bit mono left) for
/// `ms` of device time in 1 ms slices, feeding I2S0 from `word(frame index) -> (left, right)`
/// before every slice as the web adapter does. Returns the UART0 text and the last format seen.
fn run_i2s_mic(host: bool, ms: u64, word: impl Fn(u64) -> [u32; 2]) -> (String, [u32; 8]) {
    run_i2s_mic_on(Emu::boot("i2s-mic"), host, ms, word)
}
/// `run_i2s_mic` on a booted microphone fixture (the S3's `i2s-mic`, the classic's `esp32-i2s-mic`);
/// both chips run at 240 MHz.
fn run_i2s_mic_on(mut e: Emu, host: bool, ms: u64, word: impl Fn(u64) -> [u32; 2]) -> (String, [u32; 8]) {
    assert_eq!(unsafe { esp32sim_i2s_host(e.0, u32::from(host)) }, 0);
    let (mut text, mut fmt, mut k) = (String::new(), [0; 8], 0u64);
    let end = e.cycles() + ms * 1_000 * MHZ;
    while e.cycles() < end {
        let slice = (1_000 * MHZ) as u32;
        let (n, f) = i2s_need(&mut e, 0, slice);
        if f[0] != 0 && f[5] & 1 != 0 { fmt = f; }
        if host && n > 0 {
            let mut bytes = Vec::with_capacity(n as usize * 8);
            for _ in 0..n { for w in word(k) { bytes.extend_from_slice(&w.to_le_bytes()); } k += 1; }
            assert_eq!(unsafe { esp32sim_i2s_rx_push(e.0, 0, bytes.as_ptr(), n as usize) }, n);
        }
        assert_eq!(e.run(slice), 0);
        text += &e.uart(0);
    }
    (text, fmt)
}

/// The values of `key=` in the fixture's last complete report line.
fn last_report(text: &str, key: &str) -> f64 {
    let line = text.lines().rev().find(|l| l.starts_with("n=1600 ")).unwrap_or_else(|| panic!("no full report in {text}"));
    let v = line.split(' ').find_map(|f| f.strip_prefix(key)).unwrap_or_else(|| panic!("{key} in {line}"));
    v.parse().unwrap_or(f64::NEG_INFINITY)
}

#[test]
fn i2s_mic_reports_the_level_of_the_host_sine_on_the_left_slot() {
    // a 1 kHz tone with a 24-bit peak of 420 426 (−26 dBFS, the INMP441 at 94 dB SPL) in the left
    // slot, a full-scale square in the right one the receiver must ignore
    let (text, fmt) = run_i2s_mic(true, 600, |k| {
        let s = (420_426.0 * (2.0 * std::f64::consts::PI * 1000.0 * k as f64 / 16_000.0).sin()).round() as i32;
        [(s << 8) as u32, 0x7fff_ff00]
    });
    assert!(text.contains("Ready"), "{text}");
    assert_eq!(fmt, [16_000, 32, 32, 1, 2, 0b11, fmt[6], 1_024_000], "rate, slot bits, data bits, left slot, 2 slots, running Philips, queued, BCK");
    let dbfs = last_report(&text, "dbfs=");
    assert!((dbfs + 26.0).abs() < 0.2, "{text}");
    let peak = last_report(&text, "peak=");
    assert!((peak - 420_426.0).abs() < 2.0, "{text}");
}

#[test]
fn i2s_mic_without_the_host_reads_silence_at_16_khz() {
    let (text, fmt) = run_i2s_mic(false, 400, |_| [0x7fff_ff00; 2]);
    assert_eq!(&fmt[..6], [16_000, 32, 32, 1, 2, 0b11]);
    assert!(text.contains("n=1600 rms=0 peak=0 dbfs=-inf"), "{text}");
}

#[test]
fn i2s_host_is_refused_on_the_c3_and_bad_ports_need_nothing() {
    let mut e = Emu::boot("blink");
    assert_eq!(i2s_need(&mut e, 0, 1_000_000).0, 0, "the receiver is off");
    assert_eq!(i2s_need(&mut e, 2, 1_000_000).0, 0);
    assert_eq!(unsafe { esp32sim_i2s_rx_push(e.0, 7, [0u8; 8].as_ptr(), 1) }, 0);
    let board = "esp32c3";
    // SAFETY: the board name is readable for the call; the emulator is deleted below.
    let c3 = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert_eq!(unsafe { esp32sim_i2s_host(c3, 1) }, 1);
    assert_eq!(unsafe { esp32sim_i2s_rx_need(c3, 0, 1000) }, 0);
    unsafe { esp32sim_delete(c3) };
}

/// The console port a BLE fixture's `Serial` prints on: USB-Serial/JTAG (3) on the XIAO ESP32C6,
/// whose builds have CDC on boot (Jumperly patch J40); UART0 on the other boards.
fn ble_console(chip: &str) -> u32 { if chip == "c6" { 3 } else { 0 } }

/// The virtual BLE controller's log lines since the last call.
fn ble_log(e: &mut Emu) -> Vec<String> {
    let mut out = Vec::new();
    loop {
        let n = unsafe { esp32sim_ble_virtual_take(e.0) };
        if n == 0 { return out }
        out.push(String::from_utf8(unsafe { std::slice::from_raw_parts(esp32sim_ble_ptr(e.0), n) }.to_vec()).unwrap());
    }
}
fn ble_command(e: &mut Emu, cmd: &str) -> u32 { unsafe { esp32sim_ble_virtual_command(e.0, cmd.as_ptr(), cmd.len()) } }

/// The ble-server fixture as a phone would use it: advertising, connect, discover, read, write,
/// subscribe, notifications; the log of the virtual peer comes to the host, not to stderr.
fn ble_server_through_the_virtual_peer(chip: &str, mhz: u64) {
    let elf_name = match chip {
        "c3" => "fixtures/bin/c3-ble-server.elf",
        "c6" => "fixtures/bin/c6-ble-server.elf",
        "esp32" => "fixtures/bin/esp32-ble-server.elf",
        _ => "fixtures/bin/ble-server.elf",
    };
    let elf = read(elf_name);
    let enable = |e: *mut esp32sim_wasm::Emu| {
        assert_eq!(unsafe { esp32sim_ble_virtual(e, b"junk".as_ptr(), 4) }, 1, "not an ELF");
        assert_eq!(unsafe { esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()) }, 0);
    };
    let mut e = match chip {
        "c3" => Emu::boot_c3_with("c3-ble-server", enable),
        "c6" => Emu::boot_c6_with("c6-ble-server", enable),
        "esp32" => Emu::boot_esp32_with("esp32-ble-server", enable),
        _ => Emu::boot_with("ble-server", enable),
    };
    ble_central_session(&mut e, chip, mhz);
}

/// The virtual central's session with a ble-server build that has just (re)booted: its advertising
/// within 1.2 s, then connect, discover, read, write and subscribe, with the lines both sides log.
/// Returns the console text and the peer's log.
fn ble_central_session(e: &mut Emu, chip: &str, mhz: u64) -> (String, Vec<String>) {
    // The classic's BLE library is Bluedroid, which numbers the GATT table differently from the
    // NimBLE host of the S3/C3 core: (characteristic declaration, value, CCCD).
    let (declaration, value, cccd) = match chip {
        "esp32" => ("0x0029", "0x002a", "0x002b"),
        _ => ("0x000f", "0x0010", "0x0011"),
    };
    let run = |e: &mut Emu, us: u64| {
        let end = e.cycles() + us * mhz;
        let mut text = String::new();
        while e.cycles() < end {
            let left = (end - e.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(e.run(left), 0);
            text += &e.uart(ble_console(chip));
        }
        text
    };
    let mut text = run(e, 1_200_000);
    let mut log = ble_log(e);
    assert!(text.contains("ble: advertising"), "{text}");
    assert!(log.iter().any(|l| l.contains("advertising service=4fafc201-1fb5-459e-8fcc-c5c9c331914b name=\"Jumperly\"")), "{log:?}");
    assert_eq!(ble_command(e, "connect"), 0);
    text += &run(e, 200_000);
    assert_eq!(ble_command(e, "discover"), 0);
    text += &run(e, 400_000);
    for cmd in [format!("read {value}"), format!("write {value} 6869"), format!("subscribe {cccd}")]
    {
        assert_eq!(ble_command(e, &cmd), 0);
    }
    text += &run(e, 2_500_000);
    log.extend(ble_log(e));
    assert_eq!(ble_command(e, "read nothing"), 1);
    let last = ble_log(e);
    assert!(last.iter().all(|l| l.starts_with("t=")), "the reason goes to host_log, not the log: {last:?}");
    log.extend(last);
    let has = |s: &str| log.iter().any(|l| l.contains(s));
    assert!(has("connected handle=0x0001 guest=peripheral"), "{log:?}");
    assert!(has(&format!("characteristic declaration={declaration} handle={value} properties=0x1a uuid=beb5483e-36e1-4688-b7f5-ea07361b26a8")), "{log:?}");
    assert!(has(&format!("read handle={value} value=")), "{log:?}");
    assert!(has(&format!("write complete handle={value}")), "{log:?}");
    assert!(has(&format!("notification handle={value} value=")), "{log:?}");
    assert!(log.iter().all(|l| l.starts_with("t=")), "{log:?}");
    assert!(text.contains("ble: connected") && text.contains("ble: write hi"), "{text}");
    (text, log)
}

#[test]
fn ble_server_on_the_s3_through_the_virtual_peer() { ble_server_through_the_virtual_peer("s3", MHZ); }

#[test]
fn ble_server_on_the_c3_through_the_virtual_peer() { ble_server_through_the_virtual_peer("c3", C3_MHZ); }

/// The ble-server service 4fafc201-1fb5-459e-8fcc-c5c9c331914b, least significant byte first, as a
/// 128-bit UUID is in advertising data.
const SERVER_SERVICE_LE: [u8; 16] = [0x4b, 0x91, 0x31, 0xc3, 0xc9, 0xc5, 0xcc, 0x8f, 0x9e, 0x45, 0xb5, 0x1f, 0x01, 0xc2, 0xaf, 0x4f];

/// One device of `esp32sim_ble_nearby`'s list (a `--ble-nearby` spec): its address least significant
/// byte first, as the controller has it.
fn nearby(addr_le: [u8; 6], random: bool, rssi: i8, adv: &[u8], rsp: &[u8]) -> String {
    let hex = |d: &[u8]| d.iter().map(|b| format!("{b:02x}")).collect::<String>();
    let addr = addr_le.iter().rev().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":");
    format!("addr={addr},type={},rssi={rssi},adv={},rsp={}", if random { "random" } else { "public" }, hex(adv), hex(rsp))
}
/// Set the devices around: the specs, one per line.
fn set_nearby(e: &Emu, specs: &str) -> u32 { unsafe { esp32sim_ble_nearby(e.0, specs.as_ptr(), specs.len()) } }

/// A scanning sketch hears the devices around the user (and the virtual `esp32sim`), with their
/// names (also from a scan response), services and signal; a new list reaches a running scan.
fn ble_scan_hears_the_devices_around(chip: &str, mhz: u64) {
    let elf = read(match chip { "c3" => "fixtures/bin/c3-ble-scan.elf", "c6" => "fixtures/bin/c6-ble-scan.elf", _ => "fixtures/bin/ble-scan.elf" });
    let enable = |e: *mut esp32sim_wasm::Emu| assert_eq!(unsafe { esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()) }, 0);
    let mut e = match chip {
        "c3" => Emu::boot_c3_with("c3-ble-scan", enable),
        "c6" => Emu::boot_c6_with("c6-ble-scan", enable),
        _ => Emu::boot_with("ble-scan", enable),
    };
    // Heart rate: flags, the 0x180d service, a complete name; Tag: its name only in the scan response.
    let hr = nearby([0x55, 0x44, 0x33, 0x22, 0x11, 0xc2], true, -60, &[[2, 1, 6, 3, 3, 0x0d, 0x18, 10, 9].as_slice(), b"HeartRate"].concat(), b"");
    let tag = nearby([0x66, 0x55, 0x44, 0x33, 0x22, 0xd1], true, -80, &[2, 1, 6], &[[4u8, 9].as_slice(), b"Tag"].concat());
    assert_eq!(set_nearby(&e, "colour=red"), 1, "not a spec");
    assert_eq!(set_nearby(&e, &format!("{hr}
{tag}")), 0);
    let run = |e: &mut Emu, us: u64| {
        let end = e.cycles() + us * mhz;
        let mut text = String::new();
        while e.cycles() < end {
            let left = (end - e.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(e.run(left), 0);
            text += &e.uart(ble_console(chip));
        }
        text
    };
    let text = run(&mut e, 4_000_000);
    assert!(text.contains("found name=esp32sim"), "{text}");
    assert!(text.contains("found name=HeartRate addr=c2:11:22:33:44:55 rssi=-60 uuid=0000180d-0000-1000-8000-00805f9b34fb"), "{text}");
    assert!(text.contains("found name=Tag addr=d1:22:33:44:55:66 rssi=-80"), "{text}");
    assert!(text.contains("scan done n=3"), "{text}");
    // An empty list: only the virtual peripheral is left.
    assert_eq!(set_nearby(&e, ""), 0);
    // The scan running then still had them; the next one does not.
    let later = run(&mut e, 7_000_000);
    let last = later.lines().rfind(|l| l.starts_with("scan done"));
    assert_eq!(last, Some("scan done n=1"), "{later}");
}

#[test]
fn ble_scan_on_the_s3_hears_the_devices_around() { ble_scan_hears_the_devices_around("s3", MHZ); }

#[test]
fn ble_scan_on_the_c3_hears_the_devices_around() { ble_scan_hears_the_devices_around("c3", C3_MHZ); }

/// Jumperly patch J26: the frames a board sent into the air.
fn air_take(e: &mut Emu) -> Vec<Vec<u8>> {
    let n = unsafe { esp32sim_ble_air_take(e.0) } as usize;
    let len = unsafe { esp32sim_buf_len(e.0) };
    let b = e.buf(len);
    let (mut at, mut out) = (0, Vec::new());
    for _ in 0..n {
        let l = u16::from_le_bytes([b[at], b[at + 1]]) as usize;
        out.push(b[at + 2..at + 2 + l].to_vec());
        at += 2 + l;
    }
    out
}
fn air_put(e: &mut Emu, f: &[u8]) { assert_eq!(unsafe { esp32sim_ble_air_put(e.0, f.as_ptr(), f.len()) }, 0); }

/// A board of `chip` running the `app` BLE fixture (`ble-server`, `ble-client`) with the virtual
/// controller and the air on at `addr` (J26).
fn ble_air_board(chip: &str, app: &str, addr: [u8; 6]) -> Emu {
    let name = if chip == "c3" || chip == "c6" { format!("{chip}-{app}") } else { app.to_string() };
    let elf = read(&format!("fixtures/bin/{name}.elf"));
    let setup = |e: *mut esp32sim_wasm::Emu| unsafe {
        assert_eq!(esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()), 0);
        assert_eq!(esp32sim_ble_air(e, addr.as_ptr()), 0);
    };
    match chip {
        "c3" => Emu::boot_c3_with(&name, setup),
        "c6" => Emu::boot_c6_with(&name, setup),
        _ => Emu::boot_with(&name, setup),
    }
}
/// Cycles per microsecond of a BLE board's chip.
fn ble_mhz(chip: &str) -> u64 { match chip { "c3" => C3_MHZ, "c6" => C6_MHZ, _ => MHZ } }

/// Two boards: ble-server advertises, ble-client finds it, connects, reads, subscribes, writes;
/// the host (this test) carries the air between them as the web simulator's worker does.
fn two_boards_talk_ble(server_chip: &str, client_chip: &str) {
    let addr_server = [0x01, 0x00, 0x00, 0x28, 0x6f, 0x24];
    let addr_client = [0x02, 0x00, 0x00, 0x28, 0x6f, 0x24];
    let consoles = [ble_console(server_chip), ble_console(client_chip)];
    let mut boards = [
        ble_air_board(server_chip, "ble-server", addr_server),
        ble_air_board(client_chip, "ble-client", addr_client),
    ];
    let (mhzs, addrs) = ([ble_mhz(server_chip), ble_mhz(client_chip)], [addr_server, addr_client]);
    let mut texts = [String::new(), String::new()];
    let mut adv: Option<(Vec<u8>, Vec<u8>)> = None;
    let mut linked = false;
    for _ in 0..9000 {
        for i in 0..2 {
            let end = boards[i].cycles() + 1000 * mhzs[i];
            while boards[i].cycles() < end {
                let left = (end - boards[i].cycles()) as u32;
                assert_eq!(boards[i].run(left), 0);
            }
            texts[i] += &boards[i].uart(consoles[i]);
            for f in air_take(&mut boards[i]) {
                let other = 1 - i;
                match f[0] {
                    1 if i == 0 => {
                        let n = f[1] as usize;
                        adv = Some((f[2..2 + n].to_vec(), f[3 + n..].to_vec()));
                        let (a, r) = adv.clone().unwrap();
                        assert_eq!(set_nearby(&boards[1], &nearby(addr_server, false, -50, &a, &r)), 0);
                    }
                    2 if i == 0 => {
                        adv = None;
                        assert_eq!(set_nearby(&boards[1], ""), 0);
                    }
                    3 if i == 1 => {
                        assert_eq!(&f[1..7], &addr_server);
                        if adv.is_some() && !linked {
                            linked = true;
                            air_put(&mut boards[0], &[&[4u8][..], &addrs[1], &[0]].concat());
                            air_put(&mut boards[1], &[&[4u8][..], &addrs[0], &[1]].concat());
                        } else {
                            air_put(&mut boards[1], &[&[5u8][..], &addrs[0]].concat());
                        }
                    }
                    6 => air_put(&mut boards[other], &f),
                    7 => { linked = false; air_put(&mut boards[other], &f); }
                    _ => {}
                }
            }
        }
        if texts[1].matches("client: notify").count() >= 2 && texts[0].contains("ble: write hello from client") { break; }
    }
    let log = ble_log(&mut boards[1]).join("\n");
    assert!(log.contains("remote connected guest=central peer=24:6f:28:00:00:01"), "{log}");
    let (server, client) = (&texts[0], &texts[1]);
    assert!(client.contains("client: found 24:6f:28:00:00:01"), "{client}");
    assert!(client.contains("client: connected"), "{client}\n---\n{server}");
    assert!(client.contains("client: read hello") || client.contains("client: read n="), "{client}");
    assert!(server.contains("ble: connected"), "{server}");
    assert!(server.contains("ble: write hello from client"), "{server}");
    assert!(client.matches("client: notify n=").count() >= 2, "{client}");
}

#[test]
fn two_s3_boards_talk_ble() { two_boards_talk_ble("s3", "s3"); }

#[test]
fn an_s3_server_and_a_c3_client_talk_ble() { two_boards_talk_ble("s3", "c3"); }

#[test]
fn a_sketch_asks_the_host_for_a_device_around() { sketch_asks_the_host_for_a_device_around("s3", MHZ); }

fn sketch_asks_the_host_for_a_device_around(chip: &str, mhz: u64) {
    // J27: a device around the user (a random address, the page found it) is the host's to connect.
    let name = if chip == "c6" { "c6-ble-client" } else { "ble-client" };
    let elf = read(&format!("fixtures/bin/{name}.elf"));
    let setup = |e: *mut esp32sim_wasm::Emu| unsafe {
        assert_eq!(esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()), 0);
        assert_eq!(esp32sim_ble_air(e, [0x02, 0x00, 0x00, 0x28, 0x6f, 0x24].as_ptr()), 0);
    };
    let mut e = if chip == "c6" { Emu::boot_c6_with(name, setup) } else { Emu::boot_with(name, setup) };
    let device = [0x55, 0x44, 0x33, 0x22, 0x11, 0xc2];
    // Flags, then the ble-server service (128-bit, least significant byte first).
    let mut adv = vec![2, 1, 6, 17, 7];
    adv.extend_from_slice(&SERVER_SERVICE_LE);
    assert_eq!(set_nearby(&e, &nearby(device, true, -60, &adv, &[])), 0);
    let mut text = String::new();
    let mut asked = false;
    for _ in 0..6000 {
        let end = e.cycles() + 1000 * mhz;
        while e.cycles() < end {
            let left = (end - e.cycles()) as u32;
            assert_eq!(e.run(left), 0);
        }
        text += &e.uart(ble_console(chip));
        for f in air_take(&mut e) {
            if f[0] == 3 {
                assert_eq!(&f[1..7], &device);
                asked = true;
                air_put(&mut e, &[&[5u8][..], &device].concat());
            }
        }
        if text.contains("client: connect failed") { break; }
    }
    assert!(asked, "{text}");
    assert!(text.contains("client: found c2:11:22:33:44:55"), "{text}");
    assert!(text.contains("client: connect failed"), "{text}");
    assert!(ble_log(&mut e).iter().any(|l| l.contains("remote connect failed addr=c2:11:22:33:44:55")));
}

// ------------------------------------------------------------------ Jumperly patch J28: the classic ESP32

const ESP32_MHZ: u64 = 240;
/// RMT_SIG_OUT0 of the classic's GPIO matrix (its LEDC outputs are 71..=86: high-speed 71..=78,
/// low-speed 79..=86; Arduino's channels 0..7 are the high-speed group).
const ESP32_RMT_SIGNAL: u32 = 87;
const ESP32_LEDC_SIGNALS: std::ops::RangeInclusive<u32> = 71..=86;

/// The classic's mask ROM (ECO3).
fn classic_rom() -> Vec<u8> { read("rom/esp32_rev300_rom.elf") }

/// The classic fixture as a whole-flash image of the NodeMCU-32S's 4 MB: the bootloader at 0x1000
/// (not 0x0 as on the S3/C3), the partition table at 0x8000, the app at 0x10000.
fn merged_esp32(app: &str) -> Vec<u8> {
    let mut flash = vec![0xffu8; 4 << 20];
    for (off, file) in [(0x1000, format!("fixtures/bin/{app}.bootloader.bin")), (0x8000, format!("fixtures/bin/{app}.partitions.bin")), (0x10000, format!("fixtures/bin/{app}.bin"))] {
        let d = read(&file);
        flash[off..off + d.len()].copy_from_slice(&d);
    }
    flash
}

impl Emu {
    fn boot_esp32(app: &str) -> Emu { Emu::boot_esp32_with(app, |_| {}) }
    /// `boot_esp32`, calling `setup` after the images are loaded and before boot.
    fn boot_esp32_with(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        let board = "esp32";
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let (rom, flash) = (classic_rom(), merged_esp32(app));
        // SAFETY: `e` is live and exclusively ours; the buffers are readable for each call.
        unsafe {
            assert_eq!(esp32sim_jumperly_mode(e), 0);
            assert_eq!(esp32sim_load(e, 0, rom.as_ptr(), rom.len()), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    /// Like `run_c3` at the classic's clock: pin events, RMT frames and UART0 text of `us` µs.
    fn run_esp32(&mut self, us: u64) -> C3Run {
        let end = self.cycles() + us * ESP32_MHZ;
        let (mut ev, mut frames, mut text) = (Vec::new(), Vec::new(), String::new());
        while self.cycles() < end {
            let left = (end - self.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(self.run(left), 0);
            ev.extend(self.pin_events());
            frames.extend(self.rmt_frames());
            text += &self.uart(0);
        }
        (ev, frames, text)
    }
    /// Run until UART0 shows `until` or `max_us` pass; the UART0 text.
    fn run_esp32_until(&mut self, until: &str, max_us: u64) -> String {
        let end = self.cycles() + max_us * ESP32_MHZ;
        let mut text = String::new();
        while self.cycles() < end && !text.contains(until) {
            text += &self.run_esp32(10_000).2;
        }
        text
    }
}

/// The value of `key=` in the last line of `text` that has it.
fn last_value(text: &str, key: &str) -> u32 {
    let prefix = format!("{key}=");
    let line = text.lines().rev().find(|l| l.starts_with(&prefix)).unwrap_or_else(|| panic!("no {key}= in {text}"));
    line[prefix.len()..].split_whitespace().next().unwrap().parse().unwrap_or_else(|_| panic!("{line}"))
}

/// `esp32sim_dac_take` as (gpio, mV), `u32::MAX` for an output that turned off.
fn dac_take(e: &mut Emu) -> Vec<(u32, u32)> {
    let n = unsafe { esp32sim_dac_take(e.0) } as usize;
    let b = e.buf(n * 8);
    (0..n).map(|i| (u32::from_le_bytes(b[i * 8..i * 8 + 4].try_into().unwrap()), u32::from_le_bytes(b[i * 8 + 4..i * 8 + 8].try_into().unwrap()))).collect()
}

#[test]
fn esp32_blink_prints_on_uart0_and_toggles_gpio2() {
    let mut e = Emu::boot_esp32("esp32-blink");
    let (ev, _, text) = e.run_esp32(2_200_000);
    assert!(text.contains("Ready") && text.contains("led=1") && text.contains("led=0"), "{text}");
    let edges = level_changes(&ev, 2);
    let edges: Vec<_> = edges.iter().skip_while(|x| !x.1).collect();   // from the first time it lights
    assert!(edges.len() >= 4, "{ev:?}");
    for w in edges.windows(2) {
        assert_ne!(w[0].1, w[1].1);
        let us = (w[1].0 - w[0].0) / ESP32_MHZ;
        assert!((499_000..=501_000).contains(&us), "half period {us} us");
    }
    let s2 = ev.iter().rev().find(|x| x.1 == 2).expect("no GPIO2 state").2;
    assert!(s2 & ENABLE != 0 && (s2 >> 16) & 0x1ff == 0x100, "GPIO2 state {s2:#x}");      // a plain GPIO output
}

/// `esp32-serial`: UART0 echoes, Serial2 runs at 9600 baud on RX 16 / TX 17 through the matrix.
#[test]
fn esp32_serial2_on_pins_16_17_and_the_uart_pads() {
    let mut e = Emu::boot_esp32("esp32-serial");
    let (_, _, text) = e.run_esp32(400_000);
    assert!(text.contains("Ready"), "{text}");
    let two = e.uart(2);
    assert!(two.contains("two 1\n"), "{two}");
    assert_eq!(unsafe { esp32sim_uart_pins(e.0, 2) }, 17 | 16 << 8);
    assert_eq!(uart_pins(&e, 0), (1, 3));                                  // UART0 on its IO_MUX pads
    let baud = unsafe { esp32sim_uart_baud(e.0, 2) };
    assert!(baud.abs_diff(9600) * 100 <= 9600 * 3, "{baud}");
    unsafe {
        assert_eq!(esp32sim_uart_in(e.0, 0, b"ping\n".as_ptr(), 5), 5);
        assert_eq!(esp32sim_uart_in(e.0, 2, b"hi\n".as_ptr(), 3), 3);
    }
    let (_, _, text) = e.run_esp32(100_000);
    assert!(text.contains("ping") && text.contains("rx2=hi"), "{text}");
    // No USB-Serial/JTAG on the classic: console port 3 has nothing and takes nothing.
    unsafe {
        assert_eq!(esp32sim_uart_take(e.0, 3), 0);
        assert_eq!(esp32sim_uart_in(e.0, 3, b"x".as_ptr(), 1), 0);
    }
    assert_eq!(uart_pins(&e, 3), (255, 255));
}

/// Jumperly patch J50 (was J28's straight line): the classic reads like a chip with a 1100 mV eFuse
/// Vref in Jumperly mode and without it: ESP-IDF 5.5.5's line fitting puts 1.55 V at 1748 on ADC1,
/// and its 12 dB lookup table 3.1 V at 4042 on ADC2 (4095 comes from 3123 mV on).
#[test]
fn esp32_analog_read_follows_the_pad_voltage() {
    use esp_periph::sar_adc::Calibration::{Esp32Adc1, Esp32Adc2};
    let mut e = Emu::boot_esp32("esp32-adc");
    unsafe {
        assert_eq!(esp32sim_adc_set(e.0, 34, 1550), 0);                   // ADC1 CH6
        assert_eq!(esp32sim_adc_set(e.0, 4, 3100), 0);                    // ADC2 CH0 (no Wi-Fi here)
        assert_eq!(esp32sim_adc_set(e.0, 21, 100), 1);                    // not an ADC pin
    }
    let (_, _, text) = e.run_esp32(400_000);
    let line = text.lines().rev().find(|l| l.starts_with("a34=")).unwrap_or_else(|| panic!("no reading: {text}"));
    assert_eq!((chip_code(1550, Esp32Adc1), chip_code(3100, Esp32Adc2)), (1748, 4042), "without Jumperly mode");
    assert_eq!(line.trim(), "a34=1748 a4=4042");
    unsafe { assert_eq!(esp32sim_adc_set(e.0, 34, 0), 0) };
    let (_, _, text) = e.run_esp32(100_000);
    assert_eq!(last_value(&text, "a34"), 0, "{text}");
}

#[test]
fn esp32_ledc_and_tone_appear_as_pwm_outputs() {
    let mut e = Emu::boot_esp32("esp32-pwm");
    let mut ev = Vec::new();
    let mut text = String::new();
    while !text.contains("tone=0") {
        assert!(e.cycles() < 2_000_000 * ESP32_MHZ, "{text}");
        text += &e.run_esp32(10_000).2;
        ev.extend(pwm_events(&mut e));
    }
    let signal5 = signal_of(&e, 5);
    assert!(ESP32_LEDC_SIGNALS.contains(&signal5), "GPIO5 routed to signal {signal5}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 5);
    assert!(en && (f - 1000.0).abs() < 1.0 && (d - 0.25).abs() < 1e-6, "pin 5: {en} {f} {d}");
    // tone(18, 440): a LEDC output at 440 Hz, then noTone turns it off.
    let on = ev.iter().position(|x| x.2 && (x.3 - 440.0).abs() < 1.0).unwrap_or_else(|| panic!("no 440 Hz output: {ev:?}"));
    let tone = ev[on].1;
    assert!(ESP32_LEDC_SIGNALS.contains(&tone) && tone != signal5, "tone on signal {tone}");
    assert!(ev[on..].iter().any(|x| x.1 == tone && !x.2), "the tone never stopped: {ev:?}");
}

#[test]
fn esp32_servo_uses_ledc_at_50_hz() {
    let mut e = Emu::boot_esp32("esp32-servo");
    let mut ev = Vec::new();
    for _ in 0..40 {
        e.run_esp32(10_000);
        ev.extend(pwm_events(&mut e));
    }
    let signal = signal_of(&e, 13);
    assert!(ESP32_LEDC_SIGNALS.contains(&signal), "GPIO13 routed to signal {signal}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 13);
    // write(90): map(90, 0, 180, 544, 2400) = 1472 µs of the 20 ms period
    assert!(en && (f - 50.0).abs() < 0.01 && (d - 1472.0 / 20_000.0).abs() < 0.002, "pin 13: {en} {f} {d}");
}

#[test]
fn esp32_rgb_write_produces_an_rmt_frame_on_gpio4() {
    let mut e = Emu::boot_esp32("esp32-rgb");
    let (_, frames, _) = e.run_esp32(400_000);
    assert!(frames.len() >= 2, "{frames:?}");
    assert!(frames.iter().all(|f| f.1 == 4 && f.2.len() == 24), "{frames:?}");
    let byte = |bits: &[bool]| bits.iter().fold(0u8, |b, &x| b << 1 | u8::from(x));
    let lit = frames.iter().find(|f| f.2.iter().any(|&b| b)).expect("no lit frame");
    assert_eq!([byte(&lit.2[0..8]), byte(&lit.2[8..16]), byte(&lit.2[16..24])], [20, 10, 30]);   // GRB of (10, 20, 30)
    assert_eq!(signal_of(&e, 4), ESP32_RMT_SIGNAL);
}

#[test]
fn esp32_wire_scan_through_the_host_bridge() {
    use std::{cell::RefCell, rc::Rc};
    let mem = Rc::new(RefCell::new(([0u8; 256], 0usize, false)));            // (registers, pointer, expect register)
    let m = mem.clone();
    set_native_bus_host(move |_bus, op, arg| {
        let mut s = m.borrow_mut();
        match op {
            0 => { if arg >> 1 != 0x50 { return 0; } s.2 = arg & 1 == 0; 1 }
            1 => { if s.2 { s.1 = arg as usize; s.2 = false; } else { let p = s.1; s.0[p & 255] = arg as u8; s.1 += 1; } 1 }
            2 => { let p = s.1; s.1 += 1; u32::from(s.0[p & 255]) }
            _ => 0,
        }
    }, |_host, _tx, _rx| {});
    let mut e = Emu::boot_esp32("esp32-i2c");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 1, 0) }, 0);
    let start = e.cycles();
    let text = run_with_bus_service(&mut e, "rd=");
    assert!(text.contains("found 0x50"), "{text}");
    assert_eq!(text.matches("found").count(), 1, "{text}");                  // every other address NACKs
    assert!(text.contains("rd=66"), "{text}");                               // 0x42
    assert!(e.cycles() - start < 1_000_000 * ESP32_MHZ, "the scan took {} us", (e.cycles() - start) / ESP32_MHZ);
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 30) }, 21);                // I2CEXT0_SDA_IN on GPIO21
}

#[test]
fn esp32_spi_transfer_through_the_host_bridge_on_vspi() {
    set_native_bus_host(|_, _, _| 0, |host, tx, rx| { assert_eq!(host, 3); for (r, t) in rx.iter_mut().zip(tx) { *r = !t; } });
    let mut e = Emu::boot_esp32("esp32-spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    let text = run_with_bus_service(&mut e, "spi=");
    assert!(text.contains("spi=a5"), "{text}");                              // !0x5a
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 64) }, 19);                // VSPIQ (MISO) on GPIO19
}

#[test]
fn esp32_i2s_mic_reports_the_level_of_the_host_sine() {
    let (text, fmt) = run_i2s_mic_on(Emu::boot_esp32("esp32-i2s-mic"), true, 600, |k| {
        let s = (420_426.0 * (2.0 * std::f64::consts::PI * 1000.0 * k as f64 / 16_000.0).sin()).round() as i32;
        [(s << 8) as u32, 0x7fff_ff00]
    });
    assert!(text.contains("Ready"), "{text}");
    assert_eq!(fmt, [16_000, 32, 32, 1, 2, 0b11, fmt[6], 1_024_000], "rate, slot bits, data bits, left slot, 2 slots, running Philips, queued, BCK");
    let dbfs = last_report(&text, "dbfs=");
    assert!((dbfs + 26.0).abs() < 0.2, "{text}");
    let peak = last_report(&text, "peak=");
    assert!((peak - 420_426.0).abs() < 2.0, "{text}");
}

#[test]
fn esp32_wifi_scan_and_join() {
    let mut e = Emu::boot_esp32_with("esp32-wifi", |e| assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0));
    let text = e.run_esp32_until("wifi: connected", 10_000_000);
    assert!(text.contains("scan: 1 network(s)") && text.contains("Jumperly rssi=-40 ch=6 open"), "{text}");
    assert!(text.contains("wifi: connected to Jumperly ip=10.0.2.15 mac="), "{text}");
}

#[test]
fn esp32_ble_server_through_the_virtual_peer() { ble_server_through_the_virtual_peer("esp32", ESP32_MHZ); }

#[test]
fn esp32_dac_outputs_reach_the_host() {
    let mut e = Emu::boot_esp32("esp32-dac");
    let (mut seen, mut text) = (Vec::new(), String::new());
    while !text.contains("dac=off") {
        assert!(e.cycles() < 3_000_000 * ESP32_MHZ, "{text}");
        text += &e.run_esp32(10_000).2;
        seen.extend(dac_take(&mut e));
    }
    text += &e.run_esp32(10_000).2;
    seen.extend(dac_take(&mut e));
    assert_eq!(seen, [(25, 1656), (25, 3300), (25, u32::MAX)], "{text}");    // 128 and 255 of 3.3 V, then off
}

#[test]
fn esp32_touch_read_drops_when_the_pad_is_touched() {
    let mut e = Emu::boot_esp32("esp32-touch");
    let (_, _, text) = e.run_esp32(500_000);
    let free = last_value(&text, "t4");
    unsafe {
        assert_eq!(esp32sim_touch_set(e.0, 4, 1), 0);
        assert_eq!(esp32sim_touch_set(e.0, 5, 1), 1);                     // GPIO5 is no touch pad
    }
    let (_, _, text) = e.run_esp32(300_000);
    let touched = last_value(&text, "t4");
    assert!(touched < free, "untouched {free}, touched {touched}");
    unsafe { assert_eq!(esp32sim_touch_set(e.0, 4, 0), 0) };
    let (_, _, text) = e.run_esp32(300_000);
    assert_eq!(last_value(&text, "t4"), free, "{text}");
}

/// `esp32-strap` prints `rst=<reason> boot=<GPIO0>` once per boot. With nothing on the strapping
/// pins a host reset is a power-on reset in normal SPI boot (ROM `boot:0x13`).
#[test]
fn esp32_a_host_reset_reboots_the_chip_and_keeps_the_clock() {
    let mut e = Emu::boot_esp32("esp32-strap");
    let (_, _, text) = e.run_esp32(600_000);
    assert_eq!(text.matches("rst=1 boot=1").count(), 1, "{text}");
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    assert!(e.cycles() >= before, "cycles went back: {} < {before}", e.cycles());
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)"), "{text}");
    assert_eq!(text.matches("rst=1 boot=1").count(), 1, "{text}");
    assert!(e.cycles() >= before + 600_000 * ESP32_MHZ);
}

/// IO0 held low through a reset (the BOOT button): GPIO_STRAP latches 0x03 and the ROM waits for
/// a download instead of starting the app; released, the next reset boots the app again.
#[test]
fn esp32_io0_held_at_reset_puts_the_rom_into_download_mode() {
    let mut e = Emu::boot_esp32("esp32-strap");
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("rst=1 boot=1"), "{text}");
    unsafe {
        assert_eq!(esp32sim_gpio_set_input(e.0, 0, 0), 0);
        assert_eq!(esp32sim_reset(e.0), 0);
    }
    let mut text = e.run_esp32_until("waiting for download", 1_000_000);
    text += &e.run_esp32(500_000).2;
    assert!(text.contains("boot:0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))"), "{text}");
    assert!(text.contains("waiting for download"), "{text}");
    assert!(!text.contains("boot="), "the app started: {text}");
    unsafe {
        assert_eq!(esp32sim_gpio_set_input(e.0, 0, 1), 0);
        assert_eq!(esp32sim_reset(e.0), 0);
    }
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("boot:0x13 (SPI_FAST_FLASH_BOOT)") && text.contains("rst=1 boot=1"), "{text}");
}

/// `esp32sim_gpio_set_input` level 2: the strapping pins float (nothing in the circuit drives
/// them), so a host reset takes the chip's reset pulls — `boot:0x13` with the ROM log — and not a
/// driven low; IO0 driven low gives download mode, floating again normal boot.
#[test]
fn esp32_floating_strapping_pins_take_the_reset_pulls_at_a_host_reset() {
    let mut e = Emu::boot_esp32("esp32-strap");
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("rst=1 boot=1"), "{text}");
    let set = |e: &Emu, pin: u32, level: u32| unsafe { esp32sim_gpio_set_input(e.0, pin, level) };
    let reset = |e: &Emu| assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    for pin in [0, 2, 4, 5, 12, 15] { assert_eq!(set(&e, pin, 2), 0); }
    assert_eq!(set(&e, 0, 3), 1, "levels are 0, 1 and 2");
    reset(&e);
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)"), "{text}");
    assert!(text.contains("rst=1 boot="), "{text}");
    assert_eq!(set(&e, 0, 0), 0);
    reset(&e);
    let text = e.run_esp32_until("waiting for download", 1_000_000);
    assert!(text.contains("boot:0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))"), "{text}");
    assert_eq!(set(&e, 0, 2), 0);                                           // let go of IO0: the pull again
    reset(&e);
    let (_, _, text) = e.run_esp32(600_000);
    assert!(text.contains("boot:0x13 (SPI_FAST_FLASH_BOOT)") && text.contains("rst=1 boot="), "{text}");
}

/// The power-on strap comes from the circuit too: IO0 low after `esp32sim_boot` and before the
/// first run latches download mode on the very first boot.
#[test]
fn esp32_io0_low_before_the_first_run_latches_download_mode() {
    let mut e = Emu::boot_esp32("esp32-strap");
    assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, 0, 0) }, 0);
    let mut text = e.run_esp32_until("waiting for download", 1_000_000);
    text += &e.run_esp32(300_000).2;
    assert!(text.contains("rst:0x1 (POWERON_RESET),boot:0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))"), "{text}");
    assert!(text.contains("waiting for download") && !text.contains("boot="), "{text}");
}

/// The host's reset is EN (a power-on reset): the DAC powers down with the RTC domain and
/// `esp32sim_dac_take` reports it off once.
#[test]
fn esp32_a_host_reset_turns_the_dac_off() {
    let mut e = Emu::boot_esp32("esp32-dac");
    let (mut seen, mut text) = (Vec::new(), String::new());
    while !text.contains("dac=255") {
        assert!(e.cycles() < 2_000_000 * ESP32_MHZ, "{text}");
        text += &e.run_esp32(10_000).2;
        seen.extend(dac_take(&mut e));
    }
    assert_eq!(seen.last(), Some(&(25, 3300)), "{text}");
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    assert_eq!(dac_take(&mut e), [(25, u32::MAX)]);
    assert!(dac_take(&mut e).is_empty(), "reported once");
}

/// `esp_deep_sleep_start()` on the RTC timer (2 s): upstream models the timer wake (#336), so the
/// chip boots again with `wake=4` and the host log gets no note (J28's is for the other sources).
#[test]
fn esp32_deep_sleep_wakes_on_the_rtc_timer_without_a_note() {
    take_native_log();
    let mut e = Emu::boot_esp32("esp32-sleep");
    let mut text = e.run_esp32_until("wake=0", 1_000_000);
    text += &e.run_esp32_until("wake=4", 3_000_000);
    assert!(text.contains("wake=0") && text.contains("wake=4"), "{text}");
    assert!(!take_native_log().iter().any(|l| l.contains("deep sleep:")), "the RTC timer is modelled");
    let mut strap = Emu::boot_esp32("esp32-strap");
    strap.run_esp32(300_000);
    assert!(!take_native_log().iter().any(|l| l.contains("sleep")), "no note without sleep");
}

#[test]
fn esp32_abi_refuses_what_the_chip_lacks() {
    let board = "esp32";
    // SAFETY: the board name is readable for the call; the emulator is deleted below.
    let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert!(!e.is_null());
    // SAFETY: `e` is live and exclusively ours.
    unsafe {
        assert_eq!(esp32sim_flash_octal(e, 1), 1);                        // quad flash only
        assert_eq!(esp32sim_psram_octal(e, 1), 1);                        // quad PSRAM only
        assert_eq!(esp32sim_jumperly_mode(e), 0);
        assert_eq!(esp32sim_gpio_set_input(e, 40, 1), 1);                 // GPIO0..39
        assert_eq!(esp32sim_pin_state(e, 40), 0);
        assert_eq!(esp32sim_touch_set(e, 40, 1), 1);
        assert_eq!(esp32sim_dac_take(e), 0);
        esp32sim_delete(e);
    }
}

// ------------------------------------------------------------------ Jumperly patch J29: ESP8266

/// The ESP8266's device clock: cycles are 80 MHz APB cycles, also with CPU2X.
const ESP8266_MHZ: u64 = 80;
/// Pin events, PWM events (`pwm_events`) and UART0 text of an ESP8266 run.
type Esp8266Run = (Vec<(u64, u8, u32)>, Vec<(u64, u32, bool, f64, f64)>, String);

impl Emu {
    fn boot_esp8266(app: &str) -> Emu { Emu::boot_esp8266_with(app, |_| {}) }
    /// `boot_esp8266_on` on the ESP-12F (`esp8266`, 4 MB of flash).
    fn boot_esp8266_with(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu { Emu::boot_esp8266_on("esp8266", 4, app, setup) }
    /// Jumperly patch J41: `app` on the ESP8266 board `board` (`esp8266`, `esp01s`), `flash_mb` asked of `esp32sim_new`.
    fn boot_esp8266_board(board: &str, flash_mb: u32, app: &str) -> Emu { Emu::boot_esp8266_on(board, flash_mb, app, |_| {}) }
    /// `fixtures/bin/esp8266-<app>.bin` as the whole flash at 0x0 of the ESP8266 board `board`,
    /// booted from the modelled ROM (no ROM ELF), calling `setup` after the image is loaded and
    /// before boot.
    fn boot_esp8266_on(board: &str, flash_mb: u32, app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), flash_mb, 0) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let flash = read(&format!("fixtures/bin/esp8266-{app}.bin"));
        // SAFETY: `e` is live and exclusively ours; the buffer is readable for the call.
        unsafe {
            assert_eq!(esp32sim_jumperly_mode(e), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    /// Pin events, PWM events and UART0 text of `us` microseconds, in slices of at most 10 ms.
    fn run_esp8266(&mut self, us: u64) -> Esp8266Run {
        let end = self.cycles() + us * ESP8266_MHZ;
        let (mut ev, mut pwm, mut text) = (Vec::new(), Vec::new(), String::new());
        while self.cycles() < end {
            let left = (end - self.cycles()).min(10_000 * ESP8266_MHZ) as u32;
            assert_eq!(self.run(left), 0);
            ev.extend(self.pin_events());
            pwm.extend(pwm_events(self));
            text += &self.uart(0);
        }
        (ev, pwm, text)
    }
    /// Run until UART0 shows `until` or `max_us` pass, serving the bus bridges; the UART0 text.
    fn run_esp8266_until(&mut self, until: &str, max_us: u64) -> String {
        let end = self.cycles() + max_us * ESP8266_MHZ;
        let mut text = String::new();
        while self.cycles() < end && !text.contains(until) {
            assert_eq!(self.run((1_000 * ESP8266_MHZ) as u32), 0);
            unsafe { esp32sim_bus_service(self.0) };
            text += &self.uart(0);
        }
        text
    }
}

#[test]
fn esp8266_blink_prints_on_uart0_and_toggles_gpio2() {
    take_native_log();
    let mut e = Emu::boot_esp8266("blink");
    let (ev, pwm, text) = e.run_esp8266(1_800_000);
    assert!(text.contains("rst cause:1, boot mode:(3,6)") && text.contains("Ready"), "{text}");
    assert!(text.contains("led=1") && text.contains("led=0"), "{text}");
    assert!(!take_native_log().iter().any(|l| l.contains("no mask ROM")), "the ESP8266's ROM is modelled");
    // from setup() on (the SDK's start-up touches GPIO2 around 4 ms)
    let edges: Vec<_> = level_changes(&ev, 2).into_iter().filter(|x| x.0 > 10_000 * ESP8266_MHZ).collect();
    assert!(edges.len() >= 3, "{ev:?}");
    for w in edges.windows(2) {
        assert_ne!(w[0].1, w[1].1);
        let us = (w[1].0 - w[0].0) / ESP8266_MHZ;
        assert!((499_000..=501_000).contains(&us), "half period {us} us");
    }
    let s2 = ev.iter().rev().find(|x| x.1 == 2).expect("no GPIO2 state").2;
    assert!(s2 & ENABLE != 0 && s2 >> 16 == 0x100, "GPIO2 state {s2:#x}");                   // a plain GPIO output
    assert!(pwm.is_empty(), "digitalWrite is no waveform: {pwm:?}");
}

#[test]
fn esp8266_pin_ranges_and_console_ports() {
    let mut e = Emu::boot_esp8266("serial");
    let (_, _, text) = e.run_esp8266(300_000);
    assert!(text.contains("Ready"), "{text}");
    let one = e.uart(1);
    assert!(one.contains("one "), "Serial1 on UART1: {one}");
    unsafe {
        assert_eq!(esp32sim_cpu_hz(e.0), 80e6);
        assert_eq!(esp32sim_gpio_set_input(e.0, 16, 1), 0);
        assert_eq!(esp32sim_gpio_set_input(e.0, 17, 1), 1);                // GPIO0..16; 17 is the ADC
        assert_eq!(esp32sim_pin_state(e.0, 17), 0);
        assert_eq!(esp32sim_adc_set(e.0, 17, 500), 0);                     // TOUT
        assert_eq!(esp32sim_adc_set(e.0, 16, 500), 1);
        assert_eq!(esp32sim_pin_watch(e.0, 0x1ffff, 0), 0);
        assert_eq!(esp32sim_uart_take(e.0, 2), 0);                         // two UARTs
        assert_eq!(esp32sim_uart_in(e.0, 1, b"x".as_ptr(), 1), 0);         // UART1 has no receiver
        assert_eq!(esp32sim_uart_in(e.0, 0, b"hi\n".as_ptr(), 3), 3);
        assert_eq!(esp32sim_gpio_in_pin(e.0, 0), 255);                     // no input matrix
        assert_eq!(esp32sim_soft_i2c(e.0, 16, 5, 1), 1);                   // Wire uses GPIO0..15
        assert_eq!(esp32sim_soft_i2c(e.0, 4, 5, 1), 0);
    }
    let (_, _, text) = e.run_esp8266(100_000);
    assert!(text.contains("rx=hi"), "{text}");
    assert_eq!(uart_pins(&e, 0), (1, 3));
    assert_eq!(uart_pins(&e, 1), (2, 255));                               // Serial1: TX on GPIO2 only
    assert_eq!(uart_pins(&e, 2), (255, 255));
    let baud = unsafe { esp32sim_uart_baud(e.0, 0) };
    assert!(baud.abs_diff(115_200) * 100 <= 115_200, "Serial.begin(115200): {baud}");
    let baud1 = unsafe { esp32sim_uart_baud(e.0, 1) };
    assert!(baud1.abs_diff(115_200) * 100 <= 115_200, "Serial1: {baud1}");
    assert_eq!(signal_of(&e, 1), 1, "U0TXD on GPIO1");
    assert_eq!(signal_of(&e, 2), 3, "U1TXD on GPIO2");
}

#[test]
fn esp8266_rom_banner_baud_is_74880_until_serial_begin() {
    let mut e = Emu::boot_esp8266("serial");
    // J60: the registers' reset values are the same divider, on both UARTs; the ROM keeps UART1's.
    assert_eq!(unsafe { [0, 1, 2].map(|port| esp32sim_uart_baud(e.0, port)) }, [74_880, 74_880, 0], "before the ROM ran");
    let (_, _, text) = e.run_esp8266(1_000);
    assert!(text.contains("ets Jan  8 2013") && !text.contains("Ready"), "{text}");
    assert_eq!(unsafe { esp32sim_uart_baud(e.0, 0) }, 74_880, "the ROM's divider");
    e.run_esp8266(300_000);
    let baud = unsafe { esp32sim_uart_baud(e.0, 0) };
    assert!(baud.abs_diff(115_200) * 100 <= 115_200, "{baud}");
}

#[test]
fn esp8266_pwm_fixture_yields_pwm_events_not_edges() {
    let mut e = Emu::boot_esp8266("pwm");
    let (ev, pwm, text) = e.run_esp8266(4_300_000);
    assert!(text.contains("pwm="), "{text}");
    let on4: Vec<_> = pwm.iter().filter(|x| x.1 == 4).collect();
    assert_eq!(on4.len(), 3, "25 %, 75 %, off: {on4:?}");
    let (c0, _, en0, f0, d0) = *on4[0];
    assert!(en0 && (f0 - 1000.0).abs() <= 10.0 && (d0 - 0.25).abs() <= 0.01, "{on4:?}");
    let (c1, _, en1, f1, d1) = *on4[1];
    assert!(en1 && (f1 - 1000.0).abs() <= 10.0 && (d1 - 0.75).abs() <= 0.01, "{on4:?}");
    let (c2, _, en2, ..) = *on4[2];
    assert!(!en2, "{on4:?}");
    let s = |c: u64| c as f64 / (ESP8266_MHZ as f64 * 1e6);
    assert!(s(c0) < 0.1 && (1.95..2.1).contains(&s(c1)) && (3.95..4.1).contains(&s(c2)), "{:.3} {:.3} {:.3}", s(c0), s(c1), s(c2));
    // the first periods are edges; once it is PWM, GPIO4 sends no pin events until it stops
    let edges4: Vec<_> = ev.iter().filter(|x| x.1 == 4).map(|x| x.0).collect();
    assert!(!edges4.is_empty() && edges4.len() <= 12, "{} GPIO4 events before PWM", edges4.len());
    assert!(edges4.iter().all(|&c| c <= c0 || c >= c2), "GPIO4 edges while PWM: {edges4:?}");
    // tone(5, 440) from the first to the third second: a square wave, then off
    let on5: Vec<_> = pwm.iter().filter(|x| x.1 == 5).collect();
    assert!(on5.len() >= 2, "{on5:?}");
    assert!(on5[0].2 && (on5[0].3 - 440.0).abs() <= 4.4 && (on5[0].4 - 0.5).abs() <= 0.01, "{on5:?}");
    assert!(!on5.last().unwrap().2, "{on5:?}");
    assert!(on5[1..on5.len() - 1].iter().all(|x| x.2 && (x.3 - 440.0).abs() <= 4.4), "{on5:?}");
}

#[test]
fn esp8266_servo_fixture_pwm_50hz() {
    let mut e = Emu::boot_esp8266("servo");
    let (_, pwm, text) = e.run_esp8266(1_600_000);
    assert!(text.contains("servo=0") && text.contains("servo=90"), "{text}");
    let on14: Vec<_> = pwm.iter().filter(|x| x.1 == 14).collect();
    assert!(on14.len() >= 2, "{on14:?}");
    assert!(on14.iter().all(|x| x.2 && (x.3 - 50.0).abs() <= 0.5), "{on14:?}");
    assert!((on14[0].4 - 0.05).abs() <= 0.001, "write(0) = 1000 us: {on14:?}");
    assert!((on14.last().unwrap().4 - 0.075).abs() <= 0.001, "write(90) = 1500 us: {on14:?}");
}

#[test]
fn esp8266_spi_fixture_shiftout_stays_edges_and_hspi_goes_to_host() {
    use std::{cell::RefCell, rc::Rc};
    let seen = Rc::new(RefCell::new(Vec::new()));
    let s = seen.clone();
    set_native_bus_host(|_, _, _| 0, move |host, tx, _rx| { assert_eq!(host, 1, "HSPI is host 1"); s.borrow_mut().push(tx.to_vec()); });
    let mut e = Emu::boot_esp8266("spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    let mut text = String::new();
    let (mut ev, mut pwm) = (Vec::new(), Vec::new());
    while text.matches("via=shiftOut").count() < 3 {
        assert!(e.cycles() < 2_500_000 * ESP8266_MHZ, "{text}");
        assert_eq!(e.run((1_000 * ESP8266_MHZ) as u32), 0);
        unsafe { esp32sim_bus_service(e.0) };
        ev.extend(e.pin_events());
        pwm.extend(pwm_events(&mut e));
        text += &e.uart(0);
    }
    assert!(text.contains("out=55 via=spi") && text.contains("out=5d via=shiftOut"), "{text}");
    let seen = seen.borrow();
    assert!(seen.len() >= 3 && seen[..3] == [vec![0x55], vec![0x54], vec![0x57]], "{seen:?}");
    assert!(pwm.is_empty(), "shiftOut is no waveform: {pwm:?}");
    // shiftOut's clock on GPIO14: eight pulses a byte, as pin events
    let clock = level_changes(&ev, 14).into_iter().filter(|x| x.1).count();
    assert!(clock >= 16, "{clock} rising edges on GPIO14");
}

#[test]
fn esp8266_i2c_fixture_reads_bme280_id_through_soft_i2c() {
    use std::{cell::RefCell, rc::Rc};
    // a BME280 at 0x76: chip id 0x60 at 0xD0, calibration and status 0 (not measuring)
    type Bme = ([u8; 256], usize, bool, Vec<u32>);                                // (registers, pointer, expect register, buses)
    let mem: Rc<RefCell<Bme>> = Rc::new(RefCell::new(([0u8; 256], 0usize, false, Vec::new())));
    let m = mem.clone();
    set_native_bus_host(move |bus, op, arg| {
        let mut s = m.borrow_mut();
        s.3.push(bus);
        match op {
            0 => { if arg >> 1 != 0x76 { return 0; } s.2 = arg & 1 == 0; 1 }
            1 => { if s.2 { s.1 = arg as usize; s.2 = false; } else { let p = s.1; s.0[p & 255] = arg as u8; s.1 += 1; } 1 }
            2 => { let p = s.1; s.1 += 1; if p == 0xd0 { 0x60 } else { u32::from(s.0[p & 255]) } }
            _ => 0,
        }
    }, |_, _, _| {});
    let mut e = Emu::boot_esp8266_with("i2c", |e| unsafe {
        assert_eq!(esp32sim_soft_i2c(e, 4, 5, 1), 0);
        assert_eq!(esp32sim_bus_host(e, 1, 0), 0);
    });
    let text = e.run_esp8266_until("bme=", 1_500_000);
    assert!(text.contains("bme=ok"), "{text}");
    let s = mem.borrow();
    assert!(!s.3.is_empty() && s.3.iter().all(|&b| b == 4 | 5 << 8), "bus = sda | scl << 8");
    assert_eq!(s.0[0xe0], 0xb6, "the soft reset reached the target");
}

#[test]
fn esp8266_adc_set_17_reads_512_at_500mv() {
    let mut e = Emu::boot_esp8266_with("adc", |e| unsafe { assert_eq!(esp32sim_adc_set(e, 17, 500), 0) });
    let (_, _, text) = e.run_esp8266(350_000);
    let v = last_value(&text, "adc");
    assert!((511..=512).contains(&v), "{text}");
    unsafe { assert_eq!(esp32sim_adc_set(e.0, 17, 0), 0) };
    let (_, _, text) = e.run_esp8266(200_000);
    assert_eq!(last_value(&text, "adc"), 0, "{text}");
    unsafe { assert_eq!(esp32sim_adc_set(e.0, 17, 1500), 0) };
    let (_, _, text) = e.run_esp8266(200_000);
    assert_eq!(last_value(&text, "adc"), 1023, "saturates: {text}");
}

#[test]
fn esp8266_host_reset_reboots_and_keeps_rtc_memory() {
    take_native_log();
    let mut e = Emu::boot_esp8266("strap");
    let mut text = e.run_esp8266_until("reset=Software/System restart", 2_500_000);
    text += &e.run_esp8266(200_000).2;
    assert!(text.contains("reset=Power On") && text.contains("reset=Software/System restart"), "{text}");
    assert_eq!(unsafe { esp32sim_adc_set(e.0, 17, 500) }, 0);
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let (_, _, text) = e.run_esp8266(1_500_000);
    assert!(text.contains("rst cause:2, boot mode:(3,6)") && text.contains("reset=External System"), "{text}");
    // the sketch restarts only when its word is not in RTC memory: it was kept
    assert!(!text.contains("reset=Software/System restart"), "{text}");
    assert!(e.cycles() >= before + 1_500_000 * ESP8266_MHZ);
    assert!(take_native_log().iter().any(|l| l.contains("chip reset") && l.contains("EXT_RESET")));
}

/// `esp32sim_reset_cause`: 1 is the power-on reset, which clears RTC memory, 2 the RST pad, which
/// keeps it. `esp8266-strap` restarts itself once after a power-on that finds no word of its own
/// in RTC memory, so a second self-restart after the host's power-on shows the word gone.
#[test]
fn esp8266_host_power_on_clears_rtc_memory_and_rst_keeps_it() {
    take_native_log();
    let mut e = Emu::boot_esp8266("strap");
    let mut text = e.run_esp8266_until("reset=Software/System restart", 2_500_000);
    text += &e.run_esp8266(200_000).2;
    assert!(text.contains("reset=Power On") && text.contains("reset=Software/System restart"), "{text}");
    // the chip's own causes are not the host's to give
    for cause in [0, 3, 4, 5, 6] { assert_eq!(unsafe { esp32sim_reset_cause(e.0, cause) }, 1, "cause {cause}"); }
    assert!(take_native_log().iter().any(|l| l.contains("[emu] reset cause 3: not taken")));
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset_cause(e.0, 1) }, 0);
    let mut text = e.run_esp8266_until("reset=Software/System restart", 2_500_000);
    text += &e.run_esp8266(200_000).2;
    assert!(text.contains("rst cause:1, boot mode:(3,6)") && text.contains("reset=Power On"), "{text}");
    assert!(text.contains("reset=Software/System restart"), "the word in RTC memory is gone: {text}");
    assert!(e.cycles() > before, "the clock keeps going");
    assert!(take_native_log().iter().any(|l| l.contains("chip reset") && l.contains("POWERON")));
    assert_eq!(unsafe { esp32sim_reset_cause(e.0, 2) }, 0);
    let (_, _, text) = e.run_esp8266(1_500_000);
    assert!(text.contains("rst cause:2, boot mode:(3,6)") && text.contains("reset=External System"), "{text}");
    assert!(!text.contains("reset=Software/System restart"), "{text}");
    assert!(take_native_log().iter().any(|l| l.contains("chip reset") && l.contains("EXT_RESET")));
}

/// Jumperly patch J43: the SDK's microsecond counter (WDEV) starts over at a reset, and `millis()`
/// with it: after the RST pad (cause 2) and after the host's power-on (cause 1) the first `t=` of
/// `esp8266-esp01s-blink` is the one of its first boot, not the time since that boot.
#[test]
fn esp8266_millis_starts_over_after_a_reset() {
    let first_t = |text: &str| -> u32 {
        let line = text.lines().find(|l| l.starts_with("t=")).unwrap_or_else(|| panic!("no t= in {text}"));
        line[2..].split_whitespace().next().unwrap().parse().unwrap_or_else(|_| panic!("{line}"))
    };
    let mut e = Emu::boot_esp8266_board("esp01s", 1, "esp01s-blink");
    let text = e.run_esp8266(2_000_000).2;
    let boot = first_t(&text);
    assert!(boot < 500 && last_value(&text, "t") >= 1500, "{text}");
    for cause in [2, 1] {
        // SAFETY: `e.0` is live and exclusively ours.
        assert_eq!(unsafe { esp32sim_reset_cause(e.0, cause) }, 0);
        let text = e.run_esp8266(1_000_000).2;
        assert!(text.contains(&format!("rst cause:{cause}")), "{text}");
        let t = first_t(&text);
        assert!(t.abs_diff(boot) <= 5, "cause {cause}: the first t={t} after the reset, t={boot} after the first boot: {text}");
    }
}

/// A chip with one host reset refuses `esp32sim_reset_cause` (and says so); `esp32sim_reset` stays.
#[test]
fn c3_refuses_a_host_reset_cause() {
    take_native_log();
    let mut e = Emu::boot_c3("c3-blink");
    e.run_c3(300_000);
    let before = e.cycles();
    assert_eq!(unsafe { esp32sim_reset_cause(e.0, 1) }, 1);
    assert!(take_native_log().iter().any(|l| l.contains("[emu] reset cause 1: not taken")));
    let (_, _, text) = e.run_c3(300_000);
    assert!(!text.contains("ESP-ROM"), "no reboot: {text}");
    assert!(e.cycles() >= before + 300_000 * C3_MHZ);
}

#[test]
fn esp8266_wifi_begin_logs_a_note_and_stays_alive() {
    take_native_log();
    let mut e = Emu::boot_esp8266("wifi-off");
    let (_, _, text) = e.run_esp8266(1_200_000);
    assert!(text.matches("status=7").count() >= 2, "{text}");
    let log = take_native_log();
    assert_eq!(log.iter().filter(|l| l.contains("wifi: ESP8266 Wi-Fi is not modelled")).count(), 1, "{log:?}");
    assert!(!log.iter().any(|l| l.contains("reset")), "{log:?}");
    let (_, _, text) = e.run_esp8266(600_000);
    assert!(text.contains("status=7"), "the guest runs on: {text}");
    assert!(!take_native_log().iter().any(|l| l.contains("wifi:")), "once");
    // the Wi-Fi exports answer as without a radio
    unsafe {
        assert_eq!(esp32sim_wifi_probe_take(e.0), 0);
        assert_eq!(esp32sim_nat_relay(e.0, 1), 1);
    }
    let mut blink = Emu::boot_esp8266("blink");
    blink.run_esp8266(600_000);
    assert!(!take_native_log().iter().any(|l| l.contains("wifi:")), "no radio started, no note");
}

#[test]
fn esp8266_deep_sleep_logs_a_note_and_drives_gpio16() {
    take_native_log();
    let mut e = Emu::boot_esp8266("sleep");
    let (ev, _, text) = e.run_esp8266(1_300_000);
    assert!(text.contains("wake="), "{text}");
    let log = take_native_log();
    assert!(log.iter().any(|l| l.contains("deep sleep:") && !l.contains("reset")), "{log:?}");
    let s16 = ev.iter().rev().find(|x| x.1 == 16).expect("GPIO16 in deep sleep").2;
    assert!(s16 & OUT != 0 && s16 & ENABLE != 0, "XPD_DCDC high: {s16:#x}");
}

#[test]
fn esp8266_strap_from_circuit_io0_low_waits_in_uart_mode() {
    let mut e = Emu::boot_esp8266_with("blink", |e| unsafe { assert_eq!(esp32sim_gpio_set_input(e, 0, 0), 0) });
    let (_, _, text) = e.run_esp8266(500_000);
    assert!(text.contains("boot mode:(1,6)"), "{text}");
    assert!(!text.contains("Ready"), "{text}");
}

/// Jumperly patch J29: a one-segment ESP8266 image at flash 0 (`0xE9` header, the segment, the
/// checksum in the last byte of its 16-byte block, as elf2bin.py writes it), entered at `entry`.
fn esp8266_image(addr: u32, entry: u32, data: &[u8], good_checksum: bool) -> Vec<u8> {
    let mut v = vec![0xe9, 1, 3, 0x20];
    v.extend(entry.to_le_bytes());
    v.extend(addr.to_le_bytes());
    v.extend((data.len() as u32).to_le_bytes());
    v.extend(data);
    while (v.len() + 1) % 16 != 0 { v.push(0); }
    let sum = data.iter().fold(0xefu8, |c, b| c ^ b);
    v.push(if good_checksum { sum } else { !sum });
    v
}

/// An image that calls the ROM entry at `rom` (callx0 through a literal) and then stays (`j .`).
fn esp8266_call_image(rom: u32, good_checksum: bool) -> Vec<u8> {
    let mut code = rom.to_le_bytes().to_vec();
    code.extend([0x31, 0xff, 0xff, /* l32r a3, 0x40100000 */ 0xc0, 0x03, 0x00, /* callx0 a3 */ 0x06, 0xff, 0xff /* j . */]);
    code.resize(16, 0);
    esp8266_image(0x4010_0000, 0x4010_0004, &code, good_checksum)
}

/// Boot `flash` (the whole flash at 0) in Jumperly mode.
fn boot_esp8266_flash(flash: &[u8]) -> Emu {
    let board = "esp8266";
    // SAFETY: the board name is readable for the call; the pointer is checked for null.
    let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
    assert!(!e.is_null());
    // SAFETY: `e` is live and exclusively ours; the buffer is readable for the call.
    unsafe {
        assert_eq!(esp32sim_jumperly_mode(e), 0);
        assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        assert_eq!(esp32sim_boot(e, 0), 0);
    }
    Emu(e)
}

/// Jumperly patch J29: a stop of the modelled ROM is stop code 8 for every slice until a reset,
/// and its `[emu] rom:` line reaches the host log once.
#[test]
fn esp8266_rom_stop_returns_code_8_and_logs_its_line() {
    take_native_log();
    let mut e = boot_esp8266_flash(&esp8266_call_image(0x4000_2cc4, false));
    assert_eq!(e.run(80_000), 8, "the image's checksum is wrong: the ROM stops the chip");
    let log = take_native_log();
    let fail: Vec<_> = log.iter().filter(|l| l.starts_with("[emu] rom: flash boot failed: image checksum")).collect();
    assert_eq!(fail.len(), 1, "{log:?}");
    assert!(e.uart(0).contains("csum "), "the ROM's loader lines come first");
    for _ in 0..3 { assert_eq!(e.run(80_000), 8, "it stays stopped"); }
    assert!(take_native_log().is_empty(), "no line again");
    // a host reset boots again from the ROM: the same failure, one line
    unsafe { assert_eq!(esp32sim_reset(e.0), 0) };
    assert_eq!(e.run(80_000), 8);
    assert_eq!(take_native_log().iter().filter(|l| l.contains("flash boot failed")).count(), 1);
}

/// Jumperly patch J29: a ROM entry the model lacks returns 0 in Jumperly mode (not strict); the
/// host log names it, once, and the run goes on (code 0).
#[test]
fn esp8266_unmodelled_rom_entry_logs_a_note_naming_it() {
    take_native_log();
    let mut e = boot_esp8266_flash(&esp8266_call_image(0x4000_2cc4, true));
    for _ in 0..3 { assert_eq!(e.run(80_000), 0); }
    let log = take_native_log();
    let lines: Vec<_> = log.iter().filter(|l| l.contains("unimplemented")).collect();
    assert_eq!(lines.len(), 1, "{log:?}");
    assert_eq!(lines[0], "[emu] rom: unimplemented ets_timer_arm (0x40002cc4) from 0x40100007: returns 0");
}

// ------------------------------------------------------------------ Jumperly patch J41: the ESP-01S

/// The lines `text` must hold, each after the one before it.
fn assert_lines_in_order(text: &str, lines: &[&str]) {
    let mut rest = text;
    for line in lines {
        let at = rest.find(line).unwrap_or_else(|| panic!("no line {line:?} (in order) in:\n{text}"));
        rest = &rest[at + line.len()..];
    }
}

/// `esp8266-esp01s-info` (built for 1 MB: `eesz=1M64`, header `e9 02 03 20`) on the ESP-01S: the
/// chip the sketch reads is 1 MB. `id`: `Flash::jedec_id()` of the module's EON EN25Q80B, its
/// maker and type 1C 30 (`esp8266::board::esp01s::FLASH_VENDOR`, datasheet Rev. B table 5) and
/// the capacity byte of 1 MB, 0x301c | 20 << 16 = 0x14301c, low byte first; `real`: 1 << 0x14; `ide`, `mode`, `speed`: the image header; `ok`: real == ide; `fs` and `eeprom`:
/// `eagle.flash.1m64.ld`; `past=fail`: the ROM's `SPIRead` past the end of the flash fails; the
/// counters as `esp8266-storage` keeps them (blank at the first boot, then 1 and 2).
#[test]
fn esp01s_board_has_1_mb_of_flash() {
    take_native_log();
    let mut e = Emu::boot_esp8266_board("esp01s", 1, "esp01s-info");
    let text = e.run_esp8266_until("done", 8_000_000);
    assert_lines_in_order(&text, &[
        "id=14301c real=1048576 ide=1048576",
        "mode=3 speed=40000000 ok=1",
        "fs=eb000-fb000 eeprom=fb000",
        "adc=0",
        "past=fail",
        "boot=1 eeprom=4294967295 littlefs=0 flash=4294967295",
        "boot=2 eeprom=1 littlefs=1 flash=1",
        "boot=3 eeprom=2 littlefs=2 flash=2",
        "done",
    ]);
    assert!(!take_native_log().iter().any(|l| l.contains("the ESP-01S has 1 MB of flash")), "1 MB was asked");
}

/// The same image on the ESP-12F (`esp8266`): its 4 MB chip, as before J41. `id`: the model's
/// Winbond EF 40 and the capacity byte of 4 MB, 0x40ef | 22 << 16 = 0x1640ef; `real`: 1 << 0x16;
/// `ok=0`: real != ide; `past=ok`: 0x100000 is inside the chip.
#[test]
fn esp8266_board_keeps_4_mb_for_the_same_image() {
    let mut e = Emu::boot_esp8266_board("esp8266", 4, "esp01s-info");
    let text = e.run_esp8266_until("past=", 2_000_000);
    assert_lines_in_order(&text, &["id=1640ef real=4194304 ide=1048576", "mode=3 speed=40000000 ok=0", "past=ok"]);
}

/// An image larger than the ESP-01S's 1 MB does not load; one of exactly 1 MB does. The board has
/// 1 MB whatever `flash_mb` asks: the host sizes the flash from the image, ceil(((1 << 20) + 4096)
/// / (1 << 20)) = 2 MB for the larger one, and the board still refuses it, under both names, with
/// the size note in the log.
#[test]
fn esp01s_refuses_an_image_larger_than_its_flash() {
    let blink = read("fixtures/bin/esp8266-esp01s-blink.bin");
    for board in ["esp01s", "esp-01s"] {
        for (flash_mb, len, rc) in [(1, (1 << 20) + 4096, 1), (1, 1 << 20, 0), (2, (1 << 20) + 4096, 1), (2, 1 << 20, 0)] {
            take_native_log();
            let mut flash = blink.clone();
            flash.resize(len, 0xff);
            // SAFETY: the board name is readable for the call; the pointer is checked for null.
            let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), flash_mb, 0) };
            assert!(!e.is_null());
            let emu = Emu(e);
            // SAFETY: `e` is live and exclusively ours; the buffer is readable for the call.
            unsafe {
                assert_eq!(esp32sim_jumperly_mode(emu.0), 0);
                assert_eq!(esp32sim_load(emu.0, 5, flash.as_ptr(), flash.len()), rc, "{board}, flash_mb {flash_mb}, {len} bytes");
            }
            let notes: Vec<_> = take_native_log().into_iter().filter(|l| l.contains("the ESP-01S has 1 MB of flash")).collect();
            let want: &[&str] = if flash_mb == 1 { &[] } else { &["[emu] esp8266: the ESP-01S has 1 MB of flash, not 2 MB"] };
            assert_eq!(notes, want, "{board}, flash_mb {flash_mb}");
        }
    }
}

// ------------------------------------------------------------------ Jumperly patch J42: WS2812 bits

/// The WS2812B datasheet's windows in 80 MHz cycles (12.5 ns): T0H 0.40 us +- 150 ns = 0.25..0.55
/// us = 20..44 cycles, T1H 0.80 us +- 150 ns = 0.65..0.95 us = 52..76, the bit period 1.25 us +-
/// 600 ns = 0.65..1.85 us = 52..148; a low stretch of 50 us (4000 cycles) or more ends a burst
/// (the reset).
const WS2812B_T0H: std::ops::RangeInclusive<u64> = 20..=44;
const WS2812B_T1H: std::ops::RangeInclusive<u64> = 52..=76;
const WS2812B_PERIOD: std::ops::RangeInclusive<u64> = 52..=148;
const WS2812B_RESET_CYCLES: u64 = 50 * ESP8266_MHZ;

/// The bursts of high pulses on `pin`: (rise, fall) cycles, a burst ends at a low stretch of
/// `WS2812B_RESET_CYCLES` or more.
fn pulse_bursts(ev: &[(u64, u8, u32)], pin: u8) -> Vec<Vec<(u64, u64)>> {
    let mut bursts: Vec<Vec<(u64, u64)>> = Vec::new();
    let mut rise = None;
    for (c, high) in level_changes(ev, pin) {
        match (high, rise) {
            (true, _) => rise = Some(c),
            (false, Some(r)) => {
                let gap = bursts.last().and_then(|b| b.last()).map_or(u64::MAX, |&(_, f)| r - f);
                if gap < WS2812B_RESET_CYCLES { bursts.last_mut().unwrap().push((r, c)); } else { bursts.push(vec![(r, c)]); }
                rise = None;
            }
            (false, None) => {}
        }
    }
    bursts
}

/// Jumperly patch J42: `esp8266-esp01s-rgb` (Adafruit NeoPixel 1.15.5, 16 pixels on GPIO2 of the
/// ESP-01S) bit-bangs the waveform by the cycle counter (`esp8266.c`: T0H = F_CPU / 2500001 = 31
/// cycles, T1H = F_CPU / 1250001 = 63, the period F_CPU / 800001 = 99 at F_CPU = 80 MHz). With
/// each edge stamped right after the store that made it, every high part is in the T0H or T1H
/// window and every period in the period window, at CPI 1 and 2 (`cpiFor` of the adapter: 80 and
/// 40 MHz, quantum 256 / CPI), and the bits are the sketch's bytes: the first burst is `show()` of
/// `setup()` (48 zero bytes), the second frame 0 (red, `00 ff 00` per pixel in GRB order). Before
/// J42 an edge carried the start of its round, which is the end of the previous edge's: each high
/// part measured the low part of the bit before.
#[test]
fn esp01s_neopixel_bits_meet_the_ws2812b_windows() {
    let want: [Vec<u8>; 2] = [vec![0; 48], [0x00, 0xff, 0x00].repeat(16)];
    for cpi in [1u32, 2] {
        let mut e = Emu::boot_esp8266_on("esp01s", 1, "esp01s-rgb", |e| unsafe {
            assert_eq!(esp32sim_set_approximate_jit_timing(e, cpi, 256 / cpi), 0);
            assert_eq!(esp32sim_pin_watch(e, 0x1ffff, 0), 0);
        });
        let end = e.cycles() + 3_000_000 * ESP8266_MHZ;
        let (mut ev, mut text) = (Vec::new(), String::new());
        while e.cycles() < end && !text.contains("frame=1") {
            assert_eq!(e.run((1_000 * ESP8266_MHZ) as u32), 0);
            ev.extend(e.pin_events());
            text += &e.uart(0);
        }
        assert!(text.contains("Ready") && text.contains("frame=0 c0=ff0000 c15=ff0000") && text.contains("frame=1"), "CPI {cpi}: {text}");
        let bursts = pulse_bursts(&ev, 2);
        let sizes: Vec<usize> = bursts.iter().map(Vec::len).collect();
        let frames: Vec<&Vec<(u64, u64)>> = bursts.iter().filter(|b| b.len() == 16 * 24).collect();
        assert!(frames.len() >= 2, "CPI {cpi}: bursts of {sizes:?} pulses");
        // (min, max) of the high part of the 0 bits and of the 1 bits the sketch sent, and of the period
        let mut stats = [(u64::MAX, 0u64); 3];
        let mut note = |i: usize, v: u64| stats[i] = (stats[i].0.min(v), stats[i].1.max(v));
        for (burst, bytes) in frames.iter().zip(&want) {
            let sent = bytes.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1 != 0));
            for (&(r, f), bit) in burst.iter().zip(sent) { note(usize::from(bit), f - r); }
            for w in burst.windows(2) { note(2, w[1].0 - w[0].0); }
        }
        eprintln!("CPI {cpi}: high of 0 bits {:?}, high of 1 bits {:?}, period {:?} cycles; bursts {sizes:?}", stats[0], stats[1], stats[2]);
        for (n, (burst, bytes)) in frames.iter().zip(&want).enumerate() {
            for &(r, f) in burst.iter() {
                assert!(WS2812B_T0H.contains(&(f - r)) || WS2812B_T1H.contains(&(f - r)), "CPI {cpi}, burst {n}: high part {} cycles at {r}", f - r);
            }
            for w in burst.windows(2) {
                assert!(WS2812B_PERIOD.contains(&(w[1].0 - w[0].0)), "CPI {cpi}, burst {n}: period {} cycles at {}", w[1].0 - w[0].0, w[0].0);
            }
            let decoded: Vec<u8> = burst.chunks(8).map(|byte| byte.iter().fold(0u8, |acc, &(r, f)| acc << 1 | u8::from(WS2812B_T1H.contains(&(f - r))))).collect();
            assert_eq!(&decoded, bytes, "CPI {cpi}, burst {n}");
        }
    }
}

// ------------------------------------------------------------------ Jumperly patch J30: the die temperature

/// The `temp=` values a chip-temp fixture printed, in order; the driver logged no error on the way
/// (`E (..) temperature_sensor: Exceeding temperature measure range.` beyond -40..=125).
fn temps(text: &str) -> Vec<String> {
    assert!(!text.contains("E ("), "{text}");
    text.lines().filter_map(|l| l.trim_end().strip_prefix("temp=")).map(str::to_string).collect()
}

/// The `temp=` values of `us` of device time on whichever chip `run` drives.
type RunUs = fn(&mut Emu, u64) -> String;
fn run_s3_us(e: &mut Emu, us: u64) -> String { e.run_for(us * MHZ).1 }
fn run_c3_us(e: &mut Emu, us: u64) -> String { e.run_c3(us).2 }
fn run_esp32_us(e: &mut Emu, us: u64) -> String { e.run_esp32(us).2 }

/// A chip-temp fixture (`temp=%.2f` of `temperatureRead()` every 200 ms): the values without a host
/// call, after `esp32sim_chip_temp_set` to each temperature of `steps` (hundredths of a degree), and
/// after a host reset at the last one. Each list must end at its expected value; all are printed.
fn chip_temp_steps(e: &mut Emu, run: RunUs, steps: &[(i32, &str)], default: &str) {
    let (mut all, mut seen) = (Vec::new(), temps(&run(e, 800_000)));
    assert!(!seen.is_empty() && seen.iter().all(|t| t == default), "before any call: {seen:?}");
    all.push(("default".to_string(), seen));
    for &(centi, want) in steps {
        assert_eq!(unsafe { esp32sim_chip_temp_set(e.0, centi) }, 0, "{centi}");
        seen = temps(&run(e, 1_000_000));
        assert_eq!(seen.last().map(String::as_str), Some(want), "{centi}: {seen:?}");
        all.push((centi.to_string(), seen));
    }
    unsafe { assert_eq!(esp32sim_reset(e.0), 0) };
    seen = temps(&run(e, 1_000_000));
    let last = steps.last().unwrap().1;
    assert!(!seen.is_empty() && seen.iter().all(|t| t == last), "after a reset: {seen:?}");
    all.push(("reset".to_string(), seen));
    for t in [-4001, 12501] { assert_eq!(unsafe { esp32sim_chip_temp_set(e.0, t) }, 1, "{t}"); }
    eprintln!("{all:?}");
}

/// Jumperly patch J30: the S3's `temperatureRead()` (ESP-IDF's driver, whole degrees) reads the
/// host's temperature: 25 by default; across ranges the driver re-ranges by itself (125 after -40
/// reads 91, then 119, then 125). Set before boot, the first line has it already.
#[test]
fn s3_temperature_read_follows_the_host_temperature() {
    let mut e = Emu::boot("chip-temp");
    chip_temp_steps(&mut e, run_s3_us, &[(6000, "60.00"), (-1050, "-10.00"), (-4000, "-40.00"), (12500, "125.00"), (3660, "37.00")], "25.00");
    let mut e = Emu::boot_with("chip-temp", |e| assert_eq!(unsafe { esp32sim_chip_temp_set(e, 4000) }, 0));
    assert_eq!(temps(&run_s3_us(&mut e, 600_000)).first().map(String::as_str), Some("40.00"));
}

/// Jumperly patch J30: the same on the C3 (APB_SARADC_APB_TSENS_CTRL, the same driver).
#[test]
fn c3_temperature_read_follows_the_host_temperature() {
    let mut e = Emu::boot_c3("c3-chip-temp");
    chip_temp_steps(&mut e, run_c3_us, &[(6000, "60.00"), (-1050, "-10.00"), (-4000, "-40.00"), (12500, "125.00"), (3660, "37.00")], "25.00");
}

/// Jumperly patch J30: the classic's `temperatureRead()` reads TSENS_OUT as whole degrees
/// Fahrenheit, 0..=255 (-17.78..=123.89 °C), and never waits on a ready bit.
#[test]
fn esp32_temperature_read_follows_the_host_temperature_in_whole_fahrenheit() {
    let mut e = Emu::boot_esp32("esp32-chip-temp");
    chip_temp_steps(&mut e, run_esp32_us, &[(6000, "60.00"), (-1050, "-10.56"), (-4000, "-17.78"), (12500, "123.89"), (3660, "36.67")], "25.00");
}

// ------------------------------------------------------------------ Jumperly patch J37: ESP32-C6

const C6_MHZ: u64 = 160;
const PULL_DOWN: u32 = 8;
const OPEN_DRAIN: u32 = 0x10;
const INPUT_ENABLE: u32 = 0x20;
/// A pad on its own GPIO registers in a state word (bits 16..24); the C6's own selector is 128
/// (SIG_GPIO_OUT_IDX, ESP-IDF 5.5 soc/esp32c6/include/soc/gpio_sig_map.h:255).
const PLAIN_GPIO: u32 = 0x100 << 16;
/// How many cycles past a pin event or an RMT frame a slice may run before it ends (J1). The bus
/// stamps the event with its time: inside a scheduling round (a register write) that is the
/// round's start, as the bus's time moves on at the round's end; at the round's end (a device tick,
/// where an RMT transmission completes) it is that end. The scheduler tests the yield after every
/// round (`Machine::slice_over`, esp-soc/src/machine.rs), and a round is at most one quantum of
/// steps (`QUANTUM`, machine.rs:161: 256 in the wasm build, 64 in this native one), a step being
/// one cycle on the C6's unmodelled core. So at most the wasm build's quantum.
const C6_YIELD_CYCLES: u64 = 256;

/// What a C6 run collected: pin events and the text of console ports 3 (USB-Serial/JTAG: `Serial`
/// on the XIAO ESP32C6, whose builds have CDC on boot), 0 (UART0) and 1 (UART1).
struct C6Run { ev: Vec<(u64, u8, u32)>, usb: String, uart0: String, uart1: String }

impl Emu {
    fn boot_c6(app: &str) -> Emu { Emu::boot_c6_with(app, |_| {}) }
    /// `boot_c6`, calling `setup` after the images are loaded and before boot. The fixtures carry
    /// their own bootloader and partitions in the C3's layout (`merged_c3`).
    fn boot_c6_with(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        let board = "esp32c6";
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let (rom, flash) = (read("rom/esp32c6_rev0_rom.elf"), merged_c3(app));
        // SAFETY: `e` is live and exclusively ours; the buffers are readable for each call.
        unsafe {
            assert_eq!(esp32sim_jumperly_mode(e), 0);
            assert_eq!(esp32sim_load(e, 0, rom.as_ptr(), rom.len()), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    /// Run `us` more microseconds at the C6 clock (possibly in several yielded slices).
    fn run_c6(&mut self, us: u64) -> C6Run {
        let end = self.cycles() + us * C6_MHZ;
        let mut r = C6Run { ev: Vec::new(), usb: String::new(), uart0: String::new(), uart1: String::new() };
        while self.cycles() < end {
            let left = (end - self.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(self.run(left), 0);
            r.ev.extend(self.pin_events());
            r.usb += &self.uart(3);
            r.uart0 += &self.uart(0);
            r.uart1 += &self.uart(1);
        }
        r
    }
    /// `run_c6` in 10 ms steps until USB-Serial/JTAG shows `until` or `max_us` pass.
    fn run_c6_until(&mut self, until: &str, max_us: u64) -> C6Run {
        let end = self.cycles() + max_us * C6_MHZ;
        let mut r = C6Run { ev: Vec::new(), usb: String::new(), uart0: String::new(), uart1: String::new() };
        while self.cycles() < end && !r.usb.contains(until) {
            let step = self.run_c6(10_000);
            r.ev.extend(step.ev);
            r.usb += &step.usb;
            r.uart0 += &step.uart0;
            r.uart1 += &step.uart1;
        }
        r
    }
}

/// The last line of `text` that starts with `prefix`.
fn last_line<'a>(text: &'a str, prefix: &str) -> &'a str {
    text.lines().rev().find(|l| l.starts_with(prefix)).unwrap_or_else(|| panic!("no {prefix} line in {text}")).trim_end()
}

/// `c6-blink` drives the user LED on GPIO15 low (lit) and high (dark) for 500 ms each. Watching
/// GPIO15 alone, the host sees only it, driven high and low, a full period apart in cycles.
///
/// The period is exact. `delay(500)` is `vTaskDelay(500 / portTICK_PERIOD_MS)` (esp32-hal-misc.c:213
/// of the 3.3.12 core), 500 ticks of the 1 kHz FreeRTOS tick (CONFIG_FREERTOS_HZ 1000, esp32c6-libs/3.3.12
/// qio_qspi/include/sdkconfig.h:975, dio_qspi the same), and the CPU runs at 160 MHz
/// (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, :866): one tick is 160_000 cycles. Each HIGH write comes the
/// same instructions after the same tick interrupt (its `printf` ends within the tick it began in,
/// so each delay starts on the tick of its write), so two of them are 1000 ticks apart to the
/// cycle. The LOW write takes the other branch of `loop()`, a few instructions longer or shorter
/// after its tick: less than one tick, or it would land on the next one.
#[test]
fn c6_blink_pin_events() {
    const TICK: u64 = C6_MHZ * 1000;                                       // cycles per 1 ms FreeRTOS tick
    let mut e = Emu::boot_c6_with("c6-blink", |e| assert_eq!(unsafe { esp32sim_pin_watch(e, 1 << 15, 0) }, 0));
    let r = e.run_c6(2_500_000);
    assert!(r.usb.contains("Ready") && r.usb.contains("led=on") && r.usb.contains("led=off"), "{}", r.usb);
    assert!(!r.ev.is_empty() && r.ev.iter().all(|x| x.1 == 15), "{:?}", r.ev);
    let changes = level_changes(&r.ev, 15);
    let highs: Vec<u64> = changes.iter().filter(|x| x.1).map(|x| x.0).collect();
    assert!(highs.len() >= 2, "{changes:?}");
    assert_eq!(highs[1] - highs[0], 1000 * TICK, "period in cycles: {changes:?}");
    let low = changes.iter().find(|x| !x.1 && x.0 > highs[0]).expect("no low after the first high").0;
    assert!((low - highs[0]).abs_diff(500 * TICK) < TICK, "high for {} cycles: {changes:?}", low - highs[0]);
}

/// The `t=` values `c6-blink` prints are 1000 ms apart from one `led=on` to the next, and 1005 ms
/// whenever the core's loop task gives the CPU away first. On a single-core chip (the C6 libs'
/// sdkconfig.h:974 defines CONFIG_FREERTOS_UNICORE; the C3's :842 too, the S3's not) `loopTask`
/// calls `yieldIfNecessary()` before each `loop()` (main.cpp:76-78 of the 3.3.12 core), and that
/// calls `vTaskDelay(5)` when `millis()` has moved more than 2000 past its `lastYield`, which starts
/// at 0 and takes the `millis()` it tested (main.cpp:27-34). So silicon shows the same 1000 / 1005
/// alternation, and so does the C3's `c3-blink`; the S3's blinks are a steady 1000. A trace of the
/// fixture at 2017 ms shows it: the compare with 2000 at 0x42003676, then `li a0,5` and the tail
/// call of `vTaskDelay` at 0x42003688..0x42003690, then five idle ticks before the LED write.
///
/// The model of the test: each `loop()` begins when its previous `delay(500)` pair ends, 1000 ticks
/// after the previous `led=on` (each delay starts in the tick of its `printf`, `c6_blink_pin_events`),
/// and yields 5 ticks first when that beginning is more than 2000 past the last yield. The first
/// `loop()` begins inside a tick, right after `setup()`, so its delays end 999 ms later; the periods
/// are counted from the second `led=on` (1016 ms, before any yield could fall due).
#[test]
fn c6_blink_periods_include_the_cores_yield() {
    let mut e = Emu::boot_c6("c6-blink");
    let r = e.run_c6(13_000_000);                                          // the 12th `led=on` comes at about 11.1 s
    let ons: Vec<u64> = r.usb.lines().filter_map(|l| l.trim_end().strip_prefix("t=")?.strip_suffix(" led=on")?.parse().ok()).collect();
    assert!(ons.len() >= 12, "{}", r.usb);
    assert!(ons[1] <= 2000, "the second loop() began before the first yield could fall due: {ons:?}");
    let mut last_yield = 0;
    for k in 2..12 {
        let begin = ons[k - 1] + 1000;
        let yields = begin - last_yield > 2000;
        if yields { last_yield = begin; }
        assert_eq!(ons[k] - ons[k - 1], if yields { 1005 } else { 1000 }, "period {k}: {ons:?}");
    }
}

/// As J2 / J9: the next pin change hands control back to the host within one scheduling round
/// (`C6_YIELD_CYCLES`).
#[test]
fn c6_slice_yield() {
    let mut e = Emu::boot_c6_with("c6-blink", |e| assert_eq!(unsafe { esp32sim_pin_watch(e, 1 << 15, 0) }, 0));
    e.run_c6(1_000_000);
    let start = e.cycles();
    assert_eq!(e.run((1_000_000 * C6_MHZ) as u32), 0);              // asked for a full second ...
    let ran = e.cycles() - start;
    let ev = e.pin_events();
    assert!(!ev.is_empty(), "no pin event");
    assert!(ran < 600_000 * C6_MHZ, "ran {} us", ran / C6_MHZ);        // ... but the next edge (<= 500 ms) ended the slice
    let last = ev.last().unwrap().0;
    assert!(e.cycles() - last <= C6_YIELD_CYCLES, "yielded {} cycles after the event", e.cycles() - last);
}

/// The C6's pin state words have the S3 / C3 layout. `c6-pins`: D0 (GPIO0) INPUT_PULLUP, D1
/// (GPIO1) INPUT_PULLDOWN, D2 (GPIO2) OUTPUT high, D3 (GPIO21) OUTPUT_OPEN_DRAIN low, D4 (GPIO22)
/// INPUT. Arduino's pinMode passes `mode & (INPUT | OUTPUT)` to gpio_config, so the outputs keep
/// their input enabled (esp32-hal-gpio.c of the 3.3.12 core).
#[test]
fn c6_pin_state_bits() {
    let mut e = Emu::boot_c6("c6-pins");
    let r = e.run_c6_until("Ready", 1_500_000);
    assert!(r.usb.contains("Ready"), "{}", r.usb);
    let state = |pin| unsafe { esp32sim_pin_state(e.0, pin) };
    assert_eq!(state(0), PLAIN_GPIO | PULL_UP | INPUT_ENABLE, "GPIO0 {:#x}", state(0));
    assert_eq!(state(1), PLAIN_GPIO | PULL_DOWN | INPUT_ENABLE, "GPIO1 {:#x}", state(1));
    assert_eq!(state(2), PLAIN_GPIO | OUT | ENABLE | INPUT_ENABLE, "GPIO2 {:#x}", state(2));
    assert_eq!(state(21), PLAIN_GPIO | ENABLE | OPEN_DRAIN | INPUT_ENABLE, "GPIO21 {:#x}", state(21));
    assert_eq!(state(22), PLAIN_GPIO | INPUT_ENABLE, "GPIO22 {:#x}", state(22));
    // the every-pin watch saw D2 driven high
    assert!(r.ev.iter().any(|x| x.1 == 2 && x.2 == state(2)), "{:?}", r.ev);
    // GPIO0..30 (SOC_GPIO_PIN_COUNT 31, soc_caps.h:191)
    assert_eq!(state(31), 0);
    assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, 30, 1) }, 0);
    assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, 31, 1) }, 1);
}

/// `c6-pins` counts interrupts: RISING on D4 (GPIO22), FALLING on D5 (GPIO23), CHANGE on D8
/// (GPIO19), and prints its first reading of D4 before anything else. The circuit drives all
/// three from power-on (an undriven pad would read high here); a chip reset keeps those levels.
#[test]
fn c6_gpio_input_and_interrupt() {
    let mut e = Emu::boot_c6_with("c6-pins", |e| unsafe {
        assert_eq!(esp32sim_gpio_set_input(e, 22, 0), 0);
        assert_eq!(esp32sim_gpio_set_input(e, 23, 1), 0);
        assert_eq!(esp32sim_gpio_set_input(e, 19, 1), 0);
    });
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(20_000).usb;
    assert!(text.contains("boot d4=0\n"), "{text}");
    assert_eq!(last_line(&text, "in "), "in d4=0 d5=1 d8=1 r=0 f=0 c=0", "{text}");
    let mut drive = |pin: u32, level: u32, want: &str| {
        assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, pin, level) }, 0);
        let text = e.run_c6(20_000).usb;
        assert_eq!(last_line(&text, "in "), want, "GPIO{pin} <- {level}: {text}");
    };
    drive(22, 1, "in d4=1 d5=1 d8=1 r=1 f=0 c=0");
    drive(22, 0, "in d4=0 d5=1 d8=1 r=1 f=0 c=0");                      // RISING only
    drive(23, 0, "in d4=0 d5=0 d8=1 r=1 f=1 c=0");
    drive(23, 1, "in d4=0 d5=1 d8=1 r=1 f=1 c=0");                      // FALLING only
    drive(19, 0, "in d4=0 d5=1 d8=0 r=1 f=1 c=1");
    drive(19, 1, "in d4=0 d5=1 d8=1 r=1 f=1 c=2");                      // CHANGE: both
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(20_000).usb;
    assert!(text.contains("boot d4=0\n"), "D4 still held low after the reset: {text}");
    assert_eq!(last_line(&text, "in "), "in d4=0 d5=1 d8=1 r=0 f=0 c=0", "{text}");
}

/// `c6-serial1`: Serial0 is UART0 on its own pads (U0TXD GPIO16, U0RXD GPIO17: ESP-IDF 5.5
/// soc/esp32c6/include/soc/uart_pins.h:15-16) at 115200, Serial1 UART1 at 9600 on matrix pads RX
/// GPIO1 / TX GPIO2 (U1TXD_OUT / U1RXD_IN 9: gpio_sig_map.h:22-23), and `Serial` USB-Serial/JTAG.
/// The C6 has SIG_IN_SEL at bit 7 and the pad in bits 0..5 (gpio_reg.h:2459-2476).
#[test]
fn c6_uart_pins_and_baud() {
    let mut e = Emu::boot_c6("c6-serial1");
    let r = e.run_c6_until("Ready", 1_500_000);
    assert!(r.usb.contains("Ready"), "{}", r.usb);
    let r = e.run_c6(300_000);
    assert!(r.uart0.contains("zero 0\n") && r.uart0.contains("zero 2\n") && !r.uart0.contains("one"), "{}", r.uart0);
    assert!(r.uart1.contains("one 0\n") && r.uart1.contains("one 2\n") && !r.uart1.contains("zero"), "{}", r.uart1);
    assert_eq!(uart_pins(&e, 0), (16, 17));
    assert_eq!(uart_pins(&e, 1), (2, 1));
    assert_eq!(uart_pins(&e, 2), (255, 255));                              // two HP UARTs (soc_caps.h:511)
    assert_eq!(signal_of(&e, 2), 9);                                       // U1TXD_OUT on the matrix
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 9) }, 1);                // U1RXD_IN reads GPIO1
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 6) }, 255);              // U0RXD on its IO_MUX pad
    // The core clocks the C6's HP UARTs from the 40 MHz crystal (UART_SCLK_XTAL, esp32-hal-uart.c:1452;
    // PCR_UARTn_SCLK_SEL 3, hal/esp32c6/include/hal/uart_ll.h:360-361), which upstream's `Uart::baud`
    // takes as 40 MHz (its 20 MHz argument is RC_FAST, SCLK_SEL 2, which the core never picks), so
    // the baud is exact: `uart_ll_set_baudrate` (uart_ll.h:422-434) sets sclk_div = ceil(40e6 /
    // (4095 * baud)) and clk_div = (40e6 << 4) / (baud * sclk_div): 115200 -> 1 and 5555 (40e6 * 16 /
    // 5555 = 115211), 9600 -> 2 and 33333 (40e6 * 16 / 66666 = 9600).
    for (port, want) in [(0, 115_211), (1, 9_600)] {
        assert_eq!(unsafe { esp32sim_uart_baud(e.0, port) }, want, "port {port}");
    }
    assert_eq!(unsafe { (esp32sim_uart_baud(e.0, 2), esp32sim_uart_baud(e.0, 3)) }, (0, 0));
    unsafe {
        assert_eq!(esp32sim_uart_in(e.0, 0, b"hi\n".as_ptr(), 3), 3);
        assert_eq!(esp32sim_uart_in(e.0, 1, b"yo\n".as_ptr(), 3), 3);
        assert_eq!(esp32sim_uart_in(e.0, 3, b"usb\n".as_ptr(), 4), 4);
        assert_eq!(esp32sim_uart_in(e.0, 2, b"x".as_ptr(), 1), 0);
    }
    let r = e.run_c6(50_000);
    assert!(r.usb.contains("rx0=hi\n") && r.usb.contains("rx1=yo\n") && r.usb.contains("usb=usb\n"), "{}", r.usb);
}

/// The C6's ADC1 CH0..6 are GPIO0..6 (ESP-IDF 5.5 soc/esp32c6/include/soc/adc_channel.h:10-28).
/// Jumperly patch J50 (was J5's straight line): at the core's 12 dB each reads the code of a typical
/// C6, the one it reads outside Jumperly mode: ESP-IDF 5.5.5's curve fitting of calibration version 2
/// (block revision v0.3) at zero eFuse differences, whose 12 dB curve reaches 4015 mV, so 3.3 V
/// reads 3362, not full scale.
#[test]
fn c6_adc_reads_like_a_typical_chip() {
    let mut e = Emu::boot_c6("c6-adc");
    let mv = [0u32, 3300, 1550, 1000, 2000, 3100, 500];
    for (gpio, &v) in mv.iter().enumerate() { assert_eq!(unsafe { esp32sim_adc_set(e.0, gpio as u32, v) }, 0, "GPIO{gpio}"); }
    assert_eq!(unsafe { esp32sim_adc_set(e.0, 7, 1000) }, 1, "GPIO7 is no ADC pad");
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(100_000).usb;
    let want: Vec<String> = mv.iter().map(|&v| chip_code(v, esp_periph::sar_adc::Calibration::C6).to_string()).collect();
    assert_eq!(want.join(","), "0,3362,1576,1016,2034,3159,508", "without Jumperly mode");
    assert_eq!(last_line(&text, "a="), format!("a={}", want.join(",")), "{text}");
}

/// `c6-pwm`: analogWrite(D8 = GPIO19, 64) at the core's 1 kHz / 8 bits, ledcWrite(D9 = GPIO20, 256)
/// at 5 kHz / 10 bits, ledcWriteTone(D10 = GPIO18, 440). The C6's LEDC outputs are matrix signals
/// 0..5 (LEDC_LS_SIG_OUT0..5_IDX, gpio_sig_map.h:10-15).
///
/// The values are the exact ones the core programs. Its LEDC clock on the C6 is the 40 MHz crystal
/// (LEDC_DEFAULT_CLK = LEDC_USE_XTAL_CLK with SOC_LEDC_SUPPORT_XTAL_CLOCK: esp32-hal-ledc.c:44-45 of
/// the 3.3.12 core, include/soc/soc_caps.h:288; XTAL_CLK_FREQ, include/soc/soc.h:145). A timer
/// divides it by LEDC_CLK_DIV_TIMERn, 8 of its bits fractional (register/soc/ledc_reg.h:715-723,
/// LEDC_LL_FRACTIONAL_BITS, hal/esp32c6/include/hal/ledc_ll.h:31), and counts 2^resolution steps.
/// analogWrite's 1 kHz / 8 bits (esp32-hal-ledc.c:825-826) need 40e6 / 256e3 = 156.25 = 40000 / 256
/// and 5 kHz / 10 bits 7.8125 = 2000 / 256: exact. The tone is 440 Hz at 10 bits
/// (esp32-hal-ledc.c:435-436), 40e6 / (440 * 1024) = 88.778 = 22727.27 / 256, so the divider can
/// only be 22727 or 22728 / 256: 440.0053 or 439.9859 Hz, nothing nearer. Its duty is
/// `ledcWrite(pin, 0x1FF)` (esp32-hal-ledc.c:447) of 1024 steps, below the full-on fixup
/// (:344-348): exactly 511 / 1024.
#[test]
fn c6_pwm_tap() {
    const XTAL_HZ: f64 = 40_000_000.0;
    // the tap's frequency: clock * 256 / divider / steps (`Ledc::tap_wave`)
    let freq = |divider: f64, steps: f64| XTAL_HZ * 256.0 / divider / steps;
    let mut e = Emu::boot_c6("c6-pwm");
    let r = e.run_c6_until("Ready", 1_500_000);
    assert!(r.usb.contains("Ready"), "{}", r.usb);
    e.run_c6(20_000);
    let ev = pwm_events(&mut e);
    assert!(!ev.is_empty() && ev.iter().all(|x| x.1 <= 5), "{ev:?}");
    for pin in [19, 20, 18] { assert!(signal_of(&e, pin) <= 5, "GPIO{pin} on signal {}", signal_of(&e, pin)); }
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 19);
    assert!(en && f == freq(40_000.0, 256.0) && f == 1000.0 && d == 64.0 / 256.0, "GPIO19: {en} {f} {d}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 20);
    assert!(en && f == freq(2_000.0, 1024.0) && f == 5000.0 && d == 256.0 / 1024.0, "GPIO20: {en} {f} {d}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 18);
    let tone = [freq(22_727.0, 1024.0), freq(22_728.0, 1024.0)];
    assert!(en && tone.contains(&f) && d == 511.0 / 1024.0, "GPIO18: {en} {f} {d}, a divider of 22727 or 22728 gives {tone:?}");
    assert_eq!(signal_of(&e, 15), 0x100, "an untouched pad reports the plain GPIO");
}

/// A host reset keeps what the host set: Jumperly mode (raw console bytes), the pin watch mask,
/// the circuit's inputs, the ADC's pad voltages (J50: read with the same codes) and the PWM tap;
/// the log has the reset.
#[test]
fn c6_reset_keeps_host_state() {
    take_native_log();
    let driven = |s: u32| s & (OUT | ENABLE) == OUT | ENABLE;
    // inputs and the watch: D4 held low, only D2 (GPIO2, driven high by the sketch) watched
    let mut e = Emu::boot_c6_with("c6-pins", |e| unsafe {
        assert_eq!(esp32sim_gpio_set_input(e, 22, 0), 0);
        assert_eq!(esp32sim_pin_watch(e, 1 << 2, 0), 0);
    });
    let r = e.run_c6_until("Ready", 1_500_000);
    assert!(r.usb.contains("boot d4=0\n"), "{}", r.usb);
    assert!(r.ev.iter().all(|x| x.1 == 2) && r.ev.iter().any(|x| driven(x.2)), "{:?}", r.ev);
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let log = take_native_log();
    assert!(log.iter().any(|l| l.contains("chip reset")), "{log:?}");
    let r = e.run_c6_until("Ready", 1_500_000);
    // Jumperly mode: the second boot's `Serial` still arrives as raw bytes on console port 3 (without
    // `Console::raw` it would go nowhere the host reads: Jumperly mode dropped the JSON outbox)
    assert!(r.usb.contains("ESP-ROM:esp32c6") && r.usb.contains("Ready"), "the raw console after the reset: {:?}", r.usb);
    assert!(r.usb.contains("boot d4=0\n"), "{}", r.usb);
    assert!(!r.ev.is_empty() && r.ev.iter().all(|x| x.1 == 2), "the watch mask: {:?}", r.ev);
    let released = r.ev.iter().position(|x| x.2 & ENABLE == 0).expect("GPIO2 released by the reset");
    assert!(r.ev[released..].iter().any(|x| driven(x.2)), "GPIO2 not driven again: {:?}", r.ev);

    // the ADC (J50): 1550 mV reads the typical C6's 1576 before and after
    let mut e = Emu::boot_c6("c6-adc");
    assert_eq!(unsafe { esp32sim_adc_set(e.0, 2, 1550) }, 0);
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(100_000).usb;
    assert_eq!(last_line(&text, "a=").split(',').nth(2), Some("1576"), "{text}");
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(100_000).usb;
    assert_eq!(last_line(&text, "a=").split(',').nth(2), Some("1576"), "after the reset: {text}");

    // the PWM tap: the reset turns the running channels off at once, the sketch turns them on again
    let mut e = Emu::boot_c6("c6-pwm");
    e.run_c6_until("Ready", 1_500_000);
    e.run_c6(20_000);
    assert_eq!(pwm_events(&mut e).iter().filter(|x| x.2).map(|x| x.1).collect::<std::collections::BTreeSet<_>>().len(), 3);
    let at = e.cycles();
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    e.run_c6_until("Ready", 1_500_000);
    e.run_c6(20_000);
    let ev = pwm_events(&mut e);
    let first_on = ev.iter().position(|x| x.2).unwrap_or_else(|| panic!("no PWM after the reset: {ev:?}"));
    assert_eq!(ev[..first_on].iter().filter(|x| !x.2 && x.0 == at).count(), 3, "off at the reset (cycle {at}): {ev:?}");
    let (en, f, d) = pwm_on_pin(&mut e, &ev, 19);
    assert!(en && (f - 1000.0).abs() < 1.0 && (d - 0.25).abs() < 1e-6, "GPIO19: {en} {f} {d}");
}

/// A host reset keeps a level the host drives high. `c6-sleep` reads D0 (GPIO0) with
/// INPUT_PULLDOWN, so a pad nothing drives reads low (`sleep light`, `c6_sleep_note`); the host
/// holds it high, so the sketch takes the deep-sleep branch and stops there (sleep is not
/// modelled). The host's reset reboots it, and the second boot reads D0 high again: the drive came
/// through the reset (upstream's `Gpio::restore_external` in `reboot`), not from a fresh pad.
#[test]
fn c6_reset_keeps_a_high_host_input() {
    let mut e = Emu::boot_c6_with("c6-sleep", |e| assert_eq!(unsafe { esp32sim_gpio_set_input(e, 0, 1) }, 0));
    let text = e.run_c6_until("sleep deep", 1_500_000).usb.replace("\r\n", "\n");
    assert!(text.contains("Ready\nsleep deep\n"), "{text}");
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(300_000).usb;
    let text = text.replace("\r\n", "\n");
    assert!(text.contains("Ready\nsleep deep\n") && !text.contains("sleep light"), "D0 still held high after the reset: {text}");
}

/// The host's reset is the board's RESET button, EN (CHIP_PU) pulled low: a power-on reset whatever
/// the guest's last reset was (`JumperlyChip::reset` of `wasm/src/chips/c6.rs` has the sources).
/// `c6-storage` restarts itself three times with `ESP.restart()`, each a software CPU reset (cause
/// 0xc on the host log, `rst:0xc (SW_CPU)` and `Saved PC` from the ROM), and prints `done` in its
/// fourth boot. After the host's reset the log has cause 0x1 and the ROM prints `rst:0x1 (POWERON)`
/// without `Saved PC`: it reads LP_CLKRST_RESET_CAUSE, as IDF's `esp_reset_reason()` does through
/// the same ROM function, which maps 0x01 to ESP_RST_POWERON (1). Before the fix the host's reset
/// took the guest's 0xc again, and the sketch would have read ESP_RST_SW (3). The flash is on the
/// board, so the fifth boot counts on from the fourth.
#[test]
fn c6_host_reset_is_a_power_on_reset() {
    take_native_log();
    let resets = |log: &[String]| {
        log.iter().filter(|l| l.starts_with("[emu] chip reset at t=")).cloned().collect::<Vec<_>>()
    };
    let mut e = Emu::boot_c6("c6-storage");
    let text = e.run_c6_until("done", 3_000_000).usb.replace("\r\n", "\n");
    assert!(text.contains("boot=4 prefs=3 eeprom=3 spiffs=3\ndone\n"), "{text}");
    let restarts = (text.matches("rst:0xc (SW_CPU),").count(), text.matches("Saved PC:").count());
    assert_eq!(restarts, (3, 3), "{text}");
    let log = resets(&take_native_log());
    assert_eq!(log.len(), 3, "{log:?}");
    assert!(log.iter().all(|l| l.ends_with(": cause 0xc (RTC_SW_CPU_RESET)")), "{log:?}");
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let log = take_native_log();
    assert!(log.len() == 1 && resets(&log).len() == 1, "{log:?}");
    assert!(log[0].ends_with(": cause 0x1 (POWERON)"), "{log:?}");
    let text = e.run_c6_until("done", 3_000_000).usb.replace("\r\n", "\n");
    assert!(text.contains("rst:0x1 (POWERON),"), "{text}");
    assert!(!text.contains("rst:0xc") && !text.contains("Saved PC"), "{text}");
    assert!(text.contains("boot=5 prefs=4 eeprom=4 spiffs=4\ndone\n"), "{text}");
    assert!(resets(&take_native_log()).is_empty(), "the fifth boot does not restart");
}

/// `esp32sim_gpio_set_input(pin, 2)`, a floating net, reads as level 0 on the C6 (docs/wasm.md).
/// `c6-pins`' D4 (GPIO22) and D5 (GPIO23) are INPUTs without a pull, which read high while nothing
/// drives them (upstream's pad: floating keeps HIGH, esp-periph gpio.rs `Gpio::resolve`), so the low
/// level is the export's. Floating them is a falling edge (D5's FALLING interrupt counts it), and
/// D4 driven high and floated again reads low again.
#[test]
fn c6_floating_input_reads_low() {
    let mut e = Emu::boot_c6("c6-pins");
    let mut text = e.run_c6_until("Ready", 1_500_000).usb;
    text += &e.run_c6(20_000).usb;
    assert!(text.contains("boot d4=1\n"), "nothing drives D4: {text}");
    assert_eq!(last_line(&text, "in "), "in d4=1 d5=1 d8=1 r=0 f=0 c=0", "{text}");
    let mut drive = |pin: u32, level: u32, want: &str| {
        assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, pin, level) }, 0);
        let text = e.run_c6(20_000).usb;
        assert_eq!(last_line(&text, "in "), want, "GPIO{pin} <- {level}: {text}");
    };
    drive(22, 2, "in d4=0 d5=1 d8=1 r=0 f=0 c=0");
    drive(23, 2, "in d4=0 d5=0 d8=1 r=0 f=1 c=0");
    drive(22, 1, "in d4=1 d5=0 d8=1 r=1 f=1 c=0");
    drive(22, 2, "in d4=0 d5=0 d8=1 r=1 f=1 c=0");
}

// ------------------------------------------------------------------ Jumperly patch J37, part 2: buses, network, sensor, notes

/// The host log lines of the C6's emulator notes (`JumperlyChip::take_notes`, logged by
/// `esp32sim_run`); later tasks match on them, so they are written out here once more.
const LIGHT_SLEEP_NOTE: &str = "[emu] light sleep: not modelled, the sketch stops in esp_light_sleep_start()";
const C6_TWAI_NOTE: &str = "[emu] twai: the ESP32-C6 TWAI controller is not modelled: no frame is sent or received";

/// A host log line of any of the notes (Jumperly patch J39: the LP UART's too; J40: the Bluetooth
/// controller's). A sketch that neither sleeps, touches TWAI, uses `Serial2` nor starts the image's
/// own Bluetooth controller must not get one: a false warning is a bug the user sees
/// (Wi-Fi power management, a peripheral's driver writing near the PMU or the TWAI blocks, the boot's
/// write of LP_UART_CLK_CONF).
fn is_c6_note(line: &str) -> bool { ["[emu] light sleep", "[emu] deep sleep", "[emu] twai", "[emu] lp-uart", "[emu] bluetooth"].iter().any(|p| line.starts_with(p)) }

impl Emu {
    /// `boot_c6_with` outside Jumperly mode (the page's plain ABI): the console goes to the JSON
    /// outbox (`outbox_usb`), the host hooks stay off.
    fn boot_c6_plain(app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        let board = "esp32c6";
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null());
        let emu = Emu(e);
        let (rom, flash) = (read("rom/esp32c6_rev0_rom.elf"), merged_c3(app));
        // SAFETY: `e` is live and exclusively ours; the buffers are readable for each call.
        unsafe {
            assert_eq!(esp32sim_load(e, 0, rom.as_ptr(), rom.len()), 0);
            assert_eq!(esp32sim_load(e, 5, flash.as_ptr(), flash.len()), 0);
        }
        setup(e);
        // SAFETY: as above.
        unsafe { assert_eq!(esp32sim_boot(e, 0), 0) };
        emu
    }
    /// Outside Jumperly mode: run `us` more microseconds at the C6 clock and return the text of the
    /// outbox's `serial` messages from USB-Serial/JTAG (`{"t":"serial","src":"usb","data":"..."}`,
    /// esp-soc machine.rs, escaped by `web::json_escape`).
    fn outbox_usb(&mut self, us: u64) -> String { self.outbox_ports(us).usb }
    /// `outbox_usb` for the three console ports the outbox names: `usb`, `uart0` and `uart1`.
    fn outbox_ports(&mut self, us: u64) -> C6Run {
        let end = self.cycles() + us * C6_MHZ;
        let mut r = C6Run { ev: Vec::new(), usb: String::new(), uart0: String::new(), uart1: String::new() };
        while self.cycles() < end {
            let left = (end - self.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(self.run(left), 0);
            // SAFETY: `self.0` is live and exclusively ours; each payload is copied before the next call.
            let n = unsafe { esp32sim_out_take(self.0) };
            for i in 0..n {
                // SAFETY: as above; `i` came from this drain.
                let msg = unsafe {
                    if esp32sim_out_kind(self.0, i) != 1 { continue; }
                    String::from_utf8_lossy(std::slice::from_raw_parts(esp32sim_out_ptr(self.0, i), esp32sim_out_len(self.0, i))).into_owned()
                };
                let Some(rest) = msg.strip_prefix("{\"t\":\"serial\",\"src\":\"") else { continue };
                let (text, data) = match rest.split_once("\",\"data\":\"") {
                    Some(("usb", data)) => (&mut r.usb, data),
                    Some(("uart0", data)) => (&mut r.uart0, data),
                    Some(("uart1", data)) => (&mut r.uart1, data),
                    _ => continue,
                };
                let mut chars = data.chars();
                while let Some(c) = chars.next() {
                    match c {
                        '"' => break,
                        '\\' => match chars.next() {
                            Some('n') => text.push('\n'),
                            Some('r') => text.push('\r'),
                            Some('u') => { let hex: String = chars.by_ref().take(4).collect(); text.extend(u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32)); }
                            Some(c) => text.push(c),
                            None => break,
                        },
                        c => text.push(c),
                    }
                }
            }
        }
        r
    }
}

/// Serve the bus bridges after every 100 ms slice until USB-Serial/JTAG shows `until` or 3 s of
/// device time pass (J31's contract): a slice that ended with a transaction waiting reports it in
/// `esp32sim_bus_pending` and ended early, at it; `esp32sim_bus_service` runs exactly what was
/// pending. Returns the text and how many transactions waited.
fn c6_run_with_bus_service(e: &mut Emu, until: &str) -> (String, u32) {
    let end = e.cycles() + 3_000_000 * C6_MHZ;
    let (mut text, mut waited) = (String::new(), 0);
    while e.cycles() < end && !text.contains(until) {
        let start = e.cycles();
        assert_eq!(e.run((100_000 * C6_MHZ) as u32), 0);
        let pending = unsafe { esp32sim_bus_pending(e.0) };
        if pending == 1 { assert!(e.cycles() - start < 100_000 * C6_MHZ, "the slice ran on past a waiting transaction"); }
        assert_eq!(unsafe { esp32sim_bus_service(e.0) }, pending);
        assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
        waited += pending;
        text += &e.uart(3);
    }
    (text, waited)
}

/// `c6-i2c`: Wire on the XIAO's SDA D4 = GPIO22 / SCL D5 = GPIO23 through the host bridge (J6, J31):
/// each transaction waits for the host, `esp32sim_bus_service` hands its address and data to
/// `host_i2c`, and the sketch reads the host's answer. A 256-byte register memory answers at 0x50;
/// every other address NACKs. I2CEXT0 SCL / SDA are matrix signals 45 / 46 (ESP-IDF 5.5
/// soc/esp32c6/include/soc/gpio_sig_map.h:79-82).
#[test]
fn c6_i2c_host_bridge() {
    use std::{cell::RefCell, rc::Rc};
    let mem = Rc::new(RefCell::new(([0u8; 256], 0usize, false, Vec::new())));   // (registers, pointer, expect register, ops)
    let m = mem.clone();
    set_native_bus_host(move |_bus, op, arg| {
        let mut s = m.borrow_mut();
        s.3.push((op, arg));
        match op {
            0 => { if arg >> 1 != 0x50 { return 0; } s.2 = arg & 1 == 0; 1 }
            1 => { if s.2 { s.1 = arg as usize; s.2 = false; } else { let p = s.1; s.0[p & 255] = arg as u8; s.1 += 1; } 1 }
            2 => { let p = s.1; s.1 += 1; u32::from(s.0[p & 255]) }
            _ => 0,
        }
    }, |_host, _tx, _rx| {});
    take_native_log();
    let mut e = Emu::boot_c6("c6-i2c");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 1, 0) }, 0);
    assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
    let (text, waited) = c6_run_with_bus_service(&mut e, "rd=");
    assert!(text.contains("found 0x50\n"), "{text}");
    assert_eq!(text.matches("found").count(), 1, "{text}");
    assert!(text.contains("rd=66\n"), "{text}");                              // 0x42
    assert!(waited >= 0x78 - 0x08, "{waited} transactions waited");             // the scan alone
    let ops = &mem.borrow().3;
    let write = [(0, 0x50 << 1), (1, 0x00), (1, 0x42), (3, 0)];
    assert!(ops.windows(4).any(|w| w == write), "the register write reached the host: {ops:?}");
    assert_eq!(unsafe { (esp32sim_gpio_in_pin(e.0, 46), esp32sim_gpio_in_pin(e.0, 45)) }, (22, 23));
    assert_eq!((signal_of(&e, 22), signal_of(&e, 23)), (46, 45));
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note: {log:?}");
}

/// `c6-spi`: `SPI.transfer` on the XIAO's SCK D8 = GPIO19 / MISO D9 = GPIO20 / MOSI D10 = GPIO18
/// waits for the host and gets its bytes (J7, J31): the host answers each byte inverted. The pads
/// are no FSPI IO_MUX pads, so the matrix routes FSPICLK 63, FSPIQ 64, FSPID 65 (gpio_sig_map.h:115-120).
#[test]
fn c6_spi_host_bridge() {
    use std::{cell::RefCell, rc::Rc};
    let seen = Rc::new(RefCell::new(Vec::new()));
    let s = seen.clone();
    set_native_bus_host(|_, _, _| 0, move |host, tx, rx| {
        assert_eq!(host, 2);
        s.borrow_mut().push(tx.to_vec());
        for (r, t) in rx.iter_mut().zip(tx) { *r = !t; }
    });
    take_native_log();
    let mut e = Emu::boot_c6("c6-spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    let (text, waited) = c6_run_with_bus_service(&mut e, "spi=");
    assert!(text.contains("spi=5a edcb\n"), "{text}");
    assert!(waited >= 2, "{waited} transfers waited");
    let seen = seen.borrow();
    assert!(seen.windows(2).any(|w| w[0] == [0xa5] && w[1] == [0x12, 0x34]), "{seen:?}");
    assert_eq!((signal_of(&e, 19), signal_of(&e, 18)), (63, 65));
    assert_eq!(unsafe { esp32sim_gpio_in_pin(e.0, 64) }, 20);
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note: {log:?}");
}

/// Run in 100 ms slices until a transaction waits for the host (`esp32sim_bus_pending`), at most 3 s.
fn c6_run_until_pending(e: &mut Emu) {
    let end = e.cycles() + 3_000_000 * C6_MHZ;
    while unsafe { esp32sim_bus_pending(e.0) } == 0 {
        assert!(e.cycles() < end, "nothing waited for the host");
        assert_eq!(e.run((100_000 * C6_MHZ) as u32), 0);
    }
}

/// Turning a bridge off finishes what waits for the host without it (J6 / J7, docs/wasm.md): the
/// host never sees it, `esp32sim_bus_pending` reads 0 at once, and the guest goes on. `c6-i2c`
/// against a host that would ACK every address: the scan's first transaction waits, the I2C bridge
/// goes off, and it NACKs (no device is attached), as the rest of the scan does without the host;
/// the read of 0x50 gets no byte (`Wire.read()` returns -1). `c6-spi` against the inverting host:
/// the first transfer (0xA5) is served, the SPI bridge goes off while the second (0x1234) waits,
/// and that one reads 0xFF; the next ones read 0xFF from the bare board.
#[test]
fn c6_bridge_off_finishes_the_waiting_transaction() {
    use std::{cell::RefCell, rc::Rc};
    let (i2c_ops, spi_tx) = (Rc::new(RefCell::new(Vec::new())), Rc::new(RefCell::new(Vec::new())));
    let (ops, seen) = (i2c_ops.clone(), spi_tx.clone());
    set_native_bus_host(move |_bus, op, arg| { ops.borrow_mut().push((op, arg)); 1 }, move |_host, tx, rx| {
        seen.borrow_mut().push(tx.to_vec());
        for (r, t) in rx.iter_mut().zip(tx) { *r = !t; }
    });

    let mut e = Emu::boot_c6("c6-i2c");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 1, 0) }, 0);
    c6_run_until_pending(&mut e);
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 0) }, 0);
    assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0, "nothing waits once the bridge is off");
    let mut text = e.uart(3);
    let end = e.cycles() + 3_000_000 * C6_MHZ;
    while e.cycles() < end && !text.contains("rd=") {
        text += &e.run_c6(10_000).usb;
        assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
    }
    assert!(text.contains("Ready") && text.contains("rd=-1\n") && !text.contains("found"), "every address NACKs: {text}");
    assert!(i2c_ops.borrow().is_empty(), "the host saw a transaction: {:?}", i2c_ops.borrow());
    drop(e);

    let mut e = Emu::boot_c6("c6-spi");
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 1) }, 0);
    c6_run_until_pending(&mut e);
    assert_eq!(unsafe { esp32sim_bus_service(e.0) }, 1);
    assert_eq!(*spi_tx.borrow(), [vec![0xa5]], "the sketch's first transfer");
    c6_run_until_pending(&mut e);                                         // transfer16(0x1234) waits
    assert_eq!(unsafe { esp32sim_bus_host(e.0, 0, 0) }, 0);
    assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0, "nothing waits once the bridge is off");
    let text = e.run_c6(250_000).usb;
    let lines: Vec<&str> = text.lines().filter(|l| l.starts_with("spi=")).collect();
    assert!(lines.len() >= 2 && lines[0] == "spi=5a ffff" && lines[1..].iter().all(|&l| l == "spi=ff ffff"), "{text}");
    assert_eq!(spi_tx.borrow().len(), 1, "the host saw only the first transfer: {:?}", spi_tx.borrow());
}

/// The bridges survive a host reset (J6 / J7: `reboot` keeps `I2c::defer` from the bus's
/// `i2c_host`, and the bus keeps `spi_host`): the second boot's transactions still wait for the host
/// and reach it, so the scan finds 0x50 and the register reads back 0x42 again (`c6-i2c`), and
/// `SPI.transfer` reads the inverted bytes again (`c6-spi`).
#[test]
fn c6_bridges_survive_a_host_reset() {
    use std::{cell::RefCell, rc::Rc};
    let mem = Rc::new(RefCell::new(([0u8; 256], 0usize, false, 0usize, 0usize)));   // (registers, pointer, expect register, I2C ops, SPI transfers)
    let (m, n) = (mem.clone(), mem.clone());
    set_native_bus_host(move |_bus, op, arg| {
        let mut s = m.borrow_mut();
        s.3 += 1;
        match op {
            0 => { if arg >> 1 != 0x50 { return 0; } s.2 = arg & 1 == 0; 1 }
            1 => { if s.2 { s.1 = arg as usize; s.2 = false; } else { let p = s.1; s.0[p & 255] = arg as u8; s.1 += 1; } 1 }
            2 => { let p = s.1; s.1 += 1; u32::from(s.0[p & 255]) }
            _ => 0,
        }
    }, move |_host, tx, rx| {
        n.borrow_mut().4 += 1;
        for (r, t) in rx.iter_mut().zip(tx) { *r = !t; }
    });
    for (app, i2c, spi, until, want) in [("c6-i2c", 1, 0, "rd=", "rd=66\n"), ("c6-spi", 0, 1, "spi=", "spi=5a edcb\n")] {
        let mut e = Emu::boot_c6(app);
        assert_eq!(unsafe { esp32sim_bus_host(e.0, i2c, spi) }, 0);
        let (text, waited) = c6_run_with_bus_service(&mut e, until);
        assert!(text.contains(want) && waited > 0, "{app}: {text}");
        assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
        let before = (mem.borrow().3, mem.borrow().4);
        let (text, waited) = c6_run_with_bus_service(&mut e, until);
        assert!(text.contains("Ready") && text.contains(want), "{app} after the reset: {text}");
        if i2c == 1 { assert!(text.contains("found 0x50\n") && waited >= 0x78 - 0x08, "{app}: {waited} waited: {text}"); }
        assert!(waited > 0 && (mem.borrow().3, mem.borrow().4) > before, "{app}: the host is reached after the reset");
    }
}

/// A host reset while a transaction waits for the host (`esp32sim_bus_pending` 1) drops it with the
/// guest that started it (`reboot` makes the I2C0 and SPI2 controllers anew; the bridges stay on):
/// `esp32sim_bus_pending` reads 0 at once, and a late `esp32sim_bus_service`, the ABI's only answer
/// to a waiting transaction, runs nothing and calls no host import, so the host's devices see no
/// part of it. The second boot's transactions wait and complete as before: `c6-i2c` reset at the
/// scan's first address, then the whole scan finds 0x50 and the register reads back 0x42;
/// `c6-spi` reset while `SPI.transfer(0xA5)` waits, then the host gets 0xA5 and 0x1234 again and
/// the sketch reads `spi=5a edcb`.
#[test]
fn c6_a_host_reset_drops_the_waiting_transaction() {
    use std::{cell::RefCell, rc::Rc};
    /// The host's devices: a memory at I2C 0x50 and an SPI device that answers each byte inverted.
    struct Host { regs: [u8; 256], ptr: usize, expect_reg: bool, i2c_ops: usize, spi: Vec<Vec<u8>> }
    let host = Host { regs: [0; 256], ptr: 0, expect_reg: false, i2c_ops: 0, spi: Vec::new() };
    let mem = Rc::new(RefCell::new(host));
    let (m, n) = (mem.clone(), mem.clone());
    set_native_bus_host(move |_bus, op, arg| {
        let mut s = m.borrow_mut();
        s.i2c_ops += 1;
        match op {
            0 => {
                if arg >> 1 != 0x50 { return 0; }
                s.expect_reg = arg & 1 == 0;
                1
            }
            1 => {
                if s.expect_reg {
                    s.ptr = arg as usize;
                    s.expect_reg = false;
                } else {
                    let p = s.ptr;
                    s.regs[p & 255] = arg as u8;
                    s.ptr += 1;
                }
                1
            }
            2 => {
                let p = s.ptr;
                s.ptr += 1;
                u32::from(s.regs[p & 255])
            }
            _ => 0,
        }
    }, move |_host, tx, rx| {
        n.borrow_mut().spi.push(tx.to_vec());
        for (r, t) in rx.iter_mut().zip(tx) { *r = !t; }
    });
    let seen = |m: &Rc<RefCell<Host>>| (m.borrow().i2c_ops, m.borrow().spi.len());
    let apps = [("c6-i2c", 1, 0, "rd=", "rd=66\n"), ("c6-spi", 0, 1, "spi=", "spi=5a edcb\n")];
    for (app, i2c, spi, until, want) in apps {
        let mut e = Emu::boot_c6(app);
        assert_eq!(unsafe { esp32sim_bus_host(e.0, i2c, spi) }, 0);
        c6_run_until_pending(&mut e);
        let before = seen(&mem);
        assert_eq!(before, (0, 0), "{app}: the host has seen nothing of the first transaction yet");
        assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
        let pending = unsafe { esp32sim_bus_pending(e.0) };
        assert_eq!(pending, 0, "{app}: the reset dropped the waiting transaction");
        assert_eq!(unsafe { esp32sim_bus_service(e.0) }, 0, "{app}: a late service runs nothing");
        assert_eq!(unsafe { esp32sim_bus_pending(e.0) }, 0);
        assert_eq!(seen(&mem), before, "{app}: and calls no host import");
        let (text, waited) = c6_run_with_bus_service(&mut e, until);
        let done = text.contains("Ready") && text.contains(want) && waited > 0;
        assert!(done, "{app} after the reset: {waited} waited: {text}");
        if i2c == 1 {
            let scanned = text.contains("found 0x50\n") && waited >= 0x78 - 0x08;
            assert!(scanned, "{app}: {waited} waited: {text}");
        }
        if spi == 1 {
            let first = [vec![0xa5], vec![0x12, 0x34]];
            let got = mem.borrow().spi[..2].to_vec();
            assert_eq!(got, first, "{app}: the second boot's transfers from the first");
        }
        mem.borrow_mut().i2c_ops = 0;
        mem.borrow_mut().spi.clear();
    }
}

/// `c6-rgb`: `rgbLedWrite(D0, 10, 20, 30)` and off, 100 ms each: every call is one 24-bit RMT frame
/// on GPIO0 (J2), its bytes in WS2812 order (G, R, B); GPIO0 shows RMT_SIG_OUT0_IDX 71
/// (gpio_sig_map.h:132), and a frame ends the slice.
#[test]
fn c6_rmt_frames() {
    take_native_log();
    let mut e = Emu::boot_c6("c6-rgb");
    let r = e.run_c6_until("Ready", 1_500_000);
    assert!(r.usb.contains("Ready"), "{}", r.usb);
    let mut frames = e.rmt_frames();
    let end = e.cycles() + 450_000 * C6_MHZ;
    while e.cycles() < end {
        let left = (end - e.cycles()) as u32;
        assert_eq!(e.run(left), 0);
        frames.extend(e.rmt_frames());
    }
    assert!(frames.len() >= 4, "{} frames", frames.len());
    assert!(frames.iter().all(|f| f.1 == 0), "{frames:?}");
    let bytes = |f: &(u64, u32, Vec<bool>)| -> Vec<u8> { f.2.chunks(8).map(|b| b.iter().fold(0u8, |a, &x| a << 1 | u8::from(x))).collect() };
    let lit: Vec<_> = frames.iter().filter(|f| f.2.iter().any(|&b| b)).collect();
    assert!(!lit.is_empty() && lit.iter().all(|f| bytes(f) == [20, 10, 30]), "{:?}", frames.iter().map(bytes).collect::<Vec<_>>());
    assert!(frames.iter().any(|f| bytes(f) == [0, 0, 0]), "off");
    assert_eq!(signal_of(&e, 0), 71);
    // the next frame (at most 100 ms away) ends a slice asked for a second, within one scheduling
    // round (`C6_YIELD_CYCLES`; the frame completes in a device tick at a round's end, so the slice
    // ends right there)
    let start = e.cycles();
    assert_eq!(e.run((1_000_000 * C6_MHZ) as u32), 0);
    let ran = e.cycles() - start;
    let next = e.rmt_frames();
    assert!(!next.is_empty() && ran < 150_000 * C6_MHZ, "ran {} us, {} frames", ran / C6_MHZ, next.len());
    assert!(e.cycles() - next.last().unwrap().0 <= C6_YIELD_CYCLES, "yielded {} cycles after the frame", e.cycles() - next.last().unwrap().0);
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note: {log:?}");
}

/// `c6-wifi` and `c6-lan-server` on the C6's station link (J11, J13, J14 on upstream's
/// `StationLink`): the Wi-Fi exports reach it (`esp32sim_net_station` needs it), the station joins
/// with the host's MAC (`esp32sim_set_mac`, eFuse BLK1 MAC_0 / MAC_1 below MAC_EXT: ESP-IDF 5.5
/// soc/esp32c6/register/soc/efuse_reg.h:618-647) at the host's address, a name resolves through the
/// page's relay; then the C6 serves an S3 over the LAN (TCP ping / pong by name and by address, a
/// UDP broadcast), the packets leaving and entering through `esp32sim_lan_take` / `_receive`.
/// Neither run gets a sleep or TWAI note: the Wi-Fi driver's power management is the likeliest
/// source of a false one.
#[test]
fn c6_wifi_station() {
    take_native_log();
    let mut e = Emu::boot_c6_with("c6-wifi", |e| {
        assert_eq!(set_mac(e, [0x44, 0x1b, 0xf6, 0x75, 0xdc, 0xe8]), 0);
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_net_station(e, [10, 0, 2, 17].as_ptr()) }, 0);
        assert_eq!(unsafe { esp32sim_nat_relay(e, 0b111) }, 0);
    });
    let mut host = ScriptedHost::default();
    let mut text = String::new();
    let end = e.cycles() + 30_000_000 * C6_MHZ;
    while e.cycles() < end && !text.contains("server ready") && !text.contains("not connected") {
        text += &e.run_c6(10_000).usb;
        host.serve(&mut e);
    }
    assert!(text.contains("scan: 1 network(s)") && text.contains("Jumperly rssi=-40 ch=6 open"), "{text}");
    assert!(text.contains("wifi: connected to Jumperly ip=10.0.2.17 mac=44:1B:F6:75:DC:E8"), "{text}");
    assert!(text.contains("GET http://httptest.jumperly.internal:8080/hello -> 200 body=hi"), "{text}");
    assert!(text.contains("server ready"), "{text}");
    assert!(host.ops.iter().any(|o| o.0 == 8 && o.4 == b"httptest.jumperly.internal"), "no RESOLVE");
    let raw = e.0;
    let stat = |which| unsafe { esp32sim_wifi_stat(raw, which) };
    assert_eq!((stat(0), stat(1)), (1.0, 1.0), "joined, leased");
    assert!(stat(6) >= 1.0, "the name came from the page");
    assert_eq!(set_mac(e.0, [2; 6]), 1, "after boot");
    drop(e);
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note from the station: {log:?}");

    let (server_ip, client_ip) = ([10, 0, 2, 15], [10, 0, 2, 16]);
    let server = Emu::boot_c6_with("c6-lan-server", |e| lan_setup(e, server_ip, 0xe0, &[client_ip], false));
    let mut boards = [
        Board { e: server, ip: server_ip, inbox: Vec::new(), text: String::new(), host: None, mhz: C6_MHZ, port: 3 },
        lan_board("lan-client", client_ip, 0xe4, &[server_ip], true, 3),
    ];
    run_lan(&mut boards, 250, 25_000_000, |b| b[1].text.contains("done") && b[0].text.contains("udp: hello"));
    let (server, client) = (&boards[0], &boards[1]);
    assert!(server.text.contains("server ip=10.0.2.15 port=7000"), "{}", server.text);
    assert_eq!(client.text.matches("lan: pong from 10.0.2.15").count(), 2, "by name and by address: {}", client.text);
    assert_eq!(server.text.matches("lan: ping from 10.0.2.16").count(), 2, "{}", server.text);
    assert!(server.text.contains("udp: hello from 10.0.2.16"), "the broadcast reached the C6: {}", server.text);
    for b in &boards {
        let stat = |which| unsafe { esp32sim_wifi_stat(b.e.0, which) };
        assert!(stat(7) > 0.0 && stat(8) > 0.0, "LAN packets out {} in {}", stat(7), stat(8));
    }
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note from the LAN server: {log:?}");
}

fn run_c6_us(e: &mut Emu, us: u64) -> String { e.run_c6(us).usb }

/// J30 on the C6: `temperatureRead()` (ESP-IDF 5.5.5's driver, whole degrees) reads the host's
/// temperature from APB_SARADC_APB_TSENS_CTRL (base + 0x58, TSENS_OUT [7:0]: ESP-IDF 5.5
/// soc/esp32c6/register/soc/apb_saradc_reg.h:736-743) in the range the driver picks through
/// I2C_SARADC_TSENS_DAC (block 0x69, register 6: soc/esp32c6/include/soc/regi2c_saradc.h:18, :77-79):
/// 25 by default and after a set, 60 and -10 within the middle range, -40 and 125 after the driver
/// re-ranges; a host reset keeps it. Outside Jumperly mode the register is upstream's RAM, as before
/// the patch: TSENS_OUT reads 0 in every range, so the driver logs that the temperature is out of its
/// range, reads -48 in the range below the middle one, then -76 in the lowest (measured on the build
/// before part 2). Those two are the driver's formula `0.4386 * code - 27.88 * offset - 20.52`
/// (hal/esp32c6/include/hal/temperature_sensor_ll.h:37-39) with TSENS_OUT = 0, truncated toward
/// zero (as `esp_periph::chip_temp`'s `tsens_celsius` says): offset 1, the range below the middle
/// one, gives -27.88 - 20.52 = -48.40; offset 2, the lowest, -55.76 - 20.52 = -76.28. No run gets a
/// sleep or TWAI note.
#[test]
fn c6_chip_temp() {
    take_native_log();
    let mut e = Emu::boot_c6_plain("c6-chip-temp", |_| {});
    let text = e.outbox_usb(1_500_000);
    let plain: Vec<&str> = text.lines().filter_map(|l| l.trim_end().strip_prefix("temp=")).collect();
    assert!(plain.len() >= 2 && plain[0] == "-48.00" && plain[1..].iter().all(|&t| t == "-76.00"), "outside Jumperly mode: {plain:?}");
    let mut e = Emu::boot_c6("c6-chip-temp");
    assert!(e.run_c6_until("Ready", 1_500_000).usb.contains("Ready"));
    chip_temp_steps(&mut e, run_c6_us, &[(2500, "25.00"), (6000, "60.00"), (-1000, "-10.00"), (-4000, "-40.00"), (12500, "125.00"), (3660, "37.00")], "25.00");
    let mut e = Emu::boot_c6_with("c6-chip-temp", |e| assert_eq!(unsafe { esp32sim_chip_temp_set(e, 4000) }, 0));
    assert_eq!(temps(&e.run_c6_until("temp=", 1_500_000).usb).first().map(String::as_str), Some("40.00"));
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note: {log:?}");
}

/// `c6-sleep` with D0 open: a light sleep (PMU_SLP_WAKEUP_CNTL0_REG bit 31 PMU_SLEEP_REQ: ESP-IDF 5.5
/// soc/esp32c6/register/soc/pmu_reg.h:2257-2264, `pmu_ll_hp_set_sleep_enable`,
/// hal/esp32c6/include/hal/pmu_ll.h:464-467), which is not modelled: the sketch stops there and the host
/// log has the note once (Jumperly patch J69: a deep sleep, D0 high, wakes by its timer and gets none).
/// The guest prints the same outside Jumperly mode, where the strap word is upstream's constant 0xf (J76); a
/// sketch that never sleeps gets no note.
#[test]
fn c6_sleep_note() {
    for (deep, mode) in [(false, "sleep light"), (true, "sleep deep")] {
        let drive = move |e| if deep { assert_eq!(unsafe { esp32sim_gpio_set_input(e, 0, 1) }, 0) };
        take_native_log();
        let mut e = Emu::boot_c6_with("c6-sleep", drive);
        let mut text = e.run_c6_until(mode, 1_500_000).usb;
        text += &e.run_c6(3_000_000).usb;
        let text = text.replace("\r\n", "\n");                                   // Serial.println
        assert!(text.contains(&format!("wake=0\nReady\n{mode}\n")), "{text}");
        assert!(!text.contains("slept"), "the sketch stops in the light sleep call: {text}");
        assert_eq!(text.contains("wake=4\nReady\n"), deep, "{text}");
        let log = take_native_log();
        assert_eq!(log.iter().filter(|l| *l == LIGHT_SLEEP_NOTE).count(), usize::from(!deep), "{mode}: {log:?}");
        assert!(!log.iter().any(|l| l.starts_with("[emu] twai") || l.starts_with("[emu] deep sleep")), "{log:?}");
        let mut plain = Emu::boot_c6_plain("c6-sleep", drive);
        let plain_text = plain.outbox_usb(4_500_000).replace("\r\n", "\n").replace("boot:0xf ", "boot:0x6e ");
        let lines = |t: &str| t.lines().filter(|l| !l.is_empty()).take(if deep { 5 } else { usize::MAX }).map(String::from).collect::<Vec<_>>();
        assert_eq!(lines(&plain_text), lines(&text), "{mode}: the same guest outside Jumperly mode");
    }
    take_native_log();
    let mut e = Emu::boot_c6("c6-blink");
    assert!(e.run_c6(1_500_000).usb.contains("led=off"));
    let log = take_native_log();
    assert!(!log.iter().any(|l| l.contains("sleep") || l.starts_with("[emu] twai")), "{log:?}");
}

/// `c6-twai` on TWAI0 (D0 open) and TWAI1 (D0 high): the first write into the controller's block
/// (DR_REG_TWAI0_BASE 0x6000B000, DR_REG_TWAI1_BASE 0x6000D000: ESP-IDF 5.5
/// soc/esp32c6/register/soc/reg_base.h:24, :26) gives the note once, and the guest goes on as
/// upstream's register RAM lets it, the same as outside Jumperly mode (where there is no note).
#[test]
fn c6_twai_note() {
    for (twai1, want) in [(false, "twai0 "), (true, "twai1 ")] {
        let drive = move |e| if twai1 { assert_eq!(unsafe { esp32sim_gpio_set_input(e, 0, 1) }, 0) };
        take_native_log();
        let mut e = Emu::boot_c6_with("c6-twai", drive);
        let text = e.run_c6_until("done", 3_000_000).usb;
        assert!(text.contains("done"), "{text}");
        let line = last_line(&text, want).to_string();
        let log = take_native_log();
        assert_eq!(log.iter().filter(|l| *l == C6_TWAI_NOTE).count(), 1, "{want}: {log:?}");
        assert!(!log.iter().any(|l| l.starts_with("[emu] sleep")), "{log:?}");
        let mut plain = Emu::boot_c6_plain("c6-twai", drive);
        let plain_text = plain.outbox_usb(3_000_000);
        assert_eq!(last_line(&plain_text, want), line, "the same guest outside Jumperly mode");
        assert!(!take_native_log().iter().any(|l| l.starts_with("[emu] twai")), "no note outside Jumperly mode");
    }
}

// ------------------------------------------------------------------ Jumperly patch J38: the C6's RF PLL calibration ends

/// When the radio starts (`WiFi.mode(WIFI_STA)` before the scan), the C6 mask ROM's
/// `wait_rfpll_cal_end` (0x40005984) polls `rom_i2c_readReg_Mask(0x62, 1, 7, 1, 1)` (through
/// `rom_phyFuns` + 92 = 0x4000412c), the RF PLL's calibration-done bit, 100 times 20 us apart and
/// prints `error: pll_cal exceeds 2ms!!!` at the 100th (0x400059a4..0x400059d2). Upstream's analog
/// master reads that never-written register as 0, so the PHY's three calibrations each wait the 2 ms
/// out and the ROM's `ets_printf` puts three lines on UART0 and USB-Serial/JTAG before `scan:`. In
/// Jumperly mode the bit reads set, the calibration is done at the first poll, and `c6-wifi` scans
/// and joins with no such line on USB-Serial/JTAG or UART0. Outside Jumperly mode the three lines
/// stay, as upstream's goldens have them: the plain run, collected from the same three ports, has
/// them on exactly those two, which makes it the control for their absence in Jumperly mode. UART1
/// shows none in either mode (the ROM does not print there), so its check alone proves nothing.
#[test]
fn c6_wifi_rf_pll_calibration_ends() {
    const PLL_CAL: &str = "error: pll_cal exceeds 2ms!!!";
    let mut e = Emu::boot_c6_with("c6-wifi", |e| {
        assert_eq!(wifi_ap(e, "Jumperly", "", 6), 0);
        assert_eq!(unsafe { esp32sim_net_station(e, [10, 0, 2, 17].as_ptr()) }, 0);
    });
    let r = e.run_c6_until("wifi: connected", 20_000_000);
    assert!(r.usb.contains("scan: 1 network(s)") && r.usb.contains("wifi: connected to Jumperly ip=10.0.2.17"), "{}", r.usb);
    for (port, text) in [("USB-Serial/JTAG", &r.usb), ("UART0", &r.uart0), ("UART1", &r.uart1)] {
        assert!(!text.contains("pll_cal"), "{port}: {text}");
    }

    let mut plain = Emu::boot_c6_plain("c6-wifi", |_| {});
    let (mut usb, mut uart0, mut uart1) = (String::new(), String::new(), String::new());
    for _ in 0..100 {
        if usb.contains("scan:") { break; }
        let r = plain.outbox_ports(100_000);
        usb += &r.usb;
        uart0 += &r.uart0;
        uart1 += &r.uart1;
    }
    assert!(usb.contains("scan: 0 network(s)"), "{usb}");
    for (port, text, lines) in [("USB-Serial/JTAG", &usb, 3), ("UART0", &uart0, 3), ("UART1", &uart1, 0)] {
        assert_eq!(text.matches(PLL_CAL).count(), lines, "outside Jumperly mode, {port}: {text}");
    }
}

// ------------------------------------------------------------------ Jumperly patch J39: the C6's LP UART

/// The host log line of the LP UART note (`esp32c6::jumperly::LP_UART_NOTE`), written out once more.
const C6_LP_UART_NOTE: &str = "[emu] lp-uart: the ESP32-C6 LP UART (Serial2) is not modelled: nothing is sent or received";

/// The `<n>` of a line that is exactly `<prefix><n>`.
fn us_of(line: &str, prefix: &str) -> u64 {
    line.strip_prefix(prefix).and_then(|n| n.parse().ok()).unwrap_or_else(|| panic!("not `{prefix}<n>`: {line:?}"))
}

/// `c6-lp-checks` (XIAO ESP32C6) runs Serial1, then `Wire1` (the LP I2C), then `Serial2`, the LP UART
/// (DR_REG_LP_UART_BASE 0x600B1400, ESP-IDF 5.5 soc/esp32c6/register/soc/reg_base.h:66): `begin(9600)`,
/// `print` of 14 bytes, `flush()`. Upstream has the block as register RAM, and `begin()` never returns:
/// `uart_ll_update` (hal/esp32c6/include/hal/uart_ll.h:102-106) sets LP_UART_REG_UPDATE (+0x98 bit 0,
/// self-clearing on silicon: register/soc/lp_uart_reg.h:1315-1322) and spins until it reads clear. In
/// Jumperly mode the LP UART is a port with nothing connected (`esp32c6::periph::LpUart`): the sketch
/// reaches `done`, the three lines after the `wire1` one are `serial2 begin us=<n>`, `serial2 sent
/// us=<m>` and `done`. The 14 bytes vanish at once, so `m` is the calls' own time, far below the
/// 14583 us they take on the line at 9600 baud (10 bits a byte); `n` is the driver's install without
/// a wait. Both are device time of the driver's code and move with it (`m` is 10 us in the first boot
/// and 9 in the second here), so they are bounded, not pinned. The host log has the note once, also
/// after a chip reset in the same emulator, whose second boot runs to `done` the same way. Outside
/// Jumperly mode the sketch still stops in `Serial2.begin()`: `wire1` is its last line and no note
/// comes. `c6-blink` and `c6-serial1`, which never use `Serial2`, get no note (their boots write the
/// block too: LP_UART_CLK_CONF in `esp_perip_clk_init`); `c6-wifi` is checked by `c6_wifi_station`
/// through `is_c6_note`.
#[test]
fn c6_lp_uart_serial2_runs_unconnected() {
    take_native_log();
    let mut e = Emu::boot_c6("c6-lp-checks");
    for boot in ["first boot", "after a chip reset"] {
        let text = e.run_c6_until("done", 3_000_000).usb.replace("\r\n", "\n");
        let lines: Vec<&str> = text.lines().skip_while(|l| !l.starts_with("lp")).collect();
        assert!(lines.len() == 6 && lines[..2] == ["lp", "serial1 rx=4 tx=5"] && lines[2].starts_with("wire1 begin=1 err=5 us="), "{boot}: {text}");
        assert!(us_of(lines[3], "serial2 begin us=") < 5_000, "{boot}: {text}");
        assert!(us_of(lines[4], "serial2 sent us=") < 100, "{boot}: the bytes take no line time: {text}");
        assert_eq!(lines[5], "done", "{boot}: {text}");
        let log = take_native_log();
        let notes = log.iter().filter(|l| *l == C6_LP_UART_NOTE).count();
        assert_eq!(notes, if boot == "first boot" { 1 } else { 0 }, "{boot}: once per emulator: {log:?}");
        assert!(!log.iter().any(|l| l.starts_with("[emu] sleep") || l.starts_with("[emu] twai")), "{log:?}");
        if boot == "first boot" { assert_eq!(unsafe { esp32sim_reset(e.0) }, 0); }
    }

    let mut plain = Emu::boot_c6_plain("c6-lp-checks", |_| {});
    let text = plain.outbox_usb(1_500_000).replace("\r\n", "\n");
    assert!(text.contains("wire1 begin=1 err=5") && !text.contains("serial2") && !text.contains("done"), "outside Jumperly mode the sketch stops in Serial2.begin(): {text}");
    assert!(!take_native_log().iter().any(|l| l.starts_with("[emu] lp-uart")), "no note outside Jumperly mode");

    for app in ["c6-blink", "c6-serial1"] {
        let mut e = Emu::boot_c6(app);
        let r = e.run_c6(1_500_000);
        assert!(r.usb.contains("Ready"), "{app}: {}", r.usb);
        let log = take_native_log();
        assert!(!log.iter().any(|l| is_c6_note(l)), "{app}: no false note: {log:?}");
    }
}

// ------------------------------------------------------------------ Jumperly patch J40: BLE on the C6

/// `c6-ble-server` as a phone would use it, through the host's central (the virtual peer's
/// commands): advertising, connect, discover, read, write, subscribe, notifications, the same lines
/// and GATT handles as the S3 and C3 builds (NimBLE on all three).
#[test]
fn c6_ble_server_through_the_virtual_peer() { ble_server_through_the_virtual_peer("c6", C6_MHZ); }

/// `c6-ble-scan` hears the devices around the user and the virtual `esp32sim`, as the C3 build.
#[test]
fn c6_ble_scan_hears_the_devices_around() { ble_scan_hears_the_devices_around("c6", C6_MHZ); }

/// J26 between two C6 boards: `c6-ble-client` finds `c6-ble-server`, connects, reads, subscribes,
/// writes.
#[test]
fn two_c6_boards_talk_ble() { two_boards_talk_ble("c6", "c6"); }

/// J26 between chips, both ways round: a C6 server with a C3 client, an S3 server with a C6 client.
#[test]
fn a_c6_server_and_a_c3_client_talk_ble() { two_boards_talk_ble("c6", "c3"); }

#[test]
fn an_s3_server_and_a_c6_client_talk_ble() { two_boards_talk_ble("s3", "c6"); }

/// J27 on the C6: a device around the user is the host's to connect; the host's failure answer
/// reaches the sketch as a failed connection.
#[test]
fn a_c6_sketch_asks_the_host_for_a_device_around() { sketch_asks_the_host_for_a_device_around("c6", C6_MHZ); }

/// J32 on the C6: a C6 client's connection to a board that does not advertise yet waits. The client
/// hears the server's advertising from the host's list and asks to connect; the host holds the
/// request for 3 s (no answer, so NimBLE's 30 s `ble_gap_connect` duration, BLEClient.cpp:122, is
/// still running): nothing is connected, failed or cancelled. Then the server board starts, and when
/// it advertises the host connects the two: the client reads, subscribes and writes as in
/// `two_boards_talk_ble`. With the ELF the image's own controller never starts: no Bluetooth note.
#[test]
fn a_c6_clients_connection_waits_for_the_server_to_advertise() {
    take_native_log();
    let addr_server = [0x01, 0x00, 0x00, 0x28, 0x6f, 0x24];
    let addr_client = [0x02, 0x00, 0x00, 0x28, 0x6f, 0x24];
    let boot = |app: &str, addr: [u8; 6]| {
        let elf = read(&format!("fixtures/bin/{app}.elf"));
        Emu::boot_c6_with(app, |e| unsafe {
            assert_eq!(esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()), 0);
            assert_eq!(esp32sim_ble_air(e, addr.as_ptr()), 0);
        })
    };
    let step = |e: &mut Emu| {
        let end = e.cycles() + 1000 * C6_MHZ;
        while e.cycles() < end {
            let left = (end - e.cycles()) as u32;
            assert_eq!(e.run(left), 0);
        }
        (e.uart(3), air_take(e))
    };
    let mut client = boot("c6-ble-client", addr_client);
    let mut adv = vec![2, 1, 6, 17, 7];
    adv.extend_from_slice(&SERVER_SERVICE_LE);
    assert_eq!(set_nearby(&client, &nearby(addr_server, false, -50, &adv, &[])), 0);
    let (mut text, mut asked_at) = (String::new(), None);
    for ms in 0..8000 {
        let (t, frames) = step(&mut client);
        text += &t;
        for f in frames {
            assert_ne!(f[0], 8, "the request is not cancelled: {text}");
            if f[0] == 3 {
                assert_eq!(&f[1..7], &addr_server);
                asked_at.get_or_insert(ms);
            }
        }
        if asked_at.is_some_and(|at| ms >= at + 3000) { break; }
    }
    assert!(asked_at.is_some(), "{text}");
    assert!(text.contains("client: found 24:6f:28:00:00:01"), "{text}");
    assert!(!text.contains("client: connected") && !text.contains("client: connect failed"), "the request waits: {text}");

    let mut boards = [boot("c6-ble-server", addr_server), client];
    let addrs = [addr_server, addr_client];
    let mut texts = [String::new(), text];
    let mut linked = false;
    for _ in 0..9000 {
        for i in 0..2 {
            let (t, frames) = step(&mut boards[i]);
            texts[i] += &t;
            for f in frames {
                match f[0] {
                    1 if i == 0 && !linked => {
                        linked = true;
                        air_put(&mut boards[0], &[&[4u8][..], &addrs[1], &[0]].concat());
                        air_put(&mut boards[1], &[&[4u8][..], &addrs[0], &[1]].concat());
                    }
                    3 => panic!("one request only: {}", texts[1]),
                    6 | 7 => air_put(&mut boards[1 - i], &f),
                    8 => panic!("the request is not cancelled: {}", texts[1]),
                    _ => {}
                }
            }
        }
        if texts[1].matches("client: notify").count() >= 2 && texts[0].contains("ble: write hello from client") { break; }
    }
    let (server, client) = (&texts[0], &texts[1]);
    assert!(linked, "{server}");
    assert!(client.contains("client: connected") && !client.contains("client: connect failed"), "{client}");
    assert!(client.contains("client: read hello") || client.contains("client: read n="), "{client}");
    assert!(server.contains("ble: connected") && server.contains("ble: write hello from client"), "{server}");
    assert!(client.matches("client: notify n=").count() >= 2, "{client}");
    assert!(ble_log(&mut boards[1]).iter().any(|l| l.contains("remote connected guest=central peer=24:6f:28:00:00:01")));
    let log = take_native_log();
    assert!(!log.iter().any(|l| is_c6_note(l)), "no false note: {log:?}");
}

/// J40 across a chip reset, with the host's central: `c6-ble-server` with the virtual controller is
/// connected, discovered, read, written and notified (`ble_central_session`), then reset by the
/// host. The link went with the chip: the central's `disconnect` finds no connection to end (`not
/// connected`). The sketch boots again (a power-on boot), advertises again, and a new connection
/// gets the same handles, reads, writes and notifications as the first. The peer itself logs no
/// `disconnected` line at the reset: the session is made anew (`Session::reset`, shared with the
/// S3, C3 and classic transports), so the host learns of it from its own reset call.
#[test]
fn a_c6_server_is_connected_again_after_a_host_reset() {
    take_native_log();
    let elf = read("fixtures/bin/c6-ble-server.elf");
    let enable = |e| assert_eq!(unsafe { esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()) }, 0);
    let mut e = Emu::boot_c6_with("c6-ble-server", enable);
    let (_, before) = ble_central_session(&mut e, "c6", C6_MHZ);
    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    assert_eq!(ble_command(&mut e, "disconnect"), 0);
    let log = ble_log(&mut e);
    assert_eq!(log.len(), 1, "{log:?}");
    assert!(log[0].starts_with("t=") && log[0].ends_with(" not connected"), "{log:?}");
    let (text, after) = ble_central_session(&mut e, "c6", C6_MHZ);
    let text = text.replace("\r\n", "\n");
    assert!(text.contains("rst:0x1 (POWERON)"), "{text}");
    assert!(text.contains("\nReady\nble: advertising\n"), "{text}");
    let connections =
        |log: &[String]| log.iter().filter(|l| l.contains(" connected handle=")).count();
    assert_eq!((connections(&before), connections(&after)), (1, 1), "{after:?}");
    let dropped = before.iter().chain(&after).any(|l| l.ends_with(" disconnected"));
    assert!(!dropped, "{before:?} {after:?}");
    // the session's `read nothing` twice, the reset between: no restart of the guest, no note
    let log = take_native_log();
    let refused = "[emu] ble: invalid BLE attribute handle";
    assert_eq!(log.len(), 3, "{log:?}");
    assert!(log[0] == refused && log[2] == refused, "{log:?}");
    assert!(log[1].ends_with(": cause 0x1 (POWERON)"), "{log:?}");
}

/// The host's side of the air between a server board (0) and a client board (1), as the product's
/// router carries it: the server's advertising goes into the client's list of devices around (frame
/// 1, cleared by 2), a connect request from the client waits until the server advertises (J32) and
/// then both get frame 4, data (6) and the end of the link (7) go to the other board.
#[derive(Default)]
struct AirHost {
    advertising: bool,
    linked: bool,
    waiting: bool,
    requests: u32,
    waited_ms: u32,
    ends: [u32; 2],
}

impl AirHost {
    /// One millisecond of each board; their console text is appended to `texts`.
    fn ms(&mut self, boards: &mut [Emu; 2], texts: &mut [String; 2], chips: [&str; 2],
          addrs: [[u8; 6]; 2]) {
        for i in 0..2 {
            let end = boards[i].cycles() + 1000 * ble_mhz(chips[i]);
            while boards[i].cycles() < end {
                let left = (end - boards[i].cycles()) as u32;
                assert_eq!(boards[i].run(left), 0);
            }
            texts[i] += &boards[i].uart(ble_console(chips[i]));
            for f in air_take(&mut boards[i]) {
                match f[0] {
                    1 if i == 0 => {
                        self.advertising = true;
                        let n = f[1] as usize;
                        let spec = nearby(addrs[0], false, -50, &f[2..2 + n], &f[3 + n..]);
                        assert_eq!(set_nearby(&boards[1], &spec), 0);
                    }
                    2 if i == 0 => {
                        self.advertising = false;
                        assert_eq!(set_nearby(&boards[1], ""), 0);
                    }
                    3 if i == 1 => {
                        assert_eq!(&f[1..7], &addrs[0]);
                        let idle = !self.linked && !self.waiting;
                        assert!(idle, "one request at a time: {}", texts[1]);
                        (self.waiting, self.requests) = (true, self.requests + 1);
                    }
                    6 => air_put(&mut boards[1 - i], &f),
                    7 => {
                        (self.linked, self.ends[i]) = (false, self.ends[i] + 1);
                        air_put(&mut boards[1 - i], &f);
                    }
                    8 if i == 1 => self.waiting = false,
                    _ => {}
                }
            }
            if self.waiting && self.advertising {
                (self.waiting, self.linked) = (false, true);
                air_put(&mut boards[0], &[&[4u8][..], &addrs[1], &[0]].concat());
                air_put(&mut boards[1], &[&[4u8][..], &addrs[0], &[1]].concat());
            }
        }
        if self.waiting { self.waited_ms += 1; }
    }
}

/// J40 across a chip reset, between two boards: `c6-ble-client` connects to `c6-ble-server`, reads,
/// subscribes and writes (as `two_boards_talk_ble`), then the host resets the server. The reset
/// board ends its link in the air (frame 7, `Session::reset`), the client hears it (`client:
/// disconnected`) and, as the sketch does, asks for the same server at once; the request waits
/// while the server reboots (J32) and is connected when the server advertises again. The client
/// reads, subscribes and writes again and gets notifications from the server's second boot.
fn ble_client_reconnects_after_the_server_resets(chips: [&str; 2]) {
    let addrs = [[0x01, 0x00, 0x00, 0x28, 0x6f, 0x24], [0x02, 0x00, 0x00, 0x28, 0x6f, 0x24]];
    let mut boards = [
        ble_air_board(chips[0], "ble-server", addrs[0]),
        ble_air_board(chips[1], "ble-client", addrs[1]),
    ];
    let mut texts = [String::new(), String::new()];
    let mut air = AirHost::default();
    let talked = |t: &[String; 2]| {
        t[1].matches("client: notify").count() >= 2 && t[0].contains("ble: write hello from client")
    };
    for _ in 0..9000 {
        air.ms(&mut boards, &mut texts, chips, addrs);
        if talked(&texts) { break; }
    }
    assert!(talked(&texts) && air.linked, "{}\n---\n{}", texts[1], texts[0]);
    assert_eq!((air.requests, air.ends), (1, [0, 0]));
    assert_eq!(unsafe { esp32sim_reset(boards[0].0) }, 0);
    air.waited_ms = 0;
    let mut after = [String::new(), String::new()];
    for _ in 0..12000 {
        air.ms(&mut boards, &mut after, chips, addrs);
        if talked(&after) { break; }
    }
    let (server, client) = (after[0].replace("\r\n", "\n"), after[1].replace("\r\n", "\n"));
    assert_eq!(air.ends, [1, 0], "the reset server ended the link in the air");
    assert_eq!(air.requests, 2, "one request after the disconnection: {client}");
    assert!(air.waited_ms >= 100, "it waited {} ms for the server's second boot", air.waited_ms);
    assert!(air.linked && talked(&after), "{client}\n---\n{server}");
    let at = |text: &str, line: &str| {
        text.find(line).unwrap_or_else(|| panic!("no {line:?} in {text}"))
    };
    assert!(at(&client, "client: disconnected\n") < at(&client, "client: connected\n"), "{client}");
    assert!(!client.contains("client: connect failed"), "{client}");
    assert!(!client.contains("client: found"), "{client}");
    let read = client.contains("client: read hello") || client.contains("client: read n=");
    assert!(read, "{client}");
    assert!(server.contains("\nReady\nble: advertising\nble: connected\n"), "{server}");
    let again = client.contains("client: notify n=1\n");
    assert!(again, "the server's second boot counts from 1 again: {client}");
    let log = ble_log(&mut boards[1]).join("\n");
    let connected = log.matches("remote connected guest=central peer=24:6f:28:00:00:01").count();
    assert_eq!(connected, 2, "{log}");
}

#[test]
fn a_c6_client_reconnects_after_the_c6_server_resets() {
    ble_client_reconnects_after_the_server_resets(["c6", "c6"]);
}

/// J40: the C6's air exports answer as the S3's / C3's: refused before `esp32sim_ble_virtual` (the
/// reason on the host log), a bad frame refused, nothing taken from a board that sent nothing.
#[test]
fn c6_ble_air_needs_the_virtual_controller() {
    take_native_log();
    let addr = [0x02, 0x00, 0x00, 0x28, 0x6f, 0x24];
    let mut e = Emu::boot_c6_with("c6-ble-server", |e| assert_eq!(unsafe { esp32sim_ble_air(e, addr.as_ptr()) }, 1));
    assert!(take_native_log().iter().any(|l| l == "[emu] ble air: BLE requires --ble and the application ELF"));
    assert!(air_take(&mut e).is_empty());
    assert_eq!(unsafe { esp32sim_ble_air_put(e.0, [9u8].as_ptr(), 1) }, 1);
    assert!(take_native_log().iter().any(|l| l == "[emu] ble air: an unknown air frame"));
}

/// The host log line of the Bluetooth note (`esp32c6::jumperly::BLE_RADIO_NOTE`), written out once more.
const C6_BLE_RADIO_NOTE: &str = "[emu] bluetooth: the ESP32-C6 Bluetooth controller has no radio without the application ELF: nothing is sent or received";

/// J40: a BLE sketch whose host gave no ELF (no `esp32sim_ble_virtual`; the product can lose it) runs
/// the image's own Bluetooth controller. Outside Jumperly mode the C6 then restarts every half second:
/// the controller's first encryption, for the NimBLE host's resolving-list entry, waits on the
/// controller's AES block, which upstream has as register RAM, and asserts ("BLE assert: line 443 in
/// function r_ble_hw_encrypt_block"). In Jumperly mode that block ends each encryption at once
/// (`esp32c6::periph::BleAes`): no chip reset in 6 s, the host log has the Bluetooth note once, and each
/// sketch runs on with no radio. `c6-ble-server` prints `ble: advertising` (and nothing connects),
/// `c6-ble-client` scans for 2 s again and again and prints nothing after `Ready`, `c6-ble-scan` prints
/// `scan done n=0` after each 2 s scan, 3 s apart. After a host reset of the same emulator (its one
/// `chip reset` line, a power-on) the server runs the same way without a second note. The S3 and C3 builds do not restart either: their
/// controller start never returns, so they stay at `Ready`, which is not asserted here.
#[test]
fn a_c6_ble_sketch_without_the_elf_runs_on_without_a_radio() {
    let after_ready = |text: &str| -> Vec<String> {
        text.replace("\r\n", "\n").lines().skip_while(|l| *l != "Ready").map(String::from).collect()
    };
    let resets = |log: &[String]| log.iter().filter(|l| l.starts_with("[emu] chip reset")).count();
    let notes = |log: &[String]| log.iter().filter(|l| *l == C6_BLE_RADIO_NOTE).count();
    for (app, lines) in [
        ("c6-ble-server", &["Ready", "ble: advertising"][..]),
        ("c6-ble-client", &["Ready"][..]),
        ("c6-ble-scan", &["Ready", "scan done n=0", "scan done n=0"][..]),
    ] {
        take_native_log();
        let mut e = Emu::boot_c6(app);
        let text = e.run_c6(6_000_000).usb;
        let log = take_native_log();
        assert_eq!(after_ready(&text), lines, "{app}: {text}");
        assert!(!text.contains("BLE assert") && !text.contains("rst:0xc"), "{app}: {text}");
        assert_eq!((resets(&log), notes(&log)), (0, 1), "{app}: {log:?}");
        if app == "c6-ble-server" {
            assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
            let text = e.run_c6(6_000_000).usb;
            let log = take_native_log();
            assert_eq!(after_ready(&text), lines, "after a chip reset: {text}");
            assert_eq!(log, ["[emu] chip reset at t=6.000s: cause 0x1 (POWERON)"], "only the host's reset, no second note");
        }
    }

    take_native_log();
    let mut plain = Emu::boot_c6_plain("c6-ble-server", |_| {});
    let text = plain.outbox_usb(1_500_000);
    let log = take_native_log();
    assert!(text.contains("BLE assert: line 443 in function r_ble_hw_encrypt_block, param: 0x0, 0x0"), "{text}");
    assert!(text.contains("assert failed: osi_assert_wrapper bt.c:579 (0)") && !text.contains("ble: advertising"), "{text}");
    assert!(log.iter().any(|l| l.starts_with("[emu] chip reset at t=0.") && l.ends_with(": cause 0xc (RTC_SW_CPU_RESET)")), "{log:?}");
    assert!(resets(&log) >= 2, "outside Jumperly mode the C6 restarts again and again: {log:?}");
    assert_eq!(notes(&log), 0, "no note outside Jumperly mode: {log:?}");

    for (chip, app) in [("s3", "ble-server"), ("c3", "c3-ble-server")] {
        take_native_log();
        let mut e = if chip == "s3" { Emu::boot_with(app, |_| {}) } else { Emu::boot_c3_with(app, |_| {}) };
        let mhz = if chip == "s3" { MHZ } else { C3_MHZ };
        let end = e.cycles() + 3_000_000 * mhz;
        let mut text = String::new();
        while e.cycles() < end {
            let left = (end - e.cycles()).min(u32::MAX as u64) as u32;
            assert_eq!(e.run(left), 0);
            text += &e.uart(0);
        }
        assert!(text.contains("Ready") && !text.contains("rst:0xc"), "{chip}: {text}");
        assert_eq!(resets(&take_native_log()), 0, "{chip}: no restart either");
    }
}

/// Jumperly patch J44: the flash read and the sectors the guest changed (`esp32sim_flash_size`,
/// `esp32sim_flash_read`, `esp32sim_flash_sectors_take`), on the classic ESP32, the S3, the C3 and
/// the C6. A module of its own, so that the filter `flash` runs every test of the patch.
mod flash {
    use super::*;
    use std::ops::Range;

    /// The partitions of Arduino-ESP32 3.3.12's default table (`tools/partitions/default.csv`),
    /// which the storage fixtures use: nvs, otadata, app0 and app1, spiffs.
    const NVS: Range<u32> = 0x9000..0xe000;
    const APPS: Range<u32> = 0x10000..0x290000;
    const SPIFFS: Range<u32> = 0x290000..0x3f0000;
    const SECTOR: u32 = 0x1000;
    /// otadata[0], the first sector of otadata (0xe000). ESP-IDF's 2nd-stage bootloader writes it
    /// when it boots ota_0 from a blank otadata, before the app runs (`set_actual_ota_seq` in
    /// components/bootloader_support/src/bootloader_utility.c, a symbol of Arduino-ESP32 3.3.12's
    /// `tools/esp32c3-libs/3.3.12/bin/bootloader_*.elf`): sequence 1, ESP_OTA_IMG_VALID (2) at
    /// offset 24, as the C3 run shows at 16.6 ms, right after the bootloader's `entry`.
    const OTADATA_0: u32 = 0xe;
    /// The boards of the four chips, as `esp32sim_new` names them (`none`: the bare ESP32-S3).
    const BOARDS: [&str; 4] = ["esp32", "none", "esp32c3", "esp32c6"];

    fn new(board: &str) -> Emu {
        // SAFETY: the board name is readable for the call; the pointer is checked for null.
        let e = unsafe { esp32sim_new(board.as_ptr(), board.len(), 4, 0) };
        assert!(!e.is_null(), "{board}");
        Emu(e)
    }

    /// The sector numbers `esp32sim_flash_sectors_take` hands over.
    fn sectors_take(e: *mut esp32sim_wasm::Emu) -> Vec<u32> {
        // SAFETY: `e` is live and exclusively ours; the buffer holds `n` u32 until the next take.
        unsafe {
            let n = esp32sim_flash_sectors_take(e) as usize;
            std::slice::from_raw_parts(esp32sim_buf_ptr(e), n * 4).chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
        }
    }

    /// `len` bytes of the flash at `offset` through `esp32sim_flash_read`, None when it refuses.
    fn read_flash(e: *mut esp32sim_wasm::Emu, offset: u32, len: usize) -> Option<Vec<u8>> {
        let mut out = vec![0u8; len];
        // SAFETY: `e` is live and exclusively ours; `out` is writable for `len` bytes.
        (unsafe { esp32sim_flash_read(e, offset, out.as_mut_ptr(), len) } == 0).then_some(out)
    }

    /// The storage fixture of `board`, `setup` called after the image is loaded and before boot.
    fn boot(board: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
        match board {
            "esp32" => Emu::boot_esp32_with("esp32-storage", setup),
            "none" => Emu::boot_with("s3-storage", setup),
            "esp32c3" => Emu::boot_c3_with("c3-storage", setup),
            "esp32c6" => Emu::boot_c6_with("c6-storage", setup),
            _ => unreachable!("{board}"),
        }
    }

    /// `board`'s cycles per microsecond and the console port the sketch prints on: UART0, on the
    /// C6 USB-Serial/JTAG (console port 3).
    fn clock_and_port(board: &str) -> (u64, u32) {
        match board { "esp32" => (ESP32_MHZ, 0), "none" => (MHZ, 0), "esp32c3" => (C3_MHZ, 0), _ => (C6_MHZ, 3) }
    }

    /// Run `us` microseconds, draining the pin events and the console: the console text.
    fn step(e: &mut Emu, board: &str, us: u64) -> String {
        let (mhz, port) = clock_and_port(board);
        assert_eq!(e.run((us * mhz) as u32), 0, "{board}");
        e.pin_events();
        e.uart(port)
    }

    /// Run in 10 ms steps until the sketch's console shows `until`, at most 8 s of device time: the
    /// console text with `\n` line ends.
    fn run_until(e: &mut Emu, board: &str, until: &str) -> String {
        let end = e.cycles() + 8_000_000 * clock_and_port(board).0;
        let mut text = String::new();
        while e.cycles() < end && !text.contains(until) { text += &step(e, board, 10_000); }
        text.replace("\r\n", "\n")
    }

    fn count_in(sectors: &[u32], range: &Range<u32>) -> usize {
        sectors.iter().filter(|&&s| range.contains(&(s * SECTOR))).count()
    }

    /// The storage fixture's four boots (three `ESP.restart()`, each a chip reset) write NVS
    /// (Preferences, the EEPROM blob) and the spiffs partition (LittleFS, then SPIFFS formatting
    /// it) through ESP-IDF's flash driver, and the bootloader writes otadata[0] (`OTADATA_0`). The
    /// host takes those sectors once, none in the apps. Their bytes, read back and loaded with
    /// `esp32sim_load_at` into a new emulator with the same image before its boot, carry the data:
    /// its first boot is the fifth.
    fn sectors_carry_the_data_to_a_new_emulator(board: &str) {
        let mut e = boot(board, |_| {});
        assert!(sectors_take(e.0).is_empty(), "{board}: loading the image and booting write nothing");
        let text = run_until(&mut e, board, "done");
        assert!(text.contains("boot=4 prefs=3 eeprom=3 spiffs=3\ndone\n"), "{board}: {text}");
        let sectors = sectors_take(e.0);
        assert!(count_in(&sectors, &NVS) > 0 && count_in(&sectors, &SPIFFS) > 0, "{board}: {sectors:x?}");
        assert_eq!(count_in(&sectors, &APPS), 0, "{board}: {sectors:x?}");
        let others: Vec<u32> = sectors.iter().copied().filter(|&s| !NVS.contains(&(s * SECTOR)) && !SPIFFS.contains(&(s * SECTOR))).collect();
        assert_eq!(others, [OTADATA_0], "{board}: besides NVS and spiffs only the bootloader's otadata[0]");
        assert!(sectors.windows(2).all(|w| w[0] < w[1]), "{board}: ascending, each once");
        assert!(sectors_take(e.0).is_empty(), "{board}: a sector is reported once");
        // SAFETY: `e` is live and exclusively ours.
        assert_eq!(unsafe { esp32sim_flash_size(e.0) }, 4 << 20, "{board}");
        let saved: Vec<(u32, Vec<u8>)> = sectors.iter()
            .map(|&s| (s * SECTOR, read_flash(e.0, s * SECTOR, SECTOR as usize).expect("a sector inside the flash")))
            .collect();
        drop(e);

        let mut again = boot(board, |e| {
            for (offset, bytes) in &saved {
                // SAFETY: `e` is live and exclusively ours; the bytes are readable for the call.
                assert_eq!(unsafe { esp32sim_load_at(e, *offset, bytes.as_ptr(), bytes.len()) }, 0);
            }
            assert!(sectors_take(e).is_empty(), "{board}: the host's restore is no write of the guest");
        });
        let text = run_until(&mut again, board, "done");
        let first = text.lines().find(|l| l.starts_with("boot=")).unwrap_or_else(|| panic!("{board}: no boot line in {text}"));
        assert_eq!(first, "boot=5 prefs=4 eeprom=4 spiffs=4", "{board}: {text}");
    }

    #[test]
    fn esp32_storage_sectors_carry_the_data_to_a_new_emulator() { sectors_carry_the_data_to_a_new_emulator("esp32"); }
    #[test]
    fn s3_storage_sectors_carry_the_data_to_a_new_emulator() { sectors_carry_the_data_to_a_new_emulator("none"); }
    #[test]
    fn c3_storage_sectors_carry_the_data_to_a_new_emulator() { sectors_carry_the_data_to_a_new_emulator("esp32c3"); }
    #[test]
    fn c6_storage_sectors_carry_the_data_to_a_new_emulator() { sectors_carry_the_data_to_a_new_emulator("esp32c6"); }

    /// The image (`esp32sim_load` kind 5) and a partition's bytes (`esp32sim_load_at`, here across
    /// a sector boundary) are the host's writes: no sector, before or after boot. The read sees them.
    #[test]
    fn load_at_marks_no_sector() {
        let part: Vec<u8> = (0..2 * SECTOR as usize).map(|i| (i % 251) as u8).collect();
        for board in BOARDS {
            let e = boot(board, |e| {
                assert!(sectors_take(e).is_empty(), "{board}: the image");
                // SAFETY: `e` is live and exclusively ours; the bytes are readable for the call.
                assert_eq!(unsafe { esp32sim_load_at(e, 0x29_0800, part.as_ptr(), part.len()) }, 0);
                assert!(sectors_take(e).is_empty(), "{board}: a partition's bytes");
            });
            assert!(sectors_take(e.0).is_empty(), "{board}: after boot");
            assert_eq!(read_flash(e.0, 0x29_0800, part.len()).as_deref(), Some(&part[..]), "{board}");
        }
    }

    /// A chip reset re-creates SPI1 with the other digital peripherals; the sectors the host has
    /// not taken yet survive it. The run stops (200 us steps) as soon as the flash read shows the
    /// first boot's first NVS write, long before the sketch's own `ESP.restart()`, so the host's
    /// reset is the only one; its NVS sectors are still reported after it, with nothing run
    /// between the reset and the take.
    #[test]
    fn a_host_reset_keeps_untaken_sectors() {
        let resets = |log: Vec<String>| log.iter().filter(|l| l.starts_with("[emu] chip reset at t=")).count();
        let nvs = |e: &Emu| read_flash(e.0, NVS.start, NVS.len()).expect("NVS is inside the flash");
        for board in BOARDS {
            take_native_log();
            let mut e = boot(board, |_| {});
            let (blank, end) = (nvs(&e), e.cycles() + 2_000_000 * clock_and_port(board).0);
            let mut text = String::new();
            while nvs(&e) == blank {
                assert!(e.cycles() < end, "{board}: no NVS write in 2 s: {text}");
                text += &step(&mut e, board, 200);
            }
            assert!(!text.contains("boot="), "{board}: before the sketch's line: {text}");
            // SAFETY: `e` is live and exclusively ours.
            assert_eq!(unsafe { esp32sim_reset(e.0) }, 0, "{board}");
            assert_eq!(resets(take_native_log()), 1, "{board}: the host's reset alone");
            let sectors = sectors_take(e.0);
            assert!(count_in(&sectors, &NVS) > 0, "{board}: {sectors:x?}");
        }
    }

    /// The read refuses (1, nothing written) an `offset + len` that overflows or passes the end of
    /// the flash and a null buffer with a length; the last bytes and an empty read at the end are
    /// inside.
    #[test]
    fn flash_read_refuses_overflow() {
        let e = new("none");
        // SAFETY: `e` is live and exclusively ours.
        let size = unsafe { esp32sim_flash_size(e.0) };
        assert_eq!(size, 4 << 20);
        // SAFETY: as above; the bytes are readable for the call.
        assert_eq!(unsafe { esp32sim_load_at(e.0, size - 2, [0x12, 0x34].as_ptr(), 2) }, 0);
        let read = |out: &mut [u8; 2], offset: u32, len: usize| {
            // SAFETY: `e` is live and exclusively ours; `out` is writable for the lengths that pass the checks.
            unsafe { esp32sim_flash_read(e.0, offset, out.as_mut_ptr(), len) }
        };
        let mut out = [0x5au8; 2];
        assert_eq!(read(&mut out, u32::MAX, 2), 1, "offset + len past u32::MAX");
        assert_eq!(read(&mut out, 1, usize::MAX), 1, "offset + len past usize::MAX");
        assert_eq!(read(&mut out, size - 1, 2), 1, "across the end");
        assert_eq!(read(&mut out, size, 1), 1, "past the end");
        assert_eq!(out, [0x5a; 2], "nothing written");
        assert_eq!(read(&mut out, size - 2, 2), 0, "the last two bytes");
        assert_eq!(read(&mut out, size, 0), 0, "an empty read at the end");
        assert_eq!(out, [0x12, 0x34]);
        // SAFETY: as above; a null buffer is what the export checks.
        unsafe {
            assert_eq!(esp32sim_flash_read(e.0, 0, std::ptr::null_mut(), 1), 1, "a null buffer with a length");
            assert_eq!(esp32sim_flash_read(e.0, 0, std::ptr::null_mut(), 0), 0, "a null buffer, nothing to write");
        }
    }

    /// Jumperly patch J45: the ESP8266's flash through the same three exports. The size is the
    /// module's whatever `flash_mb` asks: 4 MB on the ESP-12F (`esp8266`), 1 MB on the ESP-01S
    /// (`esp01s`); the last bytes and an empty read at the end are inside, a read past it refused.
    #[test]
    fn esp8266_flash_size_and_read() {
        for (board, size) in [("esp8266", 4u32 << 20), ("esp01s", 1 << 20)] {
            let e = new(board);
            // SAFETY: `e` is live and exclusively ours; the bytes are readable for the call.
            unsafe {
                assert_eq!(esp32sim_flash_size(e.0), size, "{board}");
                assert_eq!(esp32sim_load_at(e.0, size - 2, [0x12, 0x34].as_ptr(), 2), 0, "{board}");
            }
            assert_eq!(read_flash(e.0, size - 4, 4), Some(vec![0xff, 0xff, 0x12, 0x34]), "{board}");
            assert_eq!(read_flash(e.0, size, 0), Some(vec![]), "{board}: an empty read at the end");
            assert_eq!(read_flash(e.0, size - 1, 2), None, "{board}: across the end");
            assert!(sectors_take(e.0).is_empty(), "{board}: the host's load is no write of the guest");
        }
    }

    /// The ESP-12F layout of `esp8266-storage` (`eesz=4M1M`): the sketch below 0x100000, LittleFS
    /// 0x300000..0x3FA000, EEPROM 0x3FB000, the SDK's area 0x3FC000..0x400000 (eagle.flash.4m1m.ld).
    const ESP8266_SKETCH: Range<u32> = 0..0x100000;
    const ESP8266_LITTLEFS: Range<u32> = 0x300000..0x3fa000;
    const ESP8266_EEPROM: u32 = 0x3fb;
    /// The SDK's area: the RF calibration sector (`rf cal sector: 1020` in the SDK's start-up lines)
    /// and the three sectors after it.
    const ESP8266_SDK: [u32; 4] = [0x3fc, 0x3fd, 0x3fe, 0x3ff];
    /// The free sector the sketch erases and programs with `ESP.flashEraseSector` / `ESP.flashWrite`.
    const ESP8266_FLASH_WORD: u32 = 0x200;

    /// `esp8266-storage` writes the EEPROM sector (`EEPROM.commit()`), LittleFS (formatted at the
    /// first boot, then the file /n) and the free sector 0x200000 through the SDK's flash calls, the
    /// ROM's `SPIEraseSector` and `SPIWrite`; its first boot ends in `ESP.restart()`, its second
    /// waits for the RST pad. The SDK's start-up writes its area once, at the first boot on a blank
    /// one (the `w_flash` line after `rf cal sector: 1020`). The sectors of both boots survive that
    /// restart and the host's reset (`esp32sim_reset`, the RST pad) before the take, none is in the
    /// sketch, and the read shows the second boot's counters. Their bytes, read back and loaded
    /// with `esp32sim_load_at` into a new emulator with the same image before its boot (no sector
    /// reported for that), carry the data: its first boot is the third.
    #[test]
    fn esp8266_storage_sectors_carry_the_data_to_a_new_emulator() {
        let word = |e: &Emu, offset: u32| u32::from_le_bytes(read_flash(e.0, offset, 4).expect("inside the flash").try_into().unwrap());
        let mut e = Emu::boot_esp8266_with("storage", |e| assert!(sectors_take(e).is_empty(), "the image"));
        assert!(sectors_take(e.0).is_empty(), "booting writes nothing");
        let text = e.run_esp8266_until("press reset", 8_000_000).replace("\r\n", "\n");
        assert_lines_in_order(&text, &["boot=1 eeprom=4294967295 littlefs=0 flash=4294967295\n", "boot=2 eeprom=1 littlefs=1 flash=1\n", "press reset"]);
        // SAFETY: `e` is live and exclusively ours.
        assert_eq!(unsafe { esp32sim_reset(e.0) }, 0, "the RST pad between the writes and the take");
        let sectors = sectors_take(e.0);
        assert!(sectors.contains(&ESP8266_EEPROM) && sectors.contains(&ESP8266_FLASH_WORD), "{sectors:x?}");
        assert!(count_in(&sectors, &ESP8266_LITTLEFS) > 0, "{sectors:x?}");
        assert_eq!(count_in(&sectors, &ESP8266_SKETCH), 0, "{sectors:x?}");
        let others: Vec<u32> = sectors.iter().copied()
            .filter(|&s| !ESP8266_LITTLEFS.contains(&(s * SECTOR)) && s != ESP8266_EEPROM && s != ESP8266_FLASH_WORD)
            .collect();
        assert_eq!(others, ESP8266_SDK, "besides the sketch's own only the SDK's area: {sectors:x?}");
        assert!(sectors.windows(2).all(|w| w[0] < w[1]), "ascending, each once: {sectors:x?}");
        assert!(sectors_take(e.0).is_empty(), "a sector is reported once");
        assert_eq!((word(&e, ESP8266_EEPROM * SECTOR), word(&e, ESP8266_FLASH_WORD * SECTOR)), (2, 2), "the second boot's counters");
        let saved: Vec<(u32, Vec<u8>)> = sectors.iter()
            .map(|&s| (s * SECTOR, read_flash(e.0, s * SECTOR, SECTOR as usize).expect("a sector inside the flash")))
            .collect();
        drop(e);

        let mut again = Emu::boot_esp8266_with("storage", |e| {
            for (offset, bytes) in &saved {
                // SAFETY: `e` is live and exclusively ours; the bytes are readable for the call.
                assert_eq!(unsafe { esp32sim_load_at(e, *offset, bytes.as_ptr(), bytes.len()) }, 0);
            }
            assert!(sectors_take(e).is_empty(), "the host's restore is no write of the guest");
        });
        let text = again.run_esp8266_until("done", 8_000_000).replace("\r\n", "\n");
        let first = text.lines().find(|l| l.starts_with("boot=")).unwrap_or_else(|| panic!("no boot line in {text}"));
        assert_eq!(first, "boot=3 eeprom=2 littlefs=2 flash=2", "{text}");
        assert_lines_in_order(&text, &["boot=4 eeprom=3 littlefs=3 flash=3\n", "done"]);
    }
}

// ------------------------------------------------------------------ Jumperly patch J69: the radio, deep sleep, the pads

/// The chips of J69: the sketch `<chip>-sleeper`, a station that stays connected, cycles per microsecond, the console port.
const POWER_CHIPS: [(&str, &str, u64, u32); 4] = [("s3", "wifi-home", MHZ, 0), ("c3", "c3-wifi-home", C3_MHZ, 0), ("c6", "c6-wifi-home", C6_MHZ, 3), ("esp32", "esp32-wifi", ESP32_MHZ, 0)];

fn boot_chip(chip: &str, app: &str, setup: impl FnOnce(*mut esp32sim_wasm::Emu)) -> Emu {
    match chip { "s3" => Emu::boot_with(app, setup), "c3" => Emu::boot_c3_with(app, setup), "c6" => Emu::boot_c6_with(app, setup), _ => Emu::boot_esp32_with(app, setup) }
}
/// Run `us` more microseconds, or until `until` was printed: the pin events, the text of `port`.
fn run_chip(e: &mut Emu, mhz: u64, port: u32, us: u64, until: &str) -> (Vec<(u64, u8, u32)>, String) {
    let end = e.cycles() + us * mhz;
    let (mut ev, mut text) = (Vec::new(), String::new());
    while e.cycles() < end && (until.is_empty() || !text.contains(until)) {
        assert_eq!(e.run((end - e.cycles()).min(2_000 * mhz) as u32), 0);
        ev.extend(e.pin_events());
        text += &e.uart(port);
    }
    assert!(text.contains(until), "no {until:?}: {text}");
    (ev, text)
}
/// Milliseconds so far with the radio's power on (0) or in deep sleep (1).
fn power_ms(e: &Emu, which: u32, mhz: u64) -> f64 { (unsafe { esp32sim_power(e.0, which) }) / (mhz as f64 * 1000.0) }

/// The sketch `*-sleeper` on the four chips, with the drivers of ESP-IDF: 2 s of deep sleep count as such, the
/// pad it drives lets go, the one it holds stays high through the sleep and the start after it. The
/// board's reset in the middle of a sleep is a power-on: the hold ends, the counter in RTC memory too.
#[test]
fn a_sleeping_chip_counts_its_sleep_and_lets_go_of_its_pads() {
    let driven = |e: &Emu, pin: u32| (unsafe { esp32sim_pin_state(e.0, pin) }) & (OUT | ENABLE);
    for (chip, _, mhz, port) in POWER_CHIPS {
        take_native_log();
        let mut e = boot_chip(chip, &format!("{chip}-sleeper"), |_| {});
        let (_, text) = run_chip(&mut e, mhz, port, 3_000_000, "busy");
        assert!(text.contains("boot=1 wake=0"), "{chip}: {text}");
        assert_eq!((driven(&e, 4), driven(&e, 2), power_ms(&e, 1, mhz)), (OUT | ENABLE, OUT | ENABLE, 0.0), "{chip}");
        run_chip(&mut e, mhz, port, 1_000_000, "sleep");
        let (ev, text) = run_chip(&mut e, mhz, port, 1_000_000, "");
        assert_eq!(text.trim(), "", "{chip} sleeps");
        assert_eq!((driven(&e, 4), driven(&e, 2)), (0, OUT | ENABLE), "{chip}: {ev:x?}");
        assert!(!ev.iter().any(|&(_, pin, _)| pin == 2), "{chip}: {ev:x?}");
        let asleep = power_ms(&e, 1, mhz);
        assert!((950.0..=1002.0).contains(&asleep), "{chip}: {asleep} ms");                // it fell asleep within the slice before
        let (ev, text) = run_chip(&mut e, mhz, port, 3_000_000, "idle");
        assert!(text.contains("boot=2 wake=4"), "{chip}: {text}");
        assert!(!ev.iter().any(|&(_, pin, _)| pin == 2), "{chip}, the hold outlives the sleep: {ev:x?}");
        assert_eq!((driven(&e, 4), driven(&e, 2)), (OUT | ENABLE, OUT | ENABLE), "{chip}");
        let asleep = power_ms(&e, 1, mhz);
        assert!((1950.0..=2050.0).contains(&asleep), "{chip}: {asleep} ms");
        run_chip(&mut e, mhz, port, 3_000_000, "sleep");
        run_chip(&mut e, mhz, port, 500_000, "");
        assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
        assert_eq!((driven(&e, 4), driven(&e, 2)), (0, 0), "{chip}: the reset ends the hold");
        let (_, text) = run_chip(&mut e, mhz, port, 1_000_000, "idle");
        assert!(text.contains("boot=1 wake=0"), "{chip}: {text}");
        assert_eq!(power_ms(&e, 0, mhz), 0.0, "{chip}: no radio");
        let log = take_native_log();
        assert!(!log.iter().any(|l| l.contains("sleep:")), "{chip}: {log:?}");
        assert_eq!(log.iter().filter(|l| l.ends_with("cause 0x5 (DEEPSLEEP)")).count(), 1, "{chip}: {log:?}");
        assert_eq!(log.iter().filter(|l| l.ends_with("cause 0x1 (POWERON)")).count(), 1, "{chip}: {log:?}");
    }
}

/// Where a sketch works: `loop()` runs on core 1 of the S3 and the classic, the other two have one core.
/// `delay()` leaves the cores to wait, a loop without a pause keeps its own at work: at the full speed and
/// under the host's speed limit, where an instruction costs 15 cycles. The clock is the Arduino core's default.
#[test]
fn a_loop_without_a_pause_keeps_one_core_at_work() {
    for (chip, _, mhz, port) in POWER_CHIPS {
        for (price, waiting) in [(1, 0.02), (15, 0.2)] {
            let mut e = boot_chip(chip, &format!("{chip}-sleeper"), |e| {
                // SAFETY: `e` is live, not booted yet and exclusively ours.
                if price > 1 { assert_eq!(unsafe { esp32sim_set_approximate_jit_timing(e, price, 17) }, 0); }
            });
            let power = |e: &Emu, which: u32| unsafe { esp32sim_power(e.0, which) };
            let shares = |e: &mut Emu, until: &str| {
                let (from, at) = ([2, 3].map(|which| power(e, which)), e.cycles());
                run_chip(e, mhz, port, 8_000_000, until);
                [0, 1].map(|core| (power(e, 2 + core as u32) - from[core]) / (e.cycles() - at) as f64)
            };
            shares(&mut e, "idle");
            let idle = shares(&mut e, "busy");
            assert_eq!([power(&e, 4), power(&e, 5)], [mhz as f64, 0.0], "{chip}");       // before the sleep it goes to the crystal
            let busy = shares(&mut e, "sleep");
            let (its_own, other) = if chip == "s3" || chip == "esp32" { (1, 0) } else { (0, 1) };
            assert!(idle.iter().all(|&s| s < waiting), "{chip} at {price}: {idle:?}");
            assert!(busy[its_own] > 0.95 && busy[its_own] < 1.01 && busy[other] < waiting, "{chip} at {price}: {busy:?}");
        }
    }
}

/// A station that has just joined and has nothing to say: ESP-IDF turns the PHY on for some of the beacons (modem
/// sleep, the Arduino core's default) and off in between, so the radio's time is a small part of it. That holds for
/// the first seconds only: the MAC model has no timer to wake the driver for later beacons, and the PHY stays off.
#[test]
fn the_radio_of_a_station_that_has_joined_is_off_but_for_the_beacons() {
    for (chip, app, mhz, port) in POWER_CHIPS {
        let (ssid, psk) = if chip == "esp32" { ("Jumperly", "") } else { ("Home", "home-pass-123") };
        let mut e = boot_chip(chip, app, |e| assert_eq!(wifi_ap(e, ssid, psk, 6), 0));
        run_chip(&mut e, mhz, port, 10_000_000, "connected");
        let joined = power_ms(&e, 0, mhz);
        run_chip(&mut e, mhz, port, 1_000_000, "");
        let from = power_ms(&e, 0, mhz);
        run_chip(&mut e, mhz, port, 3_000_000, "");
        let share = (power_ms(&e, 0, mhz) - from) / 3000.0;
        assert!(joined > 500.0, "{chip}: {joined} ms for the join");                       // 900 of 1760 ms, the classic 3200 with its scan
        assert!((0.03..0.08).contains(&share), "{chip}: {share}");                         // 5 to 5.5 %
    }
}

/// The virtual controller of J13 stands in for Bluetooth above the PHY: a sketch that advertises gets no radio time.
#[test]
fn the_virtual_bluetooth_takes_no_radio_time() {
    for (chip, app, mhz) in [("s3", "ble-server", MHZ), ("c3", "c3-ble-server", C3_MHZ), ("c6", "c6-ble-server", C6_MHZ), ("esp32", "esp32-ble-server", ESP32_MHZ)] {
        let elf = read(&format!("fixtures/bin/{app}.elf"));
        let mut e = boot_chip(chip, app, |e| assert_eq!(unsafe { esp32sim_ble_virtual(e, elf.as_ptr(), elf.len()) }, 0));
        run_chip(&mut e, mhz, ble_console(chip), 3_000_000, "ble: advertising");
        run_chip(&mut e, mhz, ble_console(chip), 1_000_000, "");
        assert_eq!(power_ms(&e, 0, mhz), 0.0, "{chip}");
    }
}

// ------------------------------------------------------------------ Jumperly patch J76: the strapping pins follow the circuit

/// BOOT of the board on the four chips: GPIO0, on the C3 and the C6 GPIO9.
fn hold_boot(e: &Emu, chip: &str, level: u32) {
    let pin = if chip == "s3" || chip == "esp32" { 0 } else { 9 };
    assert_eq!(unsafe { esp32sim_gpio_set_input(e.0, pin, level) }, 0);
}
/// The ROM waits for a download, and tells it on UART0 and on USB-Serial/JTAG; the program has not started.
fn waits_for_a_download(e: &mut Emu, chip: &str, mhz: u64) {
    let (_, mut text) = run_chip(e, mhz, 0, 300_000, "waiting for download");
    text += &run_chip(e, mhz, 0, 700_000, "").1;
    let banner = match chip { "s3" => "(DOWNLOAD(USB/UART0))", "c3" => "(DOWNLOAD(USB/UART0/1))", "c6" => "(DOWNLOAD(USB/UART0/SDIO_REI_FEO))", _ => "(DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))" };
    let usb = e.uart(3);
    assert!(text.contains(banner) && !text.contains("boot="), "{chip}: {text}");
    assert_eq!(usb.contains("waiting for download"), chip != "esp32", "{chip}: {usb}");
    assert!(!usb.contains("boot="), "{chip}: {usb}");
}

/// BOOT held while the board gets its power or while RESET is let go: download mode, on the real mask ROMs. Without BOOT
/// the next reset starts the program.
#[test]
fn boot_held_at_a_reset_puts_every_chip_into_download_mode() {
    for (chip, _, mhz, port) in POWER_CHIPS {
        let mut e = boot_chip(chip, &format!("{chip}-sleeper"), |_| {});
        hold_boot(&e, chip, 0);
        waits_for_a_download(&mut e, chip, mhz);
        for level in [1, 2] {
            hold_boot(&e, chip, level);
            e.uart(port);
            assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
            let (_, text) = run_chip(&mut e, mhz, port, 1_000_000, "idle");
            assert!(text.contains("(SPI_FAST_FLASH_BOOT)") && text.contains("boot=1 wake=0"), "{chip}: {text}");
            hold_boot(&e, chip, 0);
            assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
            waits_for_a_download(&mut e, chip, mhz);
        }
    }
}

/// The latches sample at that reset alone: a wake from deep sleep and `ESP.restart()` with BOOT held start the program.
#[test]
fn boot_held_while_the_program_restarts_the_chip_changes_nothing() {
    for (chip, _, mhz, port) in POWER_CHIPS {
        let mut e = boot_chip(chip, &format!("{chip}-sleeper"), |_| {});
        run_chip(&mut e, mhz, port, 1_000_000, "idle");
        hold_boot(&e, chip, 0);
        let (_, text) = run_chip(&mut e, mhz, port, 4_500_000, "idle");
        assert!(text.contains("boot=2 wake=4"), "{chip}: {text}");
        let mut e = boot_chip(chip, &format!("{chip}-storage"), |_| {});                    // it restarts itself three times
        run_chip(&mut e, mhz, port, 1_500_000, "boot=1");
        hold_boot(&e, chip, 0);
        let (_, text) = run_chip(&mut e, mhz, port, 4_000_000, "boot=4");
        assert!(!text.contains("DOWNLOAD"), "{chip}: {text}");
    }
}

// ------------------------------------------------------------------ Jumperly patch J75: the ESP8266's radio, deep sleep, the pads

/// The sketch `esp8266-sleeper` with the SDK of the Arduino core. The radio has its power for the first milliseconds
/// of the start and from `WiFi.mode(WIFI_STA)` to `WiFi.forceSleepBegin()`: `WiFi.mode(WIFI_OFF)` alone leaves it on.
/// In deep sleep the pads that the sketch left driven and its PWM let go of their nets, GPIO16 stays high until the
/// timer runs out, and the chip sleeps on until something resets it.
#[test]
fn an_esp8266_counts_its_radio_and_its_sleep_and_lets_go_of_its_pads() {
    take_native_log();
    let pads = |e: &Emu| [2, 4, 5, 12, 16].map(|pin| (unsafe { esp32sim_pin_state(e.0, pin) }) & (OUT | ENABLE));
    let ms = |e: &Emu| [0, 1].map(|which| power_ms(e, which, ESP8266_MHZ));
    let work = |e: &Emu| (unsafe { esp32sim_power(e.0, 2) }) / (ESP8266_MHZ as f64 * 1000.0);
    let mut e = Emu::boot_esp8266("sleeper");
    let (_, text) = run_chip(&mut e, ESP8266_MHZ, 0, 100_000, "idle");
    assert!(text.contains("wake=Power On"), "{text}");
    let (from, worked) = (e.cycles(), work(&e));
    run_chip(&mut e, ESP8266_MHZ, 0, 1_000_000, "radio");
    let start = ms(&e)[0];
    assert!((2.0..10.0).contains(&start), "{start} ms");
    let waiting = (work(&e) - worked) * (ESP8266_MHZ * 1000) as f64 / (e.cycles() - from) as f64;
    assert!(waiting < 0.02, "delay() leaves the core to wait: {waiting}");
    assert_eq!([4, 5].map(|which| unsafe { esp32sim_power(e.0, which) }), [80.0, 0.0]);
    run_chip(&mut e, ESP8266_MHZ, 0, 2_000_000, "off");
    run_chip(&mut e, ESP8266_MHZ, 0, 1_000_000, "sleep");
    let radio = ms(&e)[0] - start;
    assert!((1250.0..1500.0).contains(&radio), "{radio} ms from the mode to the end of the 250 ms after it");
    assert_eq!(pads(&e), [ENABLE, OUT | ENABLE, ENABLE, ENABLE, 0]);
    assert!(pwm_events(&mut e).last().is_some_and(|w| w.1 == 12 && w.2));

    let (_, text) = run_chip(&mut e, ESP8266_MHZ, 0, 1_100_000, "");                       // the SDK sleeps 100 ms after the call
    assert_eq!((text.trim(), pads(&e)), ("", [0, 0, 0, 0, OUT | ENABLE]));
    assert!(pwm_events(&mut e).last().is_some_and(|w| w.1 == 12 && !w.2));
    let asleep = ms(&e)[1];
    assert!((995.0..1005.0).contains(&asleep), "{asleep} ms");
    run_chip(&mut e, ESP8266_MHZ, 0, 1_500_000, "");
    assert_eq!((ms(&e)[1] - asleep, pads(&e)), (1500.0, [0, 0, 0, 0, ENABLE]), "GPIO16 is low and nothing resets the chip");

    assert_eq!(unsafe { esp32sim_reset(e.0) }, 0);
    let (_, text) = run_chip(&mut e, ESP8266_MHZ, 0, 100_000, "idle");
    assert!(text.contains("wake=Deep-Sleep Wake"), "{text}");
    run_chip(&mut e, ESP8266_MHZ, 0, 100_000, "");
    let after = ms(&e);
    assert_eq!((after[1] - asleep, pads(&e)), (1500.0, [ENABLE, OUT | ENABLE, ENABLE, ENABLE, 0]));
    assert!((2.0..10.0).contains(&(after[0] - radio - start)), "{after:?}: the start");
}
