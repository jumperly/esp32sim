/// RTC_CNTL and RTC_IO (IDF v5.5.5 soc/esp32/register/soc/rtc_cntl_reg.h, rtc_io_reg.h): what the drivers of
/// the pads' hold and of the deep sleep write.
mod chip {
    pub use esp32::jumperly::{state, PinWatch};
    pub use esp32::Machine;
    use emu_core::Bus;

    pub const GPIO: u32 = 0x3ff4_4000;
    const RTC: u32 = 0x3ff4_8000;
    /// RTC_CNTL_ANA_CONF_REG, and the values ESP-IDF's driver writes for a connected station (the sketch
    /// `esp32-wifi` of the Arduino core 3.3.12): the PHY on, off.
    pub const RADIO: (u32, u32, u32) = (0x3ff4_8030, 0xf880_0000, 0x2080_0000);
    /// GPIO4 is TOUCH_PAD0, GPIO18 a digital pad.
    pub const RTC_PAD: u8 = 4;
    /// RTC_CNTL_STATE0_REG: SLEEP_EN, bit 31.
    pub const SLEEP: u32 = RTC + 0x18;
    /// The LEDC with its clock of DPORT, the high-speed timer 0 (5 kHz at 8 bits), the matrix signal of its channel 0
    /// and the pads' selectors (src/pwm.rs).
    pub const LEDC: u32 = 0x3ff5_9000;
    pub const LEDC_TIMER: &[(u32, u32)] = &[(0x3ff0_00c0, 1 << 11), (0x3ff0_00c4, 0), (LEDC + 0x140, 8 | 16_000 << 5 | 1 << 25)];
    pub const PWM_SIGNAL: u32 = 71;
    pub const OUT_SEL: u32 = GPIO + 0x530;
    pub const DIGITAL_PAD: u8 = 18;
    pub const DIGITAL_HOLDS_ASLEEP: bool = false;
    /// A wake source the model lacks, in the wake enables: RTC_EXT1_TRIG_EN.
    pub const OTHER_WAKE: u32 = 1 << 1;
    pub const BUS_MHZ: f64 = 240.0;
    pub const WAIT: u32 = 0x4008_0040;
    /// RTC_CNTL_CLK_CONF_REG, DPORT_CPU_PER_CONF_REG, SYSCON_SYSCLK_CONF_REG.
    const CLK: u32 = 0x3ff4_8070;
    const PERIOD: u32 = 0x3ff0_003c;
    const SYSCLK: u32 = 0x3ff6_6000;
    pub const CLOCKS: &[(&[(u32, u32)], u32)] = &[
        (&[], 40), (&[(CLK, 1 << 27)], 80), (&[(PERIOD, 1)], 160), (&[(PERIOD, 2)], 240),
        (&[(CLK, 0)], 40), (&[(SYSCLK, 1)], 20), (&[(SYSCLK, 3)], 10), (&[(CLK, 2 << 27), (SYSCLK, 0)], 8),
    ];
    /// The clock of `BUS_MHZ`.
    pub const FULL_SPEED: &[(u32, u32)] = &[(CLK, 1 << 27), (PERIOD, 2)];
    pub fn cpu_mhz(m: &Machine) -> u32 { esp32::jumperly::cpu_mhz(&m.bus.periph) }
    pub fn notes(m: &mut Machine) -> Vec<String> {
        let mut lines = m.bus.sleep_notes.take();
        if m.bus.take_unmodelled_wake() { lines.push("[emu] deep sleep: another source".into()); }   // the line is the host layer's
        lines
    }

    /// `j .` at the start, `waiti 0; j .-3` at `WAIT`.
    pub fn loaded() -> Machine {
        let mut m = esp32::machine([0; 6], 0);
        esp_soc::SocBus::load_bytes(&mut m.bus, 0x4008_0000, &[0x06, 0xff, 0xff]).unwrap();
        esp_soc::SocBus::load_bytes(&mut m.bus, WAIT, &[0x00, 0x70, 0x00, 0x46, 0xfe, 0xff]).unwrap();
        m.cores[0].pc = 0x4008_0000;
        m
    }
    /// `loaded`, on its way.
    pub fn machine() -> Machine {
        let mut m = loaded();
        m.run(1000);
        m
    }
    fn set(m: &mut Machine, reg: u32, bits: u32, on: bool) {
        let v = m.bus.read32(reg).unwrap();
        m.bus.write32(reg, if on { v | bits } else { v & !bits }).unwrap();
    }
    /// RTC_IO_TOUCH_PAD0_REG.HOLD; RTC_IO_DIG_PAD_HOLD_REG, bit 11 for GPIO18 (hal/gpio_ll.h:680).
    pub fn hold(m: &mut Machine, pad: u8, on: bool) {
        if pad == RTC_PAD { set(m, 0x3ff4_8494, 1 << 31, on) } else { set(m, 0x3ff4_8474, 1 << 11, on) }
    }
    /// RTC_CNTL_DIG_ISO_REG: DG_PAD_FORCE_UNHOLD off, DG_PAD_AUTOHOLD_EN on.
    pub fn autohold(m: &mut Machine) {
        set(m, RTC + 0x88, 1 << 14, false);
        set(m, RTC + 0x88, 1 << 11, true);
    }
    pub fn chip_reset(m: &mut Machine) { m.bus.chip_reset(); }
    /// `rtc_sleep_start` with a timer alarm `ticks` ahead and other `wakes` (src/sleep.rs).
    pub fn sleep(m: &mut Machine, ticks: u64, wakes: u32) {
        let target = m.bus.periph.rtc.0.slow_ticks + ticks;
        m.bus.write32(RTC + 0x04, target as u32).unwrap();
        m.bus.write32(RTC + 0x08, (target >> 32) as u32).unwrap();
        m.bus.write32(RTC + 0x38, (1 << 3 | wakes) << 11).unwrap();
        m.bus.write32(RTC + 0x84, 1 << 31).unwrap();
        m.bus.write32(RTC + 0x18, 1 << 31).unwrap();
    }
    /// The same without DIG_PWC.DG_WRAP_PD_EN.
    pub fn light_sleep(m: &mut Machine) { m.bus.write32(RTC + 0x18, 1 << 31).unwrap(); }
}
include!("../../tests/power_use.rs");

/// The pulls of an RTC pad are in RTC_IO (`pinMode(4, INPUT_PULLUP)`: RTC_IO_TOUCH_PAD0_REG.RUE) and stay
/// while the RTC peripherals have power, as for an EXT0 wake by a button to ground; ESP-IDF powers them
/// down for a timer wake (RTC_CNTL_PWC_REG.PD_EN).
#[test]
fn a_pull_of_an_rtc_pad_stays_with_the_rtc_peripherals() {
    for (pwc, pull) in [(0, chip::state::PULL_UP), (1 << 20, 0)] {
        let mut m = driving();
        m.bus.write32(0x3ff4_8494, 1 << 27).unwrap();
        m.bus.write32(0x3ff4_8080, pwc).unwrap();
        m.bus.pin_watch.as_mut().unwrap().events.clear();
        chip::sleep(&mut m, 50, 0);
        let shown: Vec<_> = std::mem::take(&mut m.bus.pin_watch.as_mut().unwrap().events).into_iter().map(|(_, pin, s)| (pin, s & 0xffff)).collect();
        assert_eq!(shown, [(4, pull), (18, 0)], "PWC {pwc:#x}");
    }
}

/// `dacWrite(25, 128)` (RTC_IO_PAD_DAC1_REG: PDAC1_DAC, XPD_DAC, DAC_XPD_FORCE): the converter goes off with the RTC
/// peripherals, which ESP-IDF powers down for a timer wake, and stays with them otherwise.
#[test]
fn a_dac_is_off_in_deep_sleep_without_the_rtc_peripherals() {
    for (pwc, off) in [(1 << 20, true), (0, false)] {
        let mut m = driving();
        m.bus.write32(0x3ff4_8484, 128 << 19 | 1 << 18 | 1 << 17 | 1 << 10).unwrap();
        assert_eq!(m.bus.periph.adc.take_dac_changes(), [(25, 1656)]);
        m.bus.write32(0x3ff4_8080, pwc).unwrap();
        esp_soc::SocBus::take_slice_yield(&mut m.bus);
        chip::sleep(&mut m, 50, 0);
        assert!(esp_soc::SocBus::take_slice_yield(&mut m.bus), "the host is told now");
        let told = if off { vec![(25, u32::MAX)] } else { vec![] };
        assert_eq!(m.bus.periph.adc.take_dac_changes(), told, "PWC {pwc:#x}");
        wake(&mut m);
        assert!(m.bus.periph.adc.take_dac_changes().is_empty(), "the next program finds it so");
    }
}

/// RTC_CNTL_STORE4..7 (+0xb0..0xbc) and the registers after them, RTC_CNTL_EXT_WAKEUP1_REG (+0xcc) among them, are
/// apart: ESP-IDF ends the hold of every pad that EXT1 names after a deep sleep (`esp_deep_sleep_wakeup_io_reset`),
/// and the mask ROM keeps a CRC of the RTC memory in STORE7.
#[test]
fn the_store_registers_are_apart_from_the_wake_pins() {
    let mut m = chip::machine();
    let all: Vec<u32> = (0x3ff4_80b0..=0x3ff4_80cc).step_by(4).collect();
    for (i, &a) in all.iter().enumerate() { m.bus.write32(a, 0x1111 * (i as u32 + 1)).unwrap(); }
    for (i, &a) in all.iter().enumerate() { assert_eq!(m.bus.read32(a), Ok(0x1111 * (i as u32 + 1)), "{a:x}"); }
}
