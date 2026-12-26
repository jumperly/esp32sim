/// RTC_CNTL (IDF v5.5.5 soc/esp32s3/register/soc/rtc_cntl_reg.h): what the drivers of the pads' hold and of
/// the deep sleep write.
mod chip {
    pub use esp32s3::jumperly::{state, PinWatch};
    pub use esp32s3::Machine;
    use emu_core::Bus;

    pub const GPIO: u32 = 0x6000_4000;
    const RTC: u32 = 0x6000_8000;
    /// RTC_CNTL_ANA_CONF_REG, and the values ESP-IDF's driver writes for a connected station (the sketch
    /// `wifi-home` of the Arduino core 3.3.12): the PHY on, off.
    pub const RADIO: (u32, u32, u32) = (0x6000_8034, 0xf840_0000, 0x2040_0000);
    pub const RTC_PAD: u8 = 5;
    pub const DIGITAL_PAD: u8 = 38;
    pub const DIGITAL_HOLDS_ASLEEP: bool = false;
    /// A wake source the model lacks, in the wake enables: RTC_EXT1_TRIG_EN.
    pub const OTHER_WAKE: u32 = 1 << 1;
    pub fn notes(m: &mut Machine) -> Vec<String> { m.bus.sleep_notes.take() }

    pub fn machine() -> Machine {
        let mut m = esp32s3::machine([0; 6]);
        esp_soc::SocBus::load_bytes(&mut m.bus, 0x4038_0000, &[0x06, 0xff, 0xff]).unwrap();   // j .
        m.cores[0].pc = 0x4038_0000;
        m.run(1000);
        m
    }
    fn set(m: &mut Machine, reg: u32, bits: u32, on: bool) {
        let v = m.bus.read32(reg).unwrap();
        m.bus.write32(reg, if on { v | bits } else { v & !bits }).unwrap();
    }
    /// RTC_CNTL_PAD_HOLD_REG, RTC_CNTL_DIG_PAD_HOLD_REG.
    pub fn hold(m: &mut Machine, pad: u8, on: bool) {
        if pad <= 21 { set(m, RTC + 0xd8, 1 << pad, on) } else { set(m, RTC + 0xdc, 1 << (pad - 21), on) }
    }
    /// RTC_CNTL_DIG_ISO_REG: DG_PAD_FORCE_UNHOLD off, DG_PAD_AUTOHOLD_EN on.
    pub fn autohold(m: &mut Machine) {
        set(m, RTC + 0x94, 1 << 14, false);
        set(m, RTC + 0x94, 1 << 11, true);
    }
    pub fn chip_reset(m: &mut Machine) { m.bus.periph.rtc.chip_reset(); }
    /// `rtc_sleep_start` with a timer alarm `ticks` ahead and other `wakes` (tests/deep_sleep.rs).
    pub fn sleep(m: &mut Machine, ticks: u64, wakes: u32) {
        m.bus.flush_ticks();
        let target = m.bus.periph.rtc.slow_ticks + ticks;
        m.bus.write32(RTC + 0x04, target as u32).unwrap();
        m.bus.write32(RTC + 0x08, (target >> 32) as u32 | 1 << 16).unwrap();
        m.bus.write32(RTC + 0x3c, (1 << 3 | wakes) << 15).unwrap();
        m.bus.write32(RTC + 0x90, 1 << 31).unwrap();
        m.bus.write32(RTC + 0x18, 1 << 31).unwrap();
    }
    /// The same without DIG_PWC.DG_WRAP_PD_EN.
    pub fn light_sleep(m: &mut Machine) { m.bus.write32(RTC + 0x18, 1 << 31).unwrap(); }
}
include!("../../tests/power_use.rs");
