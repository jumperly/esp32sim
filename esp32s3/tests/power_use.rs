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
    /// RTC_CNTL_STATE0_REG: SLEEP_EN, bit 31.
    pub const SLEEP: u32 = RTC + 0x18;
    /// The LEDC, its timer 0 (1 kHz at 8 bits off the crystal), the matrix signal of channel 0 and the pads' selectors.
    pub const LEDC: u32 = 0x6001_9000;
    pub const LEDC_TIMER: &[(u32, u32)] = &[(LEDC + 0xd0, 3), (LEDC + 0xa0, 40_000 << 4 | 8 | 1 << 25)];
    pub const PWM_SIGNAL: u32 = 73;
    pub const OUT_SEL: u32 = GPIO + 0x554;
    pub const DIGITAL_PAD: u8 = 38;
    pub const DIGITAL_HOLDS_ASLEEP: bool = false;
    /// A wake source the model lacks, in the wake enables: RTC_EXT1_TRIG_EN.
    pub const OTHER_WAKE: u32 = 1 << 1;
    pub const BUS_MHZ: f64 = 240.0;
    pub const WAIT: u32 = 0x4038_0040;
    /// SYSTEM_SYSCLK_CONF_REG, SYSTEM_CPU_PER_CONF_REG.
    const SYSCLK: u32 = 0x600c_0060;
    const PERIOD: u32 = 0x600c_0010;
    /// The clock at reset is the crystal's by 2.
    pub const CLOCKS: &[(&[(u32, u32)], u32)] = &[
        (&[], 20), (&[(SYSCLK, 1 << 10), (PERIOD, 4)], 80), (&[(PERIOD, 5)], 160), (&[(PERIOD, 6)], 240),
        (&[(SYSCLK, 0)], 40), (&[(SYSCLK, 3)], 10), (&[(SYSCLK, 2 << 10)], 17),
    ];
    /// The clock of `BUS_MHZ`. The model runs at it whatever the registers say.
    pub const FULL_SPEED: &[(u32, u32)] = &[(SYSCLK, 1 << 10), (PERIOD, 6)];
    pub fn cpu_mhz(m: &Machine) -> u32 { esp32s3::jumperly::cpu_mhz(&m.bus.periph) }
    pub fn notes(m: &mut Machine) -> Vec<String> { m.bus.sleep_notes.take() }

    /// `j .` at the start, `waiti 0; j .-3` at `WAIT`.
    pub fn loaded() -> Machine {
        let mut m = esp32s3::machine([0; 6]);
        esp_soc::SocBus::load_bytes(&mut m.bus, 0x4038_0000, &[0x06, 0xff, 0xff]).unwrap();
        esp_soc::SocBus::load_bytes(&mut m.bus, WAIT, &[0x00, 0x70, 0x00, 0x46, 0xfe, 0xff]).unwrap();
        m.cores[0].pc = 0x4038_0000;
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
