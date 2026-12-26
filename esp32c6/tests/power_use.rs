/// LP_AON and the PMU (IDF v5.5.5 soc/esp32c6/register/soc/lp_aon_reg.h, pmu_reg.h): what the drivers of
/// the pads' hold and of the deep sleep write.
mod chip {
    pub use esp32c6::jumperly::{state, PinWatch};
    pub use esp32c6::Machine;
    use emu_core::Bus;

    pub const GPIO: u32 = 0x6009_1000;
    /// PMU_RF_PWC_REG, and the values ESP-IDF's driver writes for a connected station (the sketch
    /// `c6-wifi-home` of the Arduino core 3.3.12): the PHY on, off.
    pub const RADIO: (u32, u32, u32) = (0x600b_0154, 0xfc00_0000, 0x0c00_0000);
    pub const RTC_PAD: u8 = 5;
    /// PMU_SLP_WAKEUP_CNTL0_REG: SLEEP_REQ, bit 31.
    pub const SLEEP: u32 = 0x600b_0120;
    /// The LEDC with its clock of PCR, its timer 0 (1 kHz at 8 bits), the matrix signal of channel 0 and the pads'
    /// selectors (src/pwm.rs).
    pub const LEDC: u32 = 0x6000_7000;
    pub const LEDC_TIMER: &[(u32, u32)] = &[(0x6009_6034, 1), (0x6009_6038, 1 << 22 | 1 << 20), (LEDC + 0xa0, 80_000 << 5 | 8 | 1 << 26)];
    pub const PWM_SIGNAL: u32 = 0;
    pub const OUT_SEL: u32 = GPIO + 0x554;
    pub const DIGITAL_PAD: u8 = 18;
    pub const DIGITAL_HOLDS_ASLEEP: bool = true;
    /// A wake source the model lacks, in the wake enables: PMU_EXT1_WAKEUP_EN.
    pub const OTHER_WAKE: u32 = 1 << 1;
    pub const BUS_MHZ: f64 = 160.0;
    pub const WAIT: u32 = 0x4080_0040;
    /// PCR_SYSCLK_CONF_REG, PCR_CPU_FREQ_CONF_REG.
    const SYSCLK: u32 = 0x6009_6110;
    const FREQ: u32 = 0x6009_6118;
    pub const CLOCKS: &[(&[(u32, u32)], u32)] = &[
        (&[], 40), (&[(SYSCLK, 1 << 16)], 160), (&[(FREQ, 1 << 8)], 80), (&[(FREQ, 1 << 16)], 120),
        (&[(SYSCLK, 0), (FREQ, 0)], 40), (&[(FREQ, 3)], 10), (&[(SYSCLK, 2 << 16), (FREQ, 0)], 17),
    ];
    /// The clock of `BUS_MHZ`. The model runs at it whatever the registers say.
    pub const FULL_SPEED: &[(u32, u32)] = &[(SYSCLK, 1 << 16), (FREQ, 0)];
    pub fn cpu_mhz(m: &Machine) -> u32 { esp32c6::jumperly::cpu_mhz(&m.bus.periph) }
    pub fn notes(m: &mut Machine) -> Vec<String> { m.bus.sleep_notes.take() }

    /// `j .` at the start, `wfi; j .-4` at `WAIT`.
    pub fn loaded() -> Machine {
        let mut m = esp32c6::machine([0; 6], 4 << 20);
        esp_soc::SocBus::load_bytes(&mut m.bus, 0x4080_0000, &0x0000_006fu32.to_le_bytes()).unwrap();
        esp_soc::SocBus::load_bytes(&mut m.bus, WAIT, &0xffdf_f06f_1050_0073u64.to_le_bytes()).unwrap();
        m.cores[0].pc = 0x4080_0000;
        m
    }
    /// `loaded`, on its way.
    pub fn machine() -> Machine {
        let mut m = loaded();
        m.run(1000);
        m
    }
    /// LP_AON_GPIO_HOLD0_REG, every pad.
    pub fn hold(m: &mut Machine, pad: u8, on: bool) {
        let v = m.bus.read32(0x600b_102c).unwrap();
        m.bus.write32(0x600b_102c, if on { v | 1 << pad } else { v & !(1 << pad) }).unwrap();
    }
    /// The C6 has no such switch (SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP).
    pub fn autohold(_: &mut Machine) {}
    pub fn chip_reset(m: &mut Machine) { m.bus.periph.lpsys = esp32c6::periph::LpSys::new(); }
    /// `pmu_sleep_start` with a timer alarm `ticks` ahead and other `wakes` (tests/deep_sleep.rs).
    pub fn sleep(m: &mut Machine, ticks: u64, wakes: u32) {
        let target = m.bus.periph.lpsys.slow_ticks + ticks;
        m.bus.write32(0x600b_0c00, target as u32).unwrap();
        m.bus.write32(0x600b_0c04, (target >> 32) as u32 | 1 << 31).unwrap();
        m.bus.write32(0x600b_0068, 1 << 31).unwrap();
        m.bus.write32(0x600b_1024, 1).unwrap();
        m.bus.write32(0x600b_0128, 1 << 4 | wakes).unwrap();
        m.bus.write32(0x600b_0120, 1 << 31).unwrap();
    }
    /// The same without the flag of RTC_SLEEP_MODE_REG.
    pub fn light_sleep(m: &mut Machine) { m.bus.write32(0x600b_0120, 1 << 31).unwrap(); }
}
include!("../../tests/power_use.rs");
