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
    pub const DIGITAL_PAD: u8 = 18;
    pub const DIGITAL_HOLDS_ASLEEP: bool = true;
    /// A wake source the model lacks, in the wake enables: PMU_EXT1_WAKEUP_EN.
    pub const OTHER_WAKE: u32 = 1 << 1;
    pub fn notes(m: &mut Machine) -> Vec<String> { m.bus.sleep_notes.take() }

    pub fn machine() -> Machine {
        let mut m = esp32c6::machine([0; 6], 4 << 20);
        esp_soc::SocBus::load_bytes(&mut m.bus, 0x4080_0000, &0x0000_006fu32.to_le_bytes()).unwrap();   // j .
        m.cores[0].pc = 0x4080_0000;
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
