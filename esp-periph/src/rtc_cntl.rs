use crate::device::{Device, WriteEffect};
use crate::regram::RegRam;
use emu_core::ClockDomain;

// ------------------------------------------------------------------ RTC controller
/// Reset causes (RTC_CNTL_RESET_CAUSE_PROCPU), as the ROM prints them.
pub const RST_POWERON: u32 = 1; pub const RST_SW_SYS: u32 = 3; pub const RST_RTCWDT_SYS: u32 = 9; pub const RST_SW_CPU: u32 = 12;
pub const RST_RTCWDT_CPU: u32 = 13; pub const RST_RTCWDT_RTC: u32 = 16; pub const RST_DEEPSLEEP: u32 = 5;
pub fn reset_cause_name(c: u32) -> &'static str {
    match c { 1 => "POWERON", 3 => "RTC_SW_SYS_RESET", 5 => "DEEPSLEEP", 7 => "TG0WDT_SYS_RESET", 8 => "TG1WDT_SYS_RESET", 9 => "RTCWDT_SYS_RESET", 11 => "TG0WDT_CPU_RESET",
            12 => "RTC_SW_CPU_RESET", 13 => "RTCWDT_CPU_RESET", 15 => "RTCWDT_BROWN_OUT_RESET", 16 => "RTCWDT_RTC_RESET", 17 => "TG1WDT_CPU_RESET", 18 => "SUPER_WDT_RESET", _ => "?" }
}

/// RTC_CNTL: reset control, slow-clock time and the RTC watchdog.
/// WDTCONFIG0..WDTWPROTECT live at 0x98..0xb0 on S3 and 0x90..0xa8 on C3.
/// `esp_restart()` on ESP-IDF 5.x arms this watchdog and spins until it resets the chip.
pub struct RtcCntl { pub ram: RegRam, pub slow_ticks: u64, pub time_latch: u64, pub sw_reset: bool, pub reset_cause: u32,
                     wdt_base: u32, wdt_count: u64, wdt_stage: usize, wdt_unlocked: bool,
                     /// S3 only: the SENS block at +0x800 converts on SAR_MEAS1_START (see `sens_meas`); the chip refreshes
                     /// `now_cycles` before each access so a waveform source is sampled at the right emulated time.
                     pub sens_adc: bool, pub analog: crate::analog::AnalogInputs, pub now_cycles: u64,
                     /// Jumperly patch J30: the S3's die temperature for SENS_SAR_TSENS_CTRL (+0x850); the chip
                     /// sets `chip_temp.dac` from its analog I2C master before a read.
                     pub chip_temp: crate::ChipTemp,
                     /// S3 and C3 only (`DeepSleepRegs`); `None` on the classic chip, which models its own.
                     deep_sleep_regs: Option<DeepSleepRegs>,
                     /// SLEEP_EN was set with DIG_PWC.DG_WRAP_PD_EN: the digital domain is off until a wake resets it.
                     pub deep_sleep: bool }

/// Where the S3 and C3 differ for deep sleep: RTC_CNTL_DIG_PWC_REG (DG_WRAP_PD_EN, bit 31) and
/// RTC_CNTL_SLP_WAKEUP_CAUSE_REG (WAKEUP_CAUSE, bits 16:0). IDF v5.5.5
/// soc/esp32s3/register/soc/rtc_cntl_reg.h:1774-1780, 3217-3223 (0x90, 0x130);
/// soc/esp32c3/register/soc/rtc_cntl_reg.h:1327-1333, 2171-2177 (0x88, 0xf8). Both chips share
/// SLP_TIMER0/1 (0x04/0x08), STATE0 (0x18) and WAKEUP_STATE (0x3c). IDF v4.4.8 (Arduino-ESP32 2.x),
/// soc/esp32s3/include/soc/rtc_cntl_reg.h and soc/esp32c3/include/soc/rtc_cntl_reg.h, has the same
/// offsets and bits, and enters deep sleep the same way (sleep_modes.c:598-614).
#[derive(Clone, Copy)]
struct DeepSleepRegs { dig_pwc: u32, wakeup_cause: u32 }

impl RtcCntl {
    pub fn preset_after_bootloader(&mut self) { self.ram.write(0xc0, 0xFFD7_0028); self.ram.write(0xc4, 0xFF0F_00F0); }
    /// Jumperly patch J69: the RTC domain after a chip reset (EN, power): its registers and its timer start
    /// again, with the cause POWERON; what the board feeds into the chip stays.
    pub fn chip_reset(&mut self) {
        let fresh = Self::with_wdt_base(self.wdt_base);
        let old = std::mem::replace(self, fresh);
        (self.sens_adc, self.deep_sleep_regs) = (old.sens_adc, old.deep_sleep_regs);
        (self.analog, self.now_cycles, self.chip_temp) = (old.analog, old.now_cycles, old.chip_temp);
    }
    /// Jumperly patch J69: what any reset ends in the registers it keeps, before the next program changes other
    /// bits of theirs: the request to sleep (STATE0.SLEEP_EN) and the radio's power (`esp_soc::power::RTC_RF_POWER` of
    /// ANA_CONF, at `ana_conf`: a crash leaves it on).
    pub fn after_reset(&mut self, ana_conf: u32) {
        self.ram.write(0x18, self.ram.read(0x18) & !(1 << 31));
        self.ram.write(ana_conf, self.ram.read(ana_conf) & !(1 << 28 | 1 << 27));
    }
    fn request_reset(&mut self, cause: u32) { if !self.sw_reset { self.sw_reset = true; self.reset_cause = cause; } }
    /// Advance the watchdog by RTC slow-clock ticks. Deep sleep of the S3 and the C3 pauses it with
    /// WDT_PAUSE_IN_SLP (bit 9, IDF v5.5.5 soc/<chip>/register/soc/rtc_cntl_reg.h; Jumperly patch J69).
    pub fn wdt_tick(&mut self, ticks: u64) {
        let conf0 = self.ram.read(self.wdt_base);
        if conf0 & (1 << 31) == 0 || self.deep_sleep && conf0 & (1 << 9) != 0 { return; }
        self.wdt_count += ticks;
        while self.wdt_stage < 4 {
            let timeout = self.ram.read(self.wdt_base + 4 + 4 * self.wdt_stage as u32) as u64;
            let action = (conf0 >> (28 - 3 * self.wdt_stage as u32)) & 7;
            if action == 0 { self.wdt_stage += 1; continue; }              // stage disabled: skip
            if self.wdt_count < timeout { break; }
            self.wdt_count = 0; self.wdt_stage += 1;
            match action {
                1 => { self.ram.write(0x44, self.ram.read(0x44) | (1 << 3)); }   // INT_RAW.WDT
                2 => self.request_reset(RST_RTCWDT_CPU),
                3 => self.request_reset(RST_RTCWDT_SYS),
                4 => self.request_reset(RST_RTCWDT_RTC),
                _ => {}
            }
            if self.sw_reset { break; }
        }
        if self.wdt_stage >= 4 { self.wdt_stage = 0; }
    }
    pub fn new() -> Self { let mut r = Self::with_wdt_base(0x98); r.sens_adc = true; r.deep_sleep_regs = Some(DeepSleepRegs { dig_pwc: 0x90, wakeup_cause: 0x130 }); r }
    pub fn new_c3() -> Self { let mut r = Self::with_wdt_base(0x90); r.deep_sleep_regs = Some(DeepSleepRegs { dig_pwc: 0x88, wakeup_cause: 0xf8 }); r }
    pub fn with_wdt_base(wdt_base: u32) -> Self {
        let mut r = RtcCntl { ram: RegRam::new(), slow_ticks: 0, time_latch: 0, sw_reset: false, reset_cause: RST_POWERON, wdt_base, wdt_count: 0, wdt_stage: 0, wdt_unlocked: false,
                              sens_adc: false, analog: crate::analog::AnalogInputs::new(240_000_000), now_cycles: 0,
                              chip_temp: Default::default(), deep_sleep_regs: None, deep_sleep: false };
        r.ram.write(0x38, 1 | (1 << 6));           // RESET_STATE: reset cause POWERON for both CPUs
        r.ram.write(0x74, 0);                        // CLK_CONF
        r
    }
    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x10 => self.time_latch as u32, 0x14 => (self.time_latch >> 32) as u32,
            0xc => self.ram.read(off) | (1 << 30),  // TIME_UPDATE: valid
            0x1fc => 0x2007270,
            // SENS_SAR_TSENS_CTRL (SENS block at +0x800; IDF v5.5.5 soc/esp32s3/register/soc/sens_reg.h:475,
            // :514-523): TSENS_READY (bit 8) always set, which `temperature_sensor_ll_get_raw_value` polls
            // (hal/esp32s3/include/hal/temperature_sensor_ll.h:101-108). Jumperly patch J30: with the model on,
            // TSENS_OUT [7:0] is the code for the host's temperature instead of upstream's 0x80 (35 °C).
            0x850 => (self.ram.read(off) & !0x1ff) | (1 << 8) | if self.chip_temp.on { self.chip_temp.tsens_code() } else { 0x80 },
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        let wdt = self.wdt_base;
        match off {
            0x0 => { if v & (1 << 31) != 0 { self.request_reset(RST_SW_SYS); } else if v & (1 << 5) != 0 { self.request_reset(RST_SW_CPU); } self.ram.write(off, v & !((1 << 31) | (1 << 5))); }   // OPTIONS0.SW_SYS_RST / SW_PROCPU_RST
            0xc => { if v & (1 << 31) != 0 { self.time_latch = self.slow_ticks; } self.ram.write(off, v); }
            0x18 if self.deep_sleep_regs.is_some() => { self.ram.write(off, v); if v & (1 << 31) != 0 { self.enter_deep_sleep(); } }
            0x80c | 0x830 if self.sens_adc => self.sens_meas(off, v),
            _ if off == wdt + 0x18 => { self.wdt_unlocked = v == 0x50D8_3AA1; self.ram.write(off, v); }
            _ if (wdt..=wdt + 0x10).contains(&off) => { if self.wdt_unlocked { if off == wdt && (v ^ self.ram.read(wdt)) & (1 << 31) != 0 { self.wdt_count = 0; self.wdt_stage = 0; } self.ram.write(off, v); } }
            _ if off == wdt + 0x14 => { if self.wdt_unlocked && v & (1 << 31) != 0 { self.wdt_count = 0; self.wdt_stage = 0; } }   // WDTFEED
            _ => self.ram.write(off, v),
        }
    }
}

/// Deep sleep on the S3 and C3. IDF v5.5.5 enters it from `rtc_sleep_start` (S3,
/// esp_hw_support/port/esp32s3/rtc_sleep.c:269-284) or `rtc_deep_sleep_start` (C3,
/// port/esp32c3/rtc_sleep.c:280-355): WAKEUP_ENA, then STATE0.SLEEP_EN, then a poll of INT_RAW that
/// only a light sleep returns from. `rtc_sleep_init` set DIG_PWC.DG_WRAP_PD_EN for a deep sleep
/// (rtc_sleep.c:224-232 on the S3, :211-221 on the C3). Only the RTC timer wakes the chip here.
/// Entry is synchronous at SLEEP_EN; analog sequencing and delays are not simulated.
impl RtcCntl {
    fn enter_deep_sleep(&mut self) {
        let Some(regs) = self.deep_sleep_regs else { return };
        if self.ram.read(regs.dig_pwc) & (1 << 31) == 0 { return; }   // light sleep is not modelled
        self.deep_sleep = true;
        self.timer_wake();   // an alarm already past wakes at once
    }
    /// The RTC timer alarm: SLP_TIMER0 and SLP_TIMER1[15:0] hold the target and SLP_TIMER1 bit 16
    /// (MAIN_TIMER_ALARM_EN) enables it, as `rtc_cntl_ll_set_wakeup_timer` writes them
    /// (hal/esp32s3/include/hal/rtc_cntl_ll.h:22-29, hal/esp32c3/include/hal/rtc_cntl_ll.h:18-25).
    /// RTC_TIMER_TRIG_EN is bit 3 of WAKEUP_ENA, WAKEUP_STATE[31:15] (esp_hw_support/port/esp32s3/
    /// include/soc/rtc.h:678; port/esp32c3/include/soc/rtc.h:665). The wake resets the digital
    /// domain with DEEPSLEEP_RESET and leaves the cause in SLP_WAKEUP_CAUSE, where
    /// `esp_sleep_get_wakeup_cause` reads it.
    fn timer_wake(&mut self) {
        let Some(regs) = self.deep_sleep_regs else { return };
        let (timer1, ena) = (self.ram.read(0x08), self.ram.read(0x3c) >> 15);
        if ena & (1 << 3) == 0 || timer1 & (1 << 16) == 0 { return; }
        if self.slow_ticks < (u64::from(timer1 & 0xffff) << 32 | u64::from(self.ram.read(0x04))) { return; }
        self.ram.write(regs.wakeup_cause, 1 << 3);
        self.ram.write(0x18, self.ram.read(0x18) & !(1 << 31));
        self.request_reset(RST_DEEPSLEEP);
    }
}

impl RtcCntl {
    /// The 12-bit ADC1 code a typical S3 gives for `volts` at `atten`: the inverse of the ESP-IDF
    /// v5.5.5 calibration in `sar_adc` (Jumperly patch J50; the code whose calibrated reading is
    /// nearest), saturating at 4095, so analogReadMilliVolts() on the firmware reports the injected
    /// voltage. Noise, INL beyond Espressif's fitted curve and chip-to-chip spread are not modelled.
    pub fn s3_adc_code(volts: f32, atten: u32) -> u32 {
        crate::sar_adc::voltage_code(volts, atten, crate::sar_adc::Calibration::S3Adc1)
    }
    /// SENS_SAR_MEAS1_CTRL2 (IDF adc_ll_rtc_start_convert / _convert_is_done / _get_convert_value):
    /// EN_PAD [30:19] picks the ADC1 channel, START [17] rising runs one conversion, DONE [16]
    /// and DATA [15:0] carry the result. ADC1 channel n is GPIO n+1 on the S3; the channel's
    /// attenuation is SENS_SAR_ATTEN1 (+0x814) bits [2n+1:2n]. ADC2 uses CTRL2 +0x830,
    /// ATTEN2 +0x838 and GPIO n+11. Both convert instantaneously.
    fn sens_meas(&mut self, off: u32, v: u32) {
        let prev = self.ram.read(off);
        let out = crate::sar_adc::sens_oneshot(prev, v & !0xffff, || {
            let pads = (v >> 19) & 0xfff;
            let code = if pads == 0 { 0 } else {
                let ch = pads.trailing_zeros();
                let adc2 = off == 0x830;
                let atten = (self.ram.read(if adc2 { 0x838 } else { 0x814 }) >> (2 * ch)) & 3;
                if ch >= 10 { 0 } else {
                    self.analog.convert(ch as u8 + if adc2 { 11 } else { 1 }, self.now_cycles, |v| {
                        if adc2 { crate::sar_adc::voltage_code(v, atten, crate::sar_adc::Calibration::S3Adc2) }
                        else { Self::s3_adc_code(v, atten) }
                    })
                }
            };
            (1 << 16) | code
        });
        self.ram.write(off, out);
    }
}

impl Default for RtcCntl { fn default() -> Self { Self::new() } }

impl Device for RtcCntl {
    fn read(&mut self, off: u32) -> u32 { RtcCntl::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { RtcCntl::write(self, off, v); WriteEffect::NONE }
    fn clock(&self) -> Option<ClockDomain> { Some(ClockDomain::RtcSlow) }
    fn tick(&mut self, ticks: u64) { self.slow_ticks += ticks; self.wdt_tick(ticks); if self.deep_sleep { self.timer_wake(); } }
}

#[cfg(test)]
mod sens_adc_tests {
    use super::*;
    use crate::analog::AnalogSource;

    /// One SENS one-shot conversion of channel 0: ADC1 (CTRL2 +0x80c, GPIO1) or ADC2 (+0x830, GPIO11).
    fn read_ch0(r: &mut RtcCntl, adc2: bool) -> u32 {
        let ctrl2 = if adc2 { 0x830 } else { 0x80c };
        r.write(ctrl2, 1 << 19);                              // EN_PAD = CH0, START = 0
        r.write(ctrl2, (1 << 19) | (1 << 17));                // START = 1: convert
        let v = r.read(ctrl2);
        assert_ne!(v & (1 << 16), 0, "DONE not set");
        v & 0xffff
    }

    /// Jumperly patch J50: the S3's ADC1 and ADC2 read the code of a typical chip (the table in
    /// `sar_adc::calibration_tests`) at the attenuation SENS_SAR_ATTEN1 / ATTEN2 select. ADC2 at
    /// 3.13 V and ADC1 at 3.24 V read past the codes (3803, 3992) where ESP-IDF 5.5.5's own
    /// calibration wraps, without an overflow here; above its curve each reads 4095.
    #[test]
    fn sens_one_shot_reads_the_code_of_a_typical_chip() {
        let mut r = RtcCntl::new();
        r.write(0x814, 3);                                    // ADC1 CH0: 12 dB
        r.write(0x838, 3);                                    // ADC2 CH0: 12 dB
        for (volts, adc1, adc2) in [(1.65, 1779, 1812), (3.13, 3677, 3821), (3.24, 4043, 4095), (3.3, 4095, 4095), (0.0, 0, 0)] {
            r.analog.set(1, AnalogSource::Const(volts));
            r.analog.set(11, AnalogSource::Const(volts));
            assert_eq!((read_ch0(&mut r, false), read_ch0(&mut r, true)), (adc1, adc2), "{volts} V");
        }
        r.write(0x814, 0);                                    // 0 dB
        r.analog.set(1, AnalogSource::Const(0.5));
        assert_eq!(read_ch0(&mut r, false), crate::sar_adc::voltage_code(0.5, 0, crate::sar_adc::Calibration::S3Adc1));
        assert_eq!(RtcCntl::s3_adc_code(0.5, 0), crate::sar_adc::voltage_code(0.5, 0, crate::sar_adc::Calibration::S3Adc1));
    }
}

#[cfg(test)]
mod chip_temp_tests {
    use super::*;
    use crate::chip_temp::idf;

    /// Jumperly patch J30: in every range the S3 driver selects, SENS_SAR_TSENS_CTRL's TSENS_OUT reads
    /// back through ESP-IDF's conversion as the set temperature to within its whole degree, with
    /// TSENS_READY set and the control bits kept; at the ends of a range the code stops at 0 / 255.
    #[test]
    fn s3_tsens_out_reads_back_as_the_set_temperature() {
        let mut r = RtcCntl::new();
        assert_eq!(r.read(0x850) & 0x1ff, 0x180, "upstream's fixed code until the host takes the sensor over");
        r.chip_temp.on = true;                                // Jumperly mode
        assert_eq!(idf::celsius(r.read(0x850) & 0xff, 0), 25, "25 °C before the host sets one");
        r.write(0x850, 0x01ff_c000);                          // POWER_UP, POWER_UP_FORCE, DUMP_OUT, CLK_DIV
        for (dac, offset, min, max) in idf::RANGES {
            r.chip_temp.dac = Some(dac);
            for centi in (min * 100..=max * 100).step_by(37) {
                assert!(r.chip_temp.set(centi));
                let v = r.read(0x850);
                assert_eq!(v & !0xff, 0x01ff_c100, "READY and the control bits");
                let back = idf::celsius(v & 0xff, offset);
                assert!((back * 100 - centi).abs() <= 50, "DAC {dac}: {centi} -> code {} -> {back}", v & 0xff);
            }
        }
        r.chip_temp.dac = Some(15);                           // the middle range, -10..80
        assert!(r.chip_temp.set(12500));
        assert_eq!(r.read(0x850) & 0xff, 255);
        assert!(r.chip_temp.set(-4000));
        assert_eq!(r.read(0x850) & 0xff, 0);
    }
}
