//! Jumperly patch J30: the die temperature the host sets, as the internal temperature sensor codes
//! Arduino-ESP32 3.3.12 (ESP-IDF v5.5.5) reads back as that temperature on the S3, C3 and classic.
//! Jumperly patch J37: and on the C6, whose driver has the C3's factors
//! (hal/esp32c6/include/hal/temperature_sensor_ll.h:37-45) and the same five ranges (the C6's
//! `temperature_sensor_attributes`, 100 bytes in `temperature_sensor_periph.c.obj` of the core's
//! `esp32c6-libs/3.3.12/lib/libsoc.a`: offset / reg_val -2 / 5, -1 / 7, 0 / 15, 1 / 11, 2 / 10).
//! The table is cited from the library because no header of the core holds it: the core ships
//! only the compiled `components/soc/esp32c6/temperature_sensor_periph.c`, and
//! `include/soc/include/soc/temperature_sensor_periph.h:28` declares the array without its values.

/// Jumperly patch J30: the die temperature in hundredths of a degree Celsius, 25.00 °C until the
/// host sets another, within -40.00..=125.00 (the range ESP-IDF's driver measures:
/// TEMPERATURE_SENSOR_LL_MEASURE_MIN / _MAX, hal/esp32s3/include/hal/temperature_sensor_ll.h:37-38,
/// hal/esp32c3/include/hal/temperature_sensor_ll.h:40-41). `dac` is the S3 / C3 measuring range the
/// driver last selected, the analog register field I2C_SARADC_TSENS_DAC (block I2C_SAR_ADC 0x69,
/// register 6, bits 3:0: soc/esp32s3/include/soc/regi2c_saradc.h:18, :73-75,
/// soc/esp32c3/include/soc/regi2c_saradc.h:18, :77-79); the chip refreshes it before a sensor read.
/// `on`: the sensor registers answer from this model only once the host takes the sensor over
/// (Jumperly mode, or a temperature set); until then each chip keeps upstream's register (the S3's
/// fixed TSENS_OUT 0x80, the C3's and the classic's RAM), so the CLI and its goldens are unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipTemp { centi: i32, pub dac: Option<u8>, pub on: bool }

impl Default for ChipTemp { fn default() -> Self { ChipTemp { centi: 2500, dac: None, on: false } } }

impl ChipTemp {
    pub const MIN_CENTI: i32 = -4000;
    pub const MAX_CENTI: i32 = 12500;
    /// Set the temperature and turn the model on; false, and nothing changed, outside
    /// -40.00..=125.00 °C.
    pub fn set(&mut self, centi: i32) -> bool {
        if !(Self::MIN_CENTI..=Self::MAX_CENTI).contains(&centi) { return false; }
        self.centi = centi;
        self.on = true;
        true
    }
    pub fn centi(&self) -> i32 { self.centi }

    /// S3 / C3 TSENS_OUT (8 bits): the code ESP-IDF's driver turns into the degree nearest the set
    /// temperature for the range `dac` selects, ties going to the code whose unrounded value is
    /// nearest. The driver works in whole degrees, so 36.6 reads 37 and -10.5 reads -10. Beyond what
    /// a range reaches the code stops at 0 / 255, and the driver moves to the next range itself
    /// (`temp_sensor_get_raw_value`, components/esp_hw_support/sar_periph_ctrl_common.c:108-167).
    pub fn tsens_code(&self) -> u32 {
        let offset = tsens_offset(self.dac);
        let want = f64::from(self.centi) / 100.0;
        let error = |code: u32| { let (exact, read) = tsens_celsius(code, offset); ((f64::from(read) - want).abs(), (exact - want).abs()) };
        (0..=255).min_by(|&a, &b| { let (a, b) = (error(a), error(b)); a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)) }).unwrap_or(0)
    }

    /// Classic ESP32 TSENS_OUT (8 bits): Arduino-ESP32 3.3.12's `temperatureRead()` takes it as
    /// degrees Fahrenheit, `(temprature_sens_read() - 32) / 1.8` (cores/esp32/esp32-hal-misc.c:80-82),
    /// so the code is the set temperature in whole degrees Fahrenheit, rounded half up, clamped to
    /// the field (0..=255: -17.78..=123.89 °C).
    pub fn classic_code(&self) -> u32 { (32 + (self.centi * 9 + 250).div_euclid(500)).clamp(0, 255) as u32 }
}

/// The range offset of the S3 / C3 driver's DAC value, from `temperature_sensor_attributes`
/// (components/soc/esp32s3/temperature_sensor_periph.c:9-16, the same table in
/// components/soc/esp32c3/temperature_sensor_periph.c:9-16). A value the table lacks, or none
/// written yet, counts as the middle range (offset 0, DAC 15), which
/// `temperature_sensor_power_acquire` selects first (sar_periph_ctrl_common.c:50, :69).
fn tsens_offset(dac: Option<u8>) -> i32 {
    match dac.map(|d| d & 0xf) { Some(5) => -2, Some(7) => -1, Some(11) => 1, Some(10) => 2, _ => 0 }
}

/// ESP-IDF v5.5.5's conversion of a code at a range offset, exact and as the driver returns it:
/// `temperature_sensor_get_raw_value` (components/esp_hw_support/sar_periph_ctrl_common.c:97-101)
/// computes ADC_FACTOR * raw - DAC_FACTOR * offset - OFFSET_FACTOR in double with 0.4386, 27.88 and
/// 20.52 (hal/esp32s3/include/hal/temperature_sensor_ll.h:30-32,
/// hal/esp32c3/include/hal/temperature_sensor_ll.h:33-35) and returns it as an int, truncated
/// toward zero. `parse_temp_sensor_raw_value` (components/esp_driver_tsens/src/temperature_sensor.c:293-300)
/// then subtracts the eFuse TEMP_CALIB / 10 (`esp_efuse_rtc_calib_get_tsens_val`,
/// components/efuse/esp32s3/esp_efuse_rtc_calib.c:101-120, esp32c3 :86-105), which the emulator's
/// eFuse makes 0: EFUSE_RD_SYS_PART1_DATA4 (0x6c) = 1 is BLK_VERSION_MAJOR 1 and TEMP_CALIB 0
/// (components/efuse/esp32s3/esp_efuse_table.c:820-826, esp32c3 :663-669).
fn tsens_celsius(code: u32, offset: i32) -> (f64, i32) {
    let exact = 0.4386 * f64::from(code) - 27.88 * f64::from(offset) - 20.52;
    (exact, exact as i32)
}

/// Jumperly patch J30: ESP-IDF v5.5.5's conversion, written out again for the tests of the S3 and C3
/// sensor registers.
#[cfg(test)]
pub(crate) mod idf {
    /// `temperature_sensor_get_raw_value` (components/esp_hw_support/sar_periph_ctrl_common.c:97-101):
    /// ADC_FACTOR * raw - DAC_FACTOR * offset - OFFSET_FACTOR in double, returned as int, so truncated
    /// toward zero; 0.4386, 27.88 and 20.52 on both chips (hal/esp32s3/include/hal/temperature_sensor_ll.h:30-32,
    /// hal/esp32c3/include/hal/temperature_sensor_ll.h:33-35). `parse_temp_sensor_raw_value`
    /// (components/esp_driver_tsens/src/temperature_sensor.c:293-300) then subtracts the eFuse
    /// TEMP_CALIB / 10, which is 0 in the emulator's eFuse (BLK2 word 4 = 1: BLK_VERSION_MAJOR 1,
    /// TEMP_CALIB 0; components/efuse/esp32s3/esp_efuse_table.c:820-826, esp32c3 :663-669).
    pub fn celsius(code: u32, offset: i32) -> i32 { (0.4386 * f64::from(code) - 27.88 * f64::from(offset) - 20.52) as i32 }
    /// `temperature_sensor_attributes` (components/soc/esp32s3/temperature_sensor_periph.c:9-16, the
    /// same in components/soc/esp32c3/temperature_sensor_periph.c:9-16): (reg_val, offset, min, max).
    pub const RANGES: [(u8, i32, i32, i32); 5] = [(5, -2, 50, 125), (7, -1, 20, 100), (15, 0, -10, 80), (11, 1, -30, 50), (10, 2, -40, 20)];
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_at_25_and_takes_only_the_measured_range() {
        let mut t = ChipTemp::default();
        assert_eq!((t.centi(), t.on), (2500, false));
        assert!(!t.set(-4001) && !t.on, "a refused value does not turn the model on");
        assert!(t.set(-4000) && t.on && t.set(12500) && t.set(3660));
        assert!(!t.set(-4001) && !t.set(12501) && !t.set(i32::MIN) && !t.set(i32::MAX));
        assert_eq!(t.centi(), 3660, "a refused value changes nothing");
    }
}
