use crate::device::{Device, WriteEffect};
use crate::regram::RegRam;

// ------------------------------------------------------------------ efuse
pub struct Efuse { pub ram: RegRam }
impl Efuse {
    pub fn new(mac: [u8; 6]) -> Self {
        let mut e = Efuse { ram: RegRam::new() };
        e.ram.write(0x44, u32::from_be_bytes([mac[2], mac[3], mac[4], mac[5]]));
        // Jumperly patch J46: MAC high only. On the S3 the rest of 0x48 (EFUSE_RD_MAC_SPI_SYS_1_REG) is
        // SPI_PAD_CONFIG_CLK [21:16], _Q [27:22], _D [31:28]; zero = the default flash pins. The old
        // `2 << 18` meant WAFER_VERSION_MINOR_LO, which lives at 0x50 [20:18], and set CLK to 8: the ROM
        // printed `configspi:0x00000008` and ESP-IDF reserved GPIO8 as a flash pin (`esp_mspi_pin_reserve`).
        // ESP-IDF v5.5.5 components/soc/esp32s3/register/soc/efuse_reg.h:690-718, 776-804.
        e.ram.write(0x48, (mac[0] as u32) << 8 | mac[1] as u32);
        e.ram.write(0x6c, 1);                                                   // blk_version_major = 1
        e.ram.write(0x1cc, 0x8c);
        e.ram.write(0x1d0, 0);
        e
    }
    pub fn read(&self, off: u32) -> u32 { self.ram.read(off) }
    pub fn write(&mut self, off: u32, v: u32) { match off { 0x1d4 => {} /* CMD: read/pgm done immediately */ _ => self.ram.write(off, v) } }
}

impl Device for Efuse {
    fn read(&mut self, off: u32) -> u32 { Efuse::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Efuse::write(self, off, v); WriteEffect::NONE }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Jumperly patch J46: BLK1 word 1 carries the MAC's first two bytes and nothing else, so the
    /// S3's SPI pad configuration (CLK, Q, D at 0x48; CS, HD, WP, DQS at 0x4c) reads as unset.
    #[test]
    fn blk1_word1_is_the_mac_high_and_no_spi_pad_config() {
        let e = Efuse::new([0x7c, 0xdf, 0xa1, 0x02, 0x03, 0x04]);
        assert_eq!(e.read(0x44), 0xa102_0304, "MAC bytes 2..5");
        assert_eq!(e.read(0x48), 0x7cdf, "MAC bytes 0..1, SPI_PAD_CONFIG_CLK/Q/D zero");
        assert_eq!(e.read(0x4c), 0, "SPI_PAD_CONFIG_CS/HD/WP/DQS zero");
        assert_eq!((e.read(0x50) >> 18) & 7, 0, "WAFER_VERSION_MINOR_LO: rev v0.0 as before");
    }

    /// Jumperly patch J48: BLK2 (EFUSE_RD_SYS_PART1_DATA0..7, 0x5c..0x78) is a production S3's or
    /// C3's with zero calibration differences: BLK_VERSION_MAJOR (BLK2 bits 128..129, DATA4 [1:0]) = 1,
    /// "ADC calib V1" (ESP-IDF v5.5.5 efuse/esp32s3/esp_efuse_table.csv:219, esp32c3/...:179), which
    /// `esp_efuse_rtc_calib_get_ver` turns into calibration version 1 (efuse/esp32s3/
    /// esp_efuse_rtc_calib.c:15-26, esp32c3/...:12-23), so `adc_cali_create_scheme_curve_fitting`
    /// succeeds (esp_adc/adc_cali_curve_fitting.c:78-80); TEMP_CALIB, OCODE and every ADC init code and
    /// calibration voltage difference after it (bits 130..255) read 0, the base values.
    #[test]
    fn blk2_is_adc_calibration_v1_with_zero_differences() {
        let e = Efuse::new([0x7c, 0xdf, 0xa1, 0x02, 0x03, 0x04]);
        assert_eq!(e.read(0x6c) & 3, 1, "BLK_VERSION_MAJOR");
        assert_eq!(e.read(0x6c) >> 2, 0, "TEMP_CALIB, OCODE, ADC1_INIT_CODE_ATTEN0..");
        for off in [0x70, 0x74, 0x78] { assert_eq!(e.read(off), 0, "BLK2 word {off:#x}"); }
    }
}
