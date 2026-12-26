//! The SAR ADC voltage transfer of the classic ESP32, the S3, the C3 and the C6, and the C3/C6 APB
//! SAR one-shot controller.
//!
//! Jumperly patch J50: a pad voltage converts to the code a typical production chip gives: the code
//! that the firmware's own calibration (ESP-IDF v5.5.5, what Arduino-ESP32 3.3.x builds on) turns
//! back into that voltage, with the eFuse calibration values the emulated chips carry, a production
//! chip's with zero differences: the classic's line fitting with its 12 dB lookup table at a burned
//! 1100 mV Vref, the S3's and C3's curve fitting of calibration version 1, the C6's of version 2.
//! So `analogReadMilliVolts()` and `adc_cali_raw_to_voltage()` report the pad voltage (but where
//! ESP-IDF's own arithmetic overflows, on the S3 at 12 dB: see `millivolts`). Chip-to-chip spread,
//! noise and any nonlinearity beyond Espressif's fitted curves are not modelled.
use crate::{AnalogInputs, Device, RegRam, WriteEffect};
use std::sync::OnceLock;

/// SENS START rising edge and hardware-owned DONE/DATA. The caller supplies the
/// DATA value retained while START is low and the complete conversion result
/// (DONE and DATA, within bits 16:0).
#[inline(always)]
pub fn sens_oneshot(prev: u32, value: u32, convert: impl FnOnce() -> u32) -> u32 {
    let mut out = value & !0x1_ffff;                                // DATA and DONE are hardware-written
    if value & (1 << 17) == 0 { return out | (value & 0xffff); }    // START low: DONE drops
    if prev & (1 << 17) == 0 {                                      // START rising: convert now
        out |= convert();
    } else {
        out |= prev & 0x1_ffff;                                     // START held high: keep the last result
    }
    out
}

/// The calibration a unit's codes follow (Jumperly patch J50: the classic's units too).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Calibration {
    S3Adc1,
    S3Adc2,
    /// ADC1 and ADC2 alike: ESP-IDF's C3 calibration has ADC1's data only (esp_efuse_rtc_calib.c:52).
    C3,
    C6,
    Esp32Adc1,
    Esp32Adc2,
}

// ESP-IDF v5.5.5 components/esp_adc/{esp32s3,esp32c3,esp32c6}/curve_fitting_coefficients.c
// (S3 :26-52, C3 :26-40, C6 version 2 :36-62) and components/esp_adc/esp32/adc_cali_line_fitting.c
// (:84-101). Coefficients and tables copyright 2015-2023 Espressif Systems (Shanghai) CO LTD.
// Converted to Rust triples (coefficient, multiple, sign); {0, 0} ends a curve (its term_num).
// Apache-2.0, see ../LICENSE-ADC.
const S3_ADC1: [[(u64, u64, i32); 5]; 4] = [
    [(27856531419538344, 10000000000000000, -1), (50871540569528, 10000000000000000, -1), (9798249589, 1000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(29831022915028695, 10000000000000000, -1), (49393185868806, 10000000000000000, -1), (101379430548, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(23285545746296417, 10000000000000000, -1), (147640181047414, 10000000000000000, -1), (208385525314, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(644403418269478, 1000000000000000, -1), (644334888647536, 10000000000000000, -1), (1297891447611, 10000000000000000, 1), (70769718, 1000000000000000, -1), (13515, 1000000000000000, 1)],
];
const S3_ADC2: [[(u64, u64, i32); 5]; 4] = [
    [(25668651654328927, 10000000000000000, -1), (1353548869615, 10000000000000000, 1), (36615265189, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(23690184690298404, 10000000000000000, -1), (66319894226185, 10000000000000000, -1), (118964995959, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(9452499397020617, 10000000000000000, -1), (200996773954387, 10000000000000000, -1), (259011467956, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(12247719764336924, 10000000000000000, 1), (755717904943462, 10000000000000000, -1), (1478791187119, 10000000000000000, 1), (79672528, 1000000000000000, -1), (15038, 1000000000000000, 1)],
];
const C3_V1: [[(u64, u64, i32); 5]; 4] = [
    [(225966470500043, 1000000000000000, -1), (7265418501948, 10000000000000000, -1), (109410402681, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(4229623392600516, 10000000000000000, 1), (731527490903, 10000000000000000, -1), (88166562521, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(1017859239236435, 1000000000000000, -1), (97159265299153, 10000000000000000, -1), (149794028038, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(14912262772850453, 10000000000000000, -1), (228549975564099, 10000000000000000, -1), (356391935717, 10000000000000000, 1), (179964582, 10000000000000000, -1), (42046, 10000000000000000, 1)],
];
/// Calibration version 2 (block revision v0.2 and later, the C6's v0.3): 0 and 2.5 dB have no
/// error terms (esp32c6/curve_fitting_coefficients.c:70-74).
const C6_V2: [[(u64, u64, i32); 5]; 4] = [
    [(0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0)],
    [(0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0)],
    [(12217864764388775, 10000000000000000, -1), (1954123107752, 10000000000000000, -1), (6409679727, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
    [(3915910437042445, 10000000000000000, -1), (31536470857564, 10000000000000000, -1), (12493873014, 10000000000000000, 1), (0, 0, 0), (0, 0, 0)],
];

/// The classic's line fitting from Vref (adc1/adc2_vref_atten_scale and _offset, :84-87) and the
/// 12 dB lookup tables, 20 points from code 2880 in steps of 64 at Vref 1000 and 1200 mV (:89-101).
const ESP32_VREF_SCALE: [[u32; 4]; 2] = [[57431, 76236, 105481, 196602], [57236, 76175, 105678, 197170]];
const ESP32_VREF_OFFSET: [[u32; 4]; 2] = [[75, 78, 107, 142], [63, 66, 89, 128]];
const ESP32_LUT: [[[u32; 20]; 2]; 2] = [
    [[2240, 2297, 2352, 2405, 2457, 2512, 2564, 2616, 2664, 2709, 2754, 2795, 2832, 2868, 2903, 2937, 2969, 3000, 3030, 3060],
     [2667, 2706, 2745, 2780, 2813, 2844, 2873, 2901, 2928, 2956, 2982, 3006, 3032, 3059, 3084, 3110, 3135, 3160, 3184, 3209]],
    [[2238, 2293, 2347, 2399, 2451, 2507, 2561, 2613, 2662, 2710, 2754, 2792, 2831, 2869, 2904, 2937, 2968, 2999, 3029, 3059],
     [2657, 2698, 2738, 2774, 2807, 2838, 2867, 2894, 2921, 2946, 2971, 2996, 3020, 3043, 3067, 3092, 3116, 3139, 3162, 3185]],
];
/// The classic's eFuse Vref: EFUSE_RD_ADC_VREF 0x10, sign-magnitude -0 steps of 7 mV around 1100 mV
/// (`read_efuse_vref`, adc_cali_line_fitting.c:291-315; `esp32::periph::ClassicEfuse`).
const ESP32_VREF_MV: u32 = 1100;

/// Jumperly patch J50: what ESP-IDF v5.5.5 calibrates a 12-bit `raw` code at attenuation `atten`
/// into, in mV, with the eFuse values of the emulated chip (`adc_cali_raw_to_voltage`; narrower
/// widths shift their code up to 12 bits first, adc_cali_line_fitting.c:248-252).
///
/// Curve fitting (S3, C3, C6; esp_adc/adc_cali_curve_fitting.c): the reference point is `digi`
/// codes at `voltage` mV (efuse/esp32s3/esp_efuse_rtc_calib.c:64-99 with zero differences: ADC1
/// 3200 / 2400 / 1700 / 900 codes, ADC2 those +40 / +10 / +20 / +15, at 850 mV; esp32c3/...:50-84:
/// 2000 codes at 400 / 550 / 750 / 1370 mV; esp32c6/...:98-131, version 2: 2850 codes, 2900 at
/// 6 dB, at 750 / 1000 / 1500 / 2800 mV). coeff_a = 65536 * voltage / digi in 32 bits (:176),
/// v = raw * coeff_a / 65536 (:142), and v - error(v) with the polynomial error of :181-216, each
/// term divided by its multiple before it is summed. The products here are 128-bit: on the S3 at
/// 12 dB the firmware's uint64_t K2 * v^2 wraps from code 3992 (ADC1) / 3803 (ADC2) on, and its own
/// result jumps to about 5 V; this curve goes on to 3246 / 3188 mV at code 4095. Elsewhere the two
/// are the same for every code. The C6's channel compensation (:133-140) is 0 with zero eFuse
/// differences.
///
/// Line fitting (classic; esp_adc/esp32/adc_cali_line_fitting.c): coeff_a = Vref * scale / 4096,
/// coeff_b = offset (:378-398), (coeff_a * raw + 32768) / 65536 + coeff_b (:401-405); at 12 dB from
/// code 2880 on the lookup table, bilinear between its Vref 1000 and 1200 mV curves (:408-431),
/// blended with the line over the first step to 2944 (:254-263).
pub fn millivolts(raw: u32, atten: u32, calibration: Calibration) -> i32 {
    let a = (atten & 3) as usize;
    let raw = raw.min(4095);
    let (digi, voltage, coefficients) = match calibration {
        Calibration::Esp32Adc1 => return line_fitting(raw, a, 0),
        Calibration::Esp32Adc2 => return line_fitting(raw, a, 1),
        Calibration::S3Adc1 => ([3200, 2400, 1700, 900][a], 850, &S3_ADC1[a]),
        Calibration::S3Adc2 => ([3240, 2410, 1720, 915][a], 850, &S3_ADC2[a]),
        Calibration::C3 => (2000, [400, 550, 750, 1370][a], &C3_V1[a]),
        Calibration::C6 => (if a == 2 { 2900 } else { 2850 }, [750, 1000, 1500, 2800][a], &C6_V2[a]),
    };
    let coeff_a: u32 = 65536 * voltage / digi;
    let v = u64::from(raw) * u64::from(coeff_a) / 65536;
    if v == 0 { return 0; }
    let mut power = 1u128;
    let mut error = 0i32;
    for (i, &(coefficient, multiple, sign)) in coefficients.iter().enumerate() {
        if multiple == 0 { break; }
        if i > 0 { power *= u128::from(v); }
        error = error.wrapping_add(((power * u128::from(coefficient) / u128::from(multiple)) as i32).wrapping_mul(sign));
    }
    (v as i32).wrapping_sub(error)
}

fn line_fitting(raw: u32, atten: usize, unit: usize) -> i32 {
    let coeff_a = ESP32_VREF_MV * ESP32_VREF_SCALE[unit][atten] / 4096;
    let linear = (coeff_a * raw + 32768) / 65536 + ESP32_VREF_OFFSET[unit][atten];
    if atten != 3 || raw < 2880 { return linear as i32; }
    let [low, high] = &ESP32_LUT[unit];
    let i = ((raw - 2880) / 64) as usize;
    let (x2dist, x1dist) = (1200 - ESP32_VREF_MV as i32, ESP32_VREF_MV as i32 - 1000);
    let y1dist = raw as i32 - (i as i32 * 64 + 2880);
    let y2dist = 64 - y1dist;
    let sum = low[i] as i32 * x2dist * y2dist + high[i] as i32 * x1dist * y2dist
        + low[i + 1] as i32 * x2dist * y1dist + high[i + 1] as i32 * x1dist * y1dist;
    let lut = ((sum + 200 * 64 / 2) / (200 * 64)) as u32;
    if raw > 2944 { return lut as i32; }
    let x = raw - 2880;                                            // interpolate_two_points, :131-135
    ((linear * 64 + lut * x - linear * x + 32) / 64) as i32
}

/// Jumperly patch J50: the code for `volts` on the pad at `atten`: of the codes 0..4095, the one
/// whose calibrated reading (`millivolts`) is nearest to the voltage rounded to whole millivolts,
/// the lower one on a tie; 0 at or below 0 V (and for NaN), 4095 above the top of the curve. The
/// calibration's integer rounding makes its readings dip by 1-2 mV here and there; they are taken
/// at their running maximum, so a rising voltage never reads a lower code. Each curve's inverse is
/// built once, on its first conversion.
pub fn voltage_code(volts: f32, atten: u32, calibration: Calibration) -> u32 {
    if volts.is_nan() || volts <= 0.0 { return 0; }
    let mv = (f64::from(volts) * 1000.0).round();
    let inverse = inverse(atten & 3, calibration);
    if mv >= inverse.len() as f64 { 4095 } else { u32::from(inverse[mv as usize]) }
}

/// The code for every whole millivolt from 0 to the top of the curve.
fn inverse(atten: u32, calibration: Calibration) -> &'static [u16] {
    static INVERSES: [OnceLock<Box<[u16]>>; 24] = [const { OnceLock::new() }; 24];
    INVERSES[calibration as usize * 4 + atten as usize].get_or_init(|| {
        let mut top = 0;
        let curve: Vec<i32> = (0..4096).map(|raw| { top = top.max(millivolts(raw, atten, calibration)); top }).collect();
        (0..=top).map(|mv| {
            let above = curve.partition_point(|&reading| reading < mv);    // the first code reading mv or more
            if above == 0 || curve[above] == mv { return above as u16; }
            let below = curve[above - 1];
            let code = if mv - below <= curve[above] - mv { curve.partition_point(|&reading| reading < below) } else { above };
            code as u16
        }).collect()
    })
}

pub struct SarAdc {
    pub analog: AnalogInputs,
    pub now_cycles: u64,
    /// Jumperly patch J30: the C3's (J37: and the C6's) die temperature for APB_SARADC_APB_TSENS_CTRL
    /// (0x58); the chip sets `chip_temp.dac` from its analog I2C master before a read.
    pub chip_temp: crate::ChipTemp,
    c6: bool,
    ram: RegRam,
    raw: u32,
}
impl SarAdc {
    pub fn new(c6: bool, cpu_hz: u64) -> Self {
        Self { analog: AnalogInputs::new(cpu_hz), now_cycles: 0, chip_temp: Default::default(), c6, ram: RegRam::new(), raw: 0 }
    }
}
impl Device for SarAdc {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x44 => self.raw,
            0x48 => self.raw & self.ram.read(0x40),
            0x4c => 0,
            // Jumperly patch J30: APB_SARADC_APB_TSENS_CTRL (IDF v5.5.5
            // soc/esp32c3/register/soc/apb_saradc_reg.h:549, :568-573): TSENS_OUT [7:0], which
            // `temperature_sensor_ll_get_raw_value` reads without waiting for a ready bit
            // (hal/esp32c3/include/hal/temperature_sensor_ll.h:116-119), with the model on. The C3
            // until the host takes the sensor over keeps upstream's RAM. Jumperly patch J37: the C6
            // too (the same register and field: soc/esp32c6/register/soc/apb_saradc_reg.h:736-743,
            // read the same way: hal/esp32c6/include/hal/temperature_sensor_ll.h:130-134); only the
            // host turns `chip_temp.on` on, so upstream's C6 (the P4's co-processor too) keeps its RAM.
            0x58 if self.chip_temp.on => (self.ram.read(off) & !0xff) | self.chip_temp.tsens_code(),
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        match off {
            0x20 => {
                let old = self.ram.read(off);
                self.ram.write(off, value);
                if value & !old & (1 << 29) != 0 {
                    let channel = (value >> 25) & 15;
                    let unit = channel >> 3;
                    let pin = match (self.c6, channel) {
                        (true, 0..=6) | (false, 0..=4) => Some(channel as u8),
                        (false, 8) => Some(5),
                        _ => None,
                    };
                    // Jumperly patch J65: with no pad selected the armed unit converts all the same,
                    // here its own ground: code 0 and done. A self-calibration deselects the pads
                    // (0xf for ADC1 and 9 for ADC2 in `adc_oneshot_ll_disable_channel`, IDF v5.5.5
                    // hal/esp32c3/include/hal/adc_ll.h:854-861 and hal/esp32c6/...:810-814; 0xf in
                    // esp-hal's `adc_calibrate`) and then waits for the done bit.
                    if pin.is_none() {
                        for armed in (0..if self.c6 { 1 } else { 2 }).filter(|unit| value & (1 << (31 - unit)) != 0) {
                            self.ram.write(0x2c + 4 * armed, 0);
                            self.raw |= 1 << (31 - armed);
                        }
                    }
                    if let Some(pin) = pin.filter(|_| value & (1 << (31 - unit)) != 0) {
                        let calibration = if self.c6 { Calibration::C6 } else { Calibration::C3 };
                        let raw = self.analog.convert(pin, self.now_cycles, |v| {
                            voltage_code(v, (value >> 23) & 3, calibration)
                        });
                        self.ram.write(0x2c + 4 * unit, raw);
                        self.raw |= 1 << (31 - unit);
                    }
                }
            }
            0x4c => self.raw &= !value,
            0x2c | 0x30 | 0x44 | 0x48 => {}
            _ => self.ram.write(off, value),
        }
        WriteEffect::NONE
    }
}

/// Jumperly patch J50: the C3 / C6 APB SAR one-shot reads the code of a typical chip (the table in
/// `calibration_tests`) at the attenuation the register selects, on ADC1 and on the C3's ADC2.
#[cfg(test)]
mod one_shot_tests {
    use super::*;
    use crate::analog::AnalogSource;

    /// One APB SAR conversion of `channel` at `atten`. Bit 31 / 30 arms ADC1 / ADC2, bit 29 rising
    /// starts it, the result is in 0x2c (ADC1) / 0x30 (ADC2).
    fn read(adc: &mut SarAdc, channel: u32, atten: u32) -> u32 {
        let unit = channel >> 3;
        let start = (1 << (31 - unit)) | (channel << 25) | (atten << 23) | (1 << 29);
        adc.write(0x20, start & !(1 << 29));
        adc.write(0x20, start);
        adc.read(0x2c + 4 * unit)
    }

    #[test]
    fn apb_sar_reads_the_code_of_a_typical_chip() {
        let mut c3 = SarAdc::new(false, 160_000_000);
        for (volts, code) in [(1.65, 2421), (2.5, 3726), (2.8, 4095), (3.3, 4095), (0.0, 0)] {
            c3.analog.set(0, AnalogSource::Const(volts));
            c3.analog.set(5, AnalogSource::Const(volts));                // GPIO5: ADC2 CH0, ADC1's calibration
            assert_eq!(read(&mut c3, 0, 3), code, "C3 ADC1 at {volts} V");
            assert_eq!(read(&mut c3, 8, 3), code, "C3 ADC2 at {volts} V");
        }
        c3.analog.set(0, AnalogSource::Const(0.5));
        assert_eq!(read(&mut c3, 0, 0), voltage_code(0.5, 0, Calibration::C3), "0 dB");
        let mut c6 = SarAdc::new(true, 160_000_000);
        for (volts, code) in [(1.65, 1678), (3.3, 3362), (4.1, 4095)] {
            c6.analog.set(6, AnalogSource::Const(volts));
            assert_eq!(read(&mut c6, 6, 3), code, "C6 ADC1 CH6 at {volts} V");
        }
    }

    /// Jumperly patch J65: with no pad selected (channel field 0xf) an armed unit still converts,
    /// and its done bit comes up. That is the self-calibration of ESP-IDF and esp-hal, on the
    /// converter's own ground; the unit is the armed one, not the one of the channel's bit 3.
    #[test]
    fn a_conversion_with_no_pad_selected_ends_with_zero() {
        for c6 in [false, true] {
            let mut adc = SarAdc::new(c6, 160_000_000);
            adc.analog.set(0, AnalogSource::Const(1.65));
            for (unit, done) in [(0, 1 << 31), (1, 1 << 30)] {
                if c6 && unit == 1 { continue; }                         // the C6 has ADC1 alone
                let armed = (1 << (31 - unit)) | (0xf << 25) | (3 << 23);
                adc.write(0x2c + 4 * unit, 0);
                adc.write(0x20, armed);
                assert_eq!(adc.read(0x44) & done, 0, "nothing converts before the start");
                adc.write(0x20, armed | (1 << 29));
                assert_eq!((adc.read(0x44) & (3 << 30), adc.read(0x2c + 4 * unit)), (done, 0));
                adc.write(0x4c, done);
                adc.write(0x20, 0);
            }
        }
    }
}

/// Jumperly patch J30: in every range the C3 driver selects, APB_SARADC_APB_TSENS_CTRL's TSENS_OUT
/// reads back through ESP-IDF's conversion as the set temperature to within its whole degree, with
/// the control bits kept; at the ends of a range the code stops at 0 / 255.
#[cfg(test)]
mod chip_temp_tests {
    use super::*;
    use crate::chip_temp::idf;

    #[test]
    fn c3_tsens_out_reads_back_as_the_set_temperature() {
        let mut adc = SarAdc::new(false, 160_000_000);
        adc.write(0x58, 0x0040_ffff);                         // TSENS_PU, CLK_DIV, IN_INV and the low byte
        assert_eq!(adc.read(0x58), 0x0040_ffff, "upstream's RAM until the host takes the sensor over");
        adc.chip_temp.on = true;                              // Jumperly mode
        assert_eq!(idf::celsius(adc.read(0x58) & 0xff, 0), 25, "25 °C before the host sets one");
        for (dac, offset, min, max) in idf::RANGES {
            adc.chip_temp.dac = Some(dac);
            for centi in (min * 100..=max * 100).step_by(37) {
                assert!(adc.chip_temp.set(centi));
                let v = adc.read(0x58);
                assert_eq!(v & !0xff, 0x0040_ff00, "the control bits");
                let back = idf::celsius(v & 0xff, offset);
                assert!((back * 100 - centi).abs() <= 50, "DAC {dac}: {centi} -> code {} -> {back}", v & 0xff);
            }
        }
        adc.chip_temp.dac = Some(15);                         // the middle range, -10..80
        assert!(adc.chip_temp.set(12500));
        assert_eq!(adc.read(0x58) & 0xff, 255);
        assert!(adc.chip_temp.set(-4000));
        assert_eq!(adc.read(0x58) & 0xff, 0);
        // Jumperly patch J37: the C6 the same way, upstream's register until the host takes it over
        let mut c6 = SarAdc::new(true, 160_000_000);
        c6.write(0x58, 0x1234);
        assert_eq!(c6.read(0x58), 0x1234, "the C6 keeps upstream's register until then");
        assert!(c6.chip_temp.set(6000));
        c6.chip_temp.dac = Some(15);
        assert_eq!((c6.read(0x58) & !0xff, idf::celsius(c6.read(0x58) & 0xff, 0)), (0x1200, 60));
    }
}

#[cfg(test)]
mod calibration_tests {
    use super::*;
    #[test]
    fn sens_edges_preserve_only_the_selected_hardware_result() {
        let start = 1 << 17;
        let done = 1 << 16;
        assert_eq!(sens_oneshot(start | done | 42, 7, || panic!("low START")), 7);
        assert_eq!(sens_oneshot(start | done | 42, 0, || panic!("S3 low START")), 0);
        assert_eq!(sens_oneshot(42, start | 9, || done | 123), start | done | 123);
        assert_eq!(sens_oneshot(start | done | 42, start | 9, || panic!("held START")), start | done | 42);
    }

    use Calibration::*;
    const ALL: [Calibration; 6] = [Esp32Adc1, Esp32Adc2, S3Adc1, S3Adc2, C3, C6];

    // Jumperly patch J50: the expected numbers come from ESP-IDF v5.5.5 itself, not from this file.
    // Its calibration sources - components/esp_adc/adc_cali_curve_fitting.c,
    // esp_adc/esp32/adc_cali_line_fitting.c, esp_adc/<chip>/curve_fitting_coefficients.c and
    // efuse/<chip>/esp_efuse_rtc_calib.c - were compiled unchanged with the host gcc 13.3 of the
    // espressif/idf:v5.5.5 image, with stubs whose eFuse fields read what the emulated chips carry
    // (the classic's ADC_VREF 0x10, BLK3_PART_RESERVE 0; the S3's and C3's BLK_VERSION_MAJOR 1; the
    // C6's block version 3; every calibration difference 0). The program printed the calibrated mV
    // of every code at every attenuation through the scheme's own `raw_to_voltage`; the inverse
    // below was taken from those prints. docs/jumperly/adc-real-2026-12-21/README.md has the steps.

    fn fnv(values: impl Iterator<Item = i32>) -> u64 {
        values.flat_map(i32::to_le_bytes).fold(0xcbf2_9ce4_8422_2325, |hash, byte| (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3))
    }

    /// FNV-1a of the little-endian i32 results for codes 0..end at attenuations 0..3, as ESP-IDF
    /// 5.5.5 computes them (12 bits). Every code of every curve except the S3's 12 dB tail (next test).
    #[test]
    fn forward_matches_esp_idf_5_5_5_for_every_code() {
        for (calibration, expected) in [
            (Esp32Adc1, [(4096, 0xd851_1770_f32c_99c1), (4096, 0x7445_9478_6058_0725), (4096, 0xd67c_8855_03f4_04a1), (4096, 0xbd98_0da9_09fd_51e1)]),
            (Esp32Adc2, [(4096, 0x6787_32b6_46b2_81c5), (4096, 0xf843_2401_65a0_4d7d), (4096, 0x6a11_73b3_e19e_6678), (4096, 0x9e12_3529_7590_413b)]),
            (S3Adc1, [(4096, 0x8d19_2510_7b2b_6226), (4096, 0x9f62_d0e7_ec73_1602), (4096, 0xdbd6_af72_3f31_16ad), (3992, 0xd127_ae2c_ad67_c0bd)]),
            (S3Adc2, [(4096, 0xc6e0_99fd_76e3_cb32), (4096, 0x04da_eab9_6f16_c5e5), (4096, 0x3dc2_d3aa_5052_ba2b), (3803, 0xf436_b686_7eec_475d)]),
            (C3, [(4096, 0xe2a4_c09c_db73_7cc2), (4096, 0x74f3_d4eb_0e39_3acd), (4096, 0x681b_7b07_2219_b16a), (4096, 0x006d_2281_f36a_d37d)]),
            (C6, [(4096, 0x4ca4_f0f8_704c_c234), (4096, 0xbca3_1b4d_f27d_3100), (4096, 0x922f_8cd6_c039_9c8f), (4096, 0xdc13_768e_2665_4918)]),
        ] {
            for (atten, (end, hash)) in expected.into_iter().enumerate() {
                assert_eq!(fnv((0..end).map(|raw| millivolts(raw, atten as u32, calibration))), hash, "{calibration:?} atten {atten}");
            }
        }
    }

    /// At 12 dB ESP-IDF 5.5.5 multiplies v^2 by the S3's K2 in uint64_t (`get_reading_error`,
    /// adc_cali_curve_fitting.c:204-212), which wraps from code 3992 (ADC1) / 3803 (ADC2) on: the
    /// firmware's own result jumps from 3230 to 5074 mV (ADC1) and from 3123 to 4967 mV (ADC2). The
    /// model's curve goes on without the wrap, the same formula in unbounded integers (a Python
    /// transcription of :142-145, :181-216): it tops at 3246 / 3188 mV at the last codes.
    #[test]
    fn s3_12_db_curve_continues_past_the_firmware_uint64_wrap() {
        for (calibration, last_before, at_wrap, at_4095) in [(S3Adc1, (3991, 3230), (3992, 3230), 3246), (S3Adc2, (3802, 3123), (3803, 3123), 3188)] {
            assert_eq!(millivolts(last_before.0, 3, calibration), last_before.1, "{calibration:?}");
            assert_eq!(millivolts(at_wrap.0, 3, calibration), at_wrap.1, "{calibration:?}");
            assert_eq!(millivolts(4095, 3, calibration), at_4095, "{calibration:?}");
            assert_eq!((0..4096).map(|raw| millivolts(raw, 3, calibration)).max(), Some(at_4095));
        }
    }

    /// The code table of docs/jumperly/adc-real-2026-12-21/README.md: 12 dB, 12 bits, a chip with
    /// zero eFuse calibration differences.
    #[test]
    fn codes_of_a_typical_chip_at_12_db() {
        let volts = [0.1, 0.5, 1.0, 1.5, 1.65, 2.0, 2.5, 2.8, 3.0, 3.1, 3.3];
        for (calibration, codes) in [
            (Esp32Adc1, [0, 444, 1065, 1686, 1872, 2306, 2940, 3399, 3789, 4015, 4095]),
            (Esp32Adc2, [0, 460, 1079, 1698, 1884, 2317, 2950, 3407, 3807, 4042, 4095]),
            (S3Adc1, [101, 521, 1068, 1616, 1779, 2163, 2732, 3119, 3422, 3611, 4095]),
            (S3Adc2, [103, 528, 1087, 1645, 1812, 2204, 2786, 3188, 3515, 3737, 4095]),
            (C3, [142, 722, 1459, 2198, 2421, 2948, 3726, 4095, 4095, 4095, 4095]),
            (C6, [102, 508, 1016, 1525, 1678, 2034, 2545, 2852, 3056, 3159, 3362]),
        ] {
            for (v, code) in volts.into_iter().zip(codes) {
                assert_eq!(voltage_code(v, 3, calibration), code, "{calibration:?} at {v} V");
            }
        }
    }

    /// The top of each curve (its largest mV over all codes, from the prints; the S3's 12 dB from
    /// the previous test): the first code reading it at the top, 4095 one millivolt above.
    #[test]
    fn full_scale_above_the_top_of_each_curve() {
        for (calibration, tops) in [
            (Esp32Adc1, [1039, 1357, 1877, 3134]), (Esp32Adc2, [1023, 1344, 1862, 3122]),
            (S3Adc1, [1083, 1438, 1992, 3246]), (S3Adc2, [1072, 1431, 1957, 3188]),
            (C3, [811, 1115, 1515, 2727]), (C6, [1077, 1436, 2117, 4015]),
        ] {
            for (atten, top) in (0..4).zip(tops) {
                let at_top = voltage_code(top as f32 / 1000.0, atten, calibration);
                assert_eq!(millivolts(at_top, atten, calibration), top, "{calibration:?} atten {atten}");
                assert!((0..at_top).all(|raw| millivolts(raw, atten, calibration) < top), "{calibration:?} atten {atten}: the first code");
                assert_eq!(voltage_code((top + 1) as f32 / 1000.0, atten, calibration), 4095, "{calibration:?} atten {atten}");
            }
        }
    }

    /// From 0 to 3.4 V in 1 mV steps the code never falls, and inside the curve the calibration
    /// reads it back to within 2 mV: its integer rounding dips 1-2 mV here and there (the S3's
    /// 12 dB curve 77 / 88 times, the C3's 26), and those dips are flattened so the code keeps rising.
    #[test]
    fn codes_rise_with_the_voltage_and_read_back() {
        for calibration in ALL {
            for atten in 0..4 {
                let bottom = millivolts(0, atten, calibration);
                let mut last = 0;
                for mv in 0..=3400 {
                    let code = voltage_code(mv as f32 / 1000.0, atten, calibration);
                    assert!(code >= last, "{calibration:?} atten {atten}: {mv} mV reads {code} after {last}");
                    last = code;
                    let back = millivolts(code, atten, calibration);
                    if mv >= bottom && code < 4095 { assert!((back - mv).abs() <= 2, "{calibration:?} atten {atten}: {mv} mV -> {code} -> {back} mV"); }
                }
            }
        }
    }

    #[test]
    fn below_zero_nan_and_beyond_the_curve() {
        for calibration in ALL {
            for atten in 0..4 {
                for (volts, code) in [(-1.0, 0), (f32::NAN, 0), (0.0, 0), (5.0, 4095), (f32::INFINITY, 4095), (f32::MAX, 4095)] {
                    assert_eq!(voltage_code(volts, atten, calibration), code, "{calibration:?} atten {atten} at {volts} V");
                }
            }
        }
    }
}
