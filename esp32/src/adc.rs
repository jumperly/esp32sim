//! Classic ESP32 RTC-controlled SAR ADCs, DAC outputs and touch pads.
//! ESP-IDF v5.5.4 components/soc/esp32/register/soc/sens_reg.h:473-516,708-739;
//! register/soc/rtc_io_reg.h defines DAC power/mux bits;
//! include/soc/adc_channel.h and rtc_io_periph.c define pin mappings.
//! Touch counts are inferred, not silicon calibration. Jumperly patch J50: conversions give the
//! code of a typical chip, the inverse of ESP-IDF's line fitting (`esp_periph::sar_adc`).
use esp_periph::{AnalogInputs, Device, RegRam, WriteEffect};
use esp_periph::sar_adc::Calibration;

const ADC1_PINS: [u8; 8] = [36, 37, 38, 39, 32, 33, 34, 35];
const ADC2_PINS: [u8; 10] = [4, 0, 2, 15, 13, 12, 14, 27, 25, 26];
pub fn valid_pin(pin: u8) -> bool { ADC1_PINS.contains(&pin) || ADC2_PINS.contains(&pin) }

const TOUCH_PINS: [u8; 10] = [4, 0, 2, 15, 13, 12, 14, 27, 33, 32];
pub fn touch_pin(pin: u8) -> bool { TOUCH_PINS.contains(&pin) }
// GPIO, RTC_IO register, RTC mux bit (ESP-IDF rtc_io_desc).
const PADS: [(u8, u32, u32); 18] = [
    (36, 0x7c, 27),
    (37, 0x7c, 26),
    (38, 0x7c, 25),
    (39, 0x7c, 24),
    (34, 0x80, 29),
    (35, 0x80, 28),
    (25, 0x84, 17),
    (26, 0x88, 17),
    (33, 0x8c, 18),
    (32, 0x8c, 17),
    (4, 0x94, 19),
    (0, 0x98, 19),
    (2, 0x9c, 19),
    (15, 0xa0, 19),
    (13, 0xa4, 19),
    (12, 0xa8, 19),
    (14, 0xac, 19),
    (27, 0xb0, 19),
];
/// SENS registers, mounted through the chip's `device_set!` table so MMIO probes and
/// `log_all` tracing see them.
impl Device for ClassicAdc {
    fn read(&mut self, off: u32) -> u32 { self.read_sens(off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        self.write_sens(off, v);
        WriteEffect::NONE
    }
}

#[cfg(test)]
const START: u32 = 1 << 17;
const DONE: u32 = 1 << 16;
const START_FORCE: u32 = 1 << 18;
const PAD_FORCE: u32 = 1 << 31;

pub struct ClassicAdc {
    sens: RegRam,
    pub(crate) rtc_io: RegRam,
    pub analog: AnalogInputs,
    pub now_cycles: u64,
    touched: [bool; 10],
    pub(crate) touch_timer: bool,
    /// Jumperly patch J28: the DAC outputs (GPIO25, GPIO26) the host last heard of, mV.
    dac_last: [Option<u32>; 2],
    /// Jumperly patch J30: the die temperature for SENS_SAR_SLAVE_ADDR3's TSENS_OUT (+0x44).
    pub chip_temp: esp_periph::ChipTemp,
}

impl Default for ClassicAdc {
    fn default() -> Self {
        Self::new()
    }
}

impl ClassicAdc {
    pub fn new() -> Self {
        let mut sens = RegRam::new();
        sens.write(0x2c, 0xf);
        sens.write(0x58, (1 << 25) | (4 << 16) | 0x1000);
        sens.write(0x84, (0x100 << 14) | (1 << 11));
        sens.write(0x8c, 0x3fff_ffff);
        let mut rtc_io = RegRam::new();
        for channel in 0..10 {
            rtc_io.write(0x94 + channel * 4, 4 << 23);
        }
        Self {
            sens,
            rtc_io,
            analog: AnalogInputs::new(crate::periph::CPU_HZ),
            now_cycles: 0,
            touched: [false; 10],
            touch_timer: false,
            dac_last: [None; 2],                     // Jumperly patch J28
            chip_temp: Default::default(),           // Jumperly patch J30
        }
    }

    /// Jumperly patch J69: SENS and RTC_IO after a chip reset (EN, power). What the board feeds into the chip
    /// stays, and the DAC levels the host heard of, so that it hears of the end of each (`take_dac_changes`).
    pub fn chip_reset(&mut self) {
        let fresh = Self::new();
        (self.sens, self.rtc_io, self.touch_timer) = (fresh.sens, fresh.rtc_io, fresh.touch_timer);
    }

    pub fn set_touch_input(&mut self, pin: u8, touched: bool) -> bool {
        let Some(channel) = TOUCH_PINS.iter().position(|&p| p == pin) else {
            return false;
        };
        self.touched[channel] = touched;
        true
    }

    pub(crate) fn ext0_pad(&self) -> Option<u8> {
        // IDF v5.5.4 rtc_io_reg.h:1895-1901; rtc_io_periph.c maps RTC IO
        // indices (not digital GPIO numbers). Require the selected pad's RTC mux.
        let index = (self.rtc_io.read(0xbc) >> 27) as usize;
        let &(pin, off, mux) = PADS.get(index)?;
        (self.rtc_io.read(off) & (1 << mux) != 0).then_some(pin)
    }

    pub fn rtc_pad_mask(&self) -> u64 {
        PADS.iter().fold(0, |mask, &(pin, off, mux)| {
            mask | if self.rtc_io.read(off) & (1 << mux) != 0 {
                1 << pin
            } else {
                0
            }
        })
    }

    /// Jumperly patch J69: the domain of the RTC peripherals lost its power, and with it the two converters: their
    /// XPD_DAC (bit 18) and DAC_XPD_FORCE (bit 10) of RTC_IO_PAD_DAC1_REG and RTC_IO_PAD_DAC2_REG; true if one was on.
    pub fn dacs_off(&mut self) -> bool {
        let on = !self.dac_outputs().is_empty();
        for off in [0x84, 0x88] { self.rtc_io.write(off, self.rtc_io.read(off) & !(1 << 18 | 1 << 10)); }
        on
    }

    pub fn dac_outputs(&self) -> Vec<(u8, u32)> {
        (0..2)
            .filter_map(|channel| {
                let pin = 25 + channel as u8;
                let value = self.rtc_io.read(0x84 + channel * 4);
                let powered = value & ((1 << 18) | (1 << 10)) == (1 << 18) | (1 << 10);
                let cw = self.sens.read(0x9c) & (1 << (24 + channel)) != 0;
                (powered && !cw).then_some((pin, (((value >> 19) & 255) * 3300 + 127) / 255))
            })
            .collect()
    }

    /// Jumperly patch J28: the DAC outputs that changed since the last call, `(pin, mV)` for an
    /// enabled one, `(pin, u32::MAX)` once when it turns off.
    pub fn take_dac_changes(&mut self) -> Vec<(u8, u32)> {
        let now = self.dac_outputs();
        let mut changes = Vec::new();
        for (channel, last) in self.dac_last.iter_mut().enumerate() {
            let pin = 25 + channel as u8;
            let mv = now.iter().find(|&&(p, _)| p == pin).map(|&(_, mv)| mv);
            if mv != *last {
                changes.push((pin, mv.unwrap_or(u32::MAX)));
                *last = mv;
            }
        }
        changes
    }

    pub fn read_sens(&mut self, off: u32) -> u32 {
        if matches!(off, 0x70..=0x84) && self.touch_timer && self.sens.read(0x84) & (1 << 13) == 0 {
            self.measure_touch();
        }
        match off {
            // Jumperly patch J30: SENS_SAR_SLAVE_ADDR3 (IDF v5.5.5 soc/esp32/register/soc/sens_reg.h:344-356),
            // with the model on: TSENS_RDY_OUT [30] set and TSENS_OUT [29:22] the code for the host's
            // temperature, beside the I2C slave addresses [21:0]. `temprature_sens_read`
            // (components/esp_phy/lib/esp32/librtc.a, rtc_analog.o) powers the sensor up in
            // SENS_SAR_TSENS_CTRL (+0x4c), sets TSENS_DUMP_OUT, waits 100 + 2 us with ets_delay_us and
            // reads TSENS_OUT; it polls no ready bit.
            0x44 if self.chip_temp.on => (self.sens.read(off) & 0x3f_ffff) | (1 << 30) | (self.chip_temp.classic_code() << 22),
            // Preserve the existing boot temperature-ready stub.
            0x50 => (self.sens.read(off) & !0x1ff) | 0x180,
            _ => self.sens.read(off),
        }
    }

    pub fn write_sens(&mut self, off: u32, value: u32) {
        match off {
            0x54 | 0x94 => {
                let old = self.sens.read(off);
                let out = esp_periph::sar_adc::sens_oneshot(old,
                    (value & !0xffff) | (old & 0xffff),
                    || self.convert(usize::from(off == 0x94), value, old & 0xffff));
                self.sens.write(off, out);
            }
            0x70..=0x80 => {}
            0x84 => {
                let old = self.sens.read(off);
                self.sens
                    .write(off, (value & !((1 << 30) | 0x7ff)) | (old & (1 << 10)));
                if value & (1 << 13) != 0 && value & (1 << 12) != 0 && old & (1 << 12) == 0 {
                    self.measure_touch();
                }
            }
            _ => self.sens.write(off, value),
        }
    }

    fn convert(&mut self, unit: usize, value: u32, old_data: u32) -> u32 {
        let control = self.sens.read(if unit == 0 { 0 } else { 0x90 });
        let digital = if unit == 0 {
            1 << 27
        } else {
            (1 << 27) | (1 << 28)
        };
        if value & (START_FORCE | PAD_FORCE) != START_FORCE | PAD_FORCE || control & digital != 0 {
            return old_data;
        }
        let pads = (value >> 19) & 0xfff;
        let pins: &[u8] = if unit == 0 { &ADC1_PINS } else { &ADC2_PINS };
        let channel = pads.trailing_zeros() as usize;
        let powered = (self.sens.read(0x0c) >> 18) & 3 != 2;
        let mut raw = 0;
        // Analog channels connect directly to pads. IDF5.5 gpio_config_as_analog clears RTC mux.
        if powered && pads.count_ones() == 1 && channel < pins.len() {
            let attenuation =
                ((self.sens.read(0x34 + unit as u32 * 4) >> (channel * 2)) & 3) as usize;
            let width = ((self.sens.read(0x2c) >> (unit * 2)) & 3) + 9;
            // Jumperly patch J50: the code a typical chip gives, the inverse of ESP-IDF v5.5.5's
            // line fitting with its 12 dB lookup table at the burned 1100 mV Vref; a narrower
            // width keeps the code's top bits.
            let calibration = if unit == 0 { Calibration::Esp32Adc1 } else { Calibration::Esp32Adc2 };
            raw = self.analog.convert(pins[channel], self.now_cycles, |volts| {
                esp_periph::sar_adc::voltage_code(volts, attenuation as u32, calibration)
            }) >> (12 - width);
            if control & (1 << (28 + unit)) == 0 {
                raw ^= (1 << width) - 1;
            }
        }
        DONE | raw
    }

    fn measure_touch(&mut self) {
        if self.sens.read(0x84) & (1 << 11) == 0 {
            return;
        }
        let enabled = self.sens.read(0x8c) & 0x3ff;
        for register_channel in 0..10 {
            // Classic SENS result/enable bits exchange T8 and T9; RTC pad routing does not.
            let channel = match register_channel {
                8 => 9,
                9 => 8,
                n => n,
            };
            let pad = self.rtc_io.read(0x94 + channel as u32 * 4);
            let active = enabled & (1 << register_channel) != 0 && pad & (7 << 23) != 0;
            let count = if !active {
                0
            } else if self.touched[channel] {
                300
            } else {
                1000
            };
            let off = 0x70 + (register_channel as u32 / 2) * 4;
            let shift = if register_channel & 1 == 0 { 16 } else { 0 };
            self.sens.write(
                off,
                (self.sens.read(off) & !(0xffff << shift)) | (count << shift),
            );
        }
        self.sens.write(0x84, self.sens.read(0x84) | (1 << 10));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(adc: &mut ClassicAdc, pin: u8) {
        let &(_, off, mux) = PADS.iter().find(|&&(p, _, _)| p == pin).unwrap();
        adc.rtc_io.write(off, adc.rtc_io.read(off) | (1 << mux));
    }

    fn sample(adc: &mut ClassicAdc, unit: usize, channel: usize) -> u32 {
        let off = if unit == 0 { 0x54 } else { 0x94 };
        let value = PAD_FORCE | START_FORCE | (1 << (19 + channel));
        adc.write_sens(off, value);
        assert_eq!(adc.read_sens(off) & DONE, 0);
        adc.write_sens(off, value | START);
        assert_ne!(adc.read_sens(off) & DONE, 0);
        adc.read_sens(off) & 0xffff
    }

    #[test]
    fn adc_channels_mux_width_attenuation_and_input_changes() {
        let mut adc = ClassicAdc::new();
        adc.write_sens(0, 1 << 28);
        adc.write_sens(0x90, 1 << 29);
        adc.write_sens(0x34, 0xffff);
        adc.write_sens(0x38, 0xfffff);
        for (unit, pins) in [&ADC1_PINS[..], &ADC2_PINS[..]].iter().enumerate() {
            for (channel, &pin) in pins.iter().enumerate() {
                adc.analog.set(pin, esp_periph::AnalogSource::Const(1.650));
                assert_eq!(
                    sample(&mut adc, unit, channel),
                    if unit == 0 { 1872 } else { 1884 }
                );
                route(&mut adc, pin);
                assert_eq!(
                    sample(&mut adc, unit, channel),
                    if unit == 0 { 1872 } else { 1884 }
                );
            }
        }
        adc.analog.set(34, esp_periph::AnalogSource::Const(0.800));
        assert_eq!(sample(&mut adc, 0, 6), 817);
        for width in 0..4 {
            adc.write_sens(0x2c, 0xc | width);
            assert_eq!(sample(&mut adc, 0, 6), 817 >> (3 - width));
        }
        adc.write_sens(0x2c, 0xf);
        // Jumperly patch J50: the nearest code of ESP-IDF 5.5.5's line fitting (Vref 1100 mV) at 0.8 V
        // (`esp_periph::sar_adc::calibration_tests`), no longer the rounded inverse of the line
        let expected = [3079, 2310, 1603, 817];
        for attenuation in 0..4 {
            adc.write_sens(0x34, attenuation << 12);
            assert_eq!(sample(&mut adc, 0, 6), expected[attenuation as usize]);
        }
        adc.write_sens(0, 0);
        assert_eq!(sample(&mut adc, 0, 6), 4095 - 817);
        adc.rtc_io.write(0x80, 0);
        assert_eq!(sample(&mut adc, 0, 6), 4095 - 817);
    }

    #[test]
    fn adc_start_edge_read_only_result_and_controller_selection() {
        let mut adc = ClassicAdc::new();
        route(&mut adc, 34);
        adc.write_sens(0, 1 << 28);
        adc.analog.set(34, esp_periph::AnalogSource::Const(3.300));
        assert_eq!(sample(&mut adc, 0, 6), 4095);
        adc.analog.set(34, esp_periph::AnalogSource::Const(0.000));
        let start = PAD_FORCE | START_FORCE | (1 << 25) | START;
        adc.write_sens(0x54, start);
        assert_eq!(adc.read_sens(0x54) & 0x1ffff, DONE | 4095);
        assert_eq!(sample(&mut adc, 0, 6), 0);
        adc.write_sens(0, (1 << 28) | (1 << 27));
        adc.write_sens(0x54, start & !START);
        adc.write_sens(0x54, start | DONE | 42);
        assert_eq!(adc.read_sens(0x54) & 0x1ffff, 0);
        adc.write_sens(0, 1 << 28);
        adc.analog.set(34, esp_periph::AnalogSource::Const(1.650));
        adc.analog.set(33, esp_periph::AnalogSource::Const(1.650));
        for command in [start & !PAD_FORCE, start & !START_FORCE, start | (1 << 24)] {
            adc.write_sens(0x54, 0);
            adc.write_sens(0x54, command);
            assert_eq!(adc.read_sens(0x54) & 0xffff, 0);
        }
        adc.write_sens(0x0c, 2 << 18);
        assert_eq!(sample(&mut adc, 0, 6), 0);
    }

    #[test]
    fn dac_requires_power_and_dc_mode_with_either_gpio_mux() {
        let mut adc = ClassicAdc::new();
        for channel in 0..2 {
            let off = 0x84 + channel * 4;
            let value = (128 << 19) | (1 << 18) | (1 << 10);
            adc.rtc_io.write(off, value);
            assert!(adc.dac_outputs().contains(&(25 + channel as u8, 1656)));
            adc.rtc_io.write(off, value | (1 << 17));
        }
        assert_eq!(adc.dac_outputs(), vec![(25, 1656), (26, 1656)]);
        adc.write_sens(0x9c, 1 << 24);
        assert_eq!(adc.dac_outputs(), vec![(26, 1656)]);
        adc.rtc_io.write(0x88, 1 << 17);
        assert!(adc.dac_outputs().is_empty());
    }

    /// Jumperly patch J50: at 12 dB above code 2880 the codes follow ESP-IDF 5.5.5's lookup table
    /// (adc_cali_line_fitting.c:70-101, 254-263, 408-431) at Vref 1100 mV, both units: 3.0 V reads
    /// 3789 on ADC1, not the 3547 of the line alone; ADC1 reads 4095 from 3135 mV, ADC2 from 3123 mV
    /// (the tops of their tables). A narrower width drops the low bits of that code (the SAR stops
    /// after fewer bits), and ESP-IDF's line fitting at that width (raw << (12 - width), :248-252)
    /// reads 2997 / 2999 / 2999 mV for it at 9 / 10 / 11 bits, its printed values.
    #[test]
    fn twelve_db_follows_the_line_fitting_lookup_table() {
        use esp_periph::sar_adc::{millivolts, Calibration};
        let mut adc = ClassicAdc::new();
        adc.write_sens(0, 1 << 28);                                          // ADC1: not inverted
        adc.write_sens(0x90, 1 << 29);                                       // ADC2: not inverted
        adc.write_sens(0x34, 3 << 12);                                       // ADC1 CH6 (GPIO34): 12 dB
        adc.write_sens(0x38, 3 << 4);                                        // ADC2 CH2 (GPIO2): 12 dB
        for (volts, adc1, adc2) in [(1.65, 1872, 1884), (3.0, 3789, 3807), (3.1, 4015, 4042), (3.122, 4066, 4095), (3.134, 4094, 4095), (3.135, 4095, 4095), (3.3, 4095, 4095)] {
            adc.analog.set(34, esp_periph::AnalogSource::Const(volts));
            adc.analog.set(2, esp_periph::AnalogSource::Const(volts));
            assert_eq!((sample(&mut adc, 0, 6), sample(&mut adc, 1, 2)), (adc1, adc2), "{volts} V");
        }
        adc.analog.set(34, esp_periph::AnalogSource::Const(3.0));
        for (width, mv) in [(0, 2997), (1, 2999), (2, 2999)] {
            adc.write_sens(0x2c, 0xc | width);                               // ADC1: 9, 10, 11 bits
            let shift = 3 - width;
            let code = sample(&mut adc, 0, 6);
            assert_eq!(code, 3789 >> shift, "{} bits", 9 + width);
            assert_eq!(millivolts(code << shift, 3, Calibration::Esp32Adc1), mv, "{} bits", 9 + width);
        }
    }

    /// Jumperly patch J28: the host hears an enabled DAC output once per change, and once when it
    /// turns off (`u32::MAX`).
    #[test]
    fn dac_changes_report_enabled_outputs_once_per_change() {
        let mut adc = ClassicAdc::new();
        assert!(adc.take_dac_changes().is_empty());
        let on = (1 << 18) | (1 << 10);                                      // XPD_DAC, DAC_XPD_FORCE
        adc.rtc_io.write(0x84, (128 << 19) | on);
        assert_eq!(adc.take_dac_changes(), vec![(25, 1656)]);
        assert!(adc.take_dac_changes().is_empty(), "no change, nothing to report");
        adc.rtc_io.write(0x84, (255 << 19) | on);
        assert_eq!(adc.take_dac_changes(), vec![(25, 3300)]);
        adc.rtc_io.write(0x88, on);                                          // DAC2 on, code 0
        adc.rtc_io.write(0x84, 0);
        assert_eq!(adc.take_dac_changes(), vec![(25, u32::MAX), (26, 0)]);
        assert!(adc.take_dac_changes().is_empty(), "the off state is reported once");
        adc.write_sens(0x9c, 1 << 25);                                       // DAC2 in cosine mode
        assert_eq!(adc.take_dac_changes(), vec![(26, u32::MAX)]);
    }

    /// Jumperly patch J30: TSENS_OUT reads back through Arduino-ESP32 3.3.12's `temperatureRead()`
    /// on the classic, `(temprature_sens_read() - 32) / 1.8` (cores/esp32/esp32-hal-misc.c:80-82):
    /// the code is the temperature in whole degrees Fahrenheit, so within half a degree F (0.28 °C)
    /// of the set temperature between -17.78 and 123.89 °C, the ends of the 8-bit field, and stopping
    /// at 0 / 255 beyond them; TSENS_RDY_OUT is set and the I2C slave addresses kept.
    #[test]
    fn tsens_out_reads_back_through_the_core_fahrenheit_formula() {
        let arduino = |code: u32| (f64::from(code) - 32.0) / 1.8;
        let mut adc = ClassicAdc::new();
        assert_eq!(adc.read_sens(0x44), 0, "upstream's RAM until the host takes the sensor over");
        adc.chip_temp.on = true;                                             // Jumperly mode
        assert!((arduino((adc.read_sens(0x44) >> 22) & 0xff) - 25.0).abs() < 1e-9, "25 °C before the host sets one");
        adc.write_sens(0x44, 0xffff_ffff);
        for centi in (-4000..=12500).step_by(7) {
            assert!(adc.chip_temp.set(centi));
            let v = adc.read_sens(0x44);
            assert_eq!(v & !(0xff << 22), (1 << 30) | 0x3f_ffff, "TSENS_RDY_OUT and the slave addresses");
            let code = (v >> 22) & 0xff;
            let want = f64::from(centi) / 100.0;
            match code {
                0 if want < -17.5 => {}
                255 if want > 123.6 => {}
                _ => assert!((arduino(code) - want).abs() <= 0.5 / 1.8 + 1e-9, "{centi} -> code {code} -> {}", arduino(code)),
            }
        }
        for (centi, code) in [(6000, 140), (-1050, 13), (3660, 98), (-4000, 0), (12500, 255)] {
            assert!(adc.chip_temp.set(centi));
            assert_eq!((adc.read_sens(0x44) >> 22) & 0xff, code, "{centi}");
        }
    }

    #[test]
    fn touch_oneshot_timer_and_t8_t9_routing() {
        let mut adc = ClassicAdc::new();
        adc.write_sens(0x84, (1 << 11) | (1 << 12) | (1 << 13));
        assert_ne!(adc.read_sens(0x84) & (1 << 10), 0);
        for off in (0x70..=0x80).step_by(4) {
            assert_eq!(adc.read_sens(off), 1000 << 16 | 1000);
        }
        for pin in TOUCH_PINS {
            route(&mut adc, pin);
        }
        adc.set_touch_input(4, true);
        assert_eq!(adc.read_sens(0x70) >> 16, 1000);
        adc.write_sens(0x84, 1 << 11);
        adc.touch_timer = true;
        assert_eq!(adc.read_sens(0x70) >> 16, 300);
        adc.set_touch_input(33, true);
        assert_eq!(adc.read_sens(0x80), 1000 << 16 | 300);
        adc.set_touch_input(32, true);
        assert_eq!(adc.read_sens(0x80), 300 << 16 | 300);
        adc.write_sens(0x8c, 1 << 8);
        assert_eq!(adc.read_sens(0x80), 300 << 16);
        assert!(!adc.set_touch_input(34, true));
    }
}
