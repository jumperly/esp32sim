//! Jumperly patch J37 (J4 on the C3): the host tap on upstream's LEDC of the ESP32-C6. Six
//! channels (SOC_LEDC_CHANNEL_NUM 6, ESP-IDF 5.5.5 include/soc/soc_caps.h:290) on matrix signals
//! `LEDC_LS_SIG_OUT0..5_IDX` = 0..5 (include/soc/gpio_sig_map.h:10-15). `PwmTap` queues a change
//! when a channel's frequency or duty differs from the last report. The MCPWM is not tapped.
use crate::periph::Peripherals;

/// One PWM output as the circuit sees it. Same fields the S3 and C3 taps and `esp32sim_pwm_take` use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PwmOut {
    pub signal: u32,
    pub enabled: bool,
    pub idle_high: bool,
    pub freq: f64,
    pub duty: f64,
}

/// `LEDC_LS_SIG_OUT0_IDX` on the C6 (include/soc/gpio_sig_map.h:10).
pub const LEDC_SIG_OUT0: u32 = 0;
const CHANNELS: usize = 6;

fn off(signal: u32, idle_high: bool) -> PwmOut {
    PwmOut { signal, enabled: false, idle_high, freq: 0.0, duty: 0.0 }
}

pub struct PwmTap {
    last: [PwmOut; CHANNELS],
    pub events: Vec<(u64, PwmOut)>,
}

impl Default for PwmTap {
    fn default() -> Self { Self::new() }
}

impl PwmTap {
    pub fn new() -> Self {
        PwmTap {
            last: std::array::from_fn(|i| off(LEDC_SIG_OUT0 + i as u32, false)),
            events: Vec::new(),
        }
    }

    /// Record every channel whose output changed since the last check; true if any did.
    pub fn check(&mut self, p: &Peripherals, cycle: u64) -> bool {
        let mut changed = false;
        for (i, last) in self.last.iter_mut().enumerate() {
            let signal = LEDC_SIG_OUT0 + i as u32;
            let now = match p.ledc.tap_output(i) {
                Some((freq, duty)) => PwmOut { signal, enabled: true, idle_high: p.ledc.channel_idle_high(i), freq, duty },
                None => off(signal, p.ledc.channel_idle_high(i)),
            };
            if *last != now {
                *last = now;
                self.events.push((cycle, now));
                changed = true;
            }
        }
        changed
    }

    /// A chip reset turns every channel off: report the ones that ran; true if any did.
    pub fn reset(&mut self, cycle: u64) -> bool {
        let mut any = false;
        for last in &mut self.last {
            if last.enabled {
                self.events.push((cycle, off(last.signal, false)));
                any = true;
            }
            *last = off(last.signal, false);
        }
        any
    }

    /// Jumperly patch J69: the level a pad has on `signal` when its latch closes: the one a running output holds for
    /// longer (all the time at 0 and 100 %), the idle level of a stopped one; `None` for any other signal.
    pub fn level(&self, signal: u32) -> Option<bool> {
        let out = self.last.iter().find(|out| out.signal == signal)?;
        Some(if out.enabled { out.duty >= 0.5 } else { out.idle_high })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::periph::PERIPH_BASE;
    use esp_periph::Device;

    /// The C6's LEDC takes its clock from PCR: PCR_LEDC_CONF (+0x34) CLK_EN bit 0 and RST_EN bit 1
    /// (register/soc/pcr_reg.h:362-376), PCR_LEDC_SCLK_CONF (+0x38) SCLK_SEL [21:20] (1 = PLL
    /// 80 MHz) and SCLK_EN bit 22 (:381-396). LEDC_TIMER0_CONF (+0xa0, register/soc/ledc_reg.h:707):
    /// resolution [4:0], divider from bit 5 (8 fractional bits), PARA_UP bit 26 (:751-754).
    /// CH0: DUTY +0x8 (:93, 4 fractional bits), CONF1 DUTY_START bit 31, CONF0 SIG_OUT_EN bit 2 and
    /// PARA_UP bit 4 (:48-51).
    #[test]
    fn ledc_reports_channel_0_on_signal_0() {
        let mut p = Peripherals::new([0; 6]);
        let mut t = PwmTap::new();
        p.write32(PERIPH_BASE + 0x96034, 1);
        p.write32(PERIPH_BASE + 0x96038, (1 << 22) | (1 << 20));
        // 80 MHz / (80000 / 256 * 256) = 1 kHz at 8 bits
        p.ledc.write(0xa0, 8 | (80_000 << 5) | (1 << 26));
        p.ledc.write(0x08, 64 << 4);
        assert!(!t.check(&p, 5));
        p.ledc.write(0x0c, 1 << 31);
        p.ledc.write(0x00, (1 << 2) | (1 << 4));
        assert!(t.check(&p, 10));
        let (cycle, o) = t.events.pop().expect("no change");
        assert_eq!(cycle, 10);
        assert_eq!(o.signal, 0);
        assert!(o.enabled);
        assert!((o.freq - 1000.0).abs() < 1e-6, "{o:?}");
        assert!((o.duty - 0.25).abs() < 1e-9, "{o:?}");
        // no PCR clock: the channel is off
        p.write32(PERIPH_BASE + 0x96038, 0);
        assert!(t.check(&p, 20));
        assert!(!t.events.pop().unwrap().1.enabled);
        assert!(!t.reset(30), "nothing ran at the reset");
    }
}
