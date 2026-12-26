//! Jumperly patch J69: what the current of the chip depends on most, for a host that models the circuit
//! its supply comes from: the time the radio had its power and the time the chip was in deep sleep, in
//! the bus's cycles. ESP-IDF powers the radio for a scan, a join and the beacons it listens to and not in
//! between (`esp_phy_enable`, `esp_phy_disable`), so this is the time the receiver takes its current. The clock of
//! the CPU, which the rest goes by. And what the pads of a sleeping chip show (`Pad`).

/// The power switches of the radio's analog part in RTC_CNTL_ANA_CONF_REG, 0x6000_8034 on the S3 and the C3,
/// 0x3ff4_8030 on the classic ESP32: RTC_CNTL_RFRX_PBUS_PU, bit 28, and RTC_CNTL_TXRF_I2C_PU, bit 27 (IDF v5.5.5
/// soc/<chip>/register/soc/rtc_cntl_reg.h). The PHY library sets them in `phy_wakeup_init` and clears them in
/// `phy_close_rf` (esp_phy/src/phy_init.c). The clocks of the PHY tell less: the start of a sketch leaves
/// them on on the S3 and the C3, and on the C6 some stay on after the first time.
pub const RTC_RF_POWER: u32 = 1 << 28 | 1 << 27;
/// The same switches of the C6 in PMU_RF_PWC_REG, 0x600b_0154: PMU_XPD_RFRX_PBUS, bit 29, and
/// PMU_XPD_TXRF_I2C, bit 28 (soc/esp32c6/register/soc/pmu_reg.h).
pub const PMU_RF_POWER: u32 = 1 << 29 | 1 << 28;

/// The crystal of the four chips' boards and the fast RC oscillator of the newer three, MHz.
pub const XTAL_MHZ: u32 = 40;
pub const RC_FAST_MHZ: u32 = 17;

/// The CPU's clock off the PLL, MHz, by CPUPERIOD_SEL, bits 0-1 of DPORT_CPU_PER_CONF_REG of the classic ESP32 and
/// of SYSTEM_CPU_PER_CONF_REG of the S3 and the C3 (`clk_ll_cpu_get_freq_mhz_from_pll`, IDF v5.5.5 hal/clk_tree_ll.h).
pub fn pll_cpu_mhz(cpu_per_conf: u32) -> u32 { 80 * ((cpu_per_conf & 3) + 1).min(3) }

/// The CPU's clock of the S3 and the C3, MHz, by SYSTEM_SYSCLK_CONF_REG, SOC_CLK_SEL in bits 10-11 and PRE_DIV_CNT
/// in bits 0-9 (`clk_ll_cpu_get_src`, `clk_ll_cpu_get_divider`), and SYSTEM_CPU_PER_CONF_REG.
pub fn system_cpu_mhz(sysclk_conf: u32, cpu_per_conf: u32) -> u32 {
    let divider = (sysclk_conf & 0x3ff) + 1;
    match sysclk_conf >> 10 & 3 { 1 => pll_cpu_mhz(cpu_per_conf), 2 => RC_FAST_MHZ / divider, _ => XTAL_MHZ / divider }
}

/// The time a state lasted: the periods that ended and the start of the one that runs.
#[derive(Clone, Copy, Default)]
struct Spent { ended: u64, since: Option<u64> }

impl Spent {
    fn set(&mut self, on: bool, now: u64) {
        match self.since {
            None if on => self.since = Some(now),
            Some(from) if !on => { self.ended += now - from; self.since = None; }
            _ => {}
        }
    }
    fn so_far(&self, now: u64) -> u64 { self.ended + self.since.map_or(0, |from| now - from) }
}

/// Cycles since the machine was made; a chip reset keeps them.
#[derive(Clone, Copy, Default)]
pub struct PowerUse { radio: Spent, asleep: Spent }

impl PowerUse {
    /// The radio's power went on or off.
    pub fn radio(&mut self, on: bool, now: u64) { self.radio.set(on, now); }

    /// The digital domain lost its power, and the radio with it.
    pub fn fall_asleep(&mut self, now: u64) {
        self.radio.set(false, now);
        self.asleep.set(true, now);
    }

    /// A chip reset, a wake from deep sleep among them: awake, the radio off.
    pub fn reset(&mut self, now: u64) {
        self.radio.set(false, now);
        self.asleep.set(false, now);
    }

    /// The digital domain is off, until a reset.
    pub fn asleep(&self) -> bool { self.asleep.since.is_some() }

    /// Up to `now`: the cycles with the radio's power on, the cycles in deep sleep.
    pub fn so_far(&self, now: u64) -> (u64, u64) { (self.radio.so_far(now), self.asleep.so_far(now)) }
}

/// What a pad shows of its registers. The hold latch keeps the state the pad had when it was set, a
/// chip reset and deep sleep included (`gpio_hold_en`, IDF v5.5.5 driver/gpio.h); a pad without it lets go
/// of its net when the digital domain loses its power.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pad { Live, Held, Off }

impl Pad {
    pub fn new(held: bool, asleep: bool) -> Self {
        if held { Pad::Held } else if asleep { Pad::Off } else { Pad::Live }
    }

    /// RTC_CNTL_DIG_ISO_REG of the classic ESP32, the S3 and the C3: whether the digital pads hold in deep
    /// sleep, DG_PAD_AUTOHOLD_EN (bit 11) without DG_PAD_FORCE_UNHOLD (bit 14), as
    /// `gpio_ll_deep_sleep_hold_is_en` reads it.
    pub fn autohold(dig_iso: u32) -> bool { dig_iso & (1 << 11 | 1 << 14) == 1 << 11 }
}

/// The pads of a chip as its pin watch takes them: the ones a hold latch keeps, and whether the digital
/// domain is off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pads { pub held: u64, pub asleep: bool }

impl Pads {
    pub fn of(self, pin: usize) -> Pad { Pad::new(self.held & 1 << pin != 0, self.asleep) }
}

/// The state word (`state` of a chip's `jumperly`) of a pad that nothing drives or pulls, as after a reset:
/// the selector of a plain GPIO and no more.
pub const LET_GO: u32 = 0x100 << 16;

/// The state word of a pad whose latch closed over a PWM signal: `high`, the level of that moment, on a plain pad,
/// for the signal goes on without it. The pulls, the open drain and the input stay as they were.
pub fn latched(state: u32, high: bool) -> u32 { LET_GO | state & 0xfffc | 1 << 1 | u32::from(high) }

/// What a sleep the guest asked for needs that the model lacks, for the host log: each line once a run.
/// (No "reset" in them: the host's adapter takes a warning with that word for a chip reset.)
#[derive(Clone, Default)]
pub struct SleepNotes { told: Vec<&'static str>, taken: usize }

impl SleepNotes {
    pub const LIGHT: &'static str = "[emu] light sleep: not modelled, the sketch stops in esp_light_sleep_start()";
    pub const WAKE: &'static str = "[emu] deep sleep: only the RTC timer wakes the chip, other wake sources never fire";

    pub fn tell(&mut self, line: &'static str) { if !self.told.contains(&line) { self.told.push(line); } }

    /// The lines since the last call.
    pub fn take(&mut self) -> Vec<String> {
        let from = std::mem::replace(&mut self.taken, self.told.len());
        self.told[from..].iter().map(|line| line.to_string()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_state_counts_from_the_write_that_starts_it_to_the_one_that_ends_it() {
        let mut p = PowerUse::default();
        assert_eq!(p.so_far(50), (0, 0));
        p.radio(true, 100);
        p.radio(true, 150);                       // on already
        assert_eq!(p.so_far(160), (60, 0));
        p.radio(false, 200);
        p.radio(false, 250);
        assert_eq!(p.so_far(1000), (100, 0));
        p.radio(true, 1000);
        assert_eq!(p.so_far(1010), (110, 0), "on top of the time before");
    }

    #[test]
    fn deep_sleep_ends_the_radio_and_a_reset_ends_both() {
        let mut p = PowerUse::default();
        p.radio(true, 0);
        p.fall_asleep(10);
        assert_eq!(p.so_far(30), (10, 20));
        p.reset(40);
        assert_eq!(p.so_far(90), (10, 30));
        p.radio(true, 100);
        p.reset(105);                             // a watchdog, a software reset
        assert_eq!(p.so_far(200), (15, 30));
    }

    #[test]
    fn a_pad_is_held_live_or_off() {
        assert_eq!(Pad::new(false, false), Pad::Live);
        assert_eq!(Pad::new(false, true), Pad::Off);
        assert_eq!((Pad::new(true, false), Pad::new(true, true)), (Pad::Held, Pad::Held));
        assert!(Pad::autohold(1 << 11));
        assert!(!Pad::autohold(1 << 11 | 1 << 14), "the reset value of FORCE_UNHOLD wins");
        assert!(!Pad::autohold(0));
    }

    #[test]
    fn a_line_about_sleep_is_told_once_a_run() {
        let mut n = SleepNotes::default();
        assert!(n.take().is_empty());
        n.tell(SleepNotes::LIGHT);
        n.tell(SleepNotes::LIGHT);
        assert_eq!(n.take(), [SleepNotes::LIGHT]);
        n.tell(SleepNotes::LIGHT);
        n.tell(SleepNotes::WAKE);
        assert_eq!(n.take(), [SleepNotes::WAKE]);
        assert!(n.take().is_empty());
    }
}
