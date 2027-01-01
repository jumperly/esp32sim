//! ESP32-C6 peripherals.
//!
//! The data-path IP is the C3's — UART, USB-Serial/JTAG, systimer, timer groups, GPIO, the SPI
//! flash controller, SHA/AES/RSA have the same register layouts — so those models come from
//! `esp-periph`. Written here: the address map, the interrupt matrix with its PLIC/INTPRI
//! front-ends, the L1 cache controller, the always-on LP blocks (reset cause, software reset,
//! RTC timer, store registers, watchdog), PCR, PMU and the RNG.

use crate::radio::Ieee802154;
use crate::wifi::{ModemBb, WifiMac};
use emu_core::{ClockDomain, ClockTree};
use esp_periph::{device_set, mmio, Device, DeviceSet, Dispatch, Misc, RegRam, WriteEffect, NO_SOURCE};
use esp_periph::{Aes, Efuse, Gpio, GpSpi, Ledc, LedcLayout, Mcpwm, Rsa, Sha, SpiMem, Systimer, TimerGroup, Uart, UartLayout, UsbSerialJtag};
use esp_periph::{RST_DEEPSLEEP, RST_POWERON, RST_SW_CPU, RST_SW_SYS};

pub const CPU_HZ: u64 = 160_000_000;
pub const PERIPH_BASE: u32 = 0x6000_0000;
pub const PERIPH_END: u32 = 0x6010_0000;
/// The CPU-subsystem window: PLIC (machine 0x000, user 0x400) and CLINT (0x800, 0xc00).
pub const CPU_SUB_BASE: u32 = 0x2000_1000;
pub const CPU_SUB_END: u32 = 0x2000_2000;

/// Interrupt sources, numbered by the order of the `INTMTX_CORE0_*_MAP_REG` registers (which is
/// also `soc/interrupts.h`'s order on this chip). Only the sources we can assert are listed.
pub mod src {
    pub const WIFI_MAC: usize = 0; pub const WIFI_PWR: usize = 2;
    pub const LP_TIMER: usize = 7; pub const ZB_MAC: usize = 12; pub const PMU: usize = 13; pub const EFUSE: usize = 14;
    pub const LP_RTC_TIMER: usize = 15; pub const LP_WDT: usize = 18;
    /// Jumperly patch J39: ETS_LP_UART_INTR_SOURCE (IDF v5.5.5 soc/esp32c6/include/soc/interrupts.h:34),
    /// INTMTX_CORE0_LP_UART_INTR_MAP_REG at +0x40 (register/soc/interrupt_matrix_reg.h:205-208).
    pub const LP_UART: usize = 16;
    /// software interrupts, raised by writing `INTPRI_CPU_INTR_FROM_CPU_n`: the FreeRTOS yield
    pub const FROM_CPU0: usize = 22;
    pub const GPIO: usize = 30; pub const MSPI: usize = 40; pub const I2S: usize = 41;
    pub const UART0: usize = 43; pub const UART1: usize = 44; pub const LEDC: usize = 45;
    pub const USB_SERIAL_JTAG: usize = 48; pub const RMT: usize = 49; pub const I2C_EXT0: usize = 50;
    pub const TG0_T0: usize = 51; pub const TG0_T1: usize = 52; pub const TG0_WDT: usize = 53;
    pub const TG1_T0: usize = 54; pub const TG1_T1: usize = 55; pub const TG1_WDT: usize = 56;
    pub const SYSTIMER_T0: usize = 57; pub const SYSTIMER_T1: usize = 58; pub const SYSTIMER_T2: usize = 59;
    pub const MCPWM0: usize = 61;
    // IDF v5.5.4 components/soc/esp32c6/include/soc/interrupts.h, ETS_PCNT_INTR_SOURCE.
    pub const PCNT: usize = 62;
    // IDF v5.5.4 components/soc/esp32c6/include/soc/interrupts.h:83-85.
    pub const PARLIO: usize = 63;
    // IDF v5.5.3 components/soc/esp32c6/include/soc/interrupts.h:86, ETS_SLC0_INTR_SOURCE.
    pub const SLC0: usize = 64;
    pub const DMA_IN_CH0: usize = 66; pub const DMA_OUT_CH0: usize = 69; pub const GPSPI2: usize = 72;
    pub const AES: usize = 73; pub const SHA: usize = 74; pub const RSA: usize = 75; pub const ECC: usize = 76;
    pub const COUNT: usize = 77;
}

/// The interrupt matrix (`INTMTX`, 0x60010000): 77 peripheral sources, each mapped to one of the
/// 31 CPU interrupt lines, then the three read-only status registers.
pub struct IntMatrix {
    pub map: [u32; src::COUNT],
    /// `INTMTX_CORE0_INT_STATUS_REG_0..2`: the asserted sources, published by
    /// `Peripherals::refresh_lines`, which also uses it as its change-detection baseline.
    pub status: [u32; 4],
    ram: RegRam,
}
impl Default for IntMatrix { fn default() -> Self { Self::new() } }
impl IntMatrix {
    pub fn new() -> Self { IntMatrix { map: [0; src::COUNT], status: [0; 4], ram: RegRam::new() } }
    pub fn read(&self, off: u32) -> u32 {
        match off {
            off if off < src::COUNT as u32 * 4 => self.map[(off / 4) as usize],
            // INTMTX_CORE0_INT_STATUS_REG_0..2. The last map register is ECC_INTR_MAP at
            // 0x130, so the source map ends exactly where these begin (src::COUNT * 4 == 0x134)
            // and without this arm they fall through to register RAM and read zero -- leaving
            // esp-hal's vectored handler unable to tell which source fired, so it never clears
            // the latch and a level-triggered line re-fires forever. ESP-IDF v5.5.4,
            // components/soc/esp32c6/register/soc/interrupt_matrix_reg.h.
            0x134..=0x13c => self.status[((off - 0x134) / 4) as usize],
            _ => self.ram.read(off),
        }
    }
    /// The status registers are read-only: a write to them lands in register RAM that
    /// `read` shadows.
    pub fn write(&mut self, off: u32, v: u32) {
        match off { off if off < src::COUNT as u32 * 4 => self.map[(off / 4) as usize] = v & 0x1f, _ => self.ram.write(off, v) }
    }
}
impl Device for IntMatrix {
    fn read(&mut self, off: u32) -> u32 { IntMatrix::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { IntMatrix::write(self, off, v); WriteEffect::NONE }
}

/// The CPU interrupt controller: enable, type, priority and threshold per line, reachable as
/// the PLIC (0x20001000, what ESP-IDF drives) and as INTPRI (0x600C5000, the same state with the
/// C3's register order plus the four software-interrupt latches). A line is taken when it is
/// enabled, its priority is at or above the threshold, and `mstatus.MIE` is set; the CPU then
/// vectors to `mtvec + 4*line`. Level lines follow the source; edge lines latch until cleared.
pub struct Intc {
    pub lines: esp_periph::intmtx::Lines,
    /// INTPRI_CPU_INTR_FROM_CPU_0..3
    pub sw_int: u32,
    /// Jumperly patch J70: bit 0 of the CLINT's MSIP, the machine software interrupt.
    pub msip: bool,
    ram: RegRam,
}
impl Default for Intc { fn default() -> Self { Self::new() } }
impl Intc {
    pub fn new() -> Self { Intc { lines: Default::default(), sw_int: 0, msip: false, ram: RegRam::new() } }

    /// Jumperly patch J70: what the CPU is to take. The machine software interrupt, ID 3, stands behind every pending
    /// external line, and the threshold does not mask it (ESP32-C6 TRM v1.2, 1.6.2 and 1.7.1); the core gates it with
    /// `mie.MSIE`. esp-rtos switches its threads with it.
    pub fn irq(&self) -> Option<u32> {
        self.lines.pending().or(self.msip.then_some(riscv_rv32::exec::IRQ_LOCAL | 3))
    }

    /// INTPRI register order.
    pub fn intpri_read(&self, off: u32) -> u32 {
        match off {
            0x00 => self.lines.enable, 0x04 => self.lines.int_type, 0x08 => self.lines.level | self.lines.edge_pending,
            0x0c..=0x88 => self.lines.pri[((off - 0x0c) / 4) as usize], 0x8c => self.lines.thresh,
            0x90..=0x9c => (self.sw_int >> ((off - 0x90) / 4)) & 1,
            0xa8 => 0,
            _ => self.ram.read(off),
        }
    }
    pub fn intpri_write(&mut self, off: u32, v: u32) {
        match off {
            0x00 => self.lines.enable = v, 0x04 => self.lines.int_type = v,
            0x0c..=0x88 => self.lines.pri[((off - 0x0c) / 4) as usize] = v & 0xf, 0x8c => self.lines.thresh = v & 0xf,
            0x90..=0x9c => { let b = (off - 0x90) / 4; if v & 1 != 0 { self.sw_int |= 1 << b } else { self.sw_int &= !(1 << b) } }
            0xa8 => self.lines.edge_pending &= !v,
            _ => self.ram.write(off, v),
        }
    }
    /// PLIC register order: enable, type, clear, EIP status, 32 priorities, then the threshold at
    /// 0x90 (the interrupt handler raises it to the taken line's priority + 1 before enabling
    /// nesting) and the claim register. The user-level copy at 0x400 is accepted and ignored.
    pub fn plic_read(&self, off: u32) -> u32 {
        match off {
            0x00 => self.lines.enable, 0x04 => self.lines.int_type, 0x08 => 0, 0x0c => self.lines.level | self.lines.edge_pending,
            0x10..=0x8c => self.lines.pri[((off - 0x10) / 4) as usize], 0x90 => self.lines.thresh,
            0x94 => self.lines.pending().unwrap_or(0),          // CLAIM: the line being taken
            _ => self.ram.read(off),
        }
    }
    pub fn plic_write(&mut self, off: u32, v: u32) {
        match off {
            0x00 => self.lines.enable = v, 0x04 => self.lines.int_type = v, 0x08 => self.lines.edge_pending &= !v,
            0x10..=0x8c => self.lines.pri[((off - 0x10) / 4) as usize] = v & 0xf, 0x90 => self.lines.thresh = v & 0xff,
            _ => self.ram.write(off, v),
        }
    }
}
impl Device for Intc {
    fn read(&mut self, off: u32) -> u32 { Intc::intpri_read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Intc::intpri_write(self, off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { (self.sw_int & 0xf) as u64 }
}

/// The L1 cache controller. As on the C3 only the "operation finished" bits matter: the ROM and
/// the bootloader kick a sync/lock/preload and poll for done.
pub struct Cache { ram: RegRam }
impl Default for Cache { fn default() -> Self { Self::new() } }
impl Cache {
    pub fn new() -> Self { Cache { ram: RegRam::new() } }
    pub fn read(&self, off: u32) -> u32 {
        let v = self.ram.read(off);
        match off {
            0x02c => if v & (1 << 16) != 0 { v | (1 << 18) } else { v & !(1 << 18) },   // FREEZE_CTRL: DONE follows ENA
            0x088 => v | (1 << 2),                 // LOCK_CTRL: LOCK_DONE
            0x098 => v | (1 << 4),                 // SYNC_CTRL: SYNC_DONE
            0x0d8 => v | (1 << 1),                 // PRELOAD_CTRL: PRELOAD_DONE
            0x134 => v | (1 << 1),                 // AUTOLOAD_CTRL: AUTOLOAD_DONE
            0x3fc => 0x2207_0400,                  // DATE
            _ => v,
        }
    }
    pub fn write(&mut self, off: u32, v: u32) { self.ram.write(off, v); }
}
impl Device for Cache {
    fn read(&mut self, off: u32) -> u32 { Cache::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Cache::write(self, off, v); WriteEffect::NONE }
}

/// The always-on LP system blocks, one device: LP_CLKRST at 0x000 (reset cause, CPU reset),
/// LP_AON at 0x400 (the ten STORE registers, the software-reset bits), LP_WDT at 0x800, LP_TIMER
/// at 0xc00 (the RTC counter the app reads for wall time). All of it survives a CPU reset.
pub struct LpSys {
    pub ram: RegRam,
    pub reset_cause: u32,
    pub sw_reset: bool,
    /// LP_TIMER: RTC slow-clock ticks since power-on and the value latched by an UPDATE
    pub slow_ticks: u64,
    pub time_latch: u64,
    /// The HP domain is powered down in deep sleep (`SocBus::pmu_sleep_request`) until a wake resets it.
    pub deep_sleep: bool,
    /// PMU_SLP_WAKEUP_CNTL2 (the enabled wake sources) at entry, and the source that woke the chip,
    /// which the bus copies to PMU_SLP_WAKEUP_STATUS0 after the reset.
    pub wake_ena: u32,
    pub wake_cause: u32,
}
impl Default for LpSys { fn default() -> Self { Self::new() } }
impl LpSys {
    pub const CLKRST: u32 = 0x000; pub const AON: u32 = 0x400; pub const WDT: u32 = 0x800; pub const TIMER: u32 = 0xc00;
    pub fn new() -> Self { LpSys { ram: RegRam::new(), reset_cause: RST_POWERON, sw_reset: false, slow_ticks: 0, time_latch: 0, deep_sleep: false, wake_ena: 0, wake_cause: 0 } }
    /// PMU_LP_TIMER_WAKEUP_EN, bit 4 of PMU_SLP_WAKEUP_CNTL2 and of STATUS0 (IDF v5.5.5
    /// esp_hw_support/port/esp32c6/private_include/pmu_bit_defs.h:17).
    pub const LP_TIMER_WAKEUP: u32 = 1 << 4;
    /// The LP timer's alarm 0 wakes a deep sleep. `lp_timer_hal_set_alarm_target` writes the target to
    /// LP_TIMER_TAR0_LOW and TAR0_HIGH[15:0] and sets TAR0_HIGH.MAIN_TIMER_TAR_EN0 (bit 31): IDF v5.5.5
    /// hal/lp_timer_hal.c:18-23, soc/esp32c6/register/soc/lp_timer_reg.h:17-43. The wake resets the
    /// HP domain with DEEPSLEEP_RESET.
    pub fn timer_wake(&mut self) {
        if self.wake_ena & Self::LP_TIMER_WAKEUP == 0 || self.sw_reset { return; }
        let high = self.ram.read(Self::TIMER + 0x04);
        if high & (1 << 31) == 0 || self.slow_ticks < (u64::from(high & 0xffff) << 32 | u64::from(self.ram.read(Self::TIMER))) { return; }
        self.wake_cause = Self::LP_TIMER_WAKEUP;
        self.request_reset(RST_DEEPSLEEP);
    }
    fn request_reset(&mut self, cause: u32) { self.reset_cause = cause; self.sw_reset = true; }
    pub fn read(&self, off: u32) -> u32 {
        match off {
            0x010 => (self.ram.read(off) & !0x1f) | (self.reset_cause & 0x1f),   // LP_CLKRST_RESET_CAUSE
            0xc14 => self.time_latch as u32, 0xc18 => (self.time_latch >> 32) as u32,   // LP_TIMER_MAIN_BUF0
            0xc10 => self.ram.read(off) & !(1 << 28),                                   // MAIN_TIMER_UPDATE self-clears
            0x3fc | 0x7fc | 0xbfc | 0xffc => 0x2207_0400,
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        match off {
            0x434 => { if v & (1 << 31) != 0 { self.request_reset(RST_SW_SYS); } self.ram.write(off, v & !(1 << 31)); }   // LP_AON_SYS_CFG.HPSYS_SW_RESET
            0x438 => { if v & (1 << 28) != 0 { self.request_reset(RST_SW_CPU); } self.ram.write(off, v & !(1 << 28)); }   // LP_AON_CPUCORE0_CFG.CPU_CORE0_SW_RESET
            0xc10 => { if v & (1 << 28) != 0 { self.time_latch = self.slow_ticks; } self.ram.write(off, v); }
            _ => self.ram.write(off, v),
        }
    }
}
impl Device for LpSys {
    fn read(&mut self, off: u32) -> u32 { LpSys::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { LpSys::write(self, off, v); WriteEffect::NONE }
    fn clock(&self) -> Option<ClockDomain> { Some(ClockDomain::RtcSlow) }
    fn tick(&mut self, ticks: u64) { self.slow_ticks += ticks; if self.deep_sleep { self.timer_wake(); } }
}

/// The C6's SPI flash controller is the shared `SpiMem` plus a few status registers of its own:
/// the ROM's `SPI_init` waits for the AXI FIFOs to report empty (AXI_ERR_ADDR, 0x170) before
/// touching the flash.
pub struct SpiMemC6(pub SpiMem);
impl Device for SpiMemC6 {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x170 => 0xfc00_0000,                  // ALL_AXI_TRANS_AFIFO_EMPTY and every AFIFO empty/idle bit
            _ => Device::read(&mut self.0, off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Device::write(&mut self.0, off, v) }
    fn debug(&mut self, on: bool) { Device::debug(&mut self.0, on) }
}

/// The analog I2C master (regi2c): two hosts, each a CTRL word — [7:0] slave block, [15:8]
/// register, [23:16] data, [24] write, [25] busy — through which the ROM, IDF and the PHY blob
/// reach the PLL, bias, ADC and RF trim registers. Written values read back per (block,
/// register), like the S3 model. Two things the blobs poll for must come back set:
/// `ANA_CONF0.BBPLL_CAL_DONE`, and the RF block's (0x63) status bits — its registers read as
/// 0xff until written, which is what the PHY's calibration loops wait for.
pub struct AnaMst {
    ram: RegRam,
    pub ana: esp_periph::Regi2c,
    /// Jumperly patch J38: the RF PLL block's (0x62) two calibration-done bits read set, so the
    /// mask ROM's `wait_rfpll_cal_end` and the PHY's `rfpll_chgp_cal` see their calibration end at
    /// the first poll instead of waiting 2 ms each and logging (`rf_pll_done_bits`). Off by default:
    /// upstream's goldens keep the ROM's `error: pll_cal exceeds 2ms!!!` lines. Survives a reset.
    pub rf_pll_done: bool,
}
impl Default for AnaMst { fn default() -> Self { Self::new() } }
impl AnaMst {
    pub fn new() -> Self { AnaMst { ram: RegRam::new(), ana: Default::default(), rf_pll_done: false } }
    fn ctrl_read(&self, off: u32) -> u32 {
        let c = self.ram.read(off);
        // the RF block (0x63): register 0 is the sigma-delta modulator status the PHY's
        // `wait_i2c_sdm_stable` polls for 0x5b; the other status registers read all-ones
        let v = self.ana.read(0, c, |key| match key { 0x0063 => &0x5b, k if k & 0xff == 0x63 => &0xff, _ => &0 });
        if self.rf_pll_done && c & (1 << 24) == 0 { v | rf_pll_done_bits(c) } else { v }   // Jumperly patch J38
    }
}

/// Jumperly patch J38: the done bits of the RF PLL block (slave 0x62) a read control word `c`
/// ([7:0] block, [15:8] register) gets ORed into its data byte ([23:16]); 0 for any other register.
/// It matches the block and the register only (`c & 0xffff`): neither the control register that
/// carried the word (I2C_ANA_MST_I2C0_CTRL / _I2C1_CTRL, +0x0 / +0x4, register/soc/i2c_ana_mst_reg.h:16,
/// :30; the `host` argument of the ROM's `rom_i2c_readReg*`) nor its bits above 23 count, and
/// `ctrl_read` asks only for a read (bit 24 clear). That is safe because `AnaMst` has one register
/// file for both hosts (`ctrl_read` and `write` pass host 0 to `Regi2c`): before the patch block 0x62
/// register 7 or 14 read the same through either control register, and now it reads that value with
/// the done bit set through either. Both polls that wait for the bits pass host 1 to
/// `rom_i2c_readReg_Mask` (`rom_phyFuns` + 92 = 0x4000412c):
/// - register 7 bit 1, the RF PLL calibration's end: the C6 mask ROM's `wait_rfpll_cal_end`
///   (0x40005984) reads `(0x62, 1, 7, 1, 1)` up to 100 times, `ets_delay_us(20)` before each
///   (0x400059a4..0x400059be), and `ets_printf`s "error: pll_cal exceeds 2ms!!!" at the 100th
///   (0x400059c0..0x400059c8, the string at 0x400499c0);
/// - register 14 bit 7, the charge-pump calibration's end: `rfpll_chgp_cal` of the PHY library
///   (esp32c6-libs/3.3.12 ld/libphy.a, phy_rfpll.o, +0x68..+0x9e) reads `(0x62, 1, 14, 7, 7)` the
///   same 100 times and `phy_printf`s "error: chgp_cal no done!!!" (an IDF build's `I (..) phy:`
///   line; silent at the Arduino core's default log level).
///
/// No other reader of these registers expects the bits clear: the ROM's `read_pll_cap`
/// (0x40005ab2..0x40005ac6) and `get_rf_freq_cap` (0x40003af6..0x40003b08) read register 7 bit 2,
/// `rfpll_chgp_cal` then reads register 14 bits 4:0 (+0xa2..+0xb4). Calibrations are instant in
/// the model, as upstream's S31 has them (`esp32s31::analog`, `phy_transaction`).
#[inline]
fn rf_pll_done_bits(c: u32) -> u32 {
    match c & 0xffff { 0x0762 => 0x02 << 16, 0x0e62 => 0x80 << 16, _ => 0 }
}
impl Device for AnaMst {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00 | 0x04 => self.ctrl_read(off),
            0x18 => self.ram.read(off) | (1 << 24),
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        if off == 0x00 || off == 0x04 { self.ana.write(0, v); }
        self.ram.write(off, v);
        WriteEffect::NONE
    }
}

/// Jumperly patch J39: the LP UART at DR_REG_LP_UART_BASE 0x600B1400 (IDF v5.5.5
/// soc/esp32c6/register/soc/reg_base.h:66), the C6's third UART (SOC_UART_NUM 3, SOC_UART_HP_NUM 2:
/// include/soc/soc_caps.h:510-511) and so Arduino's `Serial2` (`HardwareSerial Serial2(2)`,
/// HardwareSerial.cpp:68 of the 3.3.12 core) on its fixed pads GPIO4 RX / GPIO5 TX
/// (include/soc/uart_pins.h:25-26). Upstream maps no device here: the block is register RAM, and with
/// `unconnected` off it stays exactly that. On (Jumperly mode) it is a port with nothing on its pads:
/// what the guest writes to the FIFO is dropped as if it went out at once, nothing is ever received.
/// What the driver waits for (hal/esp32c6/include/hal/uart_ll.h of the C6 libs):
/// - LP_UART_REG_UPDATE (+0x98) bit 0 clears itself once the registers are synchronised (R/W/SC,
///   register/soc/lp_uart_reg.h:1315-1322); `uart_ll_update` sets it and spins until it reads clear
///   (uart_ll.h:102-106). Register RAM keeps it set, so `Serial2.begin()` never returned (the spin at
///   0x4201bbb4..0x4201bbba of the `c6-lp-checks` fixture, after `uart_ll_set_rx_tout`).
/// - STATUS (+0x1c) TXFIFO_CNT [23:19] and FSM_STATUS (+0x70) ST_UTX_OUT [7:4] read 0
///   (lp_uart_reg.h:583-645, :1218-1232): the transmitter is idle, which `flush()` spins for
///   (`uartFlushTxOnly`, esp32-hal-uart.c:1791; `uart_ll_is_tx_idle`, uart_ll.h:1230-1233), and all
///   16 FIFO bytes are free (`uart_ll_get_txfifo_len`, uart_ll.h:624-629; SOC_LP_UART_FIFO_LEN 16,
///   soc_caps.h:514). The other STATUS bits read their reset values (CTSN, RXD, DTRN, RTSN, TXD 1).
/// - INT_RAW (+0x04) keeps TXFIFO_EMPTY (bit 1) and TX_DONE (bit 14) raised (lp_uart_reg.h:29-149),
///   INT_ST (+0x08) is INT_RAW & INT_ENA (+0x0c), and the interrupt source follows INT_ST. Arduino
///   gives the driver no TX buffer (`_txBufferSize(0)`, HardwareSerial.cpp:142), so a write longer
///   than the free FIFO waits for the TXFIFO_EMPTY interrupt before the next part: the IDF driver's
///   `uart_tx_all` takes `tx_fifo_sem`, fills the FIFO and, with bytes left, enables that interrupt
///   and takes the semaphore again (esp32c6-libs/3.3.12 lib/libesp_driver_uart.a,
///   `uart_tx_all.part.0` +0xc8..+0x116), which its handler gives back on TXFIFO_EMPTY
///   (`uart_rx_intr_handler_default` +0x68..+0xaa).
/// - FIFO (+0x00) reads 0 and no receive interrupt bit rises: nothing comes in. A byte written there
///   goes nowhere (the register RAM behind the block keeps it, which nothing reads back).
///
/// An optional device: it raises its source only after the guest writes INT_ENA, and the table caches
/// the bits on each write, so the per-round source scan does not read it.
pub struct LpUart { ram: RegRam, pub unconnected: bool }
/// INT_RAW of the unconnected port: TXFIFO_EMPTY and TX_DONE.
const LP_UART_TX_IDLE: u32 = (1 << 1) | (1 << 14);
impl Default for LpUart { fn default() -> Self { Self::new() } }
impl LpUart {
    pub fn new() -> Self { LpUart { ram: RegRam::new(), unconnected: false } }
    fn int_st(&self) -> u32 { LP_UART_TX_IDLE & self.ram.read(0x0c) }
}
impl Device for LpUart {
    fn read(&mut self, off: u32) -> u32 {
        if !self.unconnected { return self.ram.read(off); }
        match off {
            0x00 | 0x70 | 0x98 => 0,
            0x04 => LP_UART_TX_IDLE,
            0x08 => self.int_st(),
            0x1c => 0xe000_c000,
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { self.ram.write(off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { (self.unconnected && self.int_st() != 0) as u64 }
}

/// Jumperly patch J40: the Bluetooth controller's AES block at 0x600A_9400, below MODEM_SYSCON
/// (DR_REG_MODEM_SYSCON_BASE 0x600A9800, IDF v5.5.5 soc/esp32c6/include/modem/reg_base.h:8); the
/// IDF headers do not describe it. In the `c6-ble-server` image three controller functions store into
/// +0x00..+0xff: `r_ble_phy_init_registers` (+0x00), `r_ble_phy_ccm_encrypt_block` (+0x28..+0x60,
/// +0xb8; link encryption) and `r_ble_hw_encrypt_block` (esp32c6-libs/3.3.12 lib/libble_app.a,
/// ble_hw.c.o), the only one that waits on it (the other two load only +0x00, to change bits of it):
/// the controller's link-layer task calls it to make a resolvable private address when the NimBLE
/// host adds its resolving-list entry (`r_ble_ll_resolv_list_add` -> `r_ble_ll_resolv_gen_priv_addr`,
/// the return addresses on the stack of the `c6-ble-server` assert).
/// The function (at 0x408059fe in that fixture) writes the key to +0x10..+0x1c, 1 to +0x08, bits 0-1
/// into +0xb8, the source and destination pointers to +0x20 / +0x24, the length 16 to +0x0c and 1 to
/// +0x04 (its +0x38..+0xc4), then polls +0xc4 up to 0x100_0000 times for a nonzero value (+0xc8..+0xda)
/// and, failing, calls `r_ll_assert` with line 443 (+0x100): "BLE assert: line 443 in function
/// r_ble_hw_encrypt_block", then `osi_assert_wrapper` aborts and the chip restarts, every half second.
///
/// The controller runs only when the host did not give the image's symbols to the native transport
/// (`crate::ble::Ble` replaces `esp_bt_controller_init`). Upstream maps no device here: the block is
/// register RAM, and with `done_at_once` off it stays exactly that. On (Jumperly mode) +0xc4 reads 1, so
/// each encryption ends at once and the controller's start returns; no cipher text is made (the
/// destination keeps what it held) and no radio is modelled, so the sketch runs on with nothing sent or
/// received.
pub struct BleAes { ram: RegRam, pub done_at_once: bool }
impl Default for BleAes { fn default() -> Self { Self::new() } }
impl BleAes {
    pub fn new() -> Self { BleAes { ram: RegRam::new(), done_at_once: false } }
}
impl Device for BleAes {
    fn read(&mut self, off: u32) -> u32 { if self.done_at_once && off == 0xc4 { 1 } else { self.ram.read(off) } }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { self.ram.write(off, v); WriteEffect::NONE }
}

/// ASSIST_DEBUG: the ROM enables PC recording at boot and, after a reset, prints the last
/// recorded PC as `Saved PC` — the instruction after the store that requested the reset.
pub struct AssistDebug { pub saved_pc: u32, ram: RegRam }
impl Default for AssistDebug { fn default() -> Self { Self::new() } }
impl AssistDebug {
    pub fn new() -> Self { AssistDebug { saved_pc: 0, ram: RegRam::new() } }
}
impl Device for AssistDebug {
    fn read(&mut self, off: u32) -> u32 { match off { 0x48 => self.saved_pc, _ => self.ram.read(off) } }   // CORE_0_RCD_PDEBUGPC
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { self.ram.write(off, v); WriteEffect::NONE }
}

pub use esp_periph::rmt_compact::RmtCompact as RmtC6;

/// The C6's GDMA: three channels in the AHB layout (`esp_periph::gdma::AhbLayout::C6`),
/// descriptors in SRAM.
pub use esp_periph::gdma::GdmaAhb as GdmaC6;

/// PCR: peripheral clock and reset control. Configuration reads back; the hardware-fixed clock
/// tree fields read their silicon values, because the clock code derives the current CPU
/// frequency from them (SOC_ROOT → HP_ROOT is a fixed ÷3 on the PLL path, XTAL is 40 MHz, the
/// PLL is 480 MHz) and asserts on a divider it cannot explain.
pub struct Pcr { ram: RegRam }
impl Default for Pcr { fn default() -> Self { Self::new() } }
impl Pcr {
    pub fn new() -> Self {
        let mut p = Pcr { ram: RegRam::new() };
        p.ram.write(0x11c, 0x300);          // AHB_FREQ_CONF: AHB_HS_DIV_NUM = 3
        p.ram.write(0x128, 0x1f);           // PLL_DIV_CLK_EN: every PLL-derived clock on
        p
    }
    pub fn read(&self, off: u32) -> u32 {
        let v = self.ram.read(off);
        match off {
            0x110 => (v & 0x00ff_0000) | 40 << 24 | 2 << 8,   // SYSCLK_CONF: CLK_XTAL_FREQ 40, HS_DIV_NUM 2, LS_DIV_NUM 0 (all HRO)
            0x114 => v | 0x5,                                  // CPU_WAITI_CONF: CPUPERIOD_SEL 1, PLL_FREQ_SEL 1 (HRO)
            0x124 => 480 << 8 | 20,                            // SYSCLK_FREQ_QUERY_0: PLL 480 MHz, FOSC 20 MHz
            0xffc => 0x2207_0400,
            _ => v,
        }
    }
}
impl Device for Pcr {
    fn read(&mut self, off: u32) -> u32 { Pcr::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        self.ram.write(off, v);
        // IDF v5.5.5 soc/esp32c6/register/soc/pcr_reg.h:1322-1336: ECC_CONF 0xd8, ECC_RST_EN bit 1.
        if off == 0xd8 && v & 2 != 0 { WriteEffect::PERIPH_RESET } else { WriteEffect::NONE }
    }
}

/// LPPERI + 0x8 is the hardware RNG (`WDEV_RND_REG` on this chip). The model is the shared
/// xorshift32 in `esp_periph::rng`; re-exported here so `esp32c6::periph::Rng` keeps working.
pub use esp_periph::Rng;

/// Seed the efuse block the way this C6 reads back (a Waveshare ESP32-C6-LCD-1.47, MAC
/// dc:1e:d5:6e:8c:dc, `hw/c6-efuse.txt`): wafer v0.1, package 1, block revision v0.3, embedded
/// flash present. BLK1 word 3 (bits 96..127) holds WAFER_VERSION_MINOR (bit 114, 4 bits),
/// WAFER_VERSION_MAJOR (118), PKG_VERSION (120), BLK_VERSION_MINOR (123), BLK_VERSION_MAJOR (126);
/// word 4 holds FLASH_CAP (128) and FLASH_VENDOR (133). The bootloader prints the wafer and block
/// revisions on every boot and refuses an app whose `min_chip_rev` is above the wafer version.
pub fn efuse_c6(mac: [u8; 6], rev_major: u32, rev_minor: u32, pkg: u32, blk_major: u32, blk_minor: u32) -> Efuse {
    let mut e = Efuse::new(mac);
    e.write(0x48, (mac[0] as u32) << 8 | mac[1] as u32 | 0xfffe << 16);       // BLK1 word 1: MAC high, MAC_EXT ff:fe
    e.write(0x50, (rev_minor & 0xf) << 18 | (rev_major & 3) << 22 | (pkg & 7) << 24 | (blk_minor & 7) << 27 | (blk_major & 3) << 30);
    e.write(0x54, 1 | 1 << 5);                                                 // FLASH_CAP = 1 (4 MB), FLASH_VENDOR = 1
    e.write(0x6c, 0);                                                          // (the S3 layout's BLK_VERSION_MAJOR lives elsewhere here)
    e
}

/// Cold devices share one allocation so unused ECC/PARLIO do not grow the hot bus.
/// I2S stays at offset zero: its existing data path keeps the same indirection.
#[repr(C)]
pub struct OptionalPeripherals {
    pub i2s0: esp_periph::I2s,
    pub ecc: crate::ecc::Ecc,
    pub parlio: crate::parlio::Parlio,
    pub sdio: crate::sdio::SdioSlave,
}

pub struct Peripherals {
    pub adc: esp_periph::sar_adc::SarAdc,
    pub uart: [Uart; 2],
    pub usb: UsbSerialJtag,
    pub systimer: Systimer,
    pub timg: [TimerGroup; 2],
    pub gpio: Gpio,
    pub io_mux: RegRam,
    pub i2c: esp_periph::i2c::I2c,
    pub efuse: Efuse,
    pub spi0: SpiMemC6,
    pub spi1: SpiMemC6,
    pub sha: Sha,
    pub aes: Aes,
    pub rsa: Rsa,
    pub rmt: RmtC6,
    pub gdma: GdmaC6,
    pub spi2: GpSpi,
    pub radio: Ieee802154,
    /// the modem baseband block: the PHY library's channel-switch handshake (`wifi.rs`)
    pub modem_bb: ModemBb,
    /// the 802.11 MAC, as far as the WiFi library has asked for it (`wifi.rs`)
    pub wifi_mac: WifiMac,
    pub intmtx: IntMatrix,
    pub intc: Intc,
    pub cache: Cache,
    pub lpsys: LpSys,
    pub pcr: Pcr,
    pub ana_mst: AnaMst,
    /// Jumperly patch J39: `Serial2`, register RAM unless Jumperly mode makes it a port with nothing
    /// connected (`LpUart`).
    pub lp_uart: LpUart,
    /// Jumperly patch J40: the Bluetooth controller's AES block, register RAM unless Jumperly mode makes
    /// it end each encryption at once (`BleAes`).
    pub ble_aes: BleAes,
    pub assist_debug: AssistDebug,
    pub rng: Rng,
    /// the CPU-subsystem window behind the PLIC: user-level PLIC and the CLINT, unmodelled
    pub cpu_sub: RegRam,
    /// register RAM behind unmodelled blocks, first-touch logging, pc attribution
    pub misc: Misc,
    pub spi_exec: bool,
    clock: ClockTree<4>,
    pub ledc: Ledc,
    pub mcpwm: Mcpwm,
    /// PCNT at 0x6001_2000 (IDF v5.5.4 soc/esp32c6/register/soc/reg_base.h DR_REG_PCNT_BASE).
    pub pcnt: esp_periph::Pcnt,
    /// Boxed: these devices are cold unless firmware configures them.
    pub optional: Box<OptionalPeripherals>,
    /// SPI command or I2S RX pending, refreshed only when either changes.
    pub work_pending: bool,
}

// Every peripheral, where it sits (4 KB block number from 0x60000000), and its interrupt sources.
device_set! { Peripherals; inline always; clock: (clock) CPU_HZ, [(ClockDomain::Systimer, 10), (ClockDomain::Apb, 2), (ClockDomain::RtcSlow, 1067), (ClockDomain::Cpu, 1)];
    0x04 "I2C0" optional (i2c) => [src::I2C_EXT0];
    0x0e "APB_SARADC" (adc) => [];
    0x00 "UART0" (uart[0]) => [src::UART0];
    0x01 "UART1" (uart[1]) => [src::UART1];
    0x02 "SPI0" (spi0) => [];
    0x03 "SPI1" (spi1) => [];
    0x06 "RMT" (rmt) => [src::RMT];
    0x15 "PARL_IO" optional (optional.parlio) => [src::PARLIO];
    // The SDIO slave: HINF, SLC and SLCHOST (IDF v5.5.3 soc/esp32c6/register/soc/reg_base.h:35-37), one device.
    0x17 "SDIO_SLC" optional (optional.sdio) delta 0x1000 => [src::SLC0];
    0x16 "SDIO_HINF" alias (optional.sdio) => [];
    0x18 "SDIO_SLCHOST" alias (optional.sdio) delta 0x2000 => [];
    0x07 "LEDC" optional (ledc) => [src::LEDC];
    0x08 "TIMG0" (timg[0]) => [src::TG0_T0];
    0x09 "TIMG1" (timg[1]) => [src::TG1_T0];
    0x0a "SYSTIMER" (systimer) => [src::SYSTIMER_T0, src::SYSTIMER_T1, src::SYSTIMER_T2];
    0x0c "I2S" optional (optional.i2s0) => [src::I2S];
    0x0f "USB_SERIAL_JTAG" (usb) => [src::USB_SERIAL_JTAG];
    0x10 "INTMTX" (intmtx) => [];
    0x14 "MCPWM" optional (mcpwm) => [src::MCPWM0];
    0x12 "PCNT" (pcnt) => [src::PCNT];
    // three channels; the model numbers its sources out 0..4 then in 0..4
    0x80 "GDMA" (gdma) => [src::DMA_OUT_CH0, src::DMA_OUT_CH0 + 1, src::DMA_OUT_CH0 + 2, NO_SOURCE, NO_SOURCE, src::DMA_IN_CH0, src::DMA_IN_CH0 + 1, src::DMA_IN_CH0 + 2, NO_SOURCE, NO_SOURCE];
    0x81 "SPI2" (spi2) => [src::GPSPI2];
    0x88 "AES" (aes) => [src::AES];
    0x89 "SHA" (sha) => [];
    0x8a "RSA" (rsa) => [src::RSA];
    // IDF v5.5.5 soc/esp32c6/register/soc/reg_base.h:44; include/soc/interrupts.h:98.
    0x8b "ECC_MULT" optional (optional.ecc) => [src::ECC];
    0x90 "IO_MUX" (io_mux) => [];
    0x91 "GPIO" (gpio) => [src::GPIO];
    0x96 "PCR" (pcr) => [];
    0xa0 "MODEM_BB" (modem_bb) => [];
    0xa3 "IEEE802154" (radio) => [src::ZB_MAC];
    0xa4 "WIFI_MAC" (wifi_mac) => [src::WIFI_MAC];
    0xa9 "BLE_AES" (ble_aes) delta -0x400 @ 0x400..=0x4ff => [];   // Jumperly patch J40
    0xaf "I2C_ANA_MST" (ana_mst) delta -0x800 @ 0x800..=0xfff => [];
    // the LP address space: PMU at 0xb0000 is generic; the four LP blocks below are one device
    0xb0 "LP_CLKRST" (lpsys) delta -0x400 @ 0x400..=0x7ff => [];
    0xb0 "EFUSE" (efuse) delta -0x800 @ 0x800..=0xbff => [];
    0xb0 "LP_TIMER" alias (lpsys) @ 0xc00..=0xfff => [];
    0xb1 "LP_AON" alias (lpsys) delta 0x400 @ 0x000..=0x3ff => [];
    0xb1 "LP_UART" optional (lp_uart) delta -0x400 @ 0x400..=0x7ff => [src::LP_UART];   // Jumperly patch J39
    0xb1 "LP_WDT" alias (lpsys) delta -0x400 @ 0xc00..=0xfff => [];
    0xb2 "LPPERI_RNG" (rng) @ 0x808..=0x80b => [];
    0xc2 "ASSIST_DEBUG" (assist_debug) => [];
    0xc5 "INTPRI" (intc) => [src::FROM_CPU0, src::FROM_CPU0 + 1, src::FROM_CPU0 + 2, src::FROM_CPU0 + 3];
    0xc8 "CACHE" (cache) => [];
}

impl DeviceSet for Peripherals {
    const BASE: u32 = PERIPH_BASE;
    fn block_name(block: u32) -> &'static str { Peripherals::block_name(block) }
    fn misc(&self) -> &Misc { &self.misc }
    fn misc_mut(&mut self) -> &mut Misc { &mut self.misc }
    fn pre_access(&mut self, block: u32, off: u32, write: bool) {
        // IDF v5.5.4 components/soc/esp32c6/register/soc/pcr_reg.h:240-278.
        // Repack PCR's A/B/NUM/SEL fields into the shared S3/C3 layout.
        if block == 0x04 {
            let clock = self.pcr.read(0x24);
            self.i2c.set_external_clock_config(Some(((clock >> 12) & 255) | ((clock & 63) << 8) | (((clock >> 6) & 63) << 14) | (clock & (1 << 20))));
        }
        if block == 0x0e {
            self.adc.now_cycles = self.clock.cycles();
            if off == 0x58 && !write && self.adc.chip_temp.on { self.tsens_range(); }   // Jumperly patch J37 (J30 on the C6)
        }
        if block == 0xb2 { self.rng.now = self.clock.cycles() as u32; }
        if block == 0xa3 { self.radio.log_unknown = self.misc.log_unknown; }
    }
}

impl Peripherals {
    /// Jumperly patch J37 (J30 on the C6): before a read of APB_SARADC_APB_TSENS_CTRL
    /// (register/soc/apb_saradc_reg.h:736), the measuring range the temperature sensor driver set,
    /// I2C_SARADC_TSENS_DAC (`temperature_sensor_ll_set_range`,
    /// hal/esp32c6/include/hal/temperature_sensor_ll.h:120-123: block I2C_SAR_ADC 0x69, register 6,
    /// bits 3:0, include/soc/regi2c_saradc.h:18, :77-79), as the analog I2C master holds it (both
    /// of its control registers write host 0 here, `AnaMst`). The driver subtracts the eFuse
    /// TEMP_CALIB (EFUSE_RD_SYS_PART1_DATA4 0x6c bits 8:0, register/soc/efuse_reg.h:843-850), which
    /// `efuse_c6` leaves 0. Out of line: `pre_access` inlines into every register access.
    #[cold]
    #[inline(never)]
    fn tsens_range(&mut self) { self.adc.chip_temp.dac = self.ana_mst.ana.get(0, 0x69, 6); }

    pub fn new(mac: [u8; 6]) -> Self {
        let timg = || { let mut group = TimerGroup::new(); group.set_clock(esp_periph::timg::CLOCK_XTAL); group };   // PCR's reset value
        Peripherals {
            adc: esp_periph::sar_adc::SarAdc::new(true, CPU_HZ),
            uart: [Uart::new(UartLayout::C6), Uart::new(UartLayout::C6)], usb: UsbSerialJtag::new(CPU_HZ), systimer: Systimer::new(),
            timg: [timg(), timg()], gpio: { let mut g = Gpio::new(); g.func_out_sel.fill(128); g }, io_mux: RegRam::new(), i2c: esp_periph::i2c::I2c::new(), ledc: Ledc::new(LedcLayout::C6), mcpwm: Mcpwm::new(87, 8), pcnt: esp_periph::Pcnt::new(esp_periph::PcntLayout::C6),
            efuse: efuse_c6(mac, 0, 1, 1, 0, 3),
            spi0: SpiMemC6({ let mut s = SpiMem::new(false); s.has_psram = false; s }),
            spi1: SpiMemC6({ let mut s = SpiMem::new(true); s.has_psram = false; s }),   // no PSRAM on the C6
            sha: Sha::new(), aes: Aes::new(), rsa: Rsa::new(),
            rmt: RmtC6::new(CPU_HZ), gdma: GdmaC6::new(esp_periph::gdma::AhbLayout::C6, 0x4080_0000), spi2: GpSpi::new().diverting_dma_rx(), radio: Ieee802154::new(), modem_bb: ModemBb::new(), wifi_mac: WifiMac::new(),
            intmtx: IntMatrix::new(), intc: Intc::new(), cache: Cache::new(), lpsys: LpSys::new(), pcr: Pcr::new(), ana_mst: AnaMst::new(), lp_uart: LpUart::new(), ble_aes: BleAes::new(), assist_debug: AssistDebug::new(),
            rng: Rng::new(), cpu_sub: RegRam::new(),
            misc: Misc::new(), spi_exec: false, clock: Self::new_clock(),
            optional: Box::new(OptionalPeripherals { i2s0: esp_periph::I2s::new(CPU_HZ), ecc: Default::default(), parlio: crate::parlio::Parlio::new(), sdio: Default::default() }), work_pending: false,
        }
    }

    pub fn block_name(block: u32) -> &'static str {
        match block {
            0x00 => "UART0", 0x01 => "UART1", 0x02 => "SPI0", 0x03 => "SPI1", 0x04 => "I2C0", 0x05 => "UHCI0",
            0x06 => "RMT", 0x07 => "LEDC", 0x08 => "TIMG0", 0x09 => "TIMG1", 0x0a => "SYSTIMER", 0x0b => "TWAI0",
            0x0c => "I2S", 0x0d => "TWAI1", 0x0e => "APB_SARADC", 0x0f => "USB_SERIAL_JTAG", 0x10 => "INTMTX",
            0x11 => "ATOMIC", 0x12 => "PCNT", 0x13 => "SOC_ETM", 0x14 => "MCPWM", 0x15 => "PARL_IO", 0x16 => "HINF",
            0x17 => "SLC", 0x18 => "SLCHOST", 0x19 => "PVT_MONITOR", 0x80 => "GDMA", 0x81 => "SPI2", 0x88 => "AES",
            0x89 => "SHA", 0x8a => "RSA", 0x8b => "ECC_MULT", 0x8c => "DS", 0x8d => "HMAC", 0x90 => "IO_MUX",
            0x91 => "GPIO", 0x92 => "MEM_MONITOR", 0x93 => "PAU", 0x95 => "HP_SYSTEM", 0x96 => "PCR", 0x98 => "TEE",
            0x99 => "HP_APM", 0x9f => "MISC", 0xa0 => "MODEM_BB", 0xa3 => "IEEE802154", 0xa4 => "WIFI_MAC", 0xa9 => "MODEM_SYSCON", 0xaf => "I2C_ANA_MST", 0xb0 => "PMU/LP_CLKRST/EFUSE/LP_TIMER",
            0xb1 => "LP_AON/LP_UART/LP_I2C/LP_WDT", 0xb2 => "LP_IO/LP_I2C_ANA/LPPERI/LP_ANA_PERI",
            0xb3 => "LP_TEE/LP_APM/OTP_DEBUG", 0xc0 => "TRACE", 0xc2 => "ASSIST_DEBUG", 0xc5 => "INTPRI", 0xc8 => "CACHE",
            _ => "?",
        }
    }

    pub fn uart_route(&self, port: usize) -> esp_soc::uart::UartRoute {
        let clock = self.pcr.read(4 + port as u32 * 12);
        esp_soc::uart::UartPins::C6.route(port, &self.gpio, &self.io_mux,
            self.uart[port].baud(clock, 20_000_000))
    }

    pub fn uart_pin_input(&mut self, input: &esp_soc::uart::UartInput) {
        let routes: [_; 2] = std::array::from_fn(|port| self.uart_route(port));
        esp_soc::uart::uart_pin_input(&mut self.uart, input, &routes);
    }

    pub fn read32(&mut self, addr: u32) -> u32 { mmio::read32(self, addr) }

    fn i2c_pin(&self, signal: usize) -> Option<u8> {
        esp_soc::pins::ChipPins::C6.routes(&self.gpio, &self.io_mux).i2c_pin(signal)
    }

    pub fn write32(&mut self, addr: u32, v: u32) {
        // IDF v5.5.4 components/soc/esp32c6/register/soc/io_mux_reg.h:42-50 (FUN_PD/PU).
        if (0x60090004..=0x6009007c).contains(&addr) {
            self.gpio.set_pad(((addr - 0x60090004) / 4) as u8, v);
        }
        if addr == 0x6000_4004 && v & (1 << 5) != 0 && self.i2c.has_pinned_devices() {
            self.i2c.set_pins(self.i2c_pin(46).zip(self.i2c_pin(45)));
        }
        if addr == PERIPH_BASE + 0x96034 && v & 2 != 0 { self.ledc = Ledc::new(LedcLayout::C6); }
        if addr == PERIPH_BASE + 0x9609c && v & 2 != 0 { self.mcpwm = Mcpwm::new(87, 8); }
        let fx = mmio::write32(self, addr, v);
        // One test covers every effect, as the SPI test alone did before RX existed.
        if fx.contains(WriteEffect::SPI_EXEC | WriteEffect::RX_CONF | WriteEffect::TX_CONF | WriteEffect::PERIPH_RESET) {
            if fx.contains(WriteEffect::PERIPH_RESET) { self.pcr_reset(); }
            self.spi_exec |= fx.contains(WriteEffect::SPI_EXEC);
            self.refresh_work();
        }
        // Jumperly patch J64: PCR_TIMERGROUPn_TIMER_CLK_CONF, TGn_TIMER_CLK_SEL (`timer_clock_tests`).
        if addr == PERIPH_BASE + 0x96040 || addr == PERIPH_BASE + 0x9604c {
            let group = usize::from(addr == PERIPH_BASE + 0x9604c);
            self.timg[group].set_clock(match (v >> 20) & 3 { 0 => esp_periph::timg::CLOCK_XTAL, 2 => esp_periph::timg::CLOCK_RC_FAST, _ => 0 });
        }
        if addr == PERIPH_BASE + 0x96034 || addr == PERIPH_BASE + 0x96038 {
            let conf = self.pcr.read(0x34); let clock = self.pcr.read(0x38);
            self.ledc.external_clock_hz = if conf & 3 != 1 || clock & (1 << 22) == 0 { 0 } else { match (clock >> 20) & 3 { 1 => 80_000_000, 2 => 17_500_000, 3 => 40_000_000, _ => 0 } };
            self.refresh_optional(0x07);
        }
        if addr == PERIPH_BASE + 0x9609c || addr == PERIPH_BASE + 0x960a0 {
            let conf = self.pcr.read(0x9c); let clock = self.pcr.read(0xa0);
            let source = match (clock >> 20) & 3 { 1 => 160_000_000, 2 => 40_000_000, 3 => 17_500_000, _ => 0 };
            self.mcpwm.source_hz = source / (((clock >> 12) & 0xff) + 1) as u64;
            self.mcpwm.clock_enabled = conf & 3 == 1 && clock & (1 << 22) != 0 && source != 0;
            self.refresh_optional(0x14);
        }
    }

    // Jumperly patch J77: both directions can run from GDMA.
    pub fn refresh_work(&mut self) { self.work_pending = self.spi_exec || self.optional.i2s0.active(); }

    /// PCR reset pulse for a peripheral modeled here; only ECC uses it so far.
    #[cold]
    #[inline(never)]
    fn pcr_reset(&mut self) {
        self.optional.ecc.reset();
        self.refresh_optional(0x8b);
    }

    /// The CPU-subsystem window (0x20001000): the machine-level PLIC is the interrupt controller;
    /// of the CLINT only MSIP (0x800) acts (Jumperly patch J70); its timer, its user-level half and the user-level
    /// PLIC read back what was written.
    pub fn cpu_sub_read(&mut self, off: u32) -> u32 {
        match off { 0..0x400 => self.intc.plic_read(off), 0x800 => self.intc.msip as u32, _ => self.cpu_sub.read(off) }
    }
    pub fn cpu_sub_write(&mut self, off: u32, v: u32) {
        match off { 0..0x400 => self.intc.plic_write(off, v), 0x800 => self.intc.msip = v & 1 != 0, _ => self.cpu_sub.write(off, v) }
    }

    /// Advance every clocked device by `cycles` CPU cycles (16 MHz systimer, 80 MHz APB-domain
    /// timers, the RTC slow clock), with delivered-tick accounting so a slow clock never drifts.
    pub fn tick(&mut self, cycles: u64) { Dispatch::tick(self, cycles); }

    /// CPU cycles until the earliest device deadline (systimer, TIMG, the radio's air-time and
    /// timer countdowns, a running RMT channel), conservative by one device tick;
    /// `u32::MAX` when nothing is armed. What a host that skips idle time may skip.
    pub fn cycles_until_timer(&self) -> u32 { Dispatch::cycles_until_deadline(self) }
    /// CPU cycles since this peripheral set was built.
    pub(crate) fn clock_cycles(&self) -> u64 { self.clock.cycles() }

    /// Which interrupt sources are asserted right now.
    pub fn source_status(&self) -> [u32; 4] { Dispatch::source_status(self) }

    /// Refresh the interrupt matrix; returns true if any source changed.
    pub fn refresh_lines(&mut self) -> bool {
        let st = self.source_status();
        let changed = st != self.intmtx.status;
        self.intmtx.status = st;
        self.intc.lines.update(&self.intmtx.map, &st);
        changed
    }
}

#[cfg(test)]
mod chip_temp_tests {
    use super::*;

    /// Jumperly patch J37 (J30 on the C6): APB_SARADC_APB_TSENS_CTRL (0x6000_E058, TSENS_OUT [7:0]:
    /// soc/esp32c6/register/soc/apb_saradc_reg.h:736-743) is upstream's register RAM until the host
    /// takes the sensor over; then TSENS_OUT is the model's code for the range the driver wrote
    /// through I2C_ANA_MST_I2C0_CTRL (0x600A_F800, register/soc/i2c_ana_mst_reg.h:16-23): block
    /// I2C_SAR_ADC 0x69, register I2C_SARADC_TSENS_DAC 6 (include/soc/regi2c_saradc.h:18, :77-79).
    #[test]
    fn tsens_is_ram_until_the_model_is_on_then_follows_the_range_dac() {
        let mut p = Peripherals::new([0; 6]);
        assert_eq!(p.read32(0x6000_E058), 0, "upstream's RAM");
        p.write32(0x6000_E058, 1 << 22);                                    // TSENS_PU (apb_saradc_reg.h:758-764)
        assert_eq!(p.read32(0x6000_E058), 1 << 22, "reads back what was written");
        assert!(p.adc.chip_temp.set(-4000));
        assert_eq!(p.read32(0x6000_E058), 1 << 22, "middle range: -40 is below its lowest code, the rest is the register's");
        p.write32(0x600A_F800, (1 << 24) | (10 << 16) | 0x0669);            // TSENS_DAC = 10: -40..20, offset 2
        let code = p.read32(0x6000_E058) & 0xff;
        assert_eq!((0.4386 * f64::from(code) - 27.88 * 2.0 - 20.52) as i32, -40, "code {code}");
    }
}

/// Jumperly patch J50: the C6's ADC calibration comes from its block revision, unchanged by J50.
/// BLK1 word 3 (0x600B_0850) carries BLK_VERSION_MINOR 3 [29:27] and BLK_VERSION_MAJOR 0 [31:30]
/// (ESP-IDF v5.5.5 efuse/esp32c6/esp_efuse_table.csv:170-171): `efuse_hal_blk_version` = 0 * 100 + 3
/// (hal/efuse_hal.c:28-31), which `esp_efuse_rtc_calib_get_ver` makes calibration version 2
/// (efuse/esp32c6/esp_efuse_rtc_calib.c:20-33); BLK2's fields (TEMP_CALIB from 0x600B_086C on,
/// esp_efuse_table.csv:176-192) are 0, so ADC1's reference is code 2850 (2900 at 6 dB) at
/// 750 / 1000 / 1500 / 2800 mV and no channel compensation (esp_efuse_rtc_calib.c:60-96, 98-131).
#[cfg(test)]
mod adc_calibration_efuse_tests {
    use super::*;
    #[test]
    fn block_version_0_3_selects_calibration_v2_with_zero_differences() {
        let mut p = Peripherals::new([0; 6]);
        let word3 = p.read32(0x600B_0850);
        assert_eq!((word3 >> 30, word3 >> 27 & 7), (0, 3), "BLK_VERSION_MAJOR, BLK_VERSION_MINOR");
        for word in [0x600B_086C, 0x600B_0870, 0x600B_0874, 0x600B_0878] { assert_eq!(p.read32(word), 0, "{word:#x}"); }
    }
}

/// Jumperly patch J64: the clock of a timer group is PCR_TGn_TIMER_CLK_SEL (bits 21:20): 0, the reset value, the 40 MHz
/// crystal, where esp-hal leaves it, and 1 the 80 MHz of the PLL, which ESP-IDF's gptimer takes (IDF v5.5.5
/// soc/esp32c6/register/soc/pcr_reg.h:417-428, :479, hal/esp32c6/include/hal/timer_ll.h:107-128).
#[cfg(test)]
mod timer_clock_tests {
    use super::*;

    #[test]
    fn a_timer_counts_the_clock_pcr_selects() {
        for (timer, clock) in [(0x6000_8000, 0x6009_6040), (0x6000_9000, 0x6009_604c)] {
            for (select, per_us) in [(None, 40 / 4), (Some(1), 80 / 4), (Some(0), 40 / 4), (Some(2), 20 / 4)] {
                let mut p = Peripherals::new([0; 6]);
                if select.is_some() { p.write32(clock, 1 << 22 | 1 << 20); }                   // on the PLL before
                if let Some(select) = select { p.write32(clock, 1 << 22 | select << 20); }
                p.write32(timer + 0x10, 200 * per_us);
                p.write32(timer, 1 << 31 | 1 << 30 | 4 << 13 | 1 << 10);                       // EN, INCREASE, DIVIDER 4, ALARM_EN
                let deadline = p.cycles_until_timer();
                assert!((200 * 160 - 8..=200 * 160).contains(&deadline), "{timer:#x} {select:?}: {deadline}");
                p.tick(100 * 160);
                p.write32(timer + 0xc, 1);
                assert_eq!(p.read32(timer + 4), 100 * per_us, "{timer:#x} {select:?}");
            }
        }
    }
}

#[cfg(test)]
mod parlio_layout_tests {
    use super::*;
    #[test]
    fn parlio_storage_shares_the_cold_i2s_allocation() {
        assert_eq!(std::mem::offset_of!(OptionalPeripherals, i2s0), 0);
        assert!(std::mem::offset_of!(OptionalPeripherals, parlio) >= size_of::<esp_periph::I2s>());
    }
}

#[cfg(test)]
mod intmtx_status_tests {
    use super::*;

    /// The source map ends exactly where the status registers begin, so either one being off by
    /// a register turns INTR_STATUS into scratch register RAM.
    #[test]
    fn status_registers_sit_directly_above_the_source_map() {
        let mut m = IntMatrix::new();
        assert_eq!(src::COUNT as u32 * 4, 0x134, "ECC_INTR_MAP at 0x130 is the last map register");
        m.map[src::ECC] = 7;
        assert_eq!(m.read(0x130), 7);

        m.status = [1 << src::FROM_CPU0, 1 << (src::UART0 - 32), 1 << (src::ECC - 64), 0];
        assert_eq!(m.read(0x134), 1 << 22);
        assert_eq!(m.read(0x138), 1 << 11);
        assert_eq!(m.read(0x13c), 1 << 12);

        // Read-only, and nothing above them changes.
        m.write(0x134, u32::MAX);
        assert_eq!(m.read(0x134), 1 << 22);
        assert_eq!(m.read(0x140), 0);
    }

    /// esp-hal's vectored handler reads these to find the source behind a CPU line; a software
    /// interrupt is the FreeRTOS/embassy yield that exercises it first.
    #[test]
    fn refresh_lines_publishes_the_asserted_source_to_the_status_registers() {
        let mut p = Peripherals::new([0; 6]);
        p.intmtx.map[src::FROM_CPU0] = 1;
        assert_eq!(p.read32(0x6001_0134), 0);

        p.write32(0x600c_5090, 1); // INTPRI_CPU_INTR_FROM_CPU_0
        assert!(p.refresh_lines());
        assert_eq!(p.read32(0x6001_0134), 1 << src::FROM_CPU0);
        assert_eq!(p.intc.lines.level, 1 << 1);
        assert!(!p.refresh_lines());

        p.write32(0x600c_5090, 0);
        assert!(p.refresh_lines());
        assert_eq!(p.read32(0x6001_0134), 0);
        assert_eq!(p.intc.lines.level, 0);
    }
}
