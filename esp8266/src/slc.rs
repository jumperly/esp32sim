//! Jumperly patch J77: the ESP8266 standard 16-bit I2S TX path. Arduino ESP8266
//! 3.1.2 cores/esp8266/{esp8266_peri.h:599-704,761-835,core_esp8266_i2s.cpp:45-54,
//! 204-275,480-505,557-585}, tools/sdk/include/ets_sys.h:77 (ETS_SLC_INUM).
//! RX_LINK reads DRAM for the transmitter. One stereo word per 32 bit clocks.
use esp_periph::{gdma::{GdmaOutCh, SramOut}, i2s::{TxFormat, TxWire}};
use crate::bus::DRAM_LOW;

pub struct Slc {
    pub wire: TxWire,
    pub next: u64,
    dma: GdmaOutCh,
    period: u64,
    conf: u32,
    fifo: u32,
    ena: u32,
    raw: u32,
}

impl Default for Slc {
    fn default() -> Self {
        Self { wire: TxWire::default(), next: u64::MAX, dma: GdmaOutCh::default(),
            period: 0, conf: 0, fifo: 0, ena: 0, raw: 0 }
    }
}

impl Slc {
    pub fn irq(&self) -> bool { self.raw & self.ena != 0 }

    pub fn read(&self, off: u32) -> u32 {
        match off {
            0xb04 => self.raw,
            0xb08 => self.raw & self.ena,
            0xb0c => self.ena,
            0xb24 => self.dma.link,
            0xb48 => self.dma.eof_desc,
            0xe08 => self.conf,
            0xe20 => self.fifo,
            _ => 0,
        }
    }

    pub fn write(&mut self, off: u32, v: u32, now: u64) {
        match off {
            0xb00 => {
                if v & 2 != 0 { self.dma = GdmaOutCh::default(); }
                self.dma.conf0 = (v >> 4) & 4; // RX_AUTO_WRBACK
            }
            0xb0c => { self.ena = v; return; }
            0xb10 => { self.raw &= !v; return; }
            0xb24 => {
                self.dma.link = v & 0xfffff;
                if v & (1 << 28) != 0 { self.dma.running = false; }
                if v & (3 << 29) != 0 {
                    self.dma.desc = 0x3ff0_0000 | self.dma.link;
                    self.dma.buf_pos = 0;
                    self.dma.running = true;
                }
            }
            0xe08 => self.conf = v,
            0xe20 => self.fifo = v,
            _ => return,
        }
        let div = ((self.conf >> 22) & 63) * ((self.conf >> 16) & 63);
        // APB runs at half of I2SBASEFREQ (160 MHz), even with CPU2X.
        self.period = u64::from(div) * 16;
        self.next = if self.dma.running && div != 0 && self.conf & 0xf115 == 0x100
            && self.fifo & 0xf000 == 0x1000 { now.saturating_add(self.period) } else { u64::MAX };
    }

    pub fn tick(&mut self, dram: &mut [u8], now: u64) {
        if self.next > now || self.period == 0 { return; }
        let n = 1 + (now - self.next) / self.period;
        let clock = (80_000_000 * 32 / self.period) as u32;
        // The Arduino driver sets MSB_RIGHT and RIGHT_FIRST: the top half is first.
        let swap = (self.conf >> 6 & 1) == (self.conf >> 7 & 1);
        let Some(fmt) = TxFormat::stereo(clock, 16, swap) else { self.next = u64::MAX; return };
        let mut mem = SramOut { base: DRAM_LOW, bytes: dram, channel: &mut self.dma };
        self.wire.pump(&mut mem, fmt, n.min(4096) as u32);
        let flags = std::mem::take(&mut self.dma.int_raw);
        self.raw |= ((flags & 3) << 16) | ((flags & 4) << 18);
        self.next = if self.dma.running { self.next.saturating_add(n * self.period) } else { u64::MAX };
    }
}

// Jumperly patch J77: the SLC RX link feeds the I2S transmitter. EOF both
// identifies the reusable buffer and raises interrupt 1 until software clears it.
#[cfg(test)]
mod tests {
    use crate::{bus::DRAM_LOW, periph::Peripherals};

    #[test]
    fn slc_eof_and_stereo_data_follow_the_apb_clock() {
        let mut p = Peripherals::new([0; 6]);
        p.slc.wire.enable(true);
        let mut dram = vec![0; 16];
        dram[0..4].copy_from_slice(&0xc000_4004u32.to_le_bytes());
        dram[4..8].copy_from_slice(&(DRAM_LOW + 12).to_le_bytes());
        dram[8..12].copy_from_slice(&DRAM_LOW.to_le_bytes());
        dram[12..16].copy_from_slice(&0x9249_24dbu32.to_le_bytes());
        p.write32(0x6000_0b0c, 1 << 17);
        p.write32(0x6000_0b24, 1 << 29 | DRAM_LOW & 0xfffff);
        p.write32(0x6000_0e20, 1 << 12);
        p.write32(0x6000_0e08, 2 << 22 | 33 << 16 | 0x1c0);
        let due = 16 * 2 * 33;
        assert_eq!(p.slc.next, due);
        p.slc.tick(&mut dram, due - 1);
        assert!(p.slc.wire.slots.is_empty());
        p.slc.tick(&mut dram, due);
        assert_eq!(p.read32(0x6000_0b48), DRAM_LOW);
        assert_eq!(p.read32(0x6000_0b08), 1 << 17);
        assert_eq!(p.refresh_lines().0 & 2, 2);
        assert_eq!(p.slc.wire.slots, [[2_424_242, 16, 0x9249], [2_424_242, 16, 0x24db]]);
        p.write32(0x6000_0b10, 1 << 17);
        assert_eq!(p.refresh_lines().0 & 2, 0);
        p.write32(0x6000_0b24, 1 << 28);
        assert_eq!(p.slc.next, u64::MAX);
    }
}
