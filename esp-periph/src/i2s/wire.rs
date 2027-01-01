//! Jumperly patch J77: the standard two-slot serial TX stream, before scaling, clipping
//! or dropping one channel for PCM output. Opt-in, with a bound even if the host stops
//! draining it. Only complete, equal 16- or 32-bit stereo slots are exposed.
use super::I2s;
use crate::gdma::{DescriptorWalk, GDMA_DESCRIPTOR_STEP_BUDGET, OutMemory};

const SLOT_LIMIT: usize = 8192;

#[derive(Clone, Copy)]
pub struct TxFormat {
    clock: u32,
    bits: u32,
    bytes: usize,
    swap: bool,
}

impl TxFormat {
    pub fn stereo(clock: u32, bits: u32, swap: bool) -> Option<Self> {
        if !matches!(bits, 16 | 32) || clock == 0 { return None; }
        Some(Self { clock, bits, bytes: bits as usize / 8, swap })
    }
}

#[derive(Default)]
pub struct TxWire {
    /// Each slot is [bit clock in Hz, bit count, MSB-first word].
    pub slots: Vec<[u32; 3]>,
    pub enabled: bool,
}

impl TxWire {
    pub fn enable(&mut self, on: bool) {
        self.enabled = on;
        if !on { self.slots.clear(); }
    }

    pub fn frame(&mut self, fmt: TxFormat, data: &[u8]) {
        if !self.enabled || self.slots.len() >= SLOT_LIMIT || data.len() < 2 * fmt.bytes { return; }
        for index in [usize::from(fmt.swap), usize::from(!fmt.swap)] {
            let at = index * fmt.bytes;
            let mut raw = [0; 4];
            raw[..fmt.bytes].copy_from_slice(&data[at..at + fmt.bytes]);
            self.slots.push([fmt.clock, fmt.bits, u32::from_le_bytes(raw)]);
        }
    }

    /// The S3 has its own TX pump. The other controllers share the 12-byte descriptor
    /// layout and the same SRAM/ownership checks as the GDMA OUT path. A descriptor
    /// can span many calls and a ring can revisit an address after a non-empty buffer.
    pub fn pump(&mut self, mem: &mut impl OutMemory, fmt: TxFormat, frames: u32) {
        let mut walk = DescriptorWalk::new(GDMA_DESCRIPTOR_STEP_BUDGET);
        let mut need = frames;
        let width = 2 * fmt.bytes as u32;
        let fail = |m: &mut dyn OutMemory| {
            let c = m.out_channel();
            c.running = false;
            c.int_raw |= 4;
        };
        while need != 0 {
            let c = *mem.out_channel();
            if !c.running || c.desc == 0 { return; }
            let Ok((control, d)) = walk.read_with(c.desc, |a| mem.word(a)) else { return fail(mem) };
            if c.desc & 3 != 0 || d.buf & 3 != 0 || d.length > d.size || d.length <= c.buf_pos
                || !d.length.is_multiple_of(width) || !c.buf_pos.is_multiple_of(width)
                || c.conf1 & (1 << 12) != 0 && !d.owner_dma { return fail(mem); }
            let take = need.min((d.length - c.buf_pos) / width);
            let mut pos = c.buf_pos;
            for _ in 0..take {
                let mut data = [0; 8];
                for chunk in data[..width as usize].as_chunks_mut::<4>().0 {
                    let Some(addr) = d.buf.checked_add(pos) else { return fail(mem) };
                    let Ok(word) = mem.word(addr) else { return fail(mem) };
                    chunk.copy_from_slice(&word.to_le_bytes());
                    pos += 4;
                }
                self.frame(fmt, &data);
            }
            need -= take;
            if pos < d.length {
                mem.out_channel().buf_pos = pos;
                return;
            }
            if c.conf0 & 4 != 0 && mem.writeback(c.desc, control & !(1 << 31)).is_err() { return fail(mem); }
            let out = mem.out_channel();
            out.int_raw |= 1;
            if d.eof {
                out.int_raw |= 2;
                out.eof_desc = c.desc;
            }
            out.desc = d.next;
            out.buf_pos = 0;
            if d.next == 0 {
                out.int_raw |= 8;
                out.running = false;
            }
        }
    }
}

impl I2s {
    /// IDF v5.5.5 soc/{esp32s3,esp32c3,esp32c6}/register/soc/i2s_reg.h:
    /// TX_CONF1 BITS_MOD and HALF_SAMPLE_BITS, TX_CONF PDM_EN/BIT_ORDER/BIG_ENDIAN/SLAVE_MOD,
    /// TX_TDM_CTRL two enabled slots. Other formats still reach the PCM sink.
    pub fn wire_format(&self) -> Option<TxFormat> {
        if self.v2 || self.tx_mono() || self.tx_conf & (1 << 20 | 1 << 18 | 1 << 7 | 1 << 3) != 0
            || self.tx_tdm_ctrl & 0xf0003 != 0x10003 { return None; }
        let bits = ((self.tx_conf1 >> 13) & 31) + 1;
        if !matches!(bits, 16 | 32) || bits != ((self.tx_conf1 >> 18) & 63) + 1 { return None; }
        TxFormat::stereo(self.derive_rate()? * 2 * bits, bits, false)
    }
}

// Jumperly patch J77: the standard I2S stream carries both slots, including the low bits.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::gdma::{GdmaOutCh, SramOut};

    #[test]
    fn wire_reconstructs_both_slots_without_a_pcm_round_trip() {
        let mut i = I2s::new(240_000_000);
        i.write(0x54, 1 << 16 | 3);
        i.write(0x34, 2 << 27 | 1 << 26 | 8);
        i.write(0x2c, 15 << 18 | 15 << 13 | 7 << 7);
        i.write(0x24, 4);
        let format = i.wire_format().unwrap();
        let data = [0x49, 0x92, 0xdb, 0xb6];
        i.wire.frame(format, &data);
        assert!(i.wire.slots.is_empty());
        i.wire.enable(true);
        i.wire.frame(format, &data);
        assert_eq!(i.wire.slots, [[2_500_000, 16, 0x9249], [2_500_000, 16, 0xb6db]]);
        i.wire.enable(false);
        assert!(i.wire.slots.is_empty());
        i.write(0x24, 4 | 1 << 3); // Slave mode: no external BCK source.
        assert!(i.wire_format().is_none());
        i.write(0x24, 4 | 1 << 20); // PDM
        assert!(i.wire_format().is_none());
    }

    #[test]
    fn wire_consumes_only_due_frames_and_returns_the_descriptor_on_eof() {
        let mut wire = TxWire::default();
        wire.enable(true);
        let format = TxFormat::stereo(2_400_000, 16, true).unwrap();
        let mut channel = GdmaOutCh { running: true, desc: 0x1000, conf0: 4, ..Default::default() };
        let mut bytes = vec![0; 20];
        bytes[0..4].copy_from_slice(&0xc000_8008u32.to_le_bytes());
        bytes[4..8].copy_from_slice(&0x100cu32.to_le_bytes());
        bytes[8..12].copy_from_slice(&0x1000u32.to_le_bytes());
        bytes[12..20].copy_from_slice(&[4, 3, 2, 1, 8, 7, 6, 5]);
        let mut mem = SramOut { base: 0x1000, bytes: &mut bytes, channel: &mut channel };
        wire.pump(&mut mem, format, 1);
        assert_eq!(mem.channel.buf_pos, 4);
        assert_eq!(mem.channel.int_raw, 0);
        wire.pump(&mut mem, format, 1);
        assert_eq!(wire.slots.iter().map(|s| s[2]).collect::<Vec<_>>(), [0x102, 0x304, 0x506, 0x708]);
        assert_eq!(mem.channel.int_raw, 3);
        assert_eq!(mem.channel.eof_desc, 0x1000);
        assert_eq!(mem.channel.desc, 0x1000);
        assert_eq!(mem.bytes[3], 0x40);
        mem.channel.desc = u32::MAX - 3;
        wire.pump(&mut mem, format, 1);
        assert!(!mem.channel.running);
        assert_ne!(mem.channel.int_raw & 4, 0);
    }
}
