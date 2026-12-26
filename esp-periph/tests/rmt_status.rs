//! Jumperly patch J71: where the transmitters' status registers say the hardware reads.
//! esp-hal 1.3.0 (src/rmt/writer.rs, `RmtWriter::finish`) calls a transmission complete only when
//! that address stands one code past the code that ended it; anything else is `TxError::Underrun`.
use esp_periph::{rmt::Rmt, rmt_compact::RmtCompact, Device};

/// A register map: CONF0 and STATUS of channel 0 (4 bytes a channel), the symbol memory, and the
/// status fields (shift, width) of MEM_RADDR_EX, STATE, APB_MEM_WADDR and MEM_EMPTY.
struct Map { conf0: u32, status: u32, ram: u32, read: (u32, u32), state: (u32, u32), write: (u32, u32), empty: (u32, u32) }
/// ESP-IDF v5.5.5 components/soc/esp32s3/register/soc/rmt_reg.h:1073-1110.
const S3: Map = Map { conf0: 0x20, status: 0x50, ram: 0x800, read: (0, 10), state: (22, 3), write: (11, 10), empty: (25, 1) };
/// components/soc/esp32c6/register/soc/rmt_reg.h:545-600, components/soc/esp32c3/register/soc/rmt_reg.h:382-425.
const COMPACT: Map = Map { conf0: 0x10, status: 0x28, ram: 0x400, read: (0, 9), state: (9, 3), write: (12, 9), empty: (22, 1) };

const WORDS: u32 = 48;
const PULSE: u32 = 0x8000 | 1 | (1 << 16);
/// CPU cycles of `PULSE` at 160 MHz with the divider 1.
const PULSE_CYCLES: u64 = 4;
const START: u32 = (1 << 16) | (1 << 8) | (1 << 1) | 1;   // one block, divider 1, MEM_RD_RST, TX_START
const WRAP: u32 = 1 << 4;

fn both(check: impl Fn(&mut dyn Device, &Map, u32)) {
    for n in 0..2 {
        check(&mut Rmt::new(160_000_000), &S3, n);
        check(&mut RmtCompact::new(160_000_000), &COMPACT, n);
    }
}
fn field(r: &mut dyn Device, m: &Map, n: u32, (shift, width): (u32, u32)) -> u32 { r.read(m.status + 4 * n) >> shift & ((1 << width) - 1) }
fn fill(r: &mut dyn Device, m: &Map, n: u32, codes: impl IntoIterator<Item = (u32, u32)>) {
    for (at, code) in codes { r.write(m.ram + 4 * (n * WORDS + at), code); }
}

#[test]
fn after_the_end_it_stands_one_code_past_the_one_that_ended_the_data() {
    both(|r, m, n| {
        for (codes, end, expected) in [
            (5, 0, 6),                    // an end marker of its own
            (5, 0x8000 | 3, 6),           // the second half of the last code has no length
            (0, 0, 1),
            (WORDS - 1, 0, 0),            // the last word of the memory: the next one is the first
        ] {
            fill(r, m, n, (0..codes).map(|at| (at, PULSE)).chain([(codes, end)]));
            r.write(m.conf0 + 4 * n, START | WRAP);
            r.tick(1000);
            assert_eq!(field(r, m, n, m.state), 0, "{codes} codes are out");
            assert_eq!(field(r, m, n, m.read), n * WORDS + expected, "channel {n}, {codes} codes, end {end:#x}");
        }
    });
}

#[test]
fn a_wrapped_stream_ends_where_its_marker_was_written() {
    both(|r, m, n| {
        fill(r, m, n, (0..WORDS).map(|at| (at, PULSE)));
        r.write(m.conf0 + 4 * n, START | WRAP);
        r.tick(30 * PULSE_CYCLES - 1);
        assert_eq!(field(r, m, n, m.read), n * WORDS + 30, "the 30th code is on its way");
        assert_ne!(field(r, m, n, m.state), 0);
        fill(r, m, n, [(12, 0)]);
        r.tick(1000);
        assert_eq!(field(r, m, n, m.read), n * WORDS + 13);
    });
}

#[test]
fn a_reset_and_a_start_put_it_back_to_the_first_word() {
    both(|r, m, n| {
        fill(r, m, n, [(0, PULSE), (1, PULSE), (2, 0)]);
        r.write(m.conf0 + 4 * n, START);
        r.tick(1000);
        assert_eq!(field(r, m, n, m.read), n * WORDS + 3);
        r.write(m.conf0 + 4 * n, (1 << 16) | (1 << 8) | (1 << 1));
        assert_eq!(field(r, m, n, m.read), n * WORDS);
    });
}

#[test]
fn each_map_has_its_own_places_for_the_other_fields() {
    both(|r, m, n| {
        for _ in 0..3 { r.write(4 * n, PULSE); }   // CHnDATA
        assert_eq!(field(r, m, n, m.write), n * WORDS + 3);
        assert_eq!(field(r, m, n, m.empty), 0);
        fill(r, m, n, (0..WORDS).map(|at| (at, PULSE)));
        r.write(m.conf0 + 4 * n, START);   // no wrap and no end marker
        r.tick(1000);
        assert_eq!(field(r, m, n, m.empty), 1);
    });
}
