//! Pure classic CAN frame encoding and decoding: base frames with an 11-bit identifier (CAN 2.0A)
//! and extended frames with a 29-bit identifier (CAN 2.0B), Bosch CAN Specification 2.0 Part B,
//! section 3.

use std::fmt;

/// Generator polynomial for the non-reflected CRC-15/CAN calculation.
pub const CRC15_CAN_POLYNOMIAL: u16 = 0x4599;

/// A frame identifier: 11 bits in the base format, 29 bits in the extended format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CanId {
    Standard(u16),
    Extended(u32),
}

/// A classic CAN frame in the base or the extended format.
///
/// Data-frame DLC is the byte length of `data`. A remote frame carries a DLC
/// request and has no data bytes. The encoder validates the identifier range
/// and the maximum eight-byte payload.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CanFrame {
    Data { id: CanId, data: Vec<u8> },
    Remote { id: CanId, dlc: u8 },
}

/// A complete encoded frame. `bits` contains the stuffed SOF-through-CRC
/// sequence followed by the unstuffed CRC delimiter, recessive ACK slot, ACK
/// delimiter, seven-bit EOF and three-bit intermission.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EncodedFrame {
    pub bits: Vec<bool>,
    /// Zero-based index of the RTR bit (the last bit in the arbitration field: after the
    /// identifier in the base format, after SRR, IDE and the identifier extension in the
    /// extended one).
    pub arbitration_end: usize,
    /// Zero-based index of the recessive ACK slot in `bits`.
    pub ack_slot: usize,
}

/// A decoded frame and the number of sampled bits consumed from its SOF through
/// the CRC sequence, including a required stuff bit immediately after the CRC.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DecodedFrame {
    pub frame: CanFrame,
    pub consumed_bits: usize,
}

/// Errors returned when a frame cannot be represented by this codec.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EncodeError {
    IdentifierOutOfRange { id: CanId },
    DataTooLong { len: usize },
    InvalidDlc { dlc: u8 },
}

impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::IdentifierOutOfRange { id: CanId::Standard(id) } => write!(f, "standard CAN identifier 0x{id:03x} exceeds 11 bits"),
            Self::IdentifierOutOfRange { id: CanId::Extended(id) } => write!(f, "extended CAN identifier 0x{id:08x} exceeds 29 bits"),
            Self::DataTooLong { len } => write!(f, "classic CAN payload has {len} bytes; maximum is 8"),
            Self::InvalidDlc { dlc } => write!(f, "classic CAN DLC {dlc} exceeds 8"),
        }
    }
}

impl std::error::Error for EncodeError {}

/// Errors returned when sampled bus bits do not contain a valid frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Truncated { bit_index: usize },
    MissingStuffBit { bit_index: usize },
    InvalidStuffBit { bit_index: usize, expected: bool, actual: bool },
    InvalidStartOfFrame { actual: bool },
    InvalidDlc { dlc: u8 },
    CrcMismatch { expected: u16, received: u16 },
}

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated { bit_index } => write!(f, "sampled CAN frame ended at bit {bit_index}"),
            Self::MissingStuffBit { bit_index } => write!(f, "missing CAN stuff bit at sampled bit {bit_index}"),
            Self::InvalidStuffBit { bit_index, expected, actual } => write!(f, "invalid CAN stuff bit at sampled bit {bit_index}: expected {}, got {}", bit_value(*expected), bit_value(*actual)),
            Self::InvalidStartOfFrame { actual } => write!(f, "invalid CAN SOF: expected dominant 0, got {}", bit_value(*actual)),
            Self::InvalidDlc { dlc } => write!(f, "classic CAN DLC {dlc} exceeds 8"),
            Self::CrcMismatch { expected, received } => write!(f, "CAN CRC-15 mismatch: expected 0x{expected:04x}, received 0x{received:04x}"),
        }
    }
}

impl std::error::Error for DecodeError {}

fn bit_value(bit: bool) -> u8 { u8::from(bit) }

/// Calculate the classic CAN CRC-15 over an MSB-first sequence of unstuffed bits.
///
/// The CRC uses polynomial `0x4599`, initial value zero, no reflection and no
/// final XOR. The caller supplies SOF through the last data bit, excluding the
/// CRC sequence itself.
pub fn crc15_can(bits: &[bool]) -> u16 {
    let mut crc = 0u16;
    for &bit in bits {
        let feedback = ((crc & 0x4000) != 0) ^ bit;
        crc = (crc << 1) & 0x7fff;
        if feedback { crc ^= CRC15_CAN_POLYNOMIAL; }
    }
    crc
}

fn append_field(bits: &mut Vec<bool>, value: u32, width: usize) {
    for shift in (0..width).rev() { bits.push((value >> shift) & 1 != 0); }
}

/// Encode a data or remote frame into a complete classic CAN bit stream.
///
/// All fields are emitted MSB first. Bit stuffing covers SOF through the final
/// CRC bit; the CRC delimiter and remaining control bits are not stuffed. The
/// returned ACK slot is recessive so a bus receiver can pull it dominant.
pub fn encode_frame(frame: &CanFrame) -> Result<EncodedFrame, EncodeError> {
    let (id, rtr, dlc, data) = match frame {
        CanFrame::Data { id, data } => {
            if data.len() > 8 { return Err(EncodeError::DataTooLong { len: data.len() }); }
            (*id, false, data.len() as u8, data.as_slice())
        }
        CanFrame::Remote { id, dlc } => {
            if *dlc > 8 { return Err(EncodeError::InvalidDlc { dlc: *dlc }); }
            (*id, true, *dlc, &[][..])
        }
    };
    let mut raw = Vec::with_capacity(1 + 32 + 6 + data.len() * 8 + 15);
    raw.push(false); // SOF
    let rtr_index = match id {
        CanId::Standard(base) => {
            if base > 0x07ff { return Err(EncodeError::IdentifierOutOfRange { id }); }
            append_field(&mut raw, base as u32, 11);
            raw.push(rtr);
            raw.push(false); // IDE: base format
            raw.push(false); // r0
            12
        }
        CanId::Extended(full) => {
            if full > 0x1fff_ffff { return Err(EncodeError::IdentifierOutOfRange { id }); }
            append_field(&mut raw, full >> 18, 11); // base identifier, ID.28 to ID.18
            raw.push(true); // SRR: recessive
            raw.push(true); // IDE: extended format
            append_field(&mut raw, full & 0x3_ffff, 18); // identifier extension, ID.17 to ID.0
            raw.push(rtr);
            raw.push(false); // r1
            raw.push(false); // r0
            32
        }
    };
    append_field(&mut raw, dlc as u32, 4);
    for byte in data { append_field(&mut raw, *byte as u32, 8); }
    let crc = crc15_can(&raw);
    append_field(&mut raw, crc as u32, 15);

    let mut bits = Vec::with_capacity(raw.len() + raw.len() / 5 + 13);
    let mut raw_to_stuffed = Vec::with_capacity(raw.len());
    let mut last = None;
    let mut run = 0usize;
    for &bit in &raw {
        raw_to_stuffed.push(bits.len());
        bits.push(bit);
        if last == Some(bit) { run += 1; } else { last = Some(bit); run = 1; }
        if run == 5 {
            let stuff = !bit;
            bits.push(stuff);
            last = Some(stuff);
            run = 1;
        }
    }

    // SOF is raw bit 0; RTR is bit 12 after an 11-bit identifier, bit 32 after the base
    // identifier, SRR, IDE and the 18-bit extension.
    let arbitration_end = raw_to_stuffed[rtr_index];
    bits.push(true); // CRC delimiter
    let ack_slot = bits.len();
    bits.push(true); // ACK slot: recessive unless a receiver acknowledges
    bits.push(true); // ACK delimiter
    bits.extend([true; 7]); // EOF
    bits.extend([true; 3]); // intermission
    Ok(EncodedFrame { bits, arbitration_end, ack_slot })
}

struct Destuffer<'a> {
    bits: &'a [bool],
    cursor: usize,
    last: Option<bool>,
    run: usize,
}

impl<'a> Destuffer<'a> {
    fn new(bits: &'a [bool]) -> Self { Self { bits, cursor: 0, last: None, run: 0 } }

    fn read_stuff_bit(&mut self) -> Result<(), DecodeError> {
        let bit_index = self.cursor;
        let expected = match self.last { Some(last) => !last, None => return Err(DecodeError::MissingStuffBit { bit_index }) };
        let actual = self.bits.get(self.cursor).copied().ok_or(DecodeError::MissingStuffBit { bit_index })?;
        if actual != expected { return Err(DecodeError::InvalidStuffBit { bit_index, expected, actual }); }
        self.cursor += 1;
        self.last = Some(actual);
        self.run = 1;
        Ok(())
    }

    fn read_bit(&mut self) -> Result<bool, DecodeError> {
        if self.run == 5 { self.read_stuff_bit()?; }
        let bit_index = self.cursor;
        let bit = self.bits.get(self.cursor).copied().ok_or(DecodeError::Truncated { bit_index })?;
        self.cursor += 1;
        if self.last == Some(bit) { self.run += 1; } else { self.last = Some(bit); self.run = 1; }
        Ok(bit)
    }

    fn finish_crc_sequence(&mut self) -> Result<(), DecodeError> {
        if self.run == 5 { self.read_stuff_bit()?; }
        Ok(())
    }
}

fn read_field(destuffer: &mut Destuffer<'_>, raw: &mut Vec<bool>, width: usize) -> Result<u32, DecodeError> {
    let mut value = 0u32;
    for _ in 0..width {
        let bit = destuffer.read_bit()?;
        raw.push(bit);
        value = (value << 1) | u32::from(bit);
    }
    Ok(value)
}

/// Destuff and parse one frame, base or extended, from sampled bus bits.
///
/// `bits` must start at SOF and contain the stuffed sequence through the CRC
/// sequence. A suffix (starting with the CRC delimiter, if present) is left
/// unconsumed. Stuff bits are checked strictly, DLC values above eight are
/// rejected, and the CRC is verified before returning. The reserved bits (r0;
/// r1 and r0 of an extended frame) are sent dominant, but "receivers accept
/// dominant and recessive bits in all combinations" (CAN 2.0 Part B, 3.1.1,
/// Control Field), so they are not checked; neither is the extended frame's
/// SRR, sent recessive.
pub fn decode_frame(bits: &[bool]) -> Result<DecodedFrame, DecodeError> {
    let mut destuffer = Destuffer::new(bits);
    let mut raw = Vec::with_capacity(1 + 32 + 6 + 8 * 8 + 15);
    let sof = read_field(&mut destuffer, &mut raw, 1)? != 0;
    if sof { return Err(DecodeError::InvalidStartOfFrame { actual: sof }); }
    let base = read_field(&mut destuffer, &mut raw, 11)?;
    let rtr_or_srr = read_field(&mut destuffer, &mut raw, 1)? != 0;
    let ide = read_field(&mut destuffer, &mut raw, 1)? != 0;
    let (id, rtr) = if ide {
        let extension = read_field(&mut destuffer, &mut raw, 18)?;
        let rtr = read_field(&mut destuffer, &mut raw, 1)? != 0;
        read_field(&mut destuffer, &mut raw, 2)?; // r1, r0
        (CanId::Extended(base << 18 | extension), rtr)
    } else {
        read_field(&mut destuffer, &mut raw, 1)?; // r0
        (CanId::Standard(base as u16), rtr_or_srr)
    };
    let dlc = read_field(&mut destuffer, &mut raw, 4)? as u8;
    if dlc > 8 { return Err(DecodeError::InvalidDlc { dlc }); }

    let frame = if rtr {
        CanFrame::Remote { id, dlc }
    } else {
        let mut data = Vec::with_capacity(dlc as usize);
        for _ in 0..dlc { data.push(read_field(&mut destuffer, &mut raw, 8)? as u8); }
        CanFrame::Data { id, data }
    };

    let mut crc_bits = Vec::with_capacity(15);
    let received_crc = read_field(&mut destuffer, &mut crc_bits, 15)? as u16;
    let expected_crc = crc15_can(&raw);
    destuffer.finish_crc_sequence()?;
    if received_crc != expected_crc { return Err(DecodeError::CrcMismatch { expected: expected_crc, received: received_crc }); }
    Ok(DecodedFrame { frame, consumed_bits: destuffer.cursor })
}

#[cfg(test)]
mod tests {
    use super::{crc15_can, decode_frame, encode_frame, CanFrame, CanId, DecodeError};

    fn bit_string(bits: &[bool]) -> String {
        bits.iter().map(|bit| if *bit { '1' } else { '0' }).collect()
    }

    fn stuff_for_test(raw: &[bool]) -> Vec<bool> {
        let mut stuffed = Vec::new();
        let mut last = None;
        let mut run = 0;
        for &bit in raw {
            stuffed.push(bit);
            if last == Some(bit) { run += 1; } else { last = Some(bit); run = 1; }
            if run == 5 {
                let stuff = !bit;
                stuffed.push(stuff);
                last = Some(stuff);
                run = 1;
            }
        }
        stuffed
    }

    #[test]
    fn crc15_can_matches_the_standard_check_value() {
        let input: Vec<bool> = b"123456789".iter().flat_map(|byte| {
            (0..8).rev().map(move |shift| (byte >> shift) & 1 != 0)
        }).collect();
        assert_eq!(crc15_can(&input), 0x059e);
    }

    #[test]
    fn encodes_a_known_standard_data_frame_and_reports_wire_indices() {
        let frame = CanFrame::Data { id: CanId::Standard(0x123), data: vec![0x11, 0x22, 0x33] };
        let encoded = encode_frame(&frame).unwrap();

        assert_eq!(bit_string(&encoded.bits), "000100100011000001110001000100100010001100111100101111011011111111111111");
        assert_eq!(encoded.arbitration_end, 12);
        assert_eq!(encoded.ack_slot, 60);
        assert!(encoded.bits[encoded.ack_slot]);

        let decoded = decode_frame(&encoded.bits).unwrap();
        assert_eq!(decoded.frame, frame);
        assert_eq!(decoded.consumed_bits, 59);
    }

    #[test]
    fn encodes_and_decodes_the_tja1051t_simulation_request_without_stuffing_errors() {
        let frame = CanFrame::Data {
            id: CanId::Standard(0x321),
            data: vec![0xca, 0xfe, 0x10, 0x51],
        };
        let encoded = encode_frame(&frame).unwrap();
        assert_eq!(encoded.ack_slot, 70);
        assert_eq!(encoded.bits.len(), 82);
        assert_eq!(decode_frame(&encoded.bits).unwrap().frame, frame);
    }

    #[test]
    fn encodes_and_decodes_a_standard_remote_frame_without_data_bytes() {
        let frame = CanFrame::Remote { id: CanId::Standard(0x456), dlc: 4 };
        let encoded = encode_frame(&frame).unwrap();

        assert_eq!(bit_string(&encoded.bits), "01000101011010001000010010011110011111111111111");
        assert_eq!(encoded.arbitration_end, 12);
        assert_eq!(encoded.ack_slot, 35);
        let decoded = decode_frame(&encoded.bits).unwrap();
        assert_eq!(decoded.frame, frame);
        assert_eq!(decoded.consumed_bits, 34);
    }

    #[test]
    fn inserts_and_checks_stuff_bits_across_the_arbitration_field() {
        let frame = CanFrame::Data { id: CanId::Standard(0x7ff), data: vec![0xff; 8] };
        let encoded = encode_frame(&frame).unwrap();
        assert_eq!(&encoded.bits[..7], &[false, true, true, true, true, true, false]);
        assert_eq!(encoded.arbitration_end, 14);
        assert!(encoded.bits[encoded.ack_slot - 1]);
        assert!(encoded.bits[encoded.ack_slot]);
        assert_eq!(decode_frame(&encoded.bits).unwrap().frame, frame);

        let mut corrupted = encoded.bits;
        corrupted[6] = true;
        assert!(matches!(decode_frame(&corrupted), Err(DecodeError::InvalidStuffBit { bit_index: 6, .. })));
    }

    #[test]
    fn rejects_a_corrupted_crc_sequence() {
        let frame = CanFrame::Data { id: CanId::Standard(0x123), data: vec![0x11, 0x22, 0x33] };
        let mut encoded = encode_frame(&frame).unwrap().bits;
        encoded[44] = !encoded[44];
        assert!(matches!(decode_frame(&encoded), Err(DecodeError::CrcMismatch { .. })));
    }

    #[test]
    fn rejects_dlc_values_above_eight_before_reading_payload() {
        let mut raw = vec![false];
        raw.extend((0..11).rev().map(|shift| (0x123u16 >> shift) & 1 != 0));
        raw.extend([false, false, false]);
        raw.extend([true, false, false, true]); // DLC = 9
        let sampled = stuff_for_test(&raw);
        assert!(matches!(decode_frame(&sampled), Err(DecodeError::InvalidDlc { dlc: 9 })));
    }

    #[test]
    fn reports_a_missing_stuff_bit_after_five_identical_sampled_bits() {
        let frame = CanFrame::Data { id: CanId::Standard(0x7ff), data: vec![0xff; 8] };
        let encoded = encode_frame(&frame).unwrap();
        assert!(matches!(decode_frame(&encoded.bits[..6]), Err(DecodeError::MissingStuffBit { bit_index: 6 })));
    }

    fn field(raw: &mut Vec<bool>, value: u32, width: usize) {
        raw.extend((0..width).rev().map(|shift| (value >> shift) & 1 != 0));
    }

    #[test]
    fn encodes_an_extended_data_frame_field_by_field() {
        // CAN 2.0 Part B, 3.1.1: SOF, base identifier ID.28-ID.18, SRR and IDE recessive, the
        // extension ID.17-ID.0, RTR, r1 and r0 dominant, DLC, data, CRC over all of them.
        let id = 0x1abc_de12u32;
        let data = [1u8, 2, 3, 4, 5, 6, 7, 8];
        let mut raw = vec![false];
        field(&mut raw, id >> 18, 11);
        raw.extend([true, true]);
        field(&mut raw, id & 0x3_ffff, 18);
        raw.extend([false, false, false]);
        field(&mut raw, 8, 4);
        for byte in data { field(&mut raw, byte as u32, 8); }
        let crc = crc15_can(&raw);
        field(&mut raw, crc as u32, 15);
        let mut expected = stuff_for_test(&raw);
        let ack_slot = expected.len() + 1;
        expected.extend([true; 13]);

        let frame = CanFrame::Data { id: CanId::Extended(id), data: data.to_vec() };
        let encoded = encode_frame(&frame).unwrap();
        assert_eq!(bit_string(&encoded.bits), bit_string(&expected));
        assert_eq!(encoded.ack_slot, ack_slot);
        assert_eq!(encoded.arbitration_end, stuff_for_test(&raw[..32]).len()); // RTR, raw bit 32
        let decoded = decode_frame(&encoded.bits).unwrap();
        assert_eq!(decoded.frame, frame);
        assert_eq!(decoded.consumed_bits, ack_slot - 1);

        let remote = CanFrame::Remote { id: CanId::Extended(0x0abc_de21), dlc: 2 };
        assert_eq!(decode_frame(&encode_frame(&remote).unwrap().bits).unwrap().frame, remote);
    }

    #[test]
    fn a_base_frame_wins_arbitration_over_an_extended_one_with_the_same_base_identifier() {
        // The extended frame's recessive SRR meets the base data frame's dominant RTR (bit 12),
        // and a base remote frame's recessive RTR still meets a dominant IDE (bit 13).
        let base = encode_frame(&CanFrame::Data { id: CanId::Standard(0x123), data: vec![] }).unwrap();
        let remote = encode_frame(&CanFrame::Remote { id: CanId::Standard(0x123), dlc: 0 }).unwrap();
        let extended = encode_frame(&CanFrame::Data { id: CanId::Extended(0x123 << 18), data: vec![] }).unwrap();
        let first_difference = |a: &[bool], b: &[bool]| a.iter().zip(b).position(|(x, y)| x != y).unwrap();
        let at = first_difference(&base.bits, &extended.bits);
        assert_eq!((at, base.bits[at], extended.bits[at]), (12, false, true));
        assert!(at <= extended.arbitration_end);
        let at = first_difference(&remote.bits, &extended.bits);
        assert_eq!((at, remote.bits[at], extended.bits[at]), (13, false, true));
    }

    #[test]
    fn accepts_recessive_reserved_bits() {
        // Base frame with r0 recessive: sent dominant, accepted in both values (CAN 2.0, 3.1.1).
        let mut raw = vec![false];
        field(&mut raw, 0x123, 11);
        raw.extend([false, false, true]);
        field(&mut raw, 1, 4);
        field(&mut raw, 0x5a, 8);
        let crc = crc15_can(&raw);
        field(&mut raw, crc as u32, 15);
        let decoded = decode_frame(&stuff_for_test(&raw)).unwrap();
        assert_eq!(decoded.frame, CanFrame::Data { id: CanId::Standard(0x123), data: vec![0x5a] });
    }

    #[test]
    fn rejects_invalid_encode_inputs() {
        let standard = CanId::Standard(0x800);
        assert_eq!(encode_frame(&CanFrame::Data { id: standard, data: vec![] }), Err(super::EncodeError::IdentifierOutOfRange { id: standard }));
        let extended = CanId::Extended(0x2000_0000);
        assert_eq!(encode_frame(&CanFrame::Data { id: extended, data: vec![] }), Err(super::EncodeError::IdentifierOutOfRange { id: extended }));
        assert_eq!(encode_frame(&CanFrame::Data { id: CanId::Standard(0x123), data: vec![0; 9] }), Err(super::EncodeError::DataTooLong { len: 9 }));
        assert_eq!(encode_frame(&CanFrame::Remote { id: CanId::Standard(0x123), dlc: 9 }), Err(super::EncodeError::InvalidDlc { dlc: 9 }));
    }
}
