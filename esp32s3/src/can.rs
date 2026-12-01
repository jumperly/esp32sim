//! Pure classic CAN 2.0A standard-frame encoding and decoding.

use std::fmt;

/// Generator polynomial for the non-reflected CRC-15/CAN calculation.
pub const CRC15_CAN_POLYNOMIAL: u16 = 0x4599;

/// A classic CAN 2.0A base-format frame.
///
/// Data-frame DLC is the byte length of `data`. A remote frame carries a DLC
/// request and has no data bytes. The encoder validates the 11-bit identifier
/// and the maximum eight-byte payload.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CanFrame {
    Data { id: u16, data: Vec<u8> },
    Remote { id: u16, dlc: u8 },
}

/// A complete encoded frame. `bits` contains the stuffed SOF-through-CRC
/// sequence followed by the unstuffed CRC delimiter, recessive ACK slot, ACK
/// delimiter, seven-bit EOF and three-bit intermission.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EncodedFrame {
    pub bits: Vec<bool>,
    /// Zero-based index of the RTR bit (the last bit in the arbitration field).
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

/// Errors returned when a frame cannot be represented by this standard-frame codec.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EncodeError {
    IdentifierOutOfRange { id: u16 },
    DataTooLong { len: usize },
    InvalidDlc { dlc: u8 },
}

impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::IdentifierOutOfRange { id } => write!(f, "standard CAN identifier 0x{id:03x} exceeds 11 bits"),
            Self::DataTooLong { len } => write!(f, "classic CAN payload has {len} bytes; maximum is 8"),
            Self::InvalidDlc { dlc } => write!(f, "classic CAN DLC {dlc} exceeds 8"),
        }
    }
}

impl std::error::Error for EncodeError {}

/// Errors returned when sampled bus bits do not contain a valid standard frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DecodeError {
    Truncated { bit_index: usize },
    MissingStuffBit { bit_index: usize },
    InvalidStuffBit { bit_index: usize, expected: bool, actual: bool },
    InvalidStartOfFrame { actual: bool },
    ExtendedFrameNotSupported,
    ReservedBitSet,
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
            Self::ExtendedFrameNotSupported => f.write_str("extended CAN frames (IDE=1) are not supported"),
            Self::ReservedBitSet => f.write_str("standard CAN reserved bit r0 must be dominant 0"),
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

/// Encode a standard data or remote frame into a complete classic CAN bit stream.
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
    if id > 0x07ff { return Err(EncodeError::IdentifierOutOfRange { id }); }

    let mut raw = Vec::with_capacity(1 + 11 + 3 + 4 + data.len() * 8 + 15);
    raw.push(false); // SOF
    append_field(&mut raw, id as u32, 11);
    raw.push(rtr);
    raw.push(false); // IDE: standard frame
    raw.push(false); // r0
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

    // SOF is raw bit 0, the 11-bit identifier is 1..=11, and RTR is bit 12.
    let arbitration_end = raw_to_stuffed[12];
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

/// Destuff and parse one standard frame from sampled bus bits.
///
/// `bits` must start at SOF and contain the stuffed sequence through the CRC
/// sequence. A suffix (starting with the CRC delimiter, if present) is left
/// unconsumed. Stuff bits are checked strictly, DLC values above eight and
/// extended frames are rejected, and the CRC is verified before returning.
pub fn decode_frame(bits: &[bool]) -> Result<DecodedFrame, DecodeError> {
    let mut destuffer = Destuffer::new(bits);
    let mut raw = Vec::with_capacity(1 + 11 + 3 + 4 + 8 * 8 + 15);
    let sof = read_field(&mut destuffer, &mut raw, 1)? != 0;
    if sof { return Err(DecodeError::InvalidStartOfFrame { actual: sof }); }
    let id = read_field(&mut destuffer, &mut raw, 11)? as u16;
    let rtr = read_field(&mut destuffer, &mut raw, 1)? != 0;
    let ide = read_field(&mut destuffer, &mut raw, 1)? != 0;
    if ide { return Err(DecodeError::ExtendedFrameNotSupported); }
    let r0 = read_field(&mut destuffer, &mut raw, 1)? != 0;
    if r0 { return Err(DecodeError::ReservedBitSet); }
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
    use super::{crc15_can, decode_frame, encode_frame, CanFrame, DecodeError};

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
        let frame = CanFrame::Data { id: 0x123, data: vec![0x11, 0x22, 0x33] };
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
            id: 0x321,
            data: vec![0xca, 0xfe, 0x10, 0x51],
        };
        let encoded = encode_frame(&frame).unwrap();
        assert_eq!(encoded.ack_slot, 70);
        assert_eq!(encoded.bits.len(), 82);
        assert_eq!(decode_frame(&encoded.bits).unwrap().frame, frame);
    }

    #[test]
    fn encodes_and_decodes_a_standard_remote_frame_without_data_bytes() {
        let frame = CanFrame::Remote { id: 0x456, dlc: 4 };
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
        let frame = CanFrame::Data { id: 0x7ff, data: vec![0xff; 8] };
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
        let frame = CanFrame::Data { id: 0x123, data: vec![0x11, 0x22, 0x33] };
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
        let frame = CanFrame::Data { id: 0x7ff, data: vec![0xff; 8] };
        let encoded = encode_frame(&frame).unwrap();
        assert!(matches!(decode_frame(&encoded.bits[..6]), Err(DecodeError::MissingStuffBit { bit_index: 6 })));
    }

    #[test]
    fn rejects_extended_frames_and_invalid_encode_inputs() {
        let mut extended_header = vec![false];
        extended_header.extend((0..11).rev().map(|shift| (0x123u16 >> shift) & 1 != 0));
        extended_header.extend([false, true]); // RTR=0, IDE=1
        let sampled = stuff_for_test(&extended_header);
        assert_eq!(decode_frame(&sampled), Err(DecodeError::ExtendedFrameNotSupported));

        assert_eq!(encode_frame(&CanFrame::Data { id: 0x800, data: vec![] }), Err(super::EncodeError::IdentifierOutOfRange { id: 0x800 }));
        assert_eq!(encode_frame(&CanFrame::Data { id: 0x123, data: vec![0; 9] }), Err(super::EncodeError::DataTooLong { len: 9 }));
        assert_eq!(encode_frame(&CanFrame::Remote { id: 0x123, dlc: 9 }), Err(super::EncodeError::InvalidDlc { dlc: 9 }));
    }
}
