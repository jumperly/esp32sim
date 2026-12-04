//! ESP32-S3 TWAI controller model.
//!
//! The register file follows the ESP32-S3 TWAI/SJA1000-compatible layout. The
//! bus engine below implements classic CAN frames, base (11-bit identifier) and
//! extended (29-bit), at the configured bit timing and exposes TXD/RXD through
//! GPIO-matrix signal 116. The external
//! transceiver and CANH/CANL network remain electrical SimEngine components.

use crate::can::{decode_frame, encode_frame, CanFrame, CanId, DecodeError};
use emu_core::ClockDomain;
use esp_periph::{Device, WriteEffect};

const MODE_RM: u32 = 1 << 0;
const MODE_LOM: u32 = 1 << 1;
const MODE_STM: u32 = 1 << 2;
const MODE_AFM: u32 = 1 << 3;

const INT_RI: u32 = 1 << 0;
const INT_TI: u32 = 1 << 1;
const INT_EI: u32 = 1 << 2;
const INT_DOI: u32 = 1 << 3;
const INT_EPI: u32 = 1 << 5;
const INT_ALI: u32 = 1 << 6;
const INT_BEI: u32 = 1 << 7;

const STATUS_ES: u32 = 1 << 6;
const STATUS_BS: u32 = 1 << 7;

const CMD_TR: u32 = 1 << 0;
const CMD_AT: u32 = 1 << 1;
const CMD_RRB: u32 = 1 << 2;
const CMD_CDO: u32 = 1 << 3;
const CMD_SRR: u32 = 1 << 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EventPhase {
    Idle,
    Sample,
    BitEnd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxPhase {
    Idle,
    Frame,
    CrcDelimiter,
    AckSlot,
    AckDelimiter,
    Eof(u8),
    Intermission(u8),
    ErrorFlag(u8),
    ErrorDelimiter(u8),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ErrorKind {
    Bit,
    Form,
    Stuff,
    Crc,
    Ack,
}

/// ESP32-S3 TWAI controller, connected to the GPIO matrix via signal 116.
pub struct Twai {
    mode: u32,
    timing0: u32,
    timing1: u32,
    warning_limit: u32,
    tx: [u8; 13],
    rx: [u8; 13],
    acceptance_code: [u8; 4],
    acceptance_mask: [u8; 4],
    rx_full: bool,
    overrun: bool,
    tx_complete: bool,
    int_raw: u32,
    int_ena: u32,
    rx_err: u16,
    tx_err: u16,
    rx_count: u8,
    arb_lost: u32,
    err_code: u32,
    clock_divider: u32,
    bus_off: bool,
    recovering: bool,
    recovery_run: u8,
    recovery_sequences: u16,
    tx_pending: bool,
    tx_waiting: bool,
    tx_active: bool,
    tx_self_rx: bool,
    tx_single_shot: bool,
    tx_bits: Vec<bool>,
    tx_index: usize,
    tx_arbitration_end: usize,
    tx_ack_slot: usize,
    rx_active: bool,
    rx_phase: RxPhase,
    rx_wire_bits: Vec<bool>,
    rx_frame: Option<CanFrame>,
    rx_store: bool,
    rx_self: bool,
    rx_ack_active: bool,
    error_flag_dominant: bool,
    passive_ack_penalty_pending: bool,
    tx_level: bool,
    tx_enabled: bool,
    last_rx_level: bool,
    event_phase: EventPhase,
    event_remaining: u64,
    sample_pending: bool,
    sync_request: bool,
}

impl Default for Twai {
    fn default() -> Self {
        Self::new()
    }
}

impl Twai {
    pub fn new() -> Self {
        Self {
            mode: MODE_RM,
            timing0: 0,
            timing1: 0,
            warning_limit: 0x60,
            tx: [0; 13],
            rx: [0; 13],
            acceptance_code: [0; 4],
            acceptance_mask: [0xff; 4],
            rx_full: false,
            overrun: false,
            tx_complete: true,
            int_raw: 0,
            int_ena: 0,
            rx_err: 0,
            tx_err: 0,
            rx_count: 0,
            arb_lost: 0,
            err_code: 0,
            clock_divider: 0,
            bus_off: false,
            recovering: false,
            recovery_run: 0,
            recovery_sequences: 0,
            tx_pending: false,
            tx_waiting: false,
            tx_active: false,
            tx_self_rx: false,
            tx_single_shot: false,
            tx_bits: Vec::new(),
            tx_index: 0,
            tx_arbitration_end: 0,
            tx_ack_slot: 0,
            rx_active: false,
            rx_phase: RxPhase::Idle,
            rx_wire_bits: Vec::with_capacity(160),
            rx_frame: None,
            rx_store: false,
            rx_self: false,
            rx_ack_active: false,
            error_flag_dominant: false,
            passive_ack_penalty_pending: false,
            tx_level: true,
            tx_enabled: false,
            last_rx_level: true,
            event_phase: EventPhase::Idle,
            event_remaining: 0,
            sample_pending: false,
            sync_request: false,
        }
    }

    #[inline]
    pub fn irq(&self) -> bool {
        self.int_raw & self.int_ena != 0
    }

    #[inline]
    pub fn tx_output(&self) -> (bool, bool) {
        (self.tx_level, self.tx_enabled)
    }

    #[inline]
    pub fn take_sync_request(&mut self) -> bool {
        let pending = self.sync_request;
        self.sync_request = false;
        pending
    }

    #[inline]
    pub fn take_sample_pending(&mut self) -> bool {
        let pending = self.sample_pending;
        self.sample_pending = false;
        pending
    }

    #[inline]
    pub fn sample_pending(&self) -> bool {
        self.sample_pending
    }

    #[inline]
    pub fn request_sync(&mut self) {
        self.sync_request = true;
    }

    #[inline]
    fn in_reset(&self) -> bool {
        self.mode & MODE_RM != 0
    }

    #[inline]
    fn listen_only(&self) -> bool {
        self.mode & MODE_LOM != 0
    }

    #[inline]
    fn self_test(&self) -> bool {
        self.mode & MODE_STM != 0
    }

    #[inline]
    fn operational(&self) -> bool {
        !self.in_reset() && !self.bus_off
    }

    fn timing(&self) -> (u64, u64) {
        // ESP32-S3 TWAI BTR0 stores BRP as (prescaler / 2) - 1. APB is 80 MHz.
        let brp = (self.timing0 & 0x1fff) as u64;
        let tq_cycles = (brp + 1).saturating_mul(2).max(1);
        let tseg1 = (self.timing1 & 0x0f) as u64 + 1;
        let tseg2 = ((self.timing1 >> 4) & 0x07) as u64 + 1;
        let sample = tq_cycles.saturating_mul(1 + tseg1);
        let bit = tq_cycles.saturating_mul(1 + tseg1 + tseg2);
        (bit.max(2), sample.clamp(1, bit.saturating_sub(1).max(1)))
    }

    #[inline]
    fn sample_cycles(&self) -> u64 {
        self.timing().1
    }

    fn status(&self) -> u32 {
        let mut status = 0;
        if self.rx_full { status |= 1 << 0; } // RBS
        if self.overrun { status |= 1 << 1; } // DOS
        if !self.tx_pending { status |= 1 << 2; } // TBS
        if self.tx_complete { status |= 1 << 3; } // TCS
        if self.rx_active { status |= 1 << 4; } // RS
        if self.tx_active { status |= 1 << 5; } // TS
        if self.rx_err >= self.warning_limit as u16 || self.tx_err >= self.warning_limit as u16 {
            status |= STATUS_ES;
        }
        if self.bus_off { status |= STATUS_BS; }
        if self.overrun { status |= 1 << 8; } // MS
        status
    }

    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00 => self.mode,
            0x08 => self.status(),
            // ESP32-S3 TWAI clears all interrupt causes except RI on an INT_RAW read.
            0x0c => {
                let raw = self.int_raw;
                self.int_raw &= INT_RI;
                raw
            }
            0x10 => self.int_ena,
            0x18 => self.timing0,
            0x1c => self.timing1,
            0x2c => {
                let value = self.arb_lost;
                self.int_raw &= !INT_ALI;
                value
            }
            0x30 => {
                let value = self.err_code;
                self.int_raw &= !INT_BEI;
                value
            }
            0x34 => self.warning_limit,
            0x38 => self.rx_err.min(0xff) as u32,
            0x3c => self.tx_err.min(0xff) as u32,
            0x40..=0x70 if off & 3 == 0 => {
                let index = ((off - 0x40) / 4) as usize;
                if self.in_reset() {
                    match index {
                        0..=3 => self.acceptance_code[index] as u32,
                        4..=7 => self.acceptance_mask[index - 4] as u32,
                        _ => 0,
                    }
                } else if self.rx_full {
                    self.rx[index] as u32
                } else {
                    self.tx[index] as u32
                }
            }
            0x74 => self.rx_count as u32,
            0x7c => self.clock_divider,
            _ => 0,
        }
    }

    pub fn write(&mut self, off: u32, value: u32) {
        match off {
            0x00 => self.write_mode(value),
            0x04 => self.write_command(value),
            0x10 => self.int_ena = value & 0xff,
            0x18 if self.in_reset() => self.timing0 = value & 0xffff,
            0x1c if self.in_reset() => self.timing1 = value & 0xff,
            0x2c | 0x30 => {}
            0x34 | 0x38 | 0x3c if self.in_reset() => {
                let before = self.error_state();
                match off {
                    0x34 => self.warning_limit = value & 0xff,
                    0x38 => self.rx_err = (value & 0xff) as u16,
                    _ => self.tx_err = (value & 0xff) as u16,
                }
                self.error_state_changed(before);
            }
            0x40..=0x70 if off & 3 == 0 && self.in_reset() => {
                let index = ((off - 0x40) / 4) as usize;
                match index {
                    0..=3 => self.acceptance_code[index] = value as u8,
                    4..=7 => self.acceptance_mask[index - 4] = value as u8,
                    _ => {}
                }
            }
            0x40..=0x70 if off & 3 == 0 && !self.in_reset() && !self.tx_pending => {
                self.tx[((off - 0x40) / 4) as usize] = value as u8;
            }
            0x7c => self.clock_divider = value & 0x1ff,
            _ => {}
        }
    }

    fn write_mode(&mut self, value: u32) {
        let was_reset = self.in_reset();
        self.mode = value & (MODE_RM | MODE_LOM | MODE_STM | MODE_AFM);
        if self.in_reset() {
            self.tx_active = false;
            self.tx_waiting = false;
            self.tx_pending = false;
            self.rx_active = false;
            self.rx_phase = RxPhase::Idle;
            self.passive_ack_penalty_pending = false;
            self.rx_wire_bits.clear();
            self.sample_pending = false;
            self.event_phase = EventPhase::Idle;
            self.event_remaining = 0;
            self.tx_level = true;
            self.tx_enabled = false;
            self.sync_request = true;
        } else if was_reset {
            if self.bus_off {
                self.start_bus_off_recovery();
            } else {
                self.tx_enabled = !self.listen_only();
                self.sync_request = true;
            }
        } else {
            self.tx_enabled = !self.listen_only() && !self.bus_off;
            self.sync_request = true;
        }
    }

    fn write_command(&mut self, value: u32) {
        if value & CMD_CDO != 0 {
            self.overrun = false;
            self.int_raw &= !INT_DOI;
        }
        if value & CMD_RRB != 0 {
            self.rx_full = false;
            self.rx_count = 0;
            self.int_raw &= !INT_RI;
        }
        let request = value & (CMD_TR | CMD_SRR) != 0;
        if value & CMD_AT != 0 && !request {
            self.abort_tx();
        }
        if request {
            let frame_single_shot = self.tx[0] & (1 << 5) != 0;
            self.transmit(
                value & CMD_SRR != 0 || self.tx[0] & (1 << 4) != 0,
                value & CMD_AT != 0 || frame_single_shot,
            );
        }
    }

    fn abort_tx(&mut self) {
        if !self.tx_pending {
            return;
        }
        self.tx_pending = false;
        self.tx_waiting = false;
        self.tx_active = false;
        self.tx_complete = false;
        self.tx_level = true;
        self.sync_request = true;
        self.int_raw |= INT_TI;
        self.stop_tx_clock_if_idle();
    }

    fn transmit(&mut self, self_rx: bool, single_shot: bool) {
        if !self.operational() || self.listen_only() || self.tx_pending {
            return;
        }
        let Some(frame) = self.tx_frame() else {
            self.set_error_code(ErrorKind::Form, false, 0x0b);
            self.int_raw |= INT_BEI;
            self.tx_complete = false;
            self.int_raw |= INT_TI;
            return;
        };
        let Ok(encoded) = encode_frame(&frame) else {
            self.set_error_code(ErrorKind::Form, false, 0x0b);
            self.int_raw |= INT_BEI;
            self.tx_complete = false;
            self.int_raw |= INT_TI;
            return;
        };
        self.tx_pending = true;
        self.tx_waiting = true;
        self.tx_self_rx = self_rx;
        self.tx_single_shot = single_shot;
        self.tx_complete = false;
        self.tx_bits = encoded.bits;
        self.tx_arbitration_end = encoded.arbitration_end;
        self.tx_ack_slot = encoded.ack_slot;
    }

    /// The frame in the transmit buffer (TRM 31.5.4, Tables 31.5-3 to 31.5-10): FF in the frame
    /// information selects the extended layout, four identifier bytes (ID.28 first) before the
    /// data instead of two.
    fn tx_frame(&self) -> Option<CanFrame> {
        let info = self.tx[0];
        let dlc = (info & 0x0f).min(8) as usize;
        if (info & 0x0f) > 8 {
            return None;
        }
        let (id, data_at) = if info & 0x80 != 0 {
            let id = u32::from_be_bytes([self.tx[1], self.tx[2], self.tx[3], self.tx[4]]) >> 3;
            (CanId::Extended(id), 5)
        } else {
            (CanId::Standard(((self.tx[1] as u16) << 3) | ((self.tx[2] as u16) >> 5)), 3)
        };
        if info & 0x40 != 0 {
            Some(CanFrame::Remote { id, dlc: dlc as u8 })
        } else {
            Some(CanFrame::Data {
                id,
                data: self.tx[data_at..data_at + dlc].to_vec(),
            })
        }
    }

    /// Called by the GPIO-matrix bridge when the selected RX pin changes.
    pub fn input_changed(&mut self, level: bool) {
        let falling = self.last_rx_level && !level;
        self.last_rx_level = level;
        if !self.operational() || self.recovering {
            return;
        }
        if falling && !self.rx_active && !self.tx_active {
            self.start_rx(false);
        }
        if level && self.tx_pending && self.tx_waiting && !self.rx_active && !self.tx_active {
            self.start_tx();
        }
    }

    /// Establish the current RXD baseline after firmware changes the GPIO-matrix
    /// input route or writes TWAI registers. A route/power-up level is not a CAN
    /// SOF edge: only subsequent GPIO input changes may start a receive frame.
    pub fn on_rx_level(&mut self, level: bool) {
        self.last_rx_level = level;
        if !self.operational() || self.recovering {
            return;
        }
        if level && self.tx_pending && self.tx_waiting && !self.rx_active && !self.tx_active {
            self.start_tx();
        }
    }

    /// Samples RXD after the host has resolved the external transceiver and bus.
    pub fn sample_bus(&mut self, rx_level: bool) {
        let bus = if self.self_test() && self.tx_active {
            self.tx_bits.get(self.tx_index).copied().unwrap_or(rx_level)
        } else {
            rx_level
        };
        self.last_rx_level = bus;

        if self.recovering {
            self.sample_recovery(bus);
            return;
        }

        let tx_error_started = self.tx_active && self.sample_tx(bus);
        if self.rx_active && !tx_error_started {
            self.sample_rx(bus);
        }
    }

    fn start_tx(&mut self) {
        if !self.tx_pending || !self.operational() || self.listen_only() || self.rx_active {
            return;
        }
        self.tx_waiting = false;
        self.tx_active = true;
        self.tx_index = 0;
        self.rx_active = true;
        self.rx_phase = RxPhase::Frame;
        self.rx_wire_bits.clear();
        self.rx_frame = None;
        self.rx_store = self.tx_self_rx;
        self.rx_self = self.tx_self_rx;
        self.rx_ack_active = false;
        self.tx_level = self.tx_bits.first().copied().unwrap_or(false);
        self.tx_enabled = true;
        self.event_phase = EventPhase::Sample;
        self.event_remaining = self.sample_cycles();
        self.sample_pending = false;
        self.sync_request = true;
    }

    fn start_rx(&mut self, self_rx: bool) {
        if !self.operational() || self.rx_active || self.bus_off {
            return;
        }
        self.rx_active = true;
        self.rx_phase = RxPhase::Frame;
        self.rx_wire_bits.clear();
        self.rx_frame = None;
        self.rx_store = true;
        self.rx_self = self_rx;
        self.rx_ack_active = false;
        self.event_phase = EventPhase::Sample;
        self.event_remaining = self.sample_cycles();
        self.sample_pending = false;
    }

    fn sample_tx(&mut self, bus: bool) -> bool {
        let Some(bit) = self.tx_bits.get(self.tx_index).copied() else {
            return false;
        };
        if self.tx_index == self.tx_ack_slot {
            if !self.self_test() && bus {
                self.enter_tx_error(ErrorKind::Ack, 0x0c);
                return true;
            }
        } else if bit != bus {
            if bit && !bus && self.tx_index <= self.tx_arbitration_end {
                self.lose_arbitration();
            } else {
                self.enter_tx_error(ErrorKind::Bit, 0x00);
                return true;
            }
        }
        false
    }

    fn lose_arbitration(&mut self) {
        self.arb_lost = (self.tx_index as u32) & 0x1f;
        self.int_raw |= INT_ALI;
        self.tx_active = false;
        self.tx_waiting = !self.tx_single_shot;
        if self.tx_single_shot {
            self.tx_pending = false;
            self.tx_complete = false;
            self.int_raw |= INT_TI;
        }
        self.rx_store = true;
        self.rx_self = false;
        self.tx_level = true;
        self.sync_request = true;
    }

    fn sample_rx(&mut self, bus: bool) {
        match self.rx_phase {
            RxPhase::Idle => {
                self.rx_active = false;
            }
            RxPhase::Frame => {
                self.rx_wire_bits.push(bus);
                match decode_frame(&self.rx_wire_bits) {
                    Ok(decoded) => {
                        self.rx_wire_bits.truncate(decoded.consumed_bits);
                        self.rx_frame = Some(decoded.frame);
                        self.rx_phase = RxPhase::CrcDelimiter;
                    }
                    Err(DecodeError::Truncated { .. } | DecodeError::MissingStuffBit { .. }) => {}
                    Err(DecodeError::InvalidStartOfFrame { .. }) if self.rx_wire_bits.len() == 1 => {
                        self.rx_wire_bits.clear();
                        self.rx_phase = RxPhase::Idle;
                        self.rx_active = false;
                    }
                    Err(error) => {
                        let (kind, segment) = match error {
                            DecodeError::InvalidStuffBit { .. } => {
                                (ErrorKind::Stuff, 0x08)
                            }
                            DecodeError::CrcMismatch { .. } => (ErrorKind::Crc, 0x08),
                            DecodeError::InvalidDlc { .. } => (ErrorKind::Form, 0x04),
                            DecodeError::InvalidStartOfFrame { .. }
                            | DecodeError::Truncated { .. }
                            | DecodeError::MissingStuffBit { .. } => {
                                (ErrorKind::Form, 0x03)
                            }
                        };
                        if self.tx_active {
                            self.enter_tx_error(kind, segment);
                        } else {
                            self.enter_rx_error(kind, segment);
                        }
                    }
                }
            }
            RxPhase::CrcDelimiter => {
                if !bus {
                    if self.tx_active {
                        self.enter_tx_error(ErrorKind::Form, 0x0a);
                    } else {
                        self.enter_rx_error(ErrorKind::Form, 0x0a);
                    }
                } else {
                    self.rx_ack_active = !self.tx_active && !self.listen_only() && !self.self_test();
                    self.rx_phase = RxPhase::AckSlot;
                }
            }
            RxPhase::AckSlot => {
                self.rx_phase = RxPhase::AckDelimiter;
                self.rx_ack_active = false;
            }
            RxPhase::AckDelimiter => {
                if !bus {
                    if self.tx_active {
                        self.enter_tx_error(ErrorKind::Form, 0x0e);
                    } else {
                        self.enter_rx_error(ErrorKind::Form, 0x0e);
                    }
                } else {
                    self.rx_phase = RxPhase::Eof(0);
                }
            }
            RxPhase::Eof(count) => {
                if !bus {
                    if self.tx_active {
                        self.enter_tx_error(ErrorKind::Form, 0x10);
                    } else {
                        self.enter_rx_error(ErrorKind::Form, 0x10);
                    }
                } else if count == 6 {
                    self.rx_phase = RxPhase::Intermission(0);
                } else {
                    self.rx_phase = RxPhase::Eof(count + 1);
                }
            }
            RxPhase::Intermission(count) => {
                if !bus {
                    if self.tx_active {
                        self.enter_tx_error(ErrorKind::Form, 0x12);
                    } else {
                        self.enter_rx_error(ErrorKind::Form, 0x12);
                    }
                } else if count == 2 {
                    self.finish_rx();
                } else {
                    self.rx_phase = RxPhase::Intermission(count + 1);
                }
            }
            RxPhase::ErrorFlag(count) => {
                // Bosch CAN 2.0, Part B section 8, exception 1: a passive
                // transmitter's ACK error only costs TEC +8 if a dominant bit
                // is observed during its passive error flag.
                if self.passive_ack_penalty_pending && !bus {
                    let before = self.error_state();
                    self.passive_ack_penalty_pending = false;
                    self.tx_err = self.tx_err.saturating_add(8);
                    self.check_bus_off();
                    self.error_state_changed(before);
                }
                if count == 5 {
                    self.passive_ack_penalty_pending = false;
                }
                self.rx_phase = if count == 5 {
                    RxPhase::ErrorDelimiter(0)
                } else {
                    RxPhase::ErrorFlag(count + 1)
                };
            }
            RxPhase::ErrorDelimiter(count) => {
                self.rx_phase = if count == 7 {
                    RxPhase::Intermission(0)
                } else {
                    RxPhase::ErrorDelimiter(count + 1)
                };
            }
        }
    }

    fn finish_rx(&mut self) {
        let before = self.error_state();
        if let Some(frame) = self.rx_frame.take() {
            if self.rx_store && self.accepts(&frame) {
                if self.rx_full {
                    self.overrun = true;
                    self.int_raw |= INT_DOI;
                } else {
                    self.rx = Self::frame_buffer(&frame, self.rx_self);
                    self.rx_full = true;
                    self.rx_count = 1;
                    self.int_raw |= INT_RI;
                }
            }
            // TRM 31.5.1.2: in listen-only mode "The error counters will remain frozen".
            if !self.listen_only() {
                self.rx_err = self.rx_err.saturating_sub(1);
            }
        }
        self.rx_active = false;
        self.rx_phase = RxPhase::Idle;
        self.rx_wire_bits.clear();
        self.rx_ack_active = false;
        self.rx_store = false;
        self.rx_self = false;
        self.error_state_changed(before);
    }

    /// The acceptance filter (TRM 31.5.6; SJA1000 data sheet 6.4.15, Figures 9 to 12): the code
    /// and mask bytes against the frame's receive-buffer bytes, a mask bit 1 being "don't care".
    /// Single filter mode (TWAI_RX_FILTER_MODE set): a base frame's identifier, RTR and data
    /// bytes 1 and 2 (the low nibble of byte 1 unused); an extended frame's identifier and RTR.
    /// Dual filter mode: a base frame passes filter 1 (identifier, RTR, data byte 1 split over
    /// the low nibbles of bytes 1 and 3) or filter 2 (identifier, RTR); an extended frame either
    /// filter of ID.28 to ID.13. Data bytes a frame lacks (a remote frame, a shorter DLC) are not
    /// compared.
    fn accepts(&self, frame: &CanFrame) -> bool {
        let (code, mask) = (self.acceptance_code, self.acceptance_mask);
        let b = Self::frame_buffer(frame, false);
        let len = match frame {
            CanFrame::Data { data, .. } => data.len().min(8),
            CanFrame::Remote { .. } => 0,
        };
        // `value` matches filter byte `k` on the bits `care`.
        let ok = |value: u8, k: usize, care: u8| ((value ^ code[k]) & !mask[k] & care) == 0;
        let extended = b[0] & 0x80 != 0;
        if self.mode & MODE_AFM != 0 {
            if extended {
                ok(b[1], 0, 0xff) && ok(b[2], 1, 0xff) && ok(b[3], 2, 0xff) && ok(b[4], 3, 0xfc)
            } else {
                ok(b[1], 0, 0xff)
                    && ok(b[2], 1, 0xf0)
                    && (len < 1 || ok(b[3], 2, 0xff))
                    && (len < 2 || ok(b[4], 3, 0xff))
            }
        } else if extended {
            (ok(b[1], 0, 0xff) && ok(b[2], 1, 0xff)) || (ok(b[1], 2, 0xff) && ok(b[2], 3, 0xff))
        } else {
            let data1 = len < 1 || (ok(b[3] >> 4, 1, 0x0f) && ok(b[3] & 0x0f, 3, 0x0f));
            (ok(b[1], 0, 0xff) && ok(b[2], 1, 0xf0) && data1) || (ok(b[1], 2, 0xff) && ok(b[2], 3, 0xf0))
        }
    }

    /// A frame in the receive-buffer layout (TRM 31.5.4; SJA1000 data sheet Tables 34 to 41,
    /// which also put RTR into bit 4 of a base frame's identifier 2 and bit 2 of an extended
    /// frame's identifier 4).
    fn frame_buffer(frame: &CanFrame, self_rx: bool) -> [u8; 13] {
        let mut buffer = [0; 13];
        let (id, rtr, dlc, data): (CanId, bool, u8, &[u8]) = match frame {
            CanFrame::Data { id, data } => (*id, false, data.len().min(8) as u8, data),
            CanFrame::Remote { id, dlc } => (*id, true, *dlc, &[]),
        };
        buffer[0] = (dlc & 0x0f) | (u8::from(rtr) << 6);
        let data_at = match id {
            CanId::Standard(id) => {
                buffer[1] = (id >> 3) as u8;
                buffer[2] = ((id & 0x07) << 5) as u8 | (u8::from(rtr) << 4);
                3
            }
            CanId::Extended(id) => {
                buffer[0] |= 0x80;
                buffer[1..5].copy_from_slice(&(id << 3).to_be_bytes());
                buffer[4] |= u8::from(rtr) << 2;
                5
            }
        };
        for (index, byte) in data.iter().take(8).enumerate() {
            buffer[data_at + index] = *byte;
        }
        if self_rx {
            buffer[0] |= 1 << 4;
        }
        buffer
    }

    fn enter_tx_error(&mut self, kind: ErrorKind, segment: u8) {
        let before = self.error_state();
        let was_passive = before.1;
        self.passive_ack_penalty_pending = was_passive && kind == ErrorKind::Ack;
        if !self.passive_ack_penalty_pending {
            self.tx_err = self.tx_err.saturating_add(8);
        }
        self.set_error_code(kind, false, segment);
        self.int_raw |= INT_BEI;
        // The error that crosses the passive threshold still sends an active flag.
        self.error_flag_dominant = !was_passive;
        self.tx_active = false;
        self.rx_active = true;
        self.rx_phase = RxPhase::ErrorFlag(0);
        self.rx_wire_bits.clear();
        self.rx_frame = None;
        self.rx_store = false;
        self.rx_ack_active = false;
        if self.check_bus_off() {
            // Bus-off already released the transmitter.
        } else if self.tx_single_shot {
            self.tx_pending = false;
            self.tx_waiting = false;
            self.tx_complete = false;
            self.int_raw |= INT_TI;
        } else {
            self.tx_waiting = true;
        }
        self.error_state_changed(before);
        self.sync_request = true;
    }

    fn enter_rx_error(&mut self, kind: ErrorKind, segment: u8) {
        let before = self.error_state();
        let was_passive = before.1;
        self.passive_ack_penalty_pending = false;
        // TRM 31.5.1.2: in listen-only mode "The error counters will remain frozen" (TWAI_MODE_REG:
        // listen-only mode does not update the RX error counter).
        if !self.listen_only() {
            self.rx_err = self.rx_err.saturating_add(1).min(128);
        }
        self.set_error_code(kind, true, segment);
        self.int_raw |= INT_BEI;
        self.error_flag_dominant = !was_passive;
        self.rx_phase = RxPhase::ErrorFlag(0);
        self.rx_wire_bits.clear();
        self.rx_frame = None;
        self.rx_store = false;
        self.rx_ack_active = false;
        self.error_state_changed(before);
    }

    /// TRM 31.5.7.3: past a TEC of 255 the controller sets REC to 0 and TEC to 127, sets
    /// TWAI_BUS_OFF_ST and enters reset mode. The caller raises the interrupts of the change
    /// (`error_state_changed`).
    fn check_bus_off(&mut self) -> bool {
        if self.tx_err < 256 {
            return false;
        }
        self.bus_off = true;
        self.mode |= MODE_RM;
        self.tx_err = 127;
        self.rx_err = 0;
        self.tx_pending = false;
        self.tx_waiting = false;
        self.tx_enabled = false;
        self.tx_complete = false;
        self.sync_request = true;
        true
    }

    /// TWAI_ERR_ST and TWAI_BUS_OFF_ST of the status register and whether an error counter is
    /// past 127, taken before a change of the counters, the warning limit or bus-off.
    fn error_state(&self) -> (u32, bool) {
        (self.status() & (STATUS_ES | STATUS_BS), self.error_passive())
    }

    /// The interrupts of an error-state change since `before` (`error_state`). TRM 31.5.3.3 and
    /// 31.5.7.1: the Error Warning Interrupt is triggered whenever TWAI_ERR_ST or TWAI_BUS_OFF_ST
    /// changes, either way - not on every bus error, which is the Bus Error Interrupt (31.5.3.7).
    /// TRM 31.5.3.5 and 31.5.7.2: the Error Passive Interrupt when the controller goes from Error
    /// Active to Error Passive or back (SJA1000 data sheet: an error counter past 127).
    fn error_state_changed(&mut self, before: (u32, bool)) {
        let (flags, passive) = self.error_state();
        if flags != before.0 {
            self.int_raw |= INT_EI;
        }
        if passive != before.1 {
            self.int_raw |= INT_EPI;
        }
    }

    fn set_error_code(&mut self, kind: ErrorKind, receiving: bool, segment: u8) {
        let code = match kind {
            ErrorKind::Bit => 0,
            ErrorKind::Form => 1,
            ErrorKind::Stuff => 2,
            ErrorKind::Crc | ErrorKind::Ack => 3,
        };
        self.err_code = ((code as u32) << 6)
            | ((receiving as u32) << 5)
            | ((segment as u32) & 0x1f);
    }

    #[inline]
    fn error_passive(&self) -> bool {
        self.tx_err >= 128 || self.rx_err >= 128
    }

    fn complete_tx(&mut self) {
        let before = self.error_state();
        self.tx_active = false;
        self.tx_pending = false;
        self.tx_waiting = false;
        self.tx_complete = true;
        self.tx_err = self.tx_err.saturating_sub(1);
        self.error_state_changed(before);
        self.int_raw |= INT_TI;
        self.tx_level = true;
        self.sync_request = true;
    }

    fn bit_end(&mut self) {
        if self.recovering {
            self.event_phase = EventPhase::Sample;
            self.event_remaining = self.sample_cycles();
            return;
        }

        if self.tx_active {
            if self.tx_index + 1 >= self.tx_bits.len() {
                self.complete_tx();
            } else {
                self.tx_index += 1;
            }
        }

        self.update_tx_output();

        if !self.tx_active && !self.rx_active && self.tx_pending && self.tx_waiting
            && self.operational() && !self.listen_only()
        {
            self.start_tx();
            return;
        }

        if self.tx_active || self.rx_active {
            self.event_phase = EventPhase::Sample;
            self.event_remaining = self.sample_cycles();
        } else {
            self.stop_tx_clock_if_idle();
        }
    }

    fn update_tx_output(&mut self) {
        let enabled = self.operational() && !self.listen_only();
        let level = if self.tx_active {
            self.tx_bits.get(self.tx_index).copied().unwrap_or(true)
        } else {
            // dominant in the ACK slot of a frame it receives and while its active error flag goes out
            !(self.rx_ack_active || matches!(self.rx_phase, RxPhase::AckSlot)
                || (matches!(self.rx_phase, RxPhase::ErrorFlag(_)) && self.error_flag_dominant))
        };
        if self.tx_level != level || self.tx_enabled != enabled {
            self.tx_level = level;
            self.tx_enabled = enabled;
            self.sync_request = true;
        }
    }

    fn stop_tx_clock_if_idle(&mut self) {
        if !self.tx_active && !self.rx_active && !self.recovering {
            self.event_phase = EventPhase::Idle;
            self.event_remaining = 0;
            self.sample_pending = false;
            self.tx_level = true;
            self.tx_enabled = self.operational() && !self.listen_only();
        }
    }

    fn start_bus_off_recovery(&mut self) {
        self.recovering = true;
        self.recovery_run = 0;
        self.recovery_sequences = 0;
        self.rx_active = true;
        self.rx_phase = RxPhase::Idle;
        self.tx_enabled = false;
        self.tx_level = true;
        self.event_phase = EventPhase::Sample;
        self.event_remaining = self.sample_cycles();
        self.sync_request = true;
    }

    /// Bus-off recovery (TRM 31.5.7.3): 128 occurrences of 11 consecutive recessive bits, TEC
    /// counting down from 127 at each one; at the end TWAI_BUS_OFF_ST clears. Both changes of
    /// TWAI_ERR_ST / TWAI_BUS_OFF_ST on the way (TEC below the warning limit, recovery complete)
    /// raise the Error Warning Interrupt, which the driver reads as "recovery in progress" and
    /// "bus recovered" (twai_hal_decode_interrupt).
    fn sample_recovery(&mut self, bus: bool) {
        let before = self.error_state();
        if bus {
            self.recovery_run += 1;
            if self.recovery_run == 11 {
                self.recovery_run = 0;
                self.recovery_sequences += 1;
                self.tx_err = self.tx_err.saturating_sub(1);
            }
        } else {
            self.recovery_run = 0;
        }
        if self.recovery_sequences >= 128 {
            self.recovering = false;
            self.bus_off = false;
            self.tx_err = 0;
            self.rx_err = 0;
            self.rx_active = false;
            self.rx_phase = RxPhase::Idle;
            self.stop_tx_clock_if_idle();
            self.sync_request = true;
        }
        self.error_state_changed(before);
    }
}

impl Device for Twai {
    fn read(&mut self, off: u32) -> u32 {
        Twai::read(self, off)
    }

    fn write(&mut self, off: u32, value: u32) -> WriteEffect {
        Twai::write(self, off, value);
        WriteEffect::NONE
    }

    fn irq_sources(&self) -> u64 {
        self.irq() as u64
    }

    fn clock(&self) -> Option<ClockDomain> {
        Some(ClockDomain::Apb)
    }

    /// The end of the bit whose sample closed a frame or an error frame (the last intermission
    /// bit) still comes due: there a pending frame starts again (CAN 2.0 automatic
    /// retransmission) even when the bus stays idle and no RX edge would start it.
    fn has_deadline(&self) -> bool {
        self.tx_active || self.rx_active || self.recovering || self.sample_pending
            || self.event_phase == EventPhase::BitEnd
    }

    fn next_deadline(&self) -> Option<u64> {
        if !self.has_deadline() {
            None
        } else if self.sample_pending {
            Some(1)
        } else {
            Some(self.event_remaining.max(1))
        }
    }

    fn tick(&mut self, ticks: u64) {
        if !self.has_deadline() || self.sample_pending {
            return;
        }
        self.event_remaining = self.event_remaining.saturating_sub(ticks);
        if self.event_remaining != 0 {
            return;
        }
        match self.event_phase {
            EventPhase::Sample => {
                self.sample_pending = true;
                self.sync_request = true;
                self.event_phase = EventPhase::BitEnd;
                let (bit_cycles, sample_cycles) = self.timing();
                self.event_remaining = bit_cycles.saturating_sub(sample_cycles).max(1);
            }
            EventPhase::BitEnd => self.bit_end(),
            EventPhase::Idle => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn advance(twai: &mut Twai, bus: impl Fn(&Twai) -> bool, max_events: usize) {
        for _ in 0..max_events {
            if twai.take_sample_pending() {
                let level = bus(twai);
                twai.sample_bus(level);
            }
            if !twai.has_deadline() {
                break;
            }
            let next = twai.next_deadline().unwrap_or(1);
            twai.tick(next);
        }
    }

    fn configure_500k(twai: &mut Twai, mode: u32) {
        // APB 80 MHz, 8 MHz time quanta, 500 kbit/s: BRP=4, TSEG1=11, TSEG2=4.
        twai.write(0x18, 0x4004);
        twai.write(0x1c, 0x3a);
        twai.write(0x10, 0xff);
        twai.write(0x00, mode);
        twai.on_rx_level(true);
    }

    fn write_standard_tx(twai: &mut Twai, id: u16, data: &[u8]) {
        let info = (data.len() as u32) & 0x0f;
        twai.write(0x40, info);
        twai.write(0x44, (id >> 3) as u32);
        twai.write(0x48, ((id & 7) << 5) as u32);
        for (index, byte) in data.iter().enumerate() {
            twai.write(0x4c + index as u32 * 4, *byte as u32);
        }
    }

    #[test]
    fn register_layout_uses_real_esp32s3_mode_and_status_bits() {
        let mut twai = Twai::new();
        assert_eq!(twai.read(0x00), MODE_RM);
        assert_eq!(twai.read(0x08) & ((1 << 2) | (1 << 3)), (1 << 2) | (1 << 3));
        twai.write(0x18, 0x4004);
        twai.write(0x1c, 0x3a);
        twai.write(0x00, MODE_STM | MODE_AFM);
        assert_eq!(twai.read(0x18), 0x4004);
        assert_eq!(twai.read(0x1c), 0x3a);
        assert_eq!(twai.read(0x00), MODE_STM | MODE_AFM);
    }

    #[test]
    fn no_ack_self_test_uses_internal_loopback_and_completes_a_real_timed_frame() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_STM | MODE_AFM);
        write_standard_tx(&mut twai, 0x321, &[0xca, 0xfe, 0x10, 0x51]);
        twai.write(0x04, CMD_SRR);
        twai.on_rx_level(true);
        advance(&mut twai, |t| t.tx_bits.get(t.tx_index).copied().unwrap_or(true), 500);

        assert!(!twai.tx_pending);
        assert!(twai.tx_complete);
        assert!(twai.rx_full);
        assert_eq!(twai.rx_count, 1);
        assert_eq!(twai.rx[0] & 0x1f, 0x14);
        assert_eq!(&twai.rx[1..7], &[0x64, 0x20, 0xca, 0xfe, 0x10, 0x51]);
        assert_ne!(twai.read(0x08) & (1 << 0), 0);
        assert_ne!(twai.read(0x08) & (1 << 2), 0);
        assert_ne!(twai.read(0x08) & (1 << 3), 0);
        assert!(twai.irq());
        twai.write(0x04, CMD_RRB);
        assert_eq!(twai.read(0x74), 0);
        assert_eq!(twai.read(0x08) & 1, 0);
    }

    #[test]
    fn normal_mode_missing_ack_increments_tec_and_emits_an_active_error_flag() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        write_standard_tx(&mut twai, 0x123, &[1, 2, 3, 4]);
        twai.write(0x04, CMD_TR);
        twai.on_rx_level(true);
        assert!(twai.tx_active);
        let tx_bits = twai.tx_bits.clone();
        for (index, bit) in tx_bits.iter().copied().enumerate() {
            let bus = if index == twai.tx_ack_slot { true } else { bit };
            twai.sample_bus(bus);
            if index == twai.tx_ack_slot {
                break;
            }
            if !twai.tx_active { break; }
            twai.tx_index = index + 1;
        }
        assert_eq!(twai.tx_err, 8);
        assert_ne!(twai.int_raw & INT_BEI, 0);
        assert_eq!(twai.int_raw & INT_EI, 0, "TEC 8 leaves TWAI_ERR_ST clear (TRM 31.5.3.3)");
        assert_eq!(twai.err_code & (1 << 5), 0, "ECC.DIR is clear for a transmit error");
        assert_eq!(twai.rx_phase, RxPhase::ErrorFlag(0));
        assert!(twai.error_flag_dominant);
    }

    #[test]
    fn rx_route_baseline_does_not_invent_a_start_of_frame() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);

        twai.on_rx_level(false);
        assert!(!twai.rx_active);
        twai.on_rx_level(true);
        assert!(!twai.rx_active);

        twai.input_changed(false);
        assert!(twai.rx_active);
    }

    #[test]
    fn ecc_direction_bit_is_set_for_receive_errors_only() {
        let mut twai = Twai::new();
        twai.set_error_code(ErrorKind::Bit, false, 0);
        assert_eq!(twai.err_code & (1 << 5), 0);
        twai.set_error_code(ErrorKind::Stuff, true, 8);
        assert_ne!(twai.err_code & (1 << 5), 0);
        assert_eq!(twai.err_code & 0x1f, 8);
    }

    #[test]
    fn receiver_ack_is_asserted_and_released_at_bit_boundaries() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_enabled = true;
        twai.rx_active = true;
        twai.rx_phase = RxPhase::CrcDelimiter;

        twai.sample_bus(true);
        assert!(twai.rx_ack_active);
        assert!(twai.tx_level, "ACK must not corrupt the CRC delimiter bit");

        twai.bit_end();
        assert!(!twai.tx_level, "ACK begins at the ACK-slot boundary");

        twai.sample_bus(true);
        assert!(!twai.rx_ack_active);
        assert!(!twai.tx_level, "ACK remains dominant through its sample point");

        twai.bit_end();
        assert!(twai.tx_level, "ACK is released at the ACK-delimiter boundary");
    }

    #[test]
    fn active_error_flag_starts_at_the_next_bit_boundary() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_enabled = true;
        twai.tx_level = true;
        twai.rx_active = true;

        twai.enter_rx_error(ErrorKind::Stuff, 8);
        assert!(twai.tx_level, "the current sampled bit must finish unchanged");
        twai.bit_end();
        assert!(!twai.tx_level, "the active error flag begins at the next bit boundary");
    }

    /// Feeds a whole frame as a receiver up to the ACK delimiter, where `ack_delimiter` is the
    /// level on the bus (dominant: another node's error flag).
    fn receive_to_ack_delimiter(twai: &mut Twai, frame: &CanFrame, ack_delimiter: bool) {
        let encoded = encode_frame(frame).unwrap();
        twai.rx_active = true;
        twai.rx_phase = RxPhase::Frame;
        twai.rx_store = true;
        for (index, bit) in encoded.bits.iter().enumerate() {
            if index == encoded.ack_slot {
                twai.sample_rx(true); // nobody acknowledges
                twai.sample_rx(ack_delimiter);
                return;
            }
            twai.sample_rx(*bit);
        }
    }

    #[test]
    fn listen_only_mode_freezes_the_error_counters() {
        // twai_hal_start() with CONFIG_TWAI_ERRATA_FIX_LISTEN_ONLY_DOM: REC = 128 in reset
        // mode, latched interrupts read away, then listen-only operation.
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_RM | MODE_LOM | MODE_AFM);
        twai.write(0x3c, 0);
        twai.write(0x38, 128);
        twai.read(0x0c);
        twai.write(0x00, MODE_LOM | MODE_AFM);

        let frame = CanFrame::Data { id: CanId::Standard(0x321), data: vec![0xca, 0xfe] };
        receive_to_ack_delimiter(&mut twai, &frame, false);
        assert_eq!(twai.err_code, (1 << 6) | (1 << 5) | 0x0e, "form error in the ACK delimiter");
        assert_eq!(twai.rx_err, 128, "TRM 31.5.1.2: the error counters remain frozen");
        assert_eq!(twai.int_raw & (INT_EI | INT_EPI | INT_BEI), INT_BEI);

        twai.int_raw = 0;
        twai.rx_phase = RxPhase::Idle;
        twai.rx_active = false;
        twai.rx_frame = Some(frame);
        twai.rx_store = true;
        twai.finish_rx();
        assert!(twai.rx_full);
        assert_eq!(twai.rx_err, 128, "a frame received in listen-only mode leaves REC as it is");
        assert_eq!(twai.int_raw & (INT_EI | INT_EPI), 0);
    }

    #[test]
    fn error_warning_interrupt_follows_the_error_status_only() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        for error in 1..=12 {
            twai.int_raw = 0;
            twai.tx_pending = true;
            twai.tx_active = true;
            twai.enter_tx_error(ErrorKind::Bit, 0x00);
            assert_ne!(twai.int_raw & INT_BEI, 0);
            // TEC 8 .. 88 below the default limit of 96; the twelfth error reaches it.
            assert_eq!(twai.int_raw & INT_EI != 0, error == 12, "error {error}");
            assert_eq!(twai.int_raw & INT_EPI, 0);
        }
        assert_eq!(twai.tx_err, 96);

        twai.int_raw = 0;
        twai.complete_tx();
        assert_eq!(twai.tx_err, 95);
        assert_ne!(twai.int_raw & INT_EI, 0, "TWAI_ERR_ST back to 0 is a change too");

        twai.tx_err = 128;
        twai.int_raw = 0;
        twai.complete_tx();
        assert_eq!(twai.tx_err, 127);
        assert_eq!(twai.int_raw & (INT_EI | INT_EPI), INT_EPI, "error passive back to active");
    }

    #[test]
    fn a_frame_that_never_reaches_the_bus_is_retried_until_bus_off_and_recovers() {
        // TX goes nowhere, RX stays recessive: a bit error on every start of frame, and no RX
        // edge ever restarts the frame - the end of the last intermission bit does.
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        write_standard_tx(&mut twai, 0x321, &[0xca, 0xfe]);
        twai.write(0x04, CMD_TR);
        twai.on_rx_level(true);
        let mut raised = 0;
        let mut errors = 0;
        let mut cycles = 0u64;
        while !twai.bus_off && cycles < 400_000 {
            twai.tick(1);
            cycles += 1;
            if twai.take_sample_pending() {
                twai.sample_bus(true);
            }
            if twai.int_raw & INT_BEI != 0 {
                errors += 1;
            }
            raised |= twai.read(0x0c);
        }
        assert!(twai.bus_off, "bus-off after {errors} errors in {cycles} cycles");
        assert_eq!(errors, 32, "TEC +8 per bit error up to 256");
        assert_eq!(raised & (INT_EI | INT_EPI | INT_BEI), INT_EI | INT_EPI | INT_BEI);

        twai.write(0x00, MODE_AFM);
        assert!(twai.recovering);
        while twai.bus_off && cycles < 800_000 {
            twai.tick(1);
            cycles += 1;
            if twai.take_sample_pending() {
                twai.sample_bus(true);
            }
        }
        assert!(!twai.bus_off);
        assert_eq!((twai.tx_err, twai.rx_err), (0, 0));
    }

    #[test]
    fn counter_writes_in_reset_mode_change_the_error_status() {
        let mut twai = Twai::new();
        twai.write(0x00, MODE_RM);
        twai.write(0x38, 128);
        assert_eq!(twai.int_raw & (INT_EI | INT_EPI), INT_EI | INT_EPI);
        twai.read(0x0c);
        twai.write(0x34, 200);
        assert_eq!(twai.status() & STATUS_ES, 0);
        assert_ne!(twai.int_raw & INT_EI, 0);
    }

    #[test]
    fn receiver_stuff_error_increments_rec_and_reports_the_receive_segment() {
        let frame = CanFrame::Data { id: CanId::Standard(0x7ff), data: vec![0xff; 8] };
        let mut bits = encode_frame(&frame).unwrap().bits;
        bits[6] = true;

        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.rx_active = true;
        twai.rx_phase = RxPhase::Frame;
        twai.rx_store = true;
        for bit in bits {
            twai.sample_rx(bit);
            if matches!(twai.rx_phase, RxPhase::ErrorFlag(_)) { break; }
        }

        assert_eq!(twai.rx_err, 1);
        assert_eq!(twai.err_code, (2 << 6) | (1 << 5) | 0x08);
        assert!(twai.error_flag_dominant);
        twai.bit_end();
        assert!(!twai.tx_level, "the receiver's active error flag starts dominant");
    }

    #[test]
    fn receiver_crc_error_increments_rec_and_reports_crc_error_code() {
        let frame = CanFrame::Data { id: CanId::Standard(0x123), data: vec![0x11, 0x22, 0x33] };
        let mut bits = encode_frame(&frame).unwrap().bits;
        bits[44] = !bits[44];

        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.rx_active = true;
        twai.rx_phase = RxPhase::Frame;
        twai.rx_store = true;
        for bit in bits {
            twai.sample_rx(bit);
            if matches!(twai.rx_phase, RxPhase::ErrorFlag(_)) { break; }
        }

        assert_eq!(twai.rx_err, 1);
        assert_eq!(twai.err_code, (3 << 6) | (1 << 5) | 0x08);
        assert!(twai.error_flag_dominant);
    }

    #[test]
    fn transmit_error_counter_crossing_passive_threshold_uses_active_flag() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_err = 120;
        twai.tx_pending = true;
        twai.tx_active = true;

        twai.enter_tx_error(ErrorKind::Ack, 0x0c);

        assert_eq!(twai.tx_err, 128);
        assert!(twai.error_passive());
        assert_ne!(twai.int_raw & INT_EPI, 0);
        assert!(twai.error_flag_dominant);
        twai.bit_end();
        assert!(!twai.tx_level, "the threshold-crossing error flag is dominant");
    }

    #[test]
    fn passive_ack_error_without_dominant_flag_does_not_increase_tec() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_err = 128;
        for _ in 0..40 {
            twai.enter_tx_error(ErrorKind::Ack, 0x0c);
            assert!(!twai.error_flag_dominant);
            for _ in 0..6 { twai.sample_rx(true); }
            assert_eq!(twai.tx_err, 128);
            assert!(!twai.bus_off);
        }
    }

    #[test]
    fn dominant_bit_during_passive_ack_error_flag_increases_tec_once() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_err = 128;
        twai.enter_tx_error(ErrorKind::Ack, 0x0c);
        for _ in 0..6 { twai.sample_rx(false); }
        assert_eq!(twai.tx_err, 136);
        assert!(!twai.passive_ack_penalty_pending);
    }

    #[test]
    fn single_shot_failure_releases_buffer_without_success_status() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        write_standard_tx(&mut twai, 0x123, &[1, 2]);
        twai.write(0x04, CMD_TR | CMD_AT);
        twai.on_rx_level(true);
        twai.enter_tx_error(ErrorKind::Ack, 0x0c);
        assert_eq!(twai.status() & 0x0c, 0x04);
        assert_ne!(twai.int_raw & INT_TI, 0);
        assert!(!twai.tx_waiting);
    }

    #[test]
    fn single_shot_arbitration_loss_does_not_retry() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        write_standard_tx(&mut twai, 0x123, &[1, 2]);
        twai.write(0x04, CMD_TR | CMD_AT);
        twai.on_rx_level(true);
        twai.lose_arbitration();
        assert_eq!(twai.status() & 0x0c, 0x04);
        assert_ne!(twai.int_raw & (INT_TI | INT_ALI), 0);
        assert!(!twai.tx_waiting);
        assert_eq!(twai.tx_err, 0);
    }

    #[test]
    fn transmit_error_counter_enters_bus_off_at_256() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        twai.tx_err = 248;
        twai.tx_pending = true;
        twai.tx_active = true;

        twai.rx_err = 5;
        twai.enter_tx_error(ErrorKind::Bit, 0x00);

        assert!(twai.bus_off);
        assert!(twai.in_reset());
        assert!(!twai.tx_enabled);
        // TRM 31.5.7.3: REC 0, TEC 127, TWAI_BUS_OFF_ST set (an Error Warning Interrupt).
        assert_eq!((twai.tx_err, twai.rx_err), (127, 0));
        assert_eq!(twai.status() & (STATUS_ES | STATUS_BS), STATUS_ES | STATUS_BS);
        assert_ne!(twai.int_raw & INT_EI, 0);
        assert_ne!(twai.int_raw & INT_EPI, 0);
    }

    #[test]
    fn bus_off_recovery_requires_128_sequences_of_11_recessive_bits() {
        let mut twai = Twai::new();
        twai.bus_off = true;
        twai.tx_err = 127;
        twai.write_mode(0);
        assert!(twai.recovering);

        // TEC counts the sequences down; below the warning limit of 96 TWAI_ERR_ST clears while
        // TWAI_BUS_OFF_ST stays (the driver's "recovery in progress").
        for sequence in 1..=127 {
            twai.int_raw = 0;
            for _ in 0..11 { twai.sample_recovery(true); }
            assert_eq!(twai.tx_err, 127 - sequence);
            assert_eq!(twai.int_raw & INT_EI != 0, sequence == 32, "sequence {sequence}");
        }
        assert!(twai.bus_off);
        twai.sample_recovery(false);
        twai.int_raw = 0;
        for _ in 0..11 { twai.sample_recovery(true); }

        assert!(!twai.bus_off);
        assert!(!twai.recovering);
        assert_eq!(twai.tx_err, 0);
        assert_eq!(twai.rx_err, 0);
        assert_eq!(twai.int_raw & (INT_EI | INT_EPI), INT_EI, "TWAI_BUS_OFF_ST cleared");
    }

    #[test]
    fn arbitration_loss_is_not_a_transmit_error() {
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_AFM);
        write_standard_tx(&mut twai, 0x456, &[1, 2, 3, 4]);
        twai.write(0x04, CMD_TR);
        twai.on_rx_level(true);
        twai.tx_bits = vec![false, true, true, true, true, true, true, true];
        twai.tx_index = 1;
        twai.tx_arbitration_end = 3;
        twai.rx_active = false;
        twai.sample_tx(false);
        assert!(!twai.tx_active);
        assert!(twai.tx_pending);
        assert!(twai.tx_waiting);
        assert_eq!(twai.tx_err, 0);
        assert_ne!(twai.int_raw & INT_ALI, 0);
        assert_eq!(twai.arb_lost, 1);
    }

    #[test]
    fn acceptance_filter_compares_standard_identifier_and_data_prefix() {
        let mut twai = Twai::new();
        twai.write(0x00, MODE_RM | MODE_AFM); // single filter mode
        twai.write(0x40, 0x24);
        twai.write(0x44, 0x60);
        twai.write(0x48, 0x11);
        twai.write(0x4c, 0x22);
        twai.write(0x50, 0x00);
        twai.write(0x54, 0x00);
        twai.write(0x58, 0xff);
        twai.write(0x5c, 0xff);
        let frame = CanFrame::Data { id: CanId::Standard(0x123), data: vec![0x11, 0x22] };
        assert!(twai.accepts(&frame));
        let rejected = CanFrame::Data { id: CanId::Standard(0x124), data: vec![0x11, 0x22] };
        assert!(!twai.accepts(&rejected));
    }

    fn write_codes(twai: &mut Twai, code: [u32; 4], mask: [u32; 4]) {
        for k in 0..4 {
            twai.write(0x40 + 4 * k as u32, code[k]);
            twai.write(0x50 + 4 * k as u32, mask[k]);
        }
    }

    #[test]
    fn self_test_sends_and_receives_an_extended_data_frame() {
        // TRM Tables 31.5-3, 31.5-7 to 31.5-10: FF, then ID.28-21, ID.20-13, ID.12-5, ID.4-0 << 3,
        // then the data bytes.
        let mut twai = Twai::new();
        configure_500k(&mut twai, MODE_STM | MODE_AFM);
        let id = 0x1abc_de12u32;
        twai.write(0x40, 0x88);
        for (k, byte) in (id << 3).to_be_bytes().iter().enumerate() {
            twai.write(0x44 + 4 * k as u32, *byte as u32);
        }
        for k in 0..8 {
            twai.write(0x54 + 4 * k, k + 1);
        }
        assert_eq!(twai.tx_frame(), Some(CanFrame::Data { id: CanId::Extended(id), data: vec![1, 2, 3, 4, 5, 6, 7, 8] }));
        twai.write(0x04, CMD_SRR);
        twai.on_rx_level(true);
        advance(&mut twai, |t| t.tx_bits.get(t.tx_index).copied().unwrap_or(true), 1000);

        assert!(!twai.tx_pending);
        assert!(twai.tx_complete);
        assert!(twai.rx_full);
        assert_eq!(twai.rx[0], 0x88 | 0x10);
        assert_eq!(&twai.rx[1..5], &(id << 3).to_be_bytes());
        assert_eq!(&twai.rx[5..13], &[1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn receive_buffer_carries_rtr_beside_the_identifier() {
        // SJA1000 data sheet Tables 36 and 41: RTR in bit 4 of a base frame's identifier 2, in
        // bit 2 of an extended frame's identifier 4.
        let extended = CanFrame::Remote { id: CanId::Extended(0x0abc_de21), dlc: 2 };
        assert_eq!(&Twai::frame_buffer(&extended, false)[..5], &[0xc2, 0x55, 0xe6, 0xf1, 0x0c]);
        let base = CanFrame::Remote { id: CanId::Standard(0x456), dlc: 4 };
        assert_eq!(&Twai::frame_buffer(&base, false)[..3], &[0x44, 0x8a, 0xd0]);
    }

    #[test]
    fn single_filter_compares_an_extended_identifier_and_rtr() {
        let mut twai = Twai::new();
        twai.write(0x00, MODE_RM | MODE_AFM);
        let code = (0x1abc_de12u32 << 3).to_be_bytes().map(u32::from);
        write_codes(&mut twai, code, [0, 0, 0, 0x03]);
        let data = |id: u32| CanFrame::Data { id: CanId::Extended(id), data: vec![1] };
        assert!(twai.accepts(&data(0x1abc_de12)));
        assert!(!twai.accepts(&data(0x1abc_de13)));
        assert!(!twai.accepts(&CanFrame::Remote { id: CanId::Extended(0x1abc_de12), dlc: 1 }));
    }

    #[test]
    fn single_filter_skips_the_data_bytes_a_base_frame_lacks() {
        // SJA1000 data sheet 6.4.15.1: accepted also without data bytes (RTR) or with one only.
        let mut twai = Twai::new();
        twai.write(0x00, MODE_RM | MODE_AFM);
        write_codes(&mut twai, [0x24, 0x60, 0x11, 0x22], [0, 0x0f, 0, 0]);
        let data = |bytes: Vec<u8>| CanFrame::Data { id: CanId::Standard(0x123), data: bytes };
        assert!(twai.accepts(&data(vec![0x11, 0x22, 0x33])));
        assert!(twai.accepts(&data(vec![0x11])));
        assert!(twai.accepts(&data(vec![])));
        assert!(!twai.accepts(&data(vec![0x12])));
        assert!(!twai.accepts(&CanFrame::Remote { id: CanId::Standard(0x123), dlc: 0 }));
    }

    #[test]
    fn dual_filters_accept_on_either_filter() {
        // SJA1000 data sheet 6.4.15.2, Figures 11 and 12. Filter 1: ID 0x123, RTR 0, data byte 1
        // 0xa5 (high nibble in ACR1, low nibble in ACR3); filter 2: ID 0x456, RTR 1.
        let mut twai = Twai::new();
        twai.write(0x00, MODE_RM);
        write_codes(&mut twai, [0x24, 0x6a, 0x8a, 0xd5], [0; 4]);
        let data = |id: u16, bytes: Vec<u8>| CanFrame::Data { id: CanId::Standard(id), data: bytes };
        assert!(twai.accepts(&data(0x123, vec![0xa5, 0x00])));
        assert!(!twai.accepts(&data(0x123, vec![0xa4])));
        assert!(twai.accepts(&data(0x123, vec![])), "no data byte: the part up to RTR decides");
        assert!(twai.accepts(&CanFrame::Remote { id: CanId::Standard(0x456), dlc: 3 }));
        assert!(!twai.accepts(&data(0x456, vec![0xa5])));
        // An extended frame: either filter's two bytes against ID.28 to ID.13.
        let extended = |id: u32| CanFrame::Data { id: CanId::Extended(id), data: vec![] };
        assert!(twai.accepts(&extended(0x246a << 13 | 0x1fff)));
        assert!(twai.accepts(&extended(0x8ad5 << 13)));
        assert!(!twai.accepts(&extended(0x246b << 13)));
    }
}
