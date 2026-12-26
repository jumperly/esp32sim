//! Jumperly patch J66: a computer with a terminal open on the serial port of the device
//! (CDC ACM), for a host that runs the machine in slices and has nothing to wait inside:
//! `UsbHost` lets the machine run between its own requests, the browser cannot be called like that.
//! `CdcHost::poll` looks at the cable between two slices, takes what the last request brought and
//! submits the next one.
//!
//! What goes over the cable is what `UsbHost::enumerate` sends, with the same waits (`HostTiming`),
//! less the strings and the second read of the device descriptor. Then a terminal opens the port as
//! the ACM driver of Linux does (v6.12 drivers/usb/class/cdc-acm.c, acm_port_activate and
//! acm_port_dtr_rts): the line coding, 115200 8N1, and DTR and RTS risen in one request. (The two
//! moved one after the other are the pattern esptool restarts a chip into its loader with, and
//! TinyUSB firmware listens for it.) A device whose port nobody has opened writes to its own buffer.
//!
//! The cable carries one request at a time. The IN endpoint is read all the while, whatever it has
//! brought taken out at every look; for typed bytes the read is given up and one packet goes out. A
//! packet is taken whole or not at all, so one the device had no room for by the next look comes
//! back and is offered again a frame later: a program that reads nothing goes on being read.
#[cfg(test)]
mod tests;

use super::{req, setup_packet, ConfigInfo, HostTiming};
use esp_periph::usb_otg::{Completion, Outcome, Request, UsbLink};
use std::collections::VecDeque;

/// Interface classes and requests of the CDC (CDC 1.2 tables 2 and 6, PSTN 1.2 tables 13 and 18).
const CLASS_COMM: u8 = 0x02;
const SUBCLASS_ACM: u8 = 0x02;
const CLASS_DATA: u8 = 0x0a;
const SET_LINE_CODING: u8 = 0x20;
const SET_CONTROL_LINE_STATE: u8 = 0x22;
const DTR_RTS: u16 = 3;
/// 115200 baud, one stop bit, no parity, 8 data bits.
const LINE_CODING: [u8; 7] = [0x00, 0xc2, 0x01, 0x00, 0, 0, 8];
/// One read of the stream: more than a frame brings, and what came is taken out before it ends.
const READ: usize = 16 * 1024;
/// How long a packet the device did not take waits before it is offered again: a full-speed frame.
const RETRY_NS: u64 = 1_000_000;

/// The serial port of the device: its control interface and the bulk endpoints of the other one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Acm { interface: u8, ep_in: (u8, u16), ep_out: (u8, u16) }

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Step {
    #[default]
    Power,
    /// nothing pulls D+ up yet
    Connect,
    Reset,
    /// the first read of the device descriptor, for bMaxPacketSize0
    PacketSize,
    Address,
    ConfigHead,
    Config,
    Configure,
    LineCoding,
    ControlLines,
    Open,
    /// a device without a serial port, or one that answered with a STALL or nonsense
    Alone,
}

#[derive(Debug, Default)]
pub struct CdcHost {
    timing: HostTiming,
    step: Step,
    /// when the pull-up of this device appeared, which tells it from the next one
    since: u64,
    /// nothing is asked before this time
    after: u64,
    mps0: u16,
    config_len: u16,
    config_value: u8,
    acm: Option<Acm>,
    /// typed, not taken by the device
    input: VecDeque<u8>,
    /// the packet on its way to the device
    packet: Vec<u8>,
    /// a packet the device had no room for is offered again at this time
    retry: u64,
}

impl CdcHost {
    /// Bytes typed at the terminal. Before the port is open they wait for it.
    pub fn send(&mut self, data: &[u8]) { self.input.extend(data); }

    /// The terminal has the port open.
    pub fn is_open(&self) -> bool { self.step == Step::Open }

    /// Between two slices of the machine: what the device has written since the last call.
    pub fn poll(&mut self, link: &mut UsbLink) -> Vec<u8> {
        let mut read = link.take_received();
        let (now, port) = (link.now_ns(), link.port());
        if !matches!(self.step, Step::Power | Step::Connect) && (!port.connected || port.change_ns != self.since) {
            // Pulled out, or the chip has started over: what was typed to the old program goes with it.
            link.cancel();
            link.take_completion();
            (self.step, self.acm) = (Step::Connect, None);
            self.input.clear();
            self.packet.clear();
        }
        if let Some(c) = link.take_completion() { self.finished(now, c, &mut read); }
        if self.step == Step::Connect && port.connected {
            self.since = port.change_ns;
            self.after = port.change_ns + self.timing.debounce_ns;
            self.step = Step::Reset;
        }
        if self.step == Step::Open && link.busy() { self.take_turns(now, link); }
        if link.busy() || now < self.after { return read; }
        if let Some(r) = self.next(now, link) {
            // The link is idle and its last completion taken: it refuses nothing.
            let sent = link.submit(r);
            debug_assert!(sent.is_ok(), "{sent:?}");
        }
        read
    }

    /// The request of this step.
    fn next(&mut self, now: u64, link: &mut UsbLink) -> Option<Request> {
        let control = |mps0: u16, setup: [u8; 8], data: Vec<u8>| Some(Request::Control { setup, data, mps: mps0 });
        let get = |kind: u8, len: u16| setup_packet(0x80, req::GET_DESCRIPTOR, u16::from(kind) << 8, 0, len);
        match self.step {
            Step::Power => Some(Request::Attach),
            Step::Connect | Step::Alone => None,
            Step::Reset => Some(Request::Reset),
            Step::PacketSize => control(64, get(req::DEVICE, 64), Vec::new()),
            Step::Address => control(self.mps0, setup_packet(0x00, req::SET_ADDRESS, 1, 0, 0), Vec::new()),
            Step::ConfigHead => control(self.mps0, get(req::CONFIGURATION, 9), Vec::new()),
            Step::Config => control(self.mps0, get(req::CONFIGURATION, self.config_len), Vec::new()),
            Step::Configure => control(self.mps0, setup_packet(0x00, req::SET_CONFIGURATION, u16::from(self.config_value), 0, 0), Vec::new()),
            Step::LineCoding => control(self.mps0, setup_packet(0x21, SET_LINE_CODING, 0, u16::from(self.acm?.interface), 7), LINE_CODING.to_vec()),
            Step::ControlLines => {
                // configuring put the toggles of every endpoint back to DATA0 (USB 2.0 §9.1.1.5)
                link.reset_toggles();
                control(self.mps0, setup_packet(0x21, SET_CONTROL_LINE_STATE, DTR_RTS, u16::from(self.acm?.interface), 0), Vec::new())
            }
            Step::Open => {
                let Acm { ep_in, ep_out, .. } = self.acm?;
                if self.input.is_empty() || now < self.retry { return Some(Request::BulkIn { ep: ep_in.0, len: READ, mps: ep_in.1 }); }
                let n = self.input.len().min(ep_out.1 as usize);
                self.packet = self.input.drain(..n).collect();
                Some(Request::BulkOut { ep: ep_out.0, data: self.packet.clone(), mps: ep_out.1, zlp: false })
            }
        }
    }

    /// The port is open and a request has not ended: the other direction gets its turn.
    fn take_turns(&mut self, now: u64, link: &mut UsbLink) {
        if self.packet.is_empty() {
            if self.input.is_empty() || now < self.retry { return; }
        } else {
            for b in self.packet.drain(..).rev() { self.input.push_front(b); }
            self.retry = now + RETRY_NS;
        }
        link.cancel();
        link.take_completion();
    }

    fn finished(&mut self, now: u64, c: Completion, read: &mut Vec<u8>) {
        let data = match c.outcome {
            Outcome::Done(d) => d,
            // The port is looked at first, so this is a device that went and came back in one slice.
            Outcome::Disconnected | Outcome::NotRunning | Outcome::Cancelled => { self.step = Step::Connect; return; }
            // Old firmware refuses the line coding, which has nothing to say over USB.
            Outcome::Stall(_) if matches!(self.step, Step::LineCoding) => Vec::new(),
            Outcome::Stall(_) | Outcome::Babble(_) => { self.step = Step::Alone; return; }
        };
        self.step = match self.step {
            Step::Power => Step::Connect,
            Step::Reset => { self.after = now + self.timing.reset_recovery_ns; Step::PacketSize }
            Step::PacketSize => match data.get(7) {
                Some(&mps) if data[1] == req::DEVICE && matches!(mps, 8 | 16 | 32 | 64) => { self.mps0 = u16::from(mps); Step::Address }
                _ => Step::Alone,
            },
            Step::Address => { self.after = now + self.timing.set_address_ns; Step::ConfigHead }
            Step::ConfigHead if data.len() == 9 => { self.config_len = u16::from_le_bytes([data[2], data[3]]); Step::Config }
            Step::Config => match ConfigInfo::parse(&data) {
                Ok(c) => { (self.config_value, self.acm) = (c.value, serial_port(&c)); Step::Configure }
                Err(_) => Step::Alone,
            },
            Step::Configure if self.acm.is_some() => Step::LineCoding,
            Step::LineCoding => Step::ControlLines,
            Step::ControlLines => { self.retry = 0; Step::Open }
            Step::Open => {
                // a packet that was taken, or the end of a read
                self.packet.clear();
                read.extend(data);
                Step::Open
            }
            _ => Step::Alone,
        };
    }
}

/// The first serial port of a configuration: a control interface of the abstract control model and
/// the data interface after it.
fn serial_port(c: &ConfigInfo) -> Option<Acm> {
    let at = c.interfaces.iter().position(|i| i.class == CLASS_COMM && i.subclass == SUBCLASS_ACM)?;
    let data = c.interfaces[at + 1..].iter().find(|i| i.class == CLASS_DATA && i.endpoints.len() >= 2)?;
    let bulk = |out: bool| data.endpoints.iter().find(|e| e.attributes & 3 == 2 && (e.address & 0x80 == 0) == out && e.mps > 0).map(|e| (e.address & 15, e.mps));
    Some(Acm { interface: c.interfaces[at].number, ep_in: bulk(false)?, ep_out: bulk(true)? })
}
