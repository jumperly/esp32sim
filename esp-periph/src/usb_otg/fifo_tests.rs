//! Jumperly patch J67: the core in slave mode, whose driver moves the payload through the data FIFOs
//! itself. `Driver` is TinyUSB's dcd_dwc2 with CFG_TUD_DWC2_DMA_ENABLE 0, its default on the
//! ESP32-S3, written out by hand from the revision MicroPython 1.29.0 pins (micropython/
//! tinyusb-espressif e4c0ec3c, src/portable/synopsys/dwc2/dcd_dwc2.c): dcd_init,
//! handle_bus_reset, edpt_schedule_packets, handle_rxflvl_irq, handle_epout_slave,
//! handle_epin_slave and dcd_int_handler.
use super::*;
use emu_core::Fault;
use std::collections::VecDeque;

const HZ: u64 = 240_000_000;
const RXFLVL: u32 = 1 << 4;
const TXFELVL: u32 = 1 << 7;
const OUT: usize = 0;
const IN: usize = 1;

/// The payload goes through the FIFOs: the core reaches no memory in this mode.
struct NoDma;
impl DmaMemory for NoDma {
    fn read(&mut self, addr: u32, _: &mut [u8]) -> Result<(), Fault> { panic!("a DMA read at {addr:#x}") }
    fn write(&mut self, addr: u32, _: &[u8]) -> Result<(), Fault> { panic!("a DMA write at {addr:#x}") }
}

fn in_reg(n: usize, r: u32) -> u32 { reg::DIEP0 + reg::EP_STRIDE * n as u32 + r }
fn out_reg(n: usize, r: u32) -> u32 { reg::DOEP0 + reg::EP_STRIDE * n as u32 + r }
fn fifo(n: usize) -> u32 { 0x1000 * (n as u32 + 1) }

#[derive(Clone, Default)]
struct Xfer { buf: Vec<u8>, at: usize, total: u32, mps: u32 }

#[derive(Clone, PartialEq, Eq, Debug)]
enum Event { BusReset, Setup([u8; 8]), Sent { ep: usize }, Received { ep: usize, data: Vec<u8> } }

struct Driver { d: Dwc2, xfer: [[Xfer; 2]; 7], ep0_pending: [u32; 2], setup: [u8; 8], top: u32, events: VecDeque<Event> }

impl Driver {
    fn new() -> Self {
        let mut d = Dwc2::new(Dwc2Config::esp32s3_fs(HZ));
        d.attach(0, UsbLink::new(UsbTiming::default(), HZ, 0));
        Driver { d, xfer: Default::default(), ep0_pending: [0; 2], setup: [0; 8], top: 0, events: VecDeque::new() }
    }
    fn link(&mut self) -> &mut UsbLink { self.d.link.as_mut().unwrap() }
    fn rd(&mut self, off: u32) -> u32 { Device::read(&mut self.d, off) }
    fn wr(&mut self, off: u32, v: u32) { Device::write(&mut self.d, off, v); }
    fn set(&mut self, off: u32, bits: u32) { let v = self.rd(off); self.wr(off, v | bits); }
    fn clear(&mut self, off: u32, bits: u32) { let v = self.rd(off); self.wr(off, v & !bits); }

    /// dcd_init with dwc2_core_init: full speed, no DMA, RXFLVL unmasked, the TX FIFO empty level
    /// at "completely empty", then connect.
    fn init(&mut self) {
        self.set(reg::GUSBCFG, gusbcfg::PHYSEL);
        self.set(reg::GRSTCTL, grstctl::CSRST);
        self.wr(reg::GINTMSK, 0);
        self.set(reg::GINTMSK, RXFLVL);
        self.wr(reg::DCFG, 3 | 1 << 2);
        self.set(reg::GUSBCFG, gusbcfg::FDMOD);
        self.set(reg::GINTMSK, gint::OTGINT | gint::USBSUSP | gint::USBRST | gint::ENUMDNE | gint::WKUINT);
        self.set(reg::GAHBCFG, TXFELVL | GAHBCFG_GINT);
        self.clear(reg::DCTL, dctl::SDIS);
    }

    /// dfifo_device_init and dfifo_alloc for EP0 IN: 64-byte packets, 16 words.
    fn fifo_init(&mut self) {
        self.wr(reg::GRXFSIZ, 13 + 1 + 2 * (64 / 4 + 1) + 2 * 7);
        self.top = 256;
        self.wr(reg::GDFIFOCFG, self.top << 16 | self.top);
        self.top -= 16;
        self.wr(reg::GNPTXFSIZ, 16 << 16 | self.top);
    }

    fn bus_reset(&mut self) {
        self.xfer = Default::default();
        for n in 0..7 { self.set(out_reg(n, reg::EPCTL), epctl::SNAK); }
        for n in 0..5 { if self.rd(in_reg(n, reg::EPCTL)) & epctl::EPENA != 0 { self.set(in_reg(n, reg::EPCTL), epctl::SNAK | epctl::EPDIS); } }
        self.wr(reg::DAINTMSK, 1 | 1 << 16);
        self.wr(reg::DOEPMSK, epint::SETUP | epint::XFRC);
        self.wr(reg::DIEPMSK, 1 << 3 | epint::XFRC);
        self.wr(reg::GRSTCTL, grstctl::TXFFLSH | 0x10 << 6);
        self.wr(reg::GRSTCTL, grstctl::RXFFLSH);
        self.fifo_init();
        self.clear(in_reg(0, reg::EPCTL), 3);
        self.xfer[0][OUT].mps = 64;
        self.xfer[0][IN].mps = 64;
        self.set(out_reg(0, reg::EPTSIZ), 3 << STUPCNT_SHIFT);
        self.set(reg::GINTMSK, gint::OEPINT | gint::IEPINT);
    }

    /// dcd_edpt_open: the TX FIFO of an IN endpoint holds one packet, as TXFELVL is set.
    fn open(&mut self, ep: usize, dir: usize, mps: u32, kind: u32) {
        self.xfer[ep][dir].mps = mps;
        let ctl = mps | epctl::USBAEP | kind << 18 | epctl::SD0PID;
        if dir == IN {
            let words = mps.div_ceil(4);
            self.top -= words;
            self.wr(reg::DIEPTXF1 + 4 * (ep as u32 - 1), words << 16 | self.top);
            self.wr(in_reg(ep, reg::EPCTL), ctl | (ep as u32) << 22);
            self.set(reg::DAINTMSK, 1 << ep);
        } else {
            self.wr(out_reg(ep, reg::EPCTL), ctl);
            self.set(reg::DAINTMSK, 1 << (16 + ep));
        }
    }

    /// dcd_edpt_xfer
    fn start(&mut self, ep: usize, dir: usize, data: &[u8], total: u32) {
        let mps = self.xfer[ep][dir].mps;
        self.xfer[ep][dir] = Xfer { buf: data.to_vec(), at: 0, total, mps };
        if ep == 0 { self.ep0_pending[dir] = total; }
        self.schedule(ep, dir);
    }
    fn send(&mut self, ep: usize, data: &[u8]) { self.start(ep, IN, data, data.len() as u32); }
    fn receive(&mut self, ep: usize, len: u32) { self.start(ep, OUT, &[], len); }

    /// edpt_schedule_packets
    fn schedule(&mut self, ep: usize, dir: usize) {
        let (total, mps) = (self.xfer[ep][dir].total, self.xfer[ep][dir].mps);
        let (bytes, packets) = if ep == 0 {
            let n = self.ep0_pending[dir].min(mps);
            self.ep0_pending[dir] -= n;
            (n, 1)
        } else { (total, total.div_ceil(mps).max(1)) };
        let r = if dir == IN { in_reg } else { out_reg };
        self.wr(r(ep, reg::EPTSIZ), packets << PKTCNT_SHIFT | bytes);
        self.set(r(ep, reg::EPCTL), epctl::CNAK | epctl::EPENA);
        if dir == IN && bytes != 0 { self.set(reg::DIEPEMPMSK, 1 << ep); }
    }

    /// handle_rxflvl_irq
    fn rxflvl(&mut self) {
        let sts = self.rd(reg::GRXSTSP);
        let (ep, bytes, kind) = ((sts & 15) as usize, sts >> 4 & 0x7ff, sts >> 17 & 15);
        match kind {
            1 | 3 => {}
            6 => { let (a, b) = (self.rd(fifo(0)), self.rd(fifo(0))); self.setup = [a.to_le_bytes(), b.to_le_bytes()].concat().try_into().unwrap(); }
            4 => self.set(out_reg(ep, reg::EPTSIZ), 3 << STUPCNT_SHIFT),
            2 => {
                let mut data = Vec::new();
                for _ in 0..bytes.div_ceil(4) { data.extend(self.rd(fifo(0)).to_le_bytes()); }
                data.truncate(bytes as usize);
                self.xfer[ep][OUT].buf.extend(data);
                if bytes < self.xfer[ep][OUT].mps {
                    let left = self.rd(out_reg(ep, reg::EPTSIZ)) & 0xffff;
                    self.xfer[ep][OUT].total -= left;
                    if ep == 0 { self.xfer[ep][OUT].total -= std::mem::take(&mut self.ep0_pending[OUT]); }
                }
            }
            _ => panic!("PKTSTS {kind} of {sts:#x}"),
        }
    }

    fn out_irq(&mut self, ep: usize, int: u32) {
        if int & epint::SETUP != 0 { self.events.push_back(Event::Setup(self.setup)); return; }
        if int & epint::XFRC == 0 { return; }
        if ep == 0 && self.ep0_pending[OUT] != 0 { self.schedule(ep, OUT); return; }
        let x = &self.xfer[ep][OUT];
        assert_eq!(x.buf.len() as u32, x.total, "OUT{ep}: XferSize agrees with what the FIFO gave");
        self.events.push_back(Event::Received { ep, data: x.buf.clone() });
    }

    fn in_irq(&mut self, ep: usize, int: u32) {
        if int & epint::XFRC != 0 {
            if ep == 0 && self.ep0_pending[IN] != 0 { self.schedule(ep, IN); } else { self.events.push_back(Event::Sent { ep }); }
        }
        if int & epint::TXFE != 0 && self.rd(reg::DIEPEMPMSK) & 1 << ep != 0 {
            let (packets, mps) = (self.rd(in_reg(ep, reg::EPTSIZ)) >> PKTCNT_SHIFT & 0x3ff, self.xfer[ep][IN].mps);
            for _ in 0..packets {
                let bytes = (self.rd(in_reg(ep, reg::EPTSIZ)) & 0xffff).min(mps);
                if bytes > (self.rd(in_reg(ep, reg::DTXFSTS)) & 0xffff) << 2 { break; }
                let at = self.xfer[ep][IN].at;
                let data = self.xfer[ep][IN].buf[at..at + bytes as usize].to_vec();
                self.xfer[ep][IN].at += bytes as usize;
                for word in data.chunks(4) { let mut w = [0u8; 4]; w[..word.len()].copy_from_slice(word); self.wr(fifo(ep), u32::from_le_bytes(w)); }
            }
            if self.rd(in_reg(ep, reg::EPTSIZ)) & 0xffff == 0 { self.clear(reg::DIEPEMPMSK, 1 << ep); }
        }
    }

    /// dcd_int_handler
    fn isr(&mut self) {
        let sts = self.rd(reg::GINTSTS) & self.rd(reg::GINTMSK);
        if sts & gint::USBRST != 0 { self.wr(reg::GINTSTS, gint::USBRST); self.bus_reset(); }
        if sts & gint::ENUMDNE != 0 { self.wr(reg::GINTSTS, gint::ENUMDNE); self.events.push_back(Event::BusReset); }
        if sts & gint::USBSUSP != 0 { self.wr(reg::GINTSTS, gint::USBSUSP); }
        if sts & gint::WKUINT != 0 { self.wr(reg::GINTSTS, gint::WKUINT); }
        if sts & gint::OTGINT != 0 { let g = self.rd(reg::GOTGINT); self.wr(reg::GOTGINT, g); }
        if sts & RXFLVL != 0 {
            self.clear(reg::GINTMSK, RXFLVL);
            loop { self.rxflvl(); if self.rd(reg::GINTSTS) & RXFLVL == 0 { break; } }
            self.set(reg::GINTMSK, RXFLVL);
        }
        for (bit, dir) in [(gint::OEPINT, OUT), (gint::IEPINT, IN)] {
            if sts & bit == 0 { continue; }
            for ep in 0..7 {
                if self.rd(reg::DAINT) & 1 << (ep + if dir == OUT { 16 } else { 0 }) == 0 { continue; }
                let r = if dir == IN { in_reg } else { out_reg };
                let int = self.rd(r(ep, reg::EPINT));
                self.wr(r(ep, reg::EPINT), int);
                if dir == IN { self.in_irq(ep, int); } else { self.out_irq(ep, int); }
            }
        }
    }

    /// Time runs to every deadline, the interrupt handler whenever the core asks for it.
    fn advance_us(&mut self, us: u64) {
        let mut ticks = us * (HZ / 1_000_000);
        while ticks > 0 {
            let step = Device::next_deadline(&self.d).unwrap_or(u64::MAX).clamp(1, ticks);
            Device::tick(&mut self.d, step);
            ticks -= step;
            if self.d.pending() { self.d.run(&mut NoDma); }
            self.serve();
        }
    }
    fn serve(&mut self) {
        let mut entered = 0;
        while self.d.irq() { self.isr(); entered += 1; assert!(entered < 20, "the interrupt never falls: GINTSTS {:#x}", self.d.gintsts_now()); }
    }
    fn event(&mut self, limit_us: u64) -> Option<Event> {
        for _ in 0..=limit_us { if let Some(e) = self.events.pop_front() { return Some(e); } self.advance_us(1); }
        None
    }
    fn complete(&mut self, limit_us: u64) -> Completion {
        for _ in 0..=limit_us { if let Some(c) = self.link().take_completion() { return c; } self.advance_us(1); }
        panic!("the host waits: GINTSTS {:#x}, the driver has {:?}", self.d.gintsts_now(), self.events);
    }
    fn submit(&mut self, r: Request) { self.link().submit(r).unwrap(); }
    fn enumerate(&mut self) {
        self.init();
        self.submit(Request::Attach);
        self.complete(10);
        self.submit(Request::Reset);
        assert_eq!(self.complete(60_000).outcome, Outcome::Done(vec![Speed::Full as u8]));
        assert_eq!(self.event(10), Some(Event::BusReset));
    }
}

fn get_descriptor(kind: u8, len: u16) -> [u8; 8] { let l = len.to_le_bytes(); [0x80, 6, 0, kind, 0, 0, l[0], l[1]] }
fn bytes(n: usize) -> Vec<u8> { (0..n).map(|i| (i * 7 + 3) as u8).collect() }

#[test]
fn a_control_read_passes_through_the_fifos() {
    let mut b = Driver::new();
    b.enumerate();
    // one short packet, then 130 bytes as three through a FIFO of one packet
    for len in [18, 130, 64] {
        let reply = bytes(len);
        b.submit(Request::Control { setup: get_descriptor(1, len as u16), data: vec![], mps: 64 });
        assert_eq!(b.event(2_000), Some(Event::Setup(get_descriptor(1, len as u16))), "the SETUP out of the receive FIFO");
        b.send(0, &reply);
        assert_eq!(b.event(5_000), Some(Event::Sent { ep: 0 }), "{len} bytes");
        b.receive(0, 0);
        assert_eq!(b.complete(5_000).outcome, Outcome::Done(reply), "{len} bytes");
        assert_eq!(b.event(10), Some(Event::Received { ep: 0, data: vec![] }), "the status stage");
    }
    assert_eq!(b.d.stats.fifo_errors, 0);
}

#[test]
fn a_control_write_and_a_request_without_data() {
    let mut b = Driver::new();
    b.enumerate();
    for len in [7usize, 64, 70, 0] {
        let (data, l) = (bytes(len), (len as u16).to_le_bytes());
        let setup = [0x21, 0x20, 0, 0, 0, 0, l[0], l[1]];
        b.submit(Request::Control { setup, data: data.clone(), mps: 64 });
        assert_eq!(b.event(2_000), Some(Event::Setup(setup)));
        if len > 0 {
            b.receive(0, len as u32);
            assert_eq!(b.event(5_000), Some(Event::Received { ep: 0, data }), "{len} bytes");
        }
        b.send(0, &[]);
        assert_eq!(b.complete(5_000).outcome, Outcome::Done(vec![]), "the status stage after {len} bytes");
        assert_eq!(b.event(10), Some(Event::Sent { ep: 0 }));
    }
    assert_eq!((b.link().stats.toggle_errors, b.d.stats.fifo_errors), (0, 0));
}

#[test]
fn bulk_both_ways_with_every_remainder_of_a_word() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(2, OUT, 64, 2);
    b.open(2, IN, 64, 2);
    for len in [1usize, 2, 3, 4, 63, 64, 65, 200, 256] {
        let data = bytes(len);
        b.receive(2, 512.min(len.next_multiple_of(64) as u32 + 64));
        b.submit(Request::BulkOut { ep: 2, data: data.clone(), mps: 64, zlp: true });
        assert_eq!(b.complete(5_000).outcome, Outcome::Done(vec![]), "OUT, {len} bytes");
        assert_eq!(b.event(10), Some(Event::Received { ep: 2, data: data.clone() }), "OUT, {len} bytes");
        // 256 bytes: four packets of one transfer through a FIFO that holds one
        b.send(2, &data);
        b.submit(Request::BulkIn { ep: 2, len, mps: 64 });
        assert_eq!(b.complete(10_000).outcome, Outcome::Done(data), "IN, {len} bytes");
        assert_eq!(b.event(10), Some(Event::Sent { ep: 2 }), "IN, {len} bytes");
    }
    b.send(2, &[]);
    b.submit(Request::BulkIn { ep: 2, len: 64, mps: 64 });
    assert_eq!(b.complete(5_000).outcome, Outcome::Done(vec![]), "a zero-length packet needs nothing in the FIFO");
    assert_eq!(b.d.stats.fifo_errors, 0);
}

#[test]
fn the_status_word_peeks_and_pops() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(1, OUT, 64, 2);
    b.wr(reg::GINTMSK, 0);
    b.receive(1, 128);
    assert_eq!(UsbFunction::token_out(&mut b.d, &mut NoDma, 1, false, &[1, 2, 3, 4, 5]), Handshake::Ack);
    assert_ne!(b.rd(reg::GINTSTS) & RXFLVL, 0);
    // OUT data (2) of endpoint 1, 5 bytes, DATA0
    let sts = 2 << 17 | 5 << 4 | 1;
    assert_eq!((b.rd(reg::GRXSTSR), b.rd(reg::GRXSTSR)), (sts, sts), "GRXSTSR leaves the entry");
    assert_eq!(b.rd(out_reg(1, reg::EPTSIZ)), 1 << PKTCNT_SHIFT | 128, "PktCnt counts at the packet, XferSize as it is read");
    assert_eq!(b.rd(reg::GRXSTSP), sts);
    assert_eq!((b.rd(fifo(0)), b.rd(fifo(0))), (0x0403_0201, 5));
    assert_eq!(b.rd(out_reg(1, reg::EPTSIZ)) & 0xffff, 123);
    // the short packet ended the transfer: its entry is next, and only its pop tells the endpoint
    assert_eq!(b.rd(out_reg(1, reg::EPINT)) & epint::XFRC, 0);
    assert_ne!(b.rd(out_reg(1, reg::EPCTL)) & epctl::EPENA, 0);
    assert_eq!(b.rd(reg::GRXSTSP), 3 << 17 | 1);
    assert_ne!(b.rd(out_reg(1, reg::EPINT)) & epint::XFRC, 0);
    assert_eq!(b.rd(out_reg(1, reg::EPCTL)) & (epctl::EPENA | epctl::NAKSTS), epctl::NAKSTS);
    assert_eq!(b.rd(reg::GINTSTS) & RXFLVL, 0);
}

#[test]
fn the_last_of_three_setups_counts() {
    let mut b = Driver::new();
    b.enumerate();
    let (first, last) = (get_descriptor(1, 18), [0, 9, 1, 0, 0, 0, 0, 0]);
    assert_eq!(b.rd(out_reg(0, reg::EPTSIZ)) >> STUPCNT_SHIFT & 3, 3);
    for s in [first, first, last] { UsbFunction::setup(&mut b.d, &mut NoDma, s); }
    assert_eq!(b.rd(out_reg(0, reg::EPTSIZ)) >> STUPCNT_SHIFT & 3, 0);
    assert_eq!(b.rd(out_reg(0, reg::EPINT)) & epint::SETUP, 0, "no token has followed yet");
    assert_eq!(UsbFunction::token_in(&mut b.d, &mut NoDma, 0, 64), InReply::Nak);
    assert_eq!(b.rd(out_reg(0, reg::EPINT)) & epint::SETUP, 0, "the driver has not read them yet");
    b.serve();
    assert_eq!((b.events.pop_front(), b.events.pop_front()), (Some(Event::Setup(last)), None));
    assert_eq!(b.rd(out_reg(0, reg::EPTSIZ)) >> STUPCNT_SHIFT & 3, 3, "armed again");
}

/// Endpoint 0 OUT is not enabled between requests in this mode: the SETUP comes all the same.
#[test]
fn a_setup_needs_no_enabled_endpoint_and_clears_a_stall() {
    let mut b = Driver::new();
    b.enumerate();
    assert_eq!(b.rd(out_reg(0, reg::EPCTL)) & epctl::EPENA, 0);
    b.submit(Request::Control { setup: get_descriptor(6, 10), data: vec![], mps: 64 });
    assert_eq!(b.event(2_000), Some(Event::Setup(get_descriptor(6, 10))));
    b.set(in_reg(0, reg::EPCTL), epctl::STALL);
    assert_eq!(b.complete(2_000).outcome, Outcome::Stall(vec![]), "a request the device does not know");
    b.submit(Request::Control { setup: get_descriptor(1, 18), data: vec![], mps: 64 });
    assert_eq!(b.event(2_000), Some(Event::Setup(get_descriptor(1, 18))));
    assert_eq!(b.rd(in_reg(0, reg::EPCTL)) & epctl::STALL, 0);
    b.send(0, &bytes(18));
    assert_eq!(b.event(2_000), Some(Event::Sent { ep: 0 }));
    b.receive(0, 0);
    assert_eq!(b.complete(2_000).outcome, Outcome::Done(bytes(18)));
}

#[test]
fn a_full_receive_fifo_naks_until_it_is_read() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(1, OUT, 64, 2);
    b.wr(reg::GINTMSK, 0);
    b.receive(1, 640);
    // 62 words, 10 of them kept for SETUPs: three packets of 1 + 16 words and the end of the transfer
    let mut taken = 0;
    while UsbFunction::token_out(&mut b.d, &mut NoDma, 1, taken % 2 == 1, &[taken as u8; 64]) == Handshake::Ack { taken += 1; assert!(taken < 10); }
    assert_eq!(taken, 3);
    assert_eq!(b.rd(out_reg(1, reg::EPTSIZ)) >> PKTCNT_SHIFT, 7, "a packet the core did not take is not counted");
    UsbFunction::setup(&mut b.d, &mut NoDma, get_descriptor(1, 18));
    assert_eq!(b.rd(reg::GRXSTSP), 2 << 17 | 64 << 4 | 1);
    for _ in 0..16 { assert_eq!(b.rd(fifo(3)), 0, "any window reads the one receive FIFO"); }
    assert_eq!(UsbFunction::token_out(&mut b.d, &mut NoDma, 1, true, &[3; 64]), Handshake::Ack, "room again");
    // the entries come in their order, the SETUP among them
    let mut entries = Vec::new();
    while b.rd(reg::GINTSTS) & RXFLVL != 0 {
        let sts = b.rd(reg::GRXSTSP);
        let words: Vec<u32> = (0..(sts >> 4 & 0x7ff).div_ceil(4)).map(|_| b.rd(fifo(0))).collect();
        entries.push((sts >> 17, words[0]));
    }
    assert_eq!(entries, [(2, 0x0101_0101), (2, 0x0202_0202), (6, 0x0100_0680), (2, 0x0303_0303)]);
    assert_eq!(b.d.stats.fifo_errors, 0);
}

#[test]
fn an_in_packet_leaves_when_all_of_it_is_in_the_fifo() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(1, IN, 64, 2);
    b.wr(reg::GINTMSK, 0);
    b.wr(in_reg(1, reg::EPTSIZ), 2 << PKTCNT_SHIFT | 70);
    b.set(in_reg(1, reg::EPCTL), epctl::CNAK | epctl::EPENA);
    assert_eq!(b.rd(in_reg(1, reg::DTXFSTS)), 16);
    assert_ne!(b.rd(in_reg(1, reg::EPINT)) & epint::TXFE, 0);
    assert_eq!(b.rd(reg::DAINT) & 2, 0, "TXFE goes through DIEPEMPMSK");
    b.wr(reg::DIEPEMPMSK, 2);
    assert_ne!(b.rd(reg::DAINT) & 2, 0);
    for i in 0..15 { b.wr(fifo(1), i); }
    assert_eq!(UsbFunction::token_in(&mut b.d, &mut NoDma, 1, 64), InReply::Nak, "60 of 64 bytes");
    assert_eq!((b.rd(in_reg(1, reg::EPTSIZ)) & 0xffff, b.rd(in_reg(1, reg::DTXFSTS))), (10, 1));
    assert_eq!((b.rd(in_reg(1, reg::EPINT)) & epint::TXFE, b.rd(reg::DAINT) & 2), (0, 0), "the FIFO is not empty");
    b.wr(fifo(1), 15);
    let InReply::Data(first, false) = UsbFunction::token_in(&mut b.d, &mut NoDma, 1, 64) else { panic!("DATA0") };
    assert_eq!((first.len(), first[4], first[60]), (64, 1, 15));
    assert_eq!(b.rd(in_reg(1, reg::EPTSIZ)), 1 << PKTCNT_SHIFT | 6);
    assert_eq!(b.rd(in_reg(1, reg::EPINT)) & epint::XFRC, 0);
    assert_eq!(UsbFunction::token_in(&mut b.d, &mut NoDma, 1, 64), InReply::Nak, "the rest is not written yet");
    b.wr(fifo(1), 0x4433_2211);
    b.wr(fifo(1), 0x6655);
    assert_eq!(UsbFunction::token_in(&mut b.d, &mut NoDma, 1, 64), InReply::Data(vec![0x11, 0x22, 0x33, 0x44, 0x55, 0x66], true));
    assert_ne!(b.rd(in_reg(1, reg::EPINT)) & epint::XFRC, 0);
    assert_eq!((b.rd(in_reg(1, reg::EPTSIZ)), b.rd(in_reg(1, reg::EPCTL)) & epctl::EPENA), (0, 0));
}

#[test]
fn a_flush_drops_what_waits_in_a_fifo() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(1, IN, 64, 2);
    b.open(2, IN, 64, 2);
    b.open(1, OUT, 64, 2);
    b.wr(reg::GINTMSK, 0);
    for ep in [1, 2] {
        b.wr(in_reg(ep, reg::EPTSIZ), 1 << PKTCNT_SHIFT | 4);
        b.set(in_reg(ep, reg::EPCTL), epctl::CNAK | epctl::EPENA);
        b.wr(fifo(ep), ep as u32);
    }
    b.wr(reg::GRSTCTL, grstctl::TXFFLSH | 1 << 6);
    assert_eq!((b.rd(in_reg(1, reg::DTXFSTS)), b.rd(in_reg(2, reg::DTXFSTS))), (16, 15), "one FIFO by its number");
    b.wr(reg::GRSTCTL, grstctl::TXFFLSH | 0x10 << 6);
    assert_eq!(b.rd(in_reg(2, reg::DTXFSTS)), 16, "0x10 is all of them");
    b.receive(1, 64);
    UsbFunction::token_out(&mut b.d, &mut NoDma, 1, false, &[9; 12]);
    b.wr(reg::GRSTCTL, grstctl::RXFFLSH);
    assert_eq!((b.rd(reg::GINTSTS) & RXFLVL, b.rd(reg::GRXSTSP)), (0, 0));
}

/// SGONAK: the core puts the global OUT NAK into the receive FIFO behind what is there, and
/// GOUTNAKEFF comes when the driver takes it out.
#[test]
fn the_global_out_nak_passes_through_the_receive_fifo() {
    let mut b = Driver::new();
    b.enumerate();
    b.open(1, OUT, 64, 2);
    b.receive(1, 64);
    b.wr(reg::GINTMSK, 0);
    UsbFunction::token_out(&mut b.d, &mut NoDma, 1, false, &[7; 64]);
    b.wr(reg::DCTL, dctl::SGONAK);
    assert_eq!(b.rd(reg::GINTSTS) & gint::BOUTNAKEFF, 0);
    assert_eq!(b.rd(reg::GRXSTSP) >> 17, 2);
    for _ in 0..16 { b.rd(fifo(0)); }
    assert_eq!((b.rd(reg::GRXSTSP) >> 17, b.rd(reg::GINTSTS) & gint::BOUTNAKEFF), (3, 0));
    assert_eq!(b.rd(reg::GRXSTSP) >> 17, 1);
    assert_ne!(b.rd(reg::GINTSTS) & gint::BOUTNAKEFF, 0);
    b.wr(reg::DCTL, dctl::CGONAK);
    assert_eq!(b.rd(reg::GINTSTS) & gint::BOUTNAKEFF, 0);
}
