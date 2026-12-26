//! The terminal against a serial port written in Rust at the transaction level: a fake that answers
//! as TinyUSB's CDC class does (one packet a token, NAK without data or room, an empty packet after
//! a write that ends on a full one).
use super::*;
use emu_core::Fault;
use esp_periph::usb_otg::{BusEvent, DmaMemory, Handshake, InReply, Speed, UsbFunction, UsbTiming};

struct NoMem;
impl DmaMemory for NoMem {
    fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), Fault> { Err(Fault::Unmapped) }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), Fault> { Err(Fault::Unmapped) }
}

/// MicroPython 1.29.0 on an ESP32-S3: an association, the control interface with its notification
/// endpoint, the data interface with bulk OUT2 and IN2.
fn config(serial: bool) -> Vec<u8> {
    let mut c = vec![9, 2, 0, 0, if serial { 2 } else { 1 }, 1, 0, 0x80, 125];
    if serial {
        c.extend_from_slice(&[8, 11, 0, 2, 2, 2, 0, 0]);
        c.extend_from_slice(&[9, 4, 0, 0, 1, 2, 2, 0, 4]);
        c.extend_from_slice(&[5, 0x24, 0, 0x20, 1, 5, 0x24, 1, 0, 1, 4, 0x24, 2, 6, 5, 0x24, 6, 0, 1]);
        c.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 16]);
        c.extend_from_slice(&[9, 4, 1, 0, 2, 10, 0, 0, 0]);
        c.extend_from_slice(&[7, 5, 0x02, 2, 64, 0, 0, 7, 5, 0x82, 2, 64, 0, 0]);
    } else {
        c.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, 1, 0]);
        c.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 10]);
    }
    c[2] = c.len() as u8;
    c
}

struct FakeCdc {
    serial: bool,
    on: bool,
    vbus: bool,
    setup: [u8; 8],
    ctrl_in: Vec<u8>,
    ctrl_out: Vec<u8>,
    stall: bool,
    ep0_pid: bool,
    pid: [bool; 2],
    configured: bool,
    coding: Vec<u8>,
    lines: Vec<u16>,
    resets: u32,
    /// what the firmware has written and the host has not read, and what it can still take
    tx: VecDeque<u8>,
    full: bool,
    rx: Vec<u8>,
    room: usize,
    /// the firmware prints without end, once the port is open
    chatter: bool,
}
impl FakeCdc {
    fn new() -> Self {
        FakeCdc { serial: true, on: false, vbus: false, setup: [0; 8], ctrl_in: Vec::new(), ctrl_out: Vec::new(), stall: false, ep0_pid: true, pid: [false; 2], configured: false,
                  coding: Vec::new(), lines: Vec::new(), resets: 0, tx: VecDeque::new(), full: false, rx: Vec::new(), room: usize::MAX, chatter: false }
    }
    fn control(&mut self) {
        let s = self.setup;
        let (value, len) = (u16::from_le_bytes([s[2], s[3]]), u16::from_le_bytes([s[6], s[7]]) as usize);
        self.stall = false;
        self.ctrl_in.clear();
        self.ctrl_out.clear();
        match (s[0], s[1]) {
            (0x80, req::GET_DESCRIPTOR) if (value >> 8) as u8 == req::DEVICE => self.ctrl_in = vec![18, 1, 0, 2, 0xef, 2, 1, 64, 0x3a, 0x30, 0x01, 0x40, 0, 1, 1, 2, 3, 1],
            (0x80, req::GET_DESCRIPTOR) if (value >> 8) as u8 == req::CONFIGURATION => self.ctrl_in = config(self.serial),
            (0x00, req::SET_ADDRESS) => {}
            (0x00, req::SET_CONFIGURATION) => { self.configured = value == 1; self.pid = [false; 2]; }
            (0x21, 0x20) if self.serial => {}
            (0x21, 0x22) if self.serial => self.lines.push(value),
            _ => self.stall = true,
        }
        self.ctrl_in.truncate(len);
    }
}
impl UsbFunction for FakeCdc {
    fn vbus(&mut self, _: u64, on: bool) { self.vbus = on; }
    fn pullup(&self) -> bool { self.vbus && self.on }
    fn speed_capability(&self) -> Speed { Speed::Full }
    fn bus_reset(&mut self, _: u64) { self.configured = false; self.resets += 1; }
    fn enumerated(&mut self, _: u64, _: Speed) {}
    fn bus_event(&mut self, _: u64, _: BusEvent) {}
    fn setup(&mut self, _: &mut dyn DmaMemory, pkt: [u8; 8]) { self.setup = pkt; self.ep0_pid = true; self.control(); }
    fn token_in(&mut self, _: &mut dyn DmaMemory, ep: u8, max: usize) -> InReply {
        if ep == 0 {
            if self.stall { return InReply::Stall; }
            if self.setup[1] == 0x20 { self.coding = self.ctrl_out.clone(); }
            let n = self.ctrl_in.len().min(max);
            let pid = self.ep0_pid;
            self.ep0_pid = !pid;
            return InReply::Data(self.ctrl_in.drain(..n).collect(), pid);
        }
        assert_eq!(ep, 2);
        if self.chatter && self.tx.len() < 64 { self.tx.extend(b"0123456789abcdef".iter().cycle().take(64)); }
        if self.tx.is_empty() && !self.full { return InReply::Nak; }
        let n = self.tx.len().min(max);
        self.full = n == 64;
        let pid = self.pid[1];
        self.pid[1] = !pid;
        InReply::Data(self.tx.drain(..n).collect(), pid)
    }
    fn token_out(&mut self, _: &mut dyn DmaMemory, ep: u8, data1: bool, data: &[u8]) -> Handshake {
        if ep == 0 { self.ctrl_out.extend_from_slice(data); return if self.stall { Handshake::Stall } else { Handshake::Ack }; }
        assert_eq!(ep, 2);
        if self.rx.len() + data.len() > self.room { return Handshake::Nak; }
        assert_eq!(data1, self.pid[0], "a packet sent twice, or one lost");
        self.pid[0] = !data1;
        self.rx.extend_from_slice(data);
        Handshake::Ack
    }
}

/// The machine with the terminal on it, run in slices of `slice` ns as the browser does.
struct Bench { link: UsbLink, dev: FakeCdc, host: CdcHost, now: u64, pullup: bool, slice: u64, shown: Vec<u8> }
impl Bench {
    fn new(dev: FakeCdc) -> Self {
        Bench { link: UsbLink::new(UsbTiming::default(), 1_000_000_000, 0), dev, host: CdcHost::default(), now: 0, pullup: false, slice: 1_000_000, shown: Vec::new() }
    }
    fn run_ms(&mut self, ms: u64) {
        let end = self.now + ms * 1_000_000;
        while self.now < end {
            let until = (self.now + self.slice).min(end);
            loop {
                let p = self.dev.pullup();
                if p != self.pullup { self.pullup = p; self.link.device_pullup(self.now, p); }
                if self.link.tick_to(self.now) { self.link.service(self.now, &mut self.dev, &mut NoMem); continue; }
                if self.now >= until { break; }
                self.now = self.link.wake_at().map_or(until, |w| w.max(self.now + 1)).min(until);
            }
            let got = self.host.poll(&mut self.link);
            self.shown.extend(got);
        }
    }
    /// The firmware brings its port up at once, and the terminal opens it.
    fn opened() -> Self {
        let mut b = Bench::new(FakeCdc::new());
        b.dev.on = true;
        b.run_ms(250);
        assert!(b.host.is_open(), "{:?}", b.host);
        b
    }
}

#[test]
fn a_terminal_opens_the_serial_port_of_the_device() {
    let mut b = Bench::new(FakeCdc::new());
    b.run_ms(300);
    assert!(!b.host.is_open(), "nothing pulls D+ up");
    b.dev.on = true;
    b.dev.tx.extend(b"MicroPython\r\n>>> ");   // written before anybody listens, kept by its FIFO
    b.run_ms(150);
    assert!(!b.host.is_open() && b.dev.resets <= 1, "the debounce and the reset take their time");
    b.run_ms(100);
    assert!(b.host.is_open() && b.dev.configured);
    assert_eq!(b.dev.resets, 1);
    assert_eq!(b.dev.coding, [0x00, 0xc2, 0x01, 0x00, 0, 0, 8], "115200 baud, one stop bit, no parity, 8 bits");
    assert_eq!(b.dev.lines, [3], "DTR and RTS rise together: a pattern of the two restarts an ESP32-S3");
    assert_eq!(b.shown, b"MicroPython\r\n>>> ");
}

#[test]
fn what_is_typed_reaches_a_device_that_never_stops_printing() {
    let mut b = Bench::opened();
    b.dev.chatter = true;
    b.run_ms(20);
    let printed = b.shown.len();
    assert!(printed > 15_000, "19 packets of 64 bytes fit a frame, {printed} bytes came in 20 ms");
    b.host.send(b"\x03");
    b.run_ms(4);
    assert_eq!(b.dev.rx, b"\x03");
    b.run_ms(10);
    assert!(b.shown.len() > printed + 8_000);
    assert!(b.shown.chunks(16).all(|c| *c == b"0123456789abcdef"[..c.len()]), "no byte lost where the two directions took turns");
}

#[test]
fn a_device_that_takes_nothing_is_still_read_and_gets_it_all_later() {
    let mut b = Bench::opened();
    let text: Vec<u8> = (0..1000u32).map(|i| b'a' + (i % 26) as u8).collect();
    b.dev.room = 128;
    b.host.send(&text);
    b.run_ms(20);
    assert_eq!(b.dev.rx, text[..128], "two packets fit");
    b.dev.tx.extend(b"busy\r\n");
    b.run_ms(4);
    assert_eq!(b.shown, b"busy\r\n");
    b.dev.room = usize::MAX;
    b.run_ms(60);
    assert_eq!(b.dev.rx, text);
}

#[test]
fn short_slices_move_the_same_bytes() {
    let mut b = Bench::opened();
    b.slice = 7_000;   // many boards, or a pin that never rests
    b.dev.chatter = true;
    b.host.send(&[b'x'; 200]);
    b.run_ms(20);
    assert_eq!(b.dev.rx, [b'x'; 200]);
    assert!(b.shown.len() > 10_000 && b.shown.chunks(16).all(|c| *c == b"0123456789abcdef"[..c.len()]));
}

#[test]
fn a_chip_reset_closes_the_port_and_the_next_start_opens_it_again() {
    let mut b = Bench::opened();
    b.dev.room = 0;
    b.host.send(b"never taken");
    b.run_ms(5);
    b.dev = FakeCdc::new();   // the new program has not brought its USB up yet
    b.dev.vbus = true;
    b.run_ms(50);
    assert!(!b.host.is_open());
    b.dev.on = true;
    b.host.send(b"typed meanwhile");
    b.run_ms(250);
    assert!(b.host.is_open());
    assert_eq!(b.dev.lines, [3]);
    assert_eq!(b.dev.rx, b"typed meanwhile", "what the old program never took is gone with its port");
}

#[test]
fn a_device_without_a_serial_port_is_configured_and_left_alone() {
    let mut dev = FakeCdc::new();
    (dev.serial, dev.on) = (false, true);
    let mut b = Bench::new(dev);
    b.run_ms(400);
    assert!(b.dev.configured && !b.host.is_open());
    assert_eq!(b.dev.resets, 1);
    assert!(!b.link.busy(), "no request goes round for nothing");
}
