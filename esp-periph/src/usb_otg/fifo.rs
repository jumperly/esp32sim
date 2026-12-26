//! Jumperly patch J67: the data FIFOs of the core, through which a driver in slave mode
//! (GAHBCFG.DMAEN clear) moves the payload itself, as TinyUSB does by default on the ESP32-S2 and
//! S3 (CFG_TUD_DWC2_DMA_ENABLE 0). ESP32-S3 TRM v1.8, 32.3.2.2 "FIFO Access", 32.3.3.2 "Device
//! Mode FIFOs", 32.3.5.1 "Slave Mode":
//! - one receive FIFO for all OUT endpoints: every packet goes in behind a status entry, and
//!   entries of their own tell the end of a setup phase, the end of an OUT transfer and the
//!   global OUT NAK. The driver pops an entry from GRXSTSP, then the payload it announces from
//!   any of the 4 KiB windows at 0x1000 + 0x1000 n;
//! - a transmit FIFO for each IN endpoint, pushed through the window of the endpoint.
//!
//! What an entry does when it is popped: TinyUSB (micropython/tinyusb-espressif e4c0ec3c)
//! src/portable/synopsys/dwc2/dcd_dwc2.c, handle_rxflvl_irq.
use std::collections::VecDeque;

/// GRXSTSP.PktSts in device mode (dwc2_type.h, GRXSTS_PKTSTS_*).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum RxKind { GlobalOutNak = 1, OutData = 2, OutDone = 3, SetupDone = 4, SetupData = 6 }

#[derive(Debug)]
struct RxEntry { kind: RxKind, ep: usize, data1: bool, data: Vec<u8> }
impl RxEntry {
    /// EPNum (3:0), BCnt (14:4), DPID (16:15), PktSts (20:17)
    fn status(&self) -> u32 { self.ep as u32 | (self.data.len() as u32) << 4 | if self.data1 { 2 << 15 } else { 0 } | (self.kind as u32) << 17 }
    fn words(&self) -> usize { 1 + self.data.len().div_ceil(4) }
}
impl RxKind { fn of_setup(self) -> bool { matches!(self, RxKind::SetupData | RxKind::SetupDone) } }

/// The words the core keeps in the receive FIFO for three SETUPs and the end of their phase: 2 of
/// data and a status entry each, and one entry (the 13 of TinyUSB's calc_device_grxfsiz has
/// three more for the ends of transfers).
const SETUP_WORDS: usize = 10;

#[derive(Default)]
struct TxFifo {
    packets: VecDeque<Vec<u8>>,
    /// the last packet is still being written
    open: bool,
}

#[derive(Default)]
pub(super) struct Fifos {
    rx: VecDeque<RxEntry>,
    /// the payload of the entry popped last, still in the FIFO, and what it is
    head: VecDeque<u8>,
    head_of: Option<(RxKind, usize)>,
    tx: [TxFifo; 16],
}

impl Fifos {
    /// GINTSTS.RxFLvl: an entry waits.
    pub fn rx_level(&self) -> bool { !self.rx.is_empty() }
    pub fn waits(&self, kind: RxKind) -> bool { self.rx.iter().any(|e| e.kind == kind) }

    pub fn push(&mut self, kind: RxKind, ep: usize, data1: bool, data: &[u8]) { self.rx.push_back(RxEntry { kind, ep, data1, data: data.to_vec() }); }

    /// A packet of `len` bytes and the entry that may end its transfer fit into a FIFO of `depth`
    /// words, beside the words kept for SETUPs.
    pub fn rx_has_room(&self, depth: usize, len: usize) -> bool {
        let head = self.head_of.map(|(kind, _)| (kind, self.head.len().div_ceil(4)));
        let (mut setups, mut data) = (0, 2 + len.div_ceil(4));
        for (kind, words) in self.rx.iter().map(|e| (e.kind, e.words())).chain(head) { if kind.of_setup() { setups += words } else { data += words } }
        data + setups.max(SETUP_WORDS) <= depth
    }

    /// GRXSTSR
    pub fn peek(&self) -> u32 { self.rx.front().map_or(0, RxEntry::status) }

    /// GRXSTSP: the next entry, its status word, and how many bytes of the entry before were left unread.
    pub fn pop(&mut self) -> Option<(u32, RxKind, usize, usize)> {
        let e = self.rx.pop_front()?;
        let (status, left) = (e.status(), self.head.len());
        self.head_of = Some((e.kind, e.ep));
        self.head = e.data.into();
        Some((status, e.kind, e.ep, left))
    }

    /// A read of a window: the next word of the payload, how many bytes of it count, and whose they are.
    pub fn read_word(&mut self) -> Option<(u32, usize, RxKind, usize)> {
        let (kind, ep) = self.head_of?;
        let n = self.head.len().min(4);
        if n == 0 { return None; }
        let mut w = [0u8; 4];
        for (b, v) in w.iter_mut().zip(self.head.drain(..n)) { *b = v; }
        Some((u32::from_le_bytes(w), n, kind, ep))
    }

    pub fn flush_rx(&mut self) { self.rx.clear(); self.head.clear(); self.head_of = None; }

    pub fn tx_words(&self, fifo: usize) -> usize { self.tx[fifo].packets.iter().map(|p| p.len().div_ceil(4)).sum() }

    /// A write to a window: the word goes to the packet being written, or begins the next one of
    /// `left` bytes to come and at most `mps`. Returns how many of its bytes count.
    pub fn write_word(&mut self, fifo: usize, v: u32, left: usize, mps: usize) -> usize {
        let f = &mut self.tx[fifo];
        if !f.open { f.packets.push_back(Vec::new()); f.open = true; }
        let p = f.packets.back_mut().unwrap();
        let n = left.min(mps - p.len()).min(4);
        p.extend_from_slice(&v.to_le_bytes()[..n]);
        if n == left || p.len() == mps { f.open = false; }
        n
    }

    /// Whether the packet the next IN token takes is whole in the FIFO.
    pub fn tx_ready(&self, fifo: usize) -> bool { let f = &self.tx[fifo]; f.packets.len() > f.open as usize }
    pub fn take(&mut self, fifo: usize) -> Vec<u8> { self.tx[fifo].packets.pop_front().unwrap_or_default() }

    /// GRSTCTL.TxFFlsh with TxFNum: one FIFO, or all of them for 0x10.
    pub fn flush_tx(&mut self, num: usize) {
        for (n, f) in self.tx.iter_mut().enumerate() { if num == n || num == 0x10 { *f = TxFifo::default(); } }
    }
}
