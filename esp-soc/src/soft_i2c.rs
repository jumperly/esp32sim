//! Jumperly patch J29, J57: I2C for the host from a program that does it on the pins itself: Arduino's
//! `Wire` on the ESP8266, which has no I2C controller, and on every chip MicroPython's `SoftI2C` and
//! the software buses of display libraries. Such a master moves SDA and SCL as open-drain lines, by
//! the pins' output enable with the output latch at 0 (Arduino ESP8266 3.1.2
//! cores/esp8266/core_esp8266_si2c.cpp: `SDA_LOW` = `GPES`, `SDA_HIGH` = `GPEC`, `SDA_READ` =
//! `GPI`; `write_start`, `write_stop`, `write_bit`, `read_bit`, `twi_scl_valley`) or by the latch of a
//! pad in open-drain mode (MicroPython 1.29 ports/esp32/mphalport.h `mp_hal_pin_open_drain`,
//! `mp_hal_pin_od_low`, `mp_hal_pin_od_high`; extmod/machine_i2c.c). The host registers the pin pairs
//! whose nets carry I2C targets in its circuit (`set_pair`); `SoftI2c` decodes the guest's drive of
//! each pair and plays the targets' part through the same `host_i2c(bus, op, arg)` calls the
//! hardware bridge makes (J6): op 0 START with `addr << 1 | read` (returns the ACK), 1 write a byte
//! (ACK), 2 read a byte, 3 STOP; and op 4, J57, where the circuit sees the lines (`SoftPads`): the
//! master makes a START, so until now both lines rested (returns whether only I2C targets hear them).
//!
//! The lines: a pin the guest drives low (`ENABLE` set, `OUT` clear) is low; otherwise it is
//! released and the circuit's pull-ups hold it high (`SoftPads`: if it has them). Conditions and
//! bits, as the I2C specification (NXP UM10204 3.1.4, 3.1.6) defines them on the lines:
//! - START: SDA falls while SCL is high (also a repeated START); the next byte is the address;
//! - STOP: SDA rises while SCL is high; a transaction whose clock ran calls op 3;
//! - a bit the master writes is SDA at the rising edge of SCL; after eight, the ninth clock is
//!   the ACK slot: the address goes to op 0 and a data byte to op 1 at the eighth rising edge,
//!   and the target's ACK pulls SDA low from the falling edge that ends the eighth bit to the
//!   falling edge that ends the ACK clock;
//! - after an acknowledged read address the target sends: op 2 fetches a byte at the falling
//!   edge that ends the ACK clock, and each bit is on SDA from the falling edge before its clock
//!   to the falling edge after it; the master's ACK (SDA low at the ninth rising edge) asks for
//!   another byte, its NACK ends the reads until STOP or a repeated START.
//!
//! The target's drive reaches the guest's `digitalRead` / `GPI` combined with the level the circuit
//! applies to the pin (`esp8266::SocBus::soft_i2c_input`, `SoftI2cBus` on the other chips). Not
//! modelled: clock stretching by a target (the project's parts do not stretch; `WAIT_CLOCK_STRETCH`
//! always finds SCL high), a second master.

/// `host_i2c(bus, op, arg)`: the circuit's targets, as the Jumperly ABI's import answers them.
pub type HostFn = Box<dyn FnMut(u32, u32, u32) -> u32>;

/// Jumperly patch J57: the flag in the `bus` argument of a pair on a chip that has I2C controllers
/// too: theirs are buses 0 and 1, and `sda | scl << 8` alone may be 1.
pub const SOFT_BUS: u32 = 1 << 16;

/// One call to the host, as the decoder made it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cOp {
    Start { addr: u8, read: bool, ack: bool },
    Write { byte: u8, ack: bool },
    Read(u8),
    Stop,
}

/// Where a transaction is (see the module comment).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Idle,
    /// a START; the first clock tells whether it is this pair's (`Pair::falling`)
    Begun,
    /// the master clocks out a byte; `n` bits sampled
    Write { first: bool, n: u8, byte: u8 },
    /// eight bits in; the ACK (if `ack`) goes on SDA at the next falling edge of SCL
    AckWait { ack: bool, read: bool },
    /// the ACK clock: the target holds SDA low if `ack` until SCL falls
    AckClock { ack: bool, read: bool },
    /// the target sends `byte`; `n` bits clocked
    Read { n: u8, byte: u8 },
    /// eight bits read: the master's ACK clock; `ack` as SDA was at its rising edge
    MasterAck { ack: bool },
    /// the target took no more: until STOP or a repeated START
    Done,
}

/// One registered pair and its decoder.
#[derive(Clone, Copy, Debug)]
pub struct Pair {
    pub sda: u8,
    pub scl: u8,
    /// the line levels as the guest leaves them: false = it drives the line low
    sda_hi: bool,
    scl_hi: bool,
    phase: Phase,
    /// the target pulls SDA low
    pull: bool,
    /// the nets do not show the transaction that is under way (`SoftPads`)
    unseen: bool,
    /// `SOFT_BUS` or 0
    flag: u32,
}

impl Pair {
    /// The `bus` argument of the host calls for this pair: `sda | scl << 8`, with `SOFT_BUS` on a
    /// chip that has I2C controllers.
    pub fn bus(&self) -> u32 { u32::from(self.sda) | u32::from(self.scl) << 8 | self.flag }

    /// The pair's two pins, bit n = GPIOn.
    fn pins(&self) -> u64 { 1 << self.sda | 1 << self.scl }

    /// A transaction whose clock runs: it is this pair's.
    fn clocked(&self) -> bool { !matches!(self.phase, Phase::Idle | Phase::Begun) }
}

/// The registered pairs; their decoders run while `host` is set (`SocBus::bus_host`'s I2C).
pub struct SoftI2c {
    pub pairs: Vec<Pair>,
    pub host: Option<HostFn>,
    /// the pins a pair may have, bit n = GPIOn
    allowed: u64,
    flag: u32,
}

impl SoftI2c {
    /// No pairs yet; `allowed`: the pins that can be one's (bit n: GPIOn), `flag`: what their `bus`
    /// numbers carry (`SOFT_BUS` or 0).
    pub fn new(allowed: u64, flag: u32) -> Self { SoftI2c { pairs: Vec::new(), host: None, allowed, flag } }

    /// Whether `sda` / `scl` can be a pair of this chip: two different pins of `allowed`.
    fn can_have(&self, sda: u8, scl: u8) -> bool {
        let can = |pin: u8| pin < 64 && self.allowed >> pin & 1 != 0;
        can(sda) && can(scl) && sda != scl
    }

    /// Register (`on`) or drop the pair `sda`/`scl`; false for a pin outside `allowed`, `sda == scl`,
    /// or a pin that is the other line of another pair (two displays with one address may share SCL
    /// or SDA). `low` is the guest's current drive (bit n: GPIOn driven low).
    pub fn set_pair(&mut self, sda: u8, scl: u8, on: bool, low: u64) -> bool {
        if !on {
            self.pairs.retain(|p| (p.sda, p.scl) != (sda, scl));
            return true;
        }
        if !self.can_have(sda, scl) { return false; }
        if self.pairs.iter().any(|p| (p.sda, p.scl) == (sda, scl)) { return true; }
        if self.pairs.iter().any(|p| p.sda == scl || p.scl == sda) { return false; }
        let (sda_hi, scl_hi) = (low >> sda & 1 == 0, low >> scl & 1 == 0);
        self.pairs.push(Pair { sda, scl, sda_hi, scl_hi, phase: Phase::Idle, pull: false, unseen: false, flag: self.flag });
        true
    }

    /// Whether the decoders run.
    pub fn active(&self) -> bool { self.host.is_some() && !self.pairs.is_empty() }

    /// The pins whose drive the decoders follow.
    pub fn pins(&self) -> u64 { self.pairs.iter().fold(0, |m, p| m | p.pins()) }

    /// The pins of the pairs between a START and its STOP.
    pub fn busy(&self) -> u64 { self.pairs.iter().filter(|p| p.phase != Phase::Idle).fold(0, |m, p| m | p.pins()) }

    /// The pins of the pairs whose transaction the nets do not show.
    fn unseen(&self) -> u64 { self.pairs.iter().filter(|p| p.unseen).fold(0, |m, p| m | p.pins()) }

    /// Whether a target pulls `pin` low now.
    pub fn pulls_low(&self, pin: u8) -> bool { self.pairs.iter().any(|p| p.sda == pin && p.pull) }

    /// The SDA pins the targets pull low, bit n = GPIOn.
    pub fn pulled(&self) -> u64 { self.pairs.iter().fold(0, |m, p| m | u64::from(p.pull) << p.sda) }

    /// Back to idle (a chip reset): nothing pulled, the lines as `low` has them.
    pub fn reset(&mut self, low: u64) {
        for p in &mut self.pairs {
            (p.phase, p.pull, p.unseen) = (Phase::Idle, false, false);
            (p.sda_hi, p.scl_hi) = (low >> p.sda & 1 == 0, low >> p.scl & 1 == 0);
        }
    }

    /// The lines changed to `low` (bit n: GPIOn is low), `own` of them the guest drives low itself:
    /// run the decoders of the pairs whose lines moved. When both lines of a pair move in one
    /// register write, a falling SCL goes first and a rising SCL last, so the data line changes
    /// while the clock is low. The host calls made, in order.
    ///
    /// Pairs may share SDA: two displays with a clock each, or a pin that listens on SCL, which is a
    /// pair with SDA too. The clock the guest pulls low after the START says whose transaction it
    /// is; to its end the edges of SDA are data, not STARTs on the other clock.
    pub fn update(&mut self, low: u64, own: u64) -> Vec<I2cOp> {
        let mut ops = Vec::new();
        let Some(host) = self.host.as_mut() else { return ops };
        for i in 0..self.pairs.len() {
            let Pair { sda, scl, .. } = self.pairs[i];
            let taken = self.pairs.iter().any(|q| q.sda == sda && q.scl != scl && q.clocked());
            let p = &mut self.pairs[i];
            let (sda_hi, scl_hi) = (low >> sda & 1 == 0, low >> scl & 1 == 0);
            let (data, clock) = (sda_hi != p.sda_hi, scl_hi != p.scl_hi);
            let own = |pin: u8| own >> pin & 1 != 0;
            if clock && !scl_hi { ops.extend(p.on_pin_change(scl, true, own(scl), host)); }
            if data { ops.extend(p.on_pin_change(sda, !sda_hi, own(sda) && !taken, host)); }
            if clock && scl_hi { ops.extend(p.on_pin_change(scl, false, own(scl), host)); }
        }
        ops
    }
}

impl Pair {
    /// One line of the pair changed: `pin` is now low (`low`) or high; `own`: the guest itself
    /// pulls it low, for this pair. The host call it made, if any.
    pub fn on_pin_change(&mut self, pin: u8, low: bool, own: bool, host: &mut HostFn) -> Option<I2cOp> {
        let (bus, flag) = (self.bus(), self.flag);
        let mut call = |op: u32, arg: u32| host(bus, op, arg);
        if pin == self.sda {
            self.sda_hi = !low;
            if !self.scl_hi { return None; }
            if low {
                // Another master's START (that one talks to the targets, not this chip) or data.
                if !own { return None; }
                if flag != 0 { self.unseen |= call(4, 0) != 0; }
                self.pull = false;
                // A repeated START: whatever was going on, the next byte is an address.
                self.phase = if self.clocked() { Phase::Write { first: true, n: 0, byte: 0 } } else { Phase::Begun };
                return None;
            }
            let clocked = self.clocked();
            (self.phase, self.pull, self.unseen) = (Phase::Idle, false, false);
            if clocked { call(3, 0); return Some(I2cOp::Stop); }
            return None;
        }
        if pin != self.scl { return None; }
        self.scl_hi = !low;
        if self.scl_hi { self.rising(&mut call) } else { self.falling(own, &mut call) }
    }

    fn rising(&mut self, call: &mut impl FnMut(u32, u32) -> u32) -> Option<I2cOp> {
        match self.phase {
            Phase::Write { first, n, byte } => {
                let byte = byte << 1 | u8::from(self.sda_hi);
                if n + 1 < 8 { self.phase = Phase::Write { first, n: n + 1, byte }; return None; }
                let (op, ack, read) = if first {
                    let (addr, read) = (byte >> 1, byte & 1 != 0);
                    let ack = call(0, u32::from(byte)) != 0;
                    self.unseen |= ack;
                    (I2cOp::Start { addr, read, ack }, ack, read)
                } else {
                    let ack = call(1, u32::from(byte)) != 0;
                    (I2cOp::Write { byte, ack }, ack, false)
                };
                self.phase = Phase::AckWait { ack, read };
                Some(op)
            }
            Phase::Read { n, byte } => { self.phase = Phase::Read { n: n + 1, byte }; None }
            Phase::MasterAck { .. } => { self.phase = Phase::MasterAck { ack: !self.sda_hi }; None }
            _ => None,
        }
    }

    fn falling(&mut self, own: bool, call: &mut impl FnMut(u32, u32) -> u32) -> Option<I2cOp> {
        match self.phase {
            Phase::Begun if own => { self.phase = Phase::Write { first: true, n: 0, byte: 0 }; None }
            // Somebody else's clock: the guest only listens on this line.
            Phase::Begun => { (self.phase, self.unseen) = (Phase::Idle, false); None }
            Phase::AckWait { ack, read } => { self.pull = ack; self.phase = Phase::AckClock { ack, read }; None }
            Phase::AckClock { ack, read } => {
                self.pull = false;
                self.phase = match (ack, read) {
                    (false, _) => Phase::Done,
                    (true, false) => Phase::Write { first: false, n: 0, byte: 0 },
                    (true, true) => return Some(self.fetch(call)),
                };
                None
            }
            Phase::Read { n, .. } if n >= 8 => { self.pull = false; self.phase = Phase::MasterAck { ack: false }; None }
            Phase::Read { n, byte } => { self.pull = byte >> (7 - n) & 1 == 0; None }
            Phase::MasterAck { ack: true } => Some(self.fetch(call)),
            Phase::MasterAck { ack: false } => { self.phase = Phase::Done; None }
            _ => None,
        }
    }

    /// The target's next byte: its first bit goes on SDA now.
    fn fetch(&mut self, call: &mut impl FnMut(u32, u32) -> u32) -> I2cOp {
        let byte = call(2, 0) as u8;
        self.phase = Phase::Read { n: 0, byte };
        self.pull = byte & 0x80 == 0;
        I2cOp::Read(byte)
    }
}

/// Jumperly patch J57: what the chip does with a pad, from its state word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Own { Low, High, Released }

/// The state words of the pads (`jumperly::state` of each chip, one layout): the bits used here.
const OUT: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const OPEN_DRAIN: u32 = 1 << 4;
const SIGNAL_SHIFT: u32 = 16;
const PLAIN_GPIO: u32 = 0x100;

/// A pad given to a peripheral (the I2C controller on the same pads) is no software line: released.
fn own_drive(state: u32) -> Own {
    if state >> SIGNAL_SHIFT != PLAIN_GPIO || state & ENABLE == 0 { return Own::Released; }
    match (state & OUT != 0, state & OPEN_DRAIN != 0) {
        (false, _) => Own::Low,
        (true, false) => Own::High,
        (true, true) => Own::Released,
    }
}

/// The pins of `mask`, lowest first.
fn pins_of(mut mask: u64) -> impl Iterator<Item = u8> {
    std::iter::from_fn(move || {
        if mask == 0 { return None; }
        let pin = mask.trailing_zeros() as u8;
        mask &= mask - 1;
        Some(pin)
    })
}

/// Input levels for the chip: `levels` of `pads`, bit n = GPIOn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PadInputs { pub pads: u64, pub levels: u64 }

/// Jumperly patch J57: the software I2C pads of a chip whose pads the circuit sees as they are (the
/// ESP8266's own `Wire` is off the nets altogether, J29). The same pads may carry something else, an
/// SPI clock to a sensor that knows both buses, a button, another board, so outside a transaction
/// they are plain pads: their edges reach the circuit, its levels reach them.
///
/// - From a START to its STOP the input of the two pads is the line here at once, not a slice later:
///   low while the chip or a target pulls it, otherwise the level the circuit gave the pad when the
///   chip last let it go. A bus without pull-ups never rises, so there is no START on it.
/// - A transaction between the chip and the circuit's targets is off the nets, as with an I2C
///   controller's host bridge: they show both lines released (`hidden`) to its STOP, and its edges
///   end no slice. So it is from the START where the host knows of nobody else on the lines (op 4),
///   otherwise from the acknowledge of an address; one nobody answers stays visible to its STOP. The
///   slice ends where the lines go off the nets and where they come back, so the circuit is up to
///   date before the transaction and the chip after it (the outputs of a port expander).
/// - Only this chip's own START begins a transaction; another master's traffic on the nets does not.
pub struct SoftPads {
    i2c: SoftI2c,
    /// the pads the chip drives low and high, as `update` last saw them
    low: u64,
    high: u64,
    /// the level of each pad while the chip lets it go, the circuit's last word on it
    circuit: u64,
    /// `circuit` changed since the decoders last ran
    moved: bool,
    /// the state word of each pad when the chip last let it go
    released: [u32; 64],
}

impl SoftPads {
    /// `allowed`: the chip's pads with an output driver, bit n = GPIOn.
    pub fn new(allowed: u64) -> Self {
        SoftPads { i2c: SoftI2c::new(allowed, SOFT_BUS), low: 0, high: 0, circuit: 0, moved: false, released: [PLAIN_GPIO << SIGNAL_SHIFT; 64] }
    }

    /// The pads that go off the nets now, with the state word each shows: the last it had released.
    pub fn hidden(&self) -> Vec<(u8, u32)> {
        pins_of(self.i2c.unseen()).map(|pin| (pin, self.released[usize::from(pin)])).collect()
    }

    /// The lines that are low while the chip drives `low` and `high`: nothing holds the others up.
    fn lines_low(&self, low: u64, high: u64) -> u64 { low | !high & !self.circuit }

    /// The inputs of `pads` as their lines are now.
    fn inputs(&self, pads: u64) -> PadInputs {
        let low = self.lines_low(self.low, self.high) | self.i2c.pulled() & !self.high;
        PadInputs { pads, levels: !low & pads }
    }

    /// Take over what the chip does with the pads of `pins` now.
    fn look(&mut self, pins: u64, state: impl Fn(u8) -> u32) {
        for pin in pins_of(pins) {
            let (bit, word) = (1u64 << pin, state(pin));
            let own = own_drive(word);
            self.low = self.low & !bit | u64::from(own == Own::Low) << pin;
            self.high = self.high & !bit | u64::from(own == Own::High) << pin;
            if own == Own::Released { self.released[usize::from(pin)] = word; }
        }
    }

    /// The guest wrote to a register of the pads, whose state words are `state` now: run the
    /// decoders of the lines that moved. The inputs of the pads in a transaction.
    pub fn update(&mut self, state: impl Fn(u8) -> u32) -> PadInputs {
        if !self.i2c.active() { return PadInputs::default(); }
        let (low, high, busy) = (self.low, self.high, self.i2c.busy());
        self.look(self.i2c.pins(), state);
        if (low, high) == (self.low, self.high) && !self.moved { return PadInputs::default(); }
        // What the circuit did to the lines happened before this write.
        if std::mem::take(&mut self.moved) { self.i2c.update(self.lines_low(low, high), low); }
        self.i2c.update(self.lines_low(self.low, self.high), self.low);
        self.inputs(busy | self.i2c.busy())
    }

    /// The circuit puts `level` on `pin`'s net. The input the pad takes: the line in a transaction,
    /// None outside one (the circuit's level as it is).
    pub fn circuit_input(&mut self, pin: u8, level: bool) -> Option<bool> {
        let bit = 1u64.checked_shl(u32::from(pin))?;
        if !self.i2c.active() || self.i2c.pins() & bit == 0 { return None; }
        // While the chip holds the pad on the net, the level there says nothing about the others'.
        if (self.low | self.high) & bit == 0 || self.i2c.unseen() & bit != 0 {
            let circuit = self.circuit & !bit | u64::from(level) << pin;
            self.moved |= circuit != self.circuit;
            self.circuit = circuit;
        }
        (self.i2c.busy() & bit != 0).then(|| self.inputs(bit).levels != 0)
    }

    /// Register (`on`) or drop a pair (`SoftI2c::set_pair`); the state words of the pads are `state`,
    /// their inputs `input` now. False, and nothing touched, for two pins the chip cannot have.
    pub fn set_pair(&mut self, sda: u8, scl: u8, on: bool, input: u64, state: impl Fn(u8) -> u32) -> (bool, PadInputs) {
        if !self.i2c.can_have(sda, scl) { return (false, PadInputs::default()); }
        let busy = self.i2c.busy();
        let new = (1 << sda | 1 << scl) & !self.i2c.pins();
        self.look(new, state);
        // A pad the chip holds now: the circuit speaks when it is let go.
        self.circuit = self.circuit & !new | (input | self.low | self.high) & new;
        let ok = self.i2c.set_pair(sda, scl, on, self.lines_low(self.low, self.high));
        (ok, self.inputs(busy & !self.i2c.busy()))
    }

    /// The I2C targets for the pairs, or none: the decoders stop and let go. Setting the host again
    /// keeps a transaction under way.
    pub fn set_host(&mut self, host: Option<HostFn>) -> PadInputs {
        let restart = self.i2c.host.is_some() != host.is_some();
        self.i2c.host = host;
        if restart { self.reset() } else { PadInputs::default() }
    }

    /// The chip was reset, its pads are in the states `state` gives: the transactions are over.
    pub fn rebooted(&mut self, state: impl Fn(u8) -> u32) -> PadInputs {
        self.look(self.i2c.pins(), state);
        self.reset()
    }

    /// Every decoder idle; the inputs of the pads that were in a transaction.
    fn reset(&mut self) -> PadInputs {
        let busy = self.i2c.busy();
        self.moved = false;
        self.i2c.reset(self.lines_low(self.low, self.high));
        self.inputs(busy)
    }
}

/// Jumperly patch J57: a chip's bus with software I2C on its pads; what every chip does the same way.
pub trait SoftI2cBus: crate::SocBus {
    /// The pads a pair may have: those with an output driver, bit n = GPIOn.
    const SOFT_PADS: u64;
    fn soft_pads(&mut self) -> &mut Option<SoftPads>;
    /// The state word of `pin` (`jumperly::pin_state`).
    fn pad_state(&self, pin: u8) -> u32;
    /// The pads the pin watch reports in the state given here from now on, not in their own; the
    /// slice ends.
    fn hide_pads(&mut self, pads: Vec<(u8, u32)>);

    /// Run `f` on the soft pads, if the host set some up, and give the chip what comes of it.
    fn with_soft_pads(&mut self, f: impl FnOnce(&mut SoftPads, &Self) -> PadInputs) {
        // Out of the bus while the decoders read it; the host they call never enters the emulator.
        let Some(mut soft) = self.soft_pads().take() else { return };
        let before = soft.i2c.unseen();
        let inputs = f(&mut soft, self);
        let hidden = (soft.i2c.unseen() != before).then(|| soft.hidden());
        *self.soft_pads() = Some(soft);
        if let Some(pads) = hidden { self.hide_pads(pads); }
        for pin in pins_of((self.gpio_input() ^ inputs.levels) & inputs.pads) {
            self.gpio_set_input(pin, inputs.levels >> pin & 1 != 0);
        }
    }

    /// The guest wrote to a register of the pads.
    fn note_soft_i2c(&mut self) {
        if !self.soft_pads().as_ref().is_some_and(|soft| soft.i2c.active()) { return; }
        self.with_soft_pads(|soft, bus| soft.update(|pin| bus.pad_state(pin)));
    }

    /// The chip was reset.
    fn reset_soft_i2c(&mut self) { self.with_soft_pads(|soft, bus| soft.rebooted(|pin| bus.pad_state(pin))); }

    /// The circuit's level for `pin` (`SoftPads::circuit_input`).
    fn soft_i2c_input(&mut self, pin: u8, level: bool) -> Option<bool> {
        self.soft_pads().as_mut().and_then(|soft| soft.circuit_input(pin, level))
    }

    /// Register (`on`) or drop the pair `sda` / `scl`; false, and nothing touched, for one the chip
    /// cannot have (`SoftI2c::set_pair`).
    fn set_soft_i2c(&mut self, sda: u8, scl: u8, on: bool) -> bool {
        if self.soft_pads().is_none() { *self.soft_pads() = Some(SoftPads::new(Self::SOFT_PADS)); }
        let mut ok = false;
        self.with_soft_pads(|soft, bus| {
            let (done, inputs) = soft.set_pair(sda, scl, on, bus.gpio_input(), |pin| bus.pad_state(pin));
            ok = done;
            inputs
        });
        ok
    }

    /// The circuit's I2C targets for the pairs, or none.
    fn set_soft_i2c_host(&mut self, host: Option<HostFn>) {
        if self.soft_pads().is_none() { *self.soft_pads() = Some(SoftPads::new(Self::SOFT_PADS)); }
        self.with_soft_pads(|soft, _| soft.set_host(host));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};
    use std::rc::Rc;

    const SDA: u8 = 4;
    const SCL: u8 = 5;

    /// The guest's side as core_esp8266_si2c.cpp drives it: each line released or driven low,
    /// SDA read back as the line (released and not pulled by the target = high).
    struct Master { i2c: SoftI2c, sda_low: bool, scl_low: bool, log: Rc<RefCell<Vec<(u32, u32, u32)>>> }

    impl Master {
        fn new(read: u8, ack: bool) -> Master {
            let log = Rc::new(RefCell::new(Vec::new()));
            let l = log.clone();
            let mut i2c = SoftI2c::new(0xffff, 0);
            assert!(i2c.set_pair(SDA, SCL, true, 0));
            i2c.host = Some(Box::new(move |bus, op, arg| {
                l.borrow_mut().push((bus, op, arg));
                match op { 0 | 1 => u32::from(ack), 2 => u32::from(read), _ => 0 }
            }));
            Master { i2c, sda_low: false, scl_low: false, log }
        }
        fn drive(&mut self) {
            let low = u64::from(self.sda_low) << SDA | u64::from(self.scl_low) << SCL;
            self.i2c.update(low, low);
        }
        fn sda(&mut self, high: bool) { self.sda_low = !high; self.drive(); }
        fn scl(&mut self, high: bool) { self.scl_low = !high; self.drive(); }
        fn read_sda(&self) -> bool { !self.sda_low && !self.i2c.pulls_low(SDA) }
        // the core's routines
        fn start(&mut self) { self.scl(true); self.sda(true); assert!(self.read_sda(), "line busy"); self.sda(false); self.scl(false); }
        fn stop(&mut self) { self.scl(false); self.sda(false); self.scl(true); self.sda(true); }
        fn write_bit(&mut self, bit: bool) { self.scl(false); self.sda(bit); self.scl(true); }
        fn read_bit(&mut self) -> bool { self.scl(false); self.sda(true); self.scl(true); self.read_sda() }
        fn write_byte(&mut self, byte: u8) -> bool { for i in (0..8).rev() { self.write_bit(byte >> i & 1 != 0); } !self.read_bit() }
        fn read_byte(&mut self, nack: bool) -> u8 {
            let mut b = 0;
            for _ in 0..8 { b = b << 1 | u8::from(self.read_bit()); }
            self.write_bit(nack);
            b
        }
        fn valley(&mut self) { self.scl(false); self.scl(true); }
        fn ops(&self) -> Vec<(u32, u32)> { self.log.borrow().iter().map(|&(_, op, arg)| (op, arg)).collect() }
    }

    #[test]
    fn write_then_read_transaction_with_repeated_start() {
        let mut m = Master::new(0x60, true);
        // Wire.beginTransmission(0x76); write(0xD0); endTransmission(false); requestFrom(0x76, 1)
        m.start();
        assert!(m.write_byte(0xec), "the address is acknowledged");
        assert!(m.write_byte(0xd0), "the register is acknowledged");
        m.valley();                                  // twi_scl_valley before the repeated start
        assert!(m.read_sda(), "the target lets SDA go after the ACK clock");
        m.start();
        assert!(m.write_byte(0xed));
        assert_eq!(m.read_byte(true), 0x60, "the target's bits are on SDA at each rising edge");
        assert!(m.read_sda(), "after the last byte the target lets SDA go");
        m.stop();
        assert_eq!(m.ops(), vec![(0, 0x76 << 1), (1, 0xd0), (0, 0x76 << 1 | 1), (2, 0), (3, 0)]);
        assert!(m.log.borrow().iter().all(|&(bus, ..)| bus == u32::from(SDA) | u32::from(SCL) << 8));
        assert!(!m.i2c.pulls_low(SDA));
    }

    #[test]
    fn two_bytes_read_with_a_master_ack_between() {
        let mut m = Master::new(0xa5, true);
        m.start();
        assert!(m.write_byte(0x77 << 1 | 1));
        assert_eq!(m.read_byte(false), 0xa5);
        assert_eq!(m.read_byte(true), 0xa5);
        m.stop();
        assert_eq!(m.ops(), vec![(0, 0x77 << 1 | 1), (2, 0), (2, 0), (3, 0)]);
    }

    #[test]
    fn nack_from_host_keeps_sda_high_in_the_ack_slot() {
        let mut m = Master::new(0, false);
        m.start();
        // the eighth bit: the slot follows
        for i in (0..8).rev() { m.write_bit((0x3c << 1) >> i & 1 != 0); }
        m.scl(false);
        m.sda(true);
        assert!(m.read_sda() && !m.i2c.pulls_low(SDA), "no ACK on SDA");
        m.scl(true);
        assert!(m.read_sda(), "NACK at the ACK clock");
        m.stop();
        assert_eq!(m.ops(), vec![(0, 0x3c << 1), (3, 0)]);
        // the next transaction starts on a free line
        m.start();
        assert!(!m.write_byte(0x3c << 1));
        m.stop();
        assert_eq!(m.ops().len(), 4);
    }

    #[test]
    fn pair_off_ignores_edges() {
        let mut m = Master::new(0x60, true);
        assert!(m.i2c.set_pair(SDA, SCL, false, 0));
        assert!(!m.i2c.active());
        m.start();
        assert!(!m.write_byte(0xec), "nobody acknowledges");
        m.stop();
        assert!(m.ops().is_empty());
        // without the host the decoders do not run either
        let mut m = Master::new(0x60, true);
        m.i2c.host = None;
        m.start();
        assert!(!m.write_byte(0xec));
        m.stop();
        assert!(m.ops().is_empty());
    }

    #[test]
    fn pairs_are_checked() {
        let mut i = SoftI2c::new(0xffff, 0);
        assert!(i.set_pair(4, 5, true, 0));
        assert!(i.set_pair(4, 5, true, 0), "again: kept");
        assert!(!i.set_pair(5, 12, true, 0), "GPIO5 is SCL of the other pair");
        assert!(!i.set_pair(16, 2, true, 0) && !i.set_pair(2, 2, true, 0));
        assert!(i.set_pair(12, 14, true, 0));
        assert_eq!(i.pins(), 1 << 4 | 1 << 5 | 1 << 12 | 1 << 14);
        assert!(i.set_pair(4, 5, false, 0));
        assert_eq!(i.pins(), 1 << 12 | 1 << 14);
    }

    /// How a program moves an open-drain line: the latch of a pad in open-drain mode (MicroPython's
    /// `SoftI2C`), the direction of a pad with its latch low and the pull-up on when it lets go
    /// (Arduino's `pinMode(pin, OUTPUT)` / `pinMode(pin, INPUT_PULLUP)`).
    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Style { Latch, Direction }
    const PULL_UP: u32 = 1 << 2;
    const INPUT: u32 = 1 << 5;
    const RELEASED: u64 = 1 << 21 | 1 << 22;

    /// A master on GPIO21 (SDA) and GPIO22 (SCL) of a chip that has controllers too.
    struct Chip {
        soft: SoftPads,
        style: Style,
        low: u64,
        /// the inputs of the pads, bit n = GPIOn
        input: u64,
        log: Rc<RefCell<Vec<(u32, u32, u32)>>>,
        /// what the host answers to a START: only I2C targets hear the lines
        alone: Rc<Cell<bool>>,
        /// a pin that listens on SCL, so many of this program's edges late
        listener: Option<(u8, usize)>,
        clock: Vec<bool>,
    }

    impl Chip {
        /// The targets acknowledge the address `addr` and every byte, and send 0x58; somebody else
        /// hears the lines too.
        fn new(style: Style, addr: u32) -> Chip {
            let log = Rc::new(RefCell::new(Vec::new()));
            let alone = Rc::new(Cell::new(false));
            let (l, a) = (log.clone(), alone.clone());
            let mut c = Chip { soft: SoftPads::new((1 << 34) - 1), style, low: 0, input: RELEASED, log, alone, listener: None, clock: Vec::new() };
            let (ok, _) = c.soft.set_pair(21, 22, true, c.input, |_| PLAIN_GPIO << SIGNAL_SHIFT);
            assert!(ok);
            c.soft.set_host(Some(Box::new(move |bus, op, arg| {
                l.borrow_mut().push((bus, op, arg));
                match op { 0 => u32::from(arg >> 1 == addr), 1 => 1, 2 => 0x58, 4 => u32::from(a.get()), _ => 0 }
            })));
            c
        }
        fn state(style: Style, low: bool) -> u32 {
            PLAIN_GPIO << SIGNAL_SHIFT | INPUT | match (style, low) {
                (Style::Latch, true) => ENABLE | OPEN_DRAIN,
                (Style::Latch, false) => ENABLE | OPEN_DRAIN | OUT,
                (Style::Direction, true) => ENABLE,
                (Style::Direction, false) => PULL_UP,
            }
        }
        fn take(&mut self, i: PadInputs) { self.input = self.input & !i.pads | i.levels; }
        fn line(&mut self, pin: u8, high: bool) {
            self.low = self.low & !(1 << pin) | u64::from(!high) << pin;
            let (low, style) = (self.low, self.style);
            let i = self.soft.update(|p| Self::state(style, low >> p & 1 != 0));
            self.take(i);
            let Some((listener, late)) = self.listener else { return };
            self.clock.push(self.low >> 22 & 1 == 0 || self.hidden().contains(&22));
            if let Some(level) = self.clock.len().checked_sub(late + 1).map(|n| self.clock[n]) { self.circuit(listener, level); }
        }
        /// Another pin of the chip hears SCL (`Pin(pin, Pin.IN)`), `late` edges after they are made.
        fn listen(&mut self, pin: u8, late: usize) {
            let (ok, _) = self.soft.set_pair(21, pin, true, u64::MAX, |_| PLAIN_GPIO << SIGNAL_SHIFT | INPUT);
            assert!(ok);
            self.listener = Some((pin, late));
        }
        /// The circuit's answer to a pad's change, as the host gives it between two slices.
        fn circuit(&mut self, pin: u8, high: bool) {
            let level = self.soft.circuit_input(pin, high).unwrap_or(high);
            self.take(PadInputs { pads: 1 << pin, levels: u64::from(level) << pin });
        }
        fn sda(&mut self, high: bool) { self.line(21, high); }
        fn scl(&mut self, high: bool) { self.line(22, high); }
        fn reads(&self) -> bool { self.input >> 21 & 1 != 0 }
        // extmod/machine_i2c.c
        fn start(&mut self) { self.sda(true); self.scl(true); self.sda(false); }
        fn stop(&mut self) { self.sda(false); self.scl(true); self.sda(true); }
        fn write(&mut self, byte: u8) -> bool {
            self.scl(false);
            for i in (0..8).rev() { self.sda(byte >> i & 1 != 0); self.scl(true); self.scl(false); }
            self.sda(true);
            self.scl(true);
            let ack = !self.reads();
            self.scl(false);
            ack
        }
        fn read(&mut self, nack: bool) -> u8 {
            self.scl(false);
            let mut b = 0;
            for _ in 0..8 { self.scl(true); b = b << 1 | u8::from(self.reads()); self.scl(false); }
            self.sda(nack);
            self.scl(true);
            self.scl(false);
            self.sda(true);
            b
        }
        fn ops(&self) -> Vec<(u32, u32)> { self.log.borrow().iter().map(|&(_, op, arg)| (op, arg)).collect() }
        fn hidden(&self) -> Vec<u8> { self.soft.hidden().iter().map(|h| h.0).collect() }
    }

    /// Jumperly patch J57: a register read as `SoftI2C.readfrom_mem` makes it, in both ways of moving
    /// a line; the bus number carries `SOFT_BUS`, and each START is announced before its address.
    #[test]
    fn the_pads_carry_a_transaction_at_once() {
        for style in [Style::Latch, Style::Direction] {
            let mut c = Chip::new(style, 0x76);
            c.start();
            assert!(c.write(0xec) && c.write(0xd0), "{style:?}: acknowledged");
            c.start();
            assert!(c.write(0xed));
            assert_eq!(c.read(false), 0x58);
            assert_eq!(c.read(true), 0x58);
            c.stop();
            assert_eq!(c.ops(), [(4, 0), (0, 0xec), (1, 0xd0), (4, 0), (0, 0xed), (2, 0), (2, 0), (3, 0)], "{style:?}");
            assert!(c.log.borrow().iter().all(|&(bus, ..)| bus == 21 | 22 << 8 | SOFT_BUS));
            assert_eq!(c.input & RELEASED, RELEASED, "{style:?}: both lines rest after STOP");
        }
    }

    /// Jumperly patch J57: the nets see the address; from its acknowledge to STOP the two pads are
    /// shown released, with the pulls they have when they are.
    #[test]
    fn an_acknowledged_transaction_is_hidden_until_stop() {
        for style in [Style::Latch, Style::Direction] {
            let mut c = Chip::new(style, 0x76);
            c.start();
            c.scl(false);
            for i in (0..8).rev() {
                assert!(c.hidden().is_empty(), "{style:?}: bit {i} is on the nets");
                c.sda(0xecu8 >> i & 1 != 0);
                c.scl(true);
                if i > 0 { c.scl(false); }
            }
            assert_eq!(c.hidden(), [21, 22], "{style:?}: from the eighth rising edge");
            let shown = Chip::state(style, false);
            assert!(c.soft.hidden().iter().all(|h| h.1 == shown), "{style:?}: {:x?}", c.soft.hidden());
            c.scl(false);
            c.sda(true);
            c.scl(true);
            assert!(!c.reads(), "the target's ACK");
            c.scl(false);
            assert!(c.write(0xd0));
            assert_eq!(c.hidden(), [21, 22]);
            c.stop();
            assert!(c.hidden().is_empty(), "{style:?}: plain pads again");
        }
    }

    /// Jumperly patch J57: with nobody but I2C targets on the lines the nets show nothing from START
    /// to STOP, whether the address is answered or not; the next START asks again.
    #[test]
    fn a_bus_of_targets_only_is_off_the_nets() {
        for style in [Style::Latch, Style::Direction] {
            let mut c = Chip::new(style, 0x76);
            c.alone.set(true);
            for (addr, ack) in [(0xec, true), (0x3c << 1, false)] {
                c.start();
                assert_eq!(c.hidden(), [21, 22], "{style:?}: at the START");
                let shown = Chip::state(style, false);
                assert!(c.soft.hidden().iter().all(|h| h.1 == shown), "{style:?}: {:x?}", c.soft.hidden());
                assert_eq!(c.write(addr), ack);
                assert_eq!(c.hidden(), [21, 22], "{style:?}: until STOP");
                c.stop();
                assert!(c.hidden().is_empty());
                assert_eq!(c.input & RELEASED, RELEASED);
            }
            c.alone.set(false);
            c.start();
            assert!(c.hidden().is_empty(), "{style:?}: somebody came");
            c.stop();
        }
    }

    /// Jumperly patch J57: an address no target answers stays on the nets, except behind a part of
    /// the transaction that was off them.
    #[test]
    fn an_unanswered_address_stays_visible() {
        let mut c = Chip::new(Style::Latch, 0x76);
        c.start();
        assert!(!c.write(0x3c << 1));
        assert!(c.hidden().is_empty());
        c.stop();
        assert_eq!(c.ops(), [(4, 0), (0, 0x3c << 1), (3, 0)]);
        c.start();
        assert!(c.write(0x76 << 1) && c.hidden() == [21, 22]);
        c.start();
        assert!(!c.write(0x3c << 1));
        assert_eq!(c.hidden(), [21, 22], "a repeated START belongs to the transaction");
        c.stop();
        assert!(c.hidden().is_empty());
    }

    /// Jumperly patch J57: a line the chip lets go is as the circuit left it: without pull-ups it
    /// never rises, there is no START, and the master reads SCL low.
    #[test]
    fn a_bus_without_pull_ups_has_no_start() {
        let mut c = Chip::new(Style::Latch, 0x76);
        c.circuit(21, false);
        c.circuit(22, false);
        c.start();
        assert_eq!(c.input >> 22 & 1, 0, "SCL stays low");
        assert!(!c.write(0xec) || c.ops().is_empty());
        c.stop();
        assert!(c.ops().is_empty(), "{:?}", c.ops());
    }

    /// Jumperly patch J57: the level the host gives while the chip holds the line is the chip's own;
    /// it is no word on the circuit. The host's level after a release is, and SCL held low by the
    /// circuit makes the clock wait for it.
    #[test]
    fn the_chips_own_low_is_not_the_circuits() {
        let mut c = Chip::new(Style::Latch, 0x76);
        c.start();
        c.circuit(21, false);                                             // the host answers the START
        c.scl(false);
        c.circuit(22, false);
        for i in (0..8).rev() {
            c.sda(0xecu8 >> i & 1 != 0);
            c.circuit(21, 0xecu8 >> i & 1 != 0);
            c.scl(true);
            if i == 0 { break; }
            c.circuit(22, true);
            c.scl(false);
            c.circuit(22, false);
        }
        assert_eq!(c.ops(), [(4, 0), (0, 0xec)]);
        c.stop();

        // A slow device holds SCL after each release: the master waits, a bit counts once.
        let mut c = Chip::new(Style::Latch, 0x76);
        c.start();
        c.scl(false);
        for i in (0..8).rev() {
            c.sda(0xecu8 >> i & 1 != 0);
            c.scl(true);
            c.circuit(22, false);
            assert_eq!(c.input >> 22 & 1, 0, "the master waits");
            c.circuit(22, true);
            assert_eq!(c.input >> 22 & 1, 1);
            c.scl(false);
        }
        c.sda(true);
        c.scl(true);
        assert!(!c.reads(), "acknowledged");
        assert_eq!(c.ops(), [(4, 0), (0, 0xec)]);
    }

    /// Jumperly patch J57: another master on the nets, a chip reset, the bridge off: the decoders
    /// play no targets for a transaction this chip does not have.
    #[test]
    fn only_the_chips_own_start_counts() {
        let mut c = Chip::new(Style::Latch, 0x76);
        c.sda(true);
        c.scl(true);
        c.circuit(21, false);                                             // another chip's START
        for i in (0..8).rev() { c.circuit(22, false); c.circuit(21, 0xecu8 >> i & 1 != 0); c.circuit(22, true); }
        c.circuit(21, true);
        c.sda(true);
        assert!(c.ops().is_empty() && c.reads(), "{:?}", c.ops());

        c.start();
        assert!(c.write(0xec) && !c.hidden().is_empty());
        let i = c.soft.rebooted(|_| PLAIN_GPIO << SIGNAL_SHIFT);
        c.take(i);
        assert!(c.hidden().is_empty() && c.input & RELEASED == RELEASED, "the reset let both lines go");

        let mut c = Chip::new(Style::Latch, 0x76);
        c.start();
        assert!(c.write(0xec));
        let i = c.soft.set_host(None);
        c.take(i);
        assert!(c.hidden().is_empty());
        assert!(!c.write(0xd0));
    }

    /// Jumperly patch J57: two displays with one address on one SCL, each with its own SDA.
    #[test]
    fn two_pairs_share_a_line() {
        let mut c = Chip::new(Style::Latch, 0x3c);
        assert!(c.soft.set_pair(23, 22, true, u64::MAX, |_| PLAIN_GPIO << SIGNAL_SHIFT).0);
        assert!(!c.soft.set_pair(22, 19, true, u64::MAX, |_| PLAIN_GPIO << SIGNAL_SHIFT).0, "SCL of one is not SDA of another");
        c.start();
        assert!(c.write(0x78));
        assert_eq!(c.hidden(), [21, 22]);
        c.stop();
        let buses: Vec<u32> = c.log.borrow().iter().filter(|c| c.1 == 0).map(|c| c.0).collect();
        assert_eq!(buses, [21 | 22 << 8 | SOFT_BUS], "the address went to one display");
    }

    /// Jumperly patch J57: a pin that only listens on the clock line gives the host a second pair
    /// (SDA, listener). Its level is the circuit's, late while the nets show the lines and high while
    /// they do not: it plays no master, with whatever delay it follows.
    #[test]
    fn a_pin_that_listens_on_the_clock_is_no_master() {
        for alone in [false, true] {
            for late in 0..4 {
                let mut c = Chip::new(Style::Latch, 0x76);
                c.alone.set(alone);
                c.listen(19, late);
                c.start();
                assert!(c.write(0xec) && c.write(0xd0));
                c.start();
                assert!(c.write(0xed));
                assert_eq!(c.read(true), 0x58);
                c.stop();
                let calls: Vec<_> = c.log.borrow().iter().filter(|c| c.1 != 4).copied().collect();
                let bus = 21 | 22 << 8 | SOFT_BUS;
                assert_eq!(calls, [(bus, 0, 0xec), (bus, 1, 0xd0), (bus, 0, 0xed), (bus, 2, 0), (bus, 3, 0)], "{alone}, {late} edges late");
                let asked = c.log.borrow().iter().filter(|c| c.1 == 4).count();
                assert!(asked <= 4, "the data are no STARTs of the listener: {asked} questions");
            }
        }
    }

    /// Jumperly patch J57: two displays on one SDA, each with its own SCL: the clock the chip moves
    /// after the START says whose transaction it is; for the other display its data are nothing.
    #[test]
    fn two_clocks_share_a_data_line() {
        let mut c = Chip::new(Style::Latch, 0x3c);
        c.alone.set(true);
        assert!(c.soft.set_pair(21, 19, true, u64::MAX, |_| Chip::state(Style::Latch, false)).0);
        c.start();
        assert!(c.write(0x78));
        let asked = c.ops().iter().filter(|op| op.0 == 4).count();
        assert!(c.write(0x40) && c.write(0xa5));
        assert_eq!(c.hidden(), [21, 22], "the other clock is a plain pad");
        assert_eq!(c.ops().iter().filter(|op| op.0 == 4).count(), asked, "no START in the data");
        c.stop();
        let calls: Vec<_> = c.log.borrow().iter().filter(|c| c.1 != 4).copied().collect();
        let bus = 21 | 22 << 8 | SOFT_BUS;
        assert_eq!(calls, [(bus, 0, 0x78), (bus, 1, 0x40), (bus, 1, 0xa5), (bus, 3, 0)]);
    }

    /// Jumperly patch J57: a START and a STOP without a clock between them (what the constructor of
    /// `SoftI2C` leaves on the lines) address nobody; after a transaction they end it.
    #[test]
    fn a_start_without_a_clock_addresses_nobody() {
        let mut c = Chip::new(Style::Latch, 0x76);
        c.start();
        c.sda(true);
        assert_eq!(c.ops(), [(4, 0)]);
        c.start();
        assert!(c.write(0xec));
        c.scl(true);
        c.start();
        c.sda(true);
        assert_eq!(c.ops(), [(4, 0), (4, 0), (0, 0xec), (4, 0), (3, 0)]);
        assert!(c.hidden().is_empty());
    }

    /// Jumperly patch J57: a pad a peripheral has (the I2C controller on the same pins) is no line of
    /// a software master; a push-pull clock is high without a pull-up.
    #[test]
    fn a_pad_is_read_by_what_drives_it() {
        assert_eq!(own_drive(PLAIN_GPIO << SIGNAL_SHIFT | ENABLE), Own::Low);
        assert_eq!(own_drive(PLAIN_GPIO << SIGNAL_SHIFT | ENABLE | OUT), Own::High);
        assert_eq!(own_drive(PLAIN_GPIO << SIGNAL_SHIFT | ENABLE | OUT | OPEN_DRAIN), Own::Released);
        assert_eq!(own_drive(PLAIN_GPIO << SIGNAL_SHIFT | OUT), Own::Released);
        assert_eq!(own_drive(89 << SIGNAL_SHIFT | ENABLE), Own::Released, "I2CEXT0_SCL of the S3");
    }
}
