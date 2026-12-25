//! Jumperly patch J58: the scheduling round of a pin change the host watches, on the chips whose cores
//! `Machine::run` schedules in rounds (the ESP8266 keeps its own: J35, J42). Device time stands at the
//! round's start while the cores run, so a program that changed a pin and read another one soon after
//! read the circuit of before the change, and its edges all carried the round's start: a round is up
//! to 256 instructions, 1.6 us at 160 MHz. The bus notes the change (`note`), the core's dispatch
//! ends there (`Bus::block_break`), the machine ends the round (`SocBus::round_cut`) and the slice,
//! and the round's `tick` moves the edges to that instruction (`close`).

/// What the bus keeps about the round that runs.
#[derive(Default)]
pub struct PinCut {
    /// a core runs (`Soc::select_core`), until the round's `tick`
    in_round: bool,
    /// an instruction changed a watched pin, and the machine has not ended the round at it yet
    due: bool,
    /// the round was ended at such an instruction
    cut: bool,
    /// the first event the round recorded in the pin watch
    first: Option<usize>,
}

impl PinCut {
    /// The machine runs a core.
    #[inline(always)]
    pub fn enter(&mut self) { self.in_round = true; }

    /// A watched pin changed: the pin watch's events from `first` on tell how. Outside a round (the host
    /// ended a transfer whose chip select rises, a device moved a pin in the `tick`) nothing is cut.
    pub fn note(&mut self, first: usize) {
        if !self.in_round { return; }
        self.due = true;
        self.first.get_or_insert(first);
    }

    #[inline(always)]
    pub fn due(&self) -> bool { self.due }

    /// The machine ends the round here.
    pub fn taken(&mut self) {
        self.due = false;
        self.cut = true;
    }

    /// The round's `tick`, once it has counted the round's cycles: `now` is the end of the instruction a
    /// cut round ended with, and the cycle its events carry. A round that was not cut (a path of the
    /// machine that does not) leaves them at its start.
    #[inline]
    pub fn close(&mut self, now: u64, events: Option<&mut Vec<(u64, u8, u32)>>) {
        self.in_round = false;
        self.due = false;
        let cut = std::mem::take(&mut self.cut);
        if let (true, Some(first), Some(events)) = (cut, self.first.take(), events) {
            for e in events.iter_mut().skip(first) { e.0 = now; }
        }
    }
}
