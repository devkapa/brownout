//! The run-ahead board (`board.rs`) as a kernel device sees it (W4-AVR phase
//! P2, AVR4b): simulated time instead of cycles, one device timer at the
//! board's next stop, the drive states the circuit sees (which lag the
//! board's own: an edge the board has already run past is shown only when
//! its time comes), and the power gate.
//!
//! The kernel side (the board's IC-family entry, its drivers and supply) owns
//! the voltages; this module only asks for them through the two closures
//! `service` takes, at the instant of a stop:
//! - `level(pin)`: the digital level on board pin `pin` (classic's
//!   `_sampleArduinoInputs`: `v >= 0.6 * (v(5v) - v(gnd))`, v absolute);
//! - `adc_volts(channel)`: the volts on ADC channel `channel`, clamped to
//!   `[0, Vcc]` (`ArduinoMcu.setAnalogVolts`), asked only at an ADC START.
//!
//! Power (classic `_arduinoPowered`: `v(5v) - v(gnd) > 3.0`): an unpowered
//! board does not run and its clock is lost, so on power-up its cycle count
//! resumes at the power-up instant. The board may have run ahead of the
//! power loss by at most one stop (an edge or read not yet due, or the
//! HORIZON): that program work is kept and shown after power-up. Classic
//! steps the MCU before it re-checks power, so it too runs past a power
//! loss by up to one engine step.

use super::board::{AvrBoard, Stop, BOARD_PINS};
use super::gpio::PinState;

pub const CLOCK_HZ: f64 = 16e6;

/// The longest the board runs ahead without a stop (1 ms): an idle sketch
/// still comes back to the kernel each millisecond, so a power loss or a
/// later phase's interrupt input is never more than this behind.
pub const HORIZON_CYCLES: u64 = 16_000;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Pending {
    at: f64,
    stop: Stop,
}

/// W4-AVR P3b: the board as it stood before its last run-ahead, kept while
/// an interrupt can see an input, so a crossing inside the run-ahead window
/// can be replayed to its instant. `produced`: the edges that run made.
#[derive(Clone)]
struct Checkpoint {
    board: AvrBoard,
    produced: usize,
}

#[derive(Clone)]
pub struct BoardHost {
    pub board: AvrBoard,
    /// Simulated time at `origin_cycle`; moves on power-up (the lost clock).
    origin_time: f64,
    origin_cycle: u64,
    /// The stop the board is parked at and the time it is due.
    pending: Option<Pending>,
    /// What the circuit sees on each board pin.
    shown: [PinState; BOARD_PINS],
    /// Edges the board has run past but whose time has not come, oldest
    /// first: (time, pin, state).
    queued: Vec<(f64, u8, PinState)>,
    /// `Some(t)`: unpowered since `t`.
    off_since: Option<f64>,
    /// The level last given to each board pin's input (bit per pin).
    given: u32,
    checkpoint: Option<Box<Checkpoint>>,
    /// W4AVR-17 (0d): a retired checkpoint's storage, refreshed in place
    /// (`AvrBoard::copy_from`) for the next one.
    spare: CheckpointSpare,
}

/// The storage behind `BoardHost.spare`. It holds no state the host reads,
/// so a clone of the host (the engine's snapshots) leaves it behind.
#[derive(Default)]
struct CheckpointSpare(Option<Box<Checkpoint>>);

impl Clone for CheckpointSpare {
    fn clone(&self) -> Self {
        CheckpointSpare(None)
    }
}

impl std::fmt::Debug for BoardHost {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BoardHost").field("cycles", &self.board.cpu.cycles).field("pc", &self.board.cpu.pc).field("pending", &self.pending).field("shown", &self.shown).field("queued", &self.queued).field("off_since", &self.off_since).finish()
    }
}

impl BoardHost {
    /// A board powered from `start` (it is checked at the first `service`).
    pub fn new(prog: Vec<u16>, start: f64) -> Self {
        let board = AvrBoard::new(prog);
        let mut shown = [PinState::Input; BOARD_PINS];
        for (pin, s) in shown.iter_mut().enumerate() {
            *s = board.drive_state(pin);
        }
        BoardHost { board, origin_time: start, origin_cycle: 0, pending: None, shown, queued: Vec::new(), off_since: None, given: 0, checkpoint: None, spare: CheckpointSpare(None) }
    }

    pub fn time_of(&self, cycle: u64) -> f64 {
        self.origin_time + (cycle - self.origin_cycle) as f64 / CLOCK_HZ
    }

    /// The first cycle at or after `t`.
    fn cycle_at(&self, t: f64) -> u64 {
        let c = ((t - self.origin_time) * CLOCK_HZ).ceil();
        self.origin_cycle + if c > 0.0 { c as u64 } else { 0 }
    }

    /// The drive state the circuit sees on board pin `pin`.
    pub fn shown(&self, pin: usize) -> PinState {
        self.shown[pin]
    }

    /// The time of the next stop, the device timer to schedule; `None` while
    /// unpowered.
    pub fn next_time(&self) -> Option<f64> {
        if self.off_since.is_some() {
            return None;
        }
        let edge = self.queued.first().map(|e| e.0);
        match (self.pending.map(|p| p.at), edge) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// Brings the board to `now` (an evaluation instant of its device):
    /// shows every edge due by `now`, serves the read or ADC start due at
    /// `now`, and runs ahead to the next stop. Returns whether a shown drive
    /// state changed. Idempotent within one instant: a second call at the
    /// same `now` finds nothing due.
    pub fn service(&mut self, now: f64, powered: bool, level: impl Fn(usize) -> bool, adc_volts: impl Fn(usize) -> Option<f64>) -> bool {
        if !powered {
            if self.off_since.is_none() {
                self.off_since = Some(now);
            }
            return false;
        }
        if let Some(off) = self.off_since.take() {
            // The lost clock: everything not yet shown slides by the outage.
            let shift = now - off;
            self.origin_time += shift;
            if let Some(p) = self.pending.as_mut() {
                p.at += shift;
            }
            for e in &mut self.queued {
                e.0 += shift;
            }
        }
        self.take_inputs(now, &level);
        let mut changed = self.show_due(now);
        loop {
            match self.pending {
                Some(p) if p.at > now => break,
                Some(p) => match p.stop {
                    Stop::InputRead => {
                        for pin in 0..BOARD_PINS {
                            if matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                                let v = level(pin);
                                self.board.set_input(pin, v);
                                self.given = (self.given & !(1 << pin)) | (u32::from(v) << pin);
                            }
                        }
                    }
                    Stop::AdcStart => {
                        // A channel with no pin (the Uno's a6/a7 are not
                        // bonded out) is never set, as classic never sets
                        // it: it keeps avr8js's default `channelValues`.
                        for ch in 0..8 {
                            if let Some(v) = adc_volts(ch) {
                                self.board.cpu.set_adc_channel(ch, v);
                            }
                        }
                    }
                    Stop::Edge | Stop::Deadline | Stop::Watch => {}
                },
                None => {}
            }
            let end = self.cycle_at(now).max(self.board.cpu.cycles) + HORIZON_CYCLES;
            if self.board.interrupt_inputs() != 0 {
                let cp = match self.checkpoint.take().or_else(|| self.spare.0.take()) {
                    Some(mut cp) => {
                        cp.board.copy_from(&self.board);
                        cp.produced = 0;
                        cp
                    }
                    None => Box::new(Checkpoint { board: self.board.clone(), produced: 0 }),
                };
                self.checkpoint = Some(cp);
            } else if let Some(cp) = self.checkpoint.take() {
                self.spare.0 = Some(cp);
            }
            let stop = self.board.advance(end, true);
            let edges = self.board.take_edges();
            if let Some(cp) = self.checkpoint.as_mut() {
                cp.produced = edges.len();
            }
            for e in edges {
                let at = self.time_of(e.cycle);
                self.queued.push((at, e.pin, e.state));
            }
            let at = match stop {
                // An edge's own time is queued above; the board waits there.
                Stop::Edge => self.queued.last().map_or(self.time_of(self.board.cpu.cycles), |e| e.0),
                _ => self.time_of(self.board.cpu.cycles),
            };
            self.pending = Some(Pending { at, stop });
            changed |= self.show_due(now);
        }
        changed
    }

    /// W4-AVR P3b: gives the board the input levels of `now` that changed
    /// since it last had them. A pin no interrupt can see just takes its new
    /// level (nothing in the program can tell when, short of a PINx read,
    /// which stops and takes every level anyway), so its PINx bit is current
    /// when an interrupt starts watching it and the first watched change is
    /// a real edge. A pin an interrupt sees (`AvrBoard::interrupt_inputs`)
    /// changed at `now`, a crossing the kernel's watch puts at its instant:
    /// the board is replayed from its checkpoint to `now`'s cycle and given
    /// the level there, so the port raises EIFR/PCIFR as avr8js's `setPin`
    /// does and the AVR takes the interrupt at the next instruction boundary.
    /// A run-ahead stops where its interrupt inputs change (`Stop::Watch`,
    /// or the `Edge` of a pin turned input), so a watched pin always has a
    /// checkpoint from the instant its watch began; without one that old
    /// (a replay, which does not stop there) the level is given where the
    /// board stands.
    fn take_inputs(&mut self, now: f64, level: &impl Fn(usize) -> bool) {
        let watched = self.board.interrupt_inputs();
        let mut crossed = 0u32;
        for pin in 0..BOARD_PINS {
            if !matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                continue;
            }
            let v = level(pin);
            if v == (self.given & (1 << pin) != 0) {
                continue;
            }
            if watched & (1 << pin) != 0 {
                crossed |= 1 << pin;
            } else {
                self.board.set_input(pin, v);
                self.given ^= 1 << pin;
            }
        }
        if crossed == 0 {
            return;
        }
        let target = self.cycle_at(now);
        if self.board.cpu.cycles > target {
            if self.checkpoint.as_ref().is_some_and(|cp| cp.board.cpu.cycles <= target) {
                let mut cp = self.checkpoint.take().expect("checked just above");
                // Every queued edge came from that last run-ahead (each
                // earlier one was due, so shown); the replay makes them
                // again in order, and the first `shown` already are.
                let shown = cp.produced.saturating_sub(self.queued.len());
                std::mem::swap(&mut self.board, &mut cp.board);
                self.spare.0 = Some(cp);
                self.queued.clear();
                let stop = self.board.advance(target, false);
                for e in self.board.take_edges().into_iter().skip(shown) {
                    let at = self.time_of(e.cycle);
                    self.queued.push((at, e.pin, e.state));
                }
                let at = self.time_of(self.board.cpu.cycles);
                self.pending = match stop {
                    Stop::InputRead | Stop::AdcStart => Some(Pending { at, stop }),
                    _ => None,
                };
                // Levels given since the checkpoint went with the discarded
                // run; give them again here (a watched one re-raises the
                // flag it had raised there).
                for pin in 0..BOARD_PINS {
                    if crossed & (1 << pin) == 0 && matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                        self.board.set_input(pin, self.given & (1 << pin) != 0);
                    }
                }
            }
        }
        for pin in 0..BOARD_PINS {
            if crossed & (1 << pin) != 0 {
                self.board.set_input(pin, level(pin));
                self.given ^= 1 << pin;
            }
        }
    }

    /// Whether the board is unpowered (its clock stopped).
    pub fn is_off(&self) -> bool {
        self.off_since.is_some()
    }

    fn show_due(&mut self, now: f64) -> bool {
        let n = self.queued.iter().take_while(|e| e.0 <= now).count();
        let mut changed = false;
        for (_, pin, state) in self.queued.drain(..n) {
            changed |= self.shown[pin as usize] != state;
            self.shown[pin as usize] = state;
        }
        changed
    }
}

/// W4-AVR P3b: the boards a carry took off an engine (`carry::FAMILY_BOARD`),
/// by token, until a load claims them or the engine that took them takes
/// again or is dropped (`carry::BoardTokens`). By reference, as classic keeps
/// its running `ArduinoMcu` across a reload, not as flat values: the whole
/// board (SRAM, every peripheral, its place in time) comes back as it was.
/// A `BTreeMap`, as the snapshot table's (no hashing on the module's paths).
mod carried {
    use super::BoardHost;
    use std::cell::{Cell, RefCell};
    use std::collections::BTreeMap;

    thread_local! {
        static STORE: RefCell<BTreeMap<u32, BoardHost>> = const { RefCell::new(BTreeMap::new()) };
        static NEXT: Cell<u32> = const { Cell::new(1) };
    }

    /// Holds `host` and returns its token (never `0`, never reused).
    pub fn stash(host: BoardHost) -> u32 {
        let token = NEXT.with(|n| {
            let t = n.get();
            n.set(t.checked_add(1).expect("board carry tokens exhausted"));
            t
        });
        STORE.with(|s| s.borrow_mut().insert(token, host));
        token
    }

    /// A copy of the board under `token`; the store keeps it until the load
    /// commits (`carry::release_loaded_boards`) or its owner releases it, so
    /// a load that fails after seeding leaves it for a retry.
    pub fn claim(token: u32) -> Option<BoardHost> {
        STORE.with(|s| s.borrow().get(&token).cloned())
    }

    /// Drops the boards under `tokens` (those not claimed).
    pub fn release(tokens: &[u32]) {
        STORE.with(|s| {
            let mut s = s.borrow_mut();
            for t in tokens {
                s.remove(t);
            }
        });
    }

    #[cfg(test)]
    pub fn held() -> usize {
        STORE.with(|s| s.borrow().len())
    }
}

pub use carried::{claim as claim_carried, release as release_carried, stash as stash_carried};
#[cfg(test)]
pub use carried::held as carried_held;

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Pending {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stop, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Checkpoint {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.produced, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for BoardHost {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pending, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shown, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.queued, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.off_since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.given, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.checkpoint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.spare, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CheckpointSpare {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.0, w); }
        n
    }
}
