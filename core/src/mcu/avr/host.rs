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
        BoardHost { board, origin_time: start, origin_cycle: 0, pending: None, shown, queued: Vec::new(), off_since: None }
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
        let mut changed = self.show_due(now);
        loop {
            match self.pending {
                Some(p) if p.at > now => break,
                Some(p) => match p.stop {
                    Stop::InputRead => {
                        for pin in 0..BOARD_PINS {
                            if matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                                self.board.set_input(pin, level(pin));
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
                    Stop::Edge | Stop::Deadline => {}
                },
                None => {}
            }
            let end = self.cycle_at(now).max(self.board.cpu.cycles) + HORIZON_CYCLES;
            let stop = self.board.advance(end, true);
            for e in self.board.take_edges() {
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
        n
    }
}
