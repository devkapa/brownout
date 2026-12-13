//! The run-ahead Pico board (`board.rs`) as a kernel device will see it
//! (W7-R7 phase P1, as `avr/host.rs` is for the Uno/Nano): simulated time in
//! seconds instead of the machine's nanoseconds, one device timer at the
//! board's next stop, the drive states the circuit sees (which lag the
//! board's own: an edge the board has already run past is shown only when its
//! time comes), and the power gate.
//!
//! The kernel side (P2: the board's IC-family entry, its pad drivers, the
//! supply and the ADC taps) owns the voltages; this module asks for them
//! through the closures `service` takes, at the instant of a stop:
//! - `level(pin)`: the digital level on GPIO `pin`;
//! - `adc(channel)`: the value ADC channel `channel` converts, in counts
//!   (classic: `round(clamp(v / vref, 0, 1) * 4095)`; ADC4 the temperature
//!   sensor), asked only at an ADC sample.
//!
//! Unlike the AVR board, the run-ahead does not stop at edges: an edge only
//! changes what the circuit sees, never what the program does, so it is
//! queued with its time and shown when the kernel reaches it. The run-ahead
//! stops at a read, an ADC sample or the HORIZON.
//!
//! Power: an unpowered board does not run and its clock is lost, so on
//! power-up its time resumes at the power-up instant (as the AVR host).

use super::board::{PicoBoard, Stop, GPIO_PINS};

/// The longest the board runs ahead without a stop (1 ms of simulated
/// time), as the AVR host's HORIZON_CYCLES.
pub const HORIZON: f64 = 1e-3;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Due {
    Read,
    Adc(u32),
    Horizon,
}

#[derive(Clone)]
pub struct PicoHost {
    pub board: PicoBoard,
    /// The board's clock (ns) at `origin_time` (s).
    origin_nanos: f64,
    origin_time: f64,
    pending: Option<(f64, Due)>,
    /// Edges run past but not yet shown: (time, pin, drive state).
    queued: Vec<(f64, u32, u32)>,
    shown: [u32; GPIO_PINS],
    off: bool,
}

impl PicoHost {
    /// A board powered from `start` (checked at the first `service`).
    pub fn new(board: PicoBoard, start: f64) -> Self {
        let mut shown = [0; GPIO_PINS];
        for (pin, s) in shown.iter_mut().enumerate() {
            *s = board.drive_state(pin);
        }
        let origin_nanos = board.nanos();
        PicoHost { board, origin_nanos, origin_time: start, pending: None, queued: Vec::new(), shown, off: false }
    }

    pub fn time_of(&self, nanos: f64) -> f64 {
        self.origin_time + (nanos - self.origin_nanos) * 1e-9
    }

    fn nanos_at(&self, t: f64) -> f64 {
        self.origin_nanos + (t - self.origin_time) * 1e9
    }

    /// The drive state (`GPIOPinState`) the circuit sees on GPIO `pin`.
    pub fn shown(&self, pin: usize) -> u32 {
        self.shown[pin]
    }

    /// The time of the next stop or edge, the device timer to schedule;
    /// `None` while unpowered.
    pub fn next_time(&self) -> Option<f64> {
        if self.off {
            return None;
        }
        let edge = self.queued.first().map(|e| e.0);
        match (self.pending.map(|p| p.0), edge) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// Brings the board to `now`: shows every edge due by `now`, serves the
    /// read or ADC sample due at `now`, and runs ahead to the next stop.
    /// Returns whether a shown drive state changed. A second call at the
    /// same `now` finds nothing due.
    pub fn service(&mut self, now: f64, powered: bool, level: impl Fn(usize) -> bool, adc: impl Fn(usize) -> f64) -> bool {
        if !powered {
            self.off = true;
            return false;
        }
        if self.off {
            // Power-up: the clock lost while off resumes here. Work the
            // board ran ahead of the loss (one stop at most) is kept and
            // shown from now on.
            self.off = false;
            let board_now = self.board.nanos();
            let shift = self.time_of(board_now) - now;
            if shift < 0.0 {
                self.origin_nanos = board_now;
                self.origin_time = now;
                for e in &mut self.queued {
                    e.0 = e.0.max(now);
                }
                if let Some(p) = &mut self.pending {
                    p.0 = p.0.max(now);
                }
            }
        }
        let mut changed = self.show_due(now);
        loop {
            match self.pending {
                Some((at, due)) if at <= now => {
                    self.pending = None;
                    match due {
                        Due::Read => {
                            for pin in 0..GPIO_PINS {
                                self.board.set_input(pin, level(pin));
                            }
                        }
                        Due::Adc(ch) => self.board.set_adc(ch as usize, adc(ch as usize)),
                        Due::Horizon => {}
                    }
                }
                Some(_) => break,
                None => {}
            }
            let end = self.nanos_at(now + HORIZON);
            let stop = self.board.advance(end, false);
            let at = self.time_of(self.board.nanos());
            for e in self.board.take_edges() {
                let t = self.time_of(e.nanos).max(now);
                self.queued.push((t, e.pin, e.state));
            }
            self.pending = match stop {
                Stop::InputRead { .. } => Some((at, Due::Read)),
                Stop::AdcSample { channel } => Some((at, Due::Adc(channel))),
                Stop::Deadline | Stop::Edge => Some((at, Due::Horizon)),
                // A halted board runs no more; what it drove stays.
                Stop::Halt(_) => None,
            };
            changed |= self.show_due(now);
            if self.pending.is_none() {
                break;
            }
        }
        changed
    }

    fn show_due(&mut self, now: f64) -> bool {
        let n = self.queued.iter().take_while(|e| e.0 <= now).count();
        let mut changed = false;
        for (_, pin, state) in self.queued.drain(..n) {
            let p = pin as usize;
            if p < GPIO_PINS && self.shown[p] != state {
                self.shown[p] = state;
                changed = true;
            }
        }
        changed
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Due {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Due::Read => 0,
            Due::Adc(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Due::Horizon => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for PicoHost {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_nanos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pending, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.queued, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shown, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.off, w); }
        n
    }
}
