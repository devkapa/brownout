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
//! Interrupt inputs (W7-R7 P2): a GPIO whose IO_BANK0 interrupt is enabled
//! is a sync point. While any is, each run-ahead starts from a delta
//! snapshot of the board (`board.rs`, `snap.rs`), and a level the circuit
//! changes there before the board's next stop rewinds the board to the
//! snapshot, replays it to the change's instant (no input is given inside a
//! run-ahead, so the replay is the run it made) and gives the level then.
//!
//! Power: an unpowered board does not run and its clock is lost, so on
//! power-up its time resumes at the power-up instant (as the AVR host).

use super::board::{BoardSnapshot, PicoBoard, Stop, GPIO_PINS};
use super::sio::{PIN_HIGH, PIN_LOW};

/// The longest the board runs ahead without a stop (1 ms of simulated
/// time), as the AVR host's HORIZON_CYCLES.
pub const HORIZON: f64 = 1e-3;

/// CORE1R (ruling 61 (e), blocker 69): the reason a Pico's program fails the
/// run with when it launches core 1, which the port does not have (one core,
/// CPUID 0). It goes the way of the core's other mid-run decline
/// (`solve::BACK_DRIVE_REASON`): the advance fails with a message that
/// starts with it, and the host reads `mid-run:pico-core1-launch`
/// (src/core/errors.ts `PICO_CORE1_LAUNCH`).
pub const CORE1_LAUNCH_REASON: &str = "pico-core1-launch";

/// PICOWDG (release blocker 74): the reason a Pico's run fails with when its
/// watchdog resets it, the same way as `CORE1_LAUNCH_REASON`
/// (src/core/errors.ts `PICO_WATCHDOG_RESET`).
pub const WATCHDOG_RESET_REASON: &str = "pico-watchdog-reset";

#[derive(Clone, Copy, Debug, PartialEq)]
enum Due {
    Read,
    Adc(u32),
    Horizon,
    /// CORE1R: the board halted on a core-1 launch at this time.
    Core1Launch { entry: u32 },
    /// PICOWDG: the board halted on a watchdog reset at this time.
    WatchdogReset,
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
    /// The board at the current run-ahead's start, taken while it has an
    /// interrupt input (module doc).
    checkpoint: Option<BoardSnapshot>,
    /// How many of `queued`'s last entries the current run-ahead made.
    ahead: usize,
    /// W7-R7e: the board clock (ns) the CDC text is drained through; a
    /// rewind's replay remakes bytes up to here, which are not given again.
    serial_mark: f64,
}

impl std::fmt::Debug for PicoHost {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PicoHost").field("nanos", &self.board.nanos()).field("pending", &self.pending).field("off", &self.off).finish()
    }
}

impl PicoHost {
    /// A board powered from `start` (checked at the first `service`).
    pub fn new(board: PicoBoard, start: f64) -> Self {
        let mut shown = [0; GPIO_PINS];
        for (pin, s) in shown.iter_mut().enumerate() {
            *s = board.drive_state(pin);
        }
        let origin_nanos = board.nanos();
        PicoHost { board, origin_nanos, origin_time: start, pending: None, queued: Vec::new(), shown, off: false, checkpoint: None, ahead: 0, serial_mark: f64::NEG_INFINITY }
    }

    pub fn time_of(&self, nanos: f64) -> f64 {
        self.origin_time + (nanos - self.origin_nanos) * 1e-9
    }

    fn nanos_at(&self, t: f64) -> f64 {
        self.origin_nanos + (t - self.origin_time) * 1e9
    }

    /// The GPIOs whose level is a sync point (`PicoBoard::interrupt_inputs`).
    pub fn interrupt_inputs(&self) -> u32 {
        self.board.interrupt_inputs()
    }

    /// Gives every GPIO not driving the level the circuit has on it (classic
    /// `_sampleArduinoInputs` skips an output, and the pins not on the
    /// header, `level` `None`).
    fn give_levels(&mut self, level: &impl Fn(usize) -> Option<bool>) {
        for pin in 0..GPIO_PINS {
            let drive = self.board.drive_state(pin);
            if drive == PIN_HIGH || drive == PIN_LOW {
                continue;
            }
            if let Some(l) = level(pin) {
                self.board.set_input(pin, l);
            }
        }
    }

    /// Whether an interrupt input's level differs from what the board was
    /// last given, and the board has run past `now`: then it goes back to
    /// its run-ahead's start and on to `now` (module doc).
    fn rewind_for_inputs(&mut self, now: f64, level: &impl Fn(usize) -> Option<bool>) -> bool {
        let watch = self.board.interrupt_inputs();
        if watch == 0 || self.time_of(self.board.nanos()) <= now {
            return false;
        }
        let differs = (0..GPIO_PINS).any(|pin| watch & (1 << pin) != 0 && level(pin).is_some_and(|l| l != self.board.m.sio.gpio[pin].raw_input_value));
        let Some(check) = self.checkpoint.as_ref() else { return false };
        if !differs {
            return false;
        }
        self.board.restore(check);
        self.board.take_edges();
        self.queued.truncate(self.queued.len() - self.ahead);
        self.ahead = 0;
        let end = self.nanos_at(now);
        // The run-ahead made no stop before `now` (its first is past it),
        // so the replay to `now` makes none either.
        let _ = self.board.run(end);
        for e in self.board.take_edges() {
            let t = self.time_of(e.nanos).max(now);
            self.queued.push((t, e.pin, e.state));
        }
        true
    }

    /// W7-R7e: the USB CDC bytes the firmware wrote by `now` (the board
    /// call's serial drain), each given once: only bytes the board has
    /// already run past, and none a rewind's replay remade.
    pub fn serial_take(&mut self, now: f64) -> Vec<u8> {
        let limit = self.nanos_at(now).min(self.board.nanos());
        let mark = self.serial_mark;
        let out = self.board.take_serial(limit).into_iter().filter(|&(t, _)| t > mark).map(|(_, b)| b).collect();
        self.serial_mark = mark.max(limit);
        out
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
    /// `level(gpio)` and `adc(channel)` are `None` for a GPIO or channel the
    /// circuit does not reach (it keeps what it had).
    pub fn service(&mut self, now: f64, powered: bool, level: impl Fn(usize) -> Option<bool>, adc: impl Fn(usize) -> Option<f64>) -> bool {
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
        if self.rewind_for_inputs(now, &level) {
            // The board stands at `now`: give it the levels there, then run
            // ahead afresh.
            self.pending = Some((now, Due::Read));
        }
        let mut changed = self.show_due(now);
        loop {
            match self.pending {
                // CORE1R: the board stays halted at the launch; nothing runs.
                // PICOWDG: the same at a watchdog reset.
                Some((_, Due::Core1Launch { .. } | Due::WatchdogReset)) => break,
                Some((at, due)) if at <= now => {
                    self.pending = None;
                    // An interrupt input changed at any stop is given
                    // before the board goes on, a read's levels always.
                    if due == Due::Read || self.board.interrupt_inputs() != 0 {
                        self.give_levels(&level);
                    }
                    if let Due::Adc(ch) = due {
                        if let Some(v) = adc(ch as usize) {
                            self.board.set_adc(ch as usize, v);
                        }
                    }
                }
                Some(_) => break,
                None => {}
            }
            let end = self.nanos_at(now + HORIZON);
            self.checkpoint = if self.board.interrupt_inputs() != 0 { Some(self.board.snapshot()) } else { None };
            self.ahead = 0;
            let stop = self.board.run(end);
            let at = self.time_of(self.board.nanos());
            for e in self.board.take_edges() {
                let t = self.time_of(e.nanos).max(now);
                self.queued.push((t, e.pin, e.state));
                self.ahead += 1;
            }
            self.pending = match stop {
                Stop::InputRead { .. } => Some((at, Due::Read)),
                Stop::AdcSample { channel } => Some((at, Due::Adc(channel))),
                Stop::Deadline | Stop::Edge => Some((at, Due::Horizon)),
                // CORE1R: kept due at the launch's instant, where the run
                // fails (`core1_launch`).
                Stop::Halt(super::Stop::Core1Launch { entry, .. }) => Some((at, Due::Core1Launch { entry })),
                // PICOWDG: kept due at the reset's own instant
                // (`watchdog_reset`).
                Stop::Halt(super::Stop::WatchdogReset { at_ns }) => Some((self.time_of(at_ns as f64), Due::WatchdogReset)),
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

    /// CORE1R: the message the run fails with once `now` reaches the
    /// instant the program launched core 1 (`CORE1_LAUNCH_REASON` first).
    pub fn core1_launch(&self, now: f64) -> Option<String> {
        match self.pending {
            Some((at, Due::Core1Launch { entry })) if at <= now => Some(format!(
                "{CORE1_LAUNCH_REASON}: the Pico's program launched core 1 (entry {entry:#010x}) at {at} s; the RP2040 model runs core 0 only (release blocker 69)"
            )),
            _ => None,
        }
    }

    /// PICOWDG: the message the run fails with once `now` reaches the
    /// instant of the watchdog reset (`WATCHDOG_RESET_REASON` first).
    pub fn watchdog_reset(&self, now: f64) -> Option<String> {
        match self.pending {
            Some((at, Due::WatchdogReset)) if at <= now => Some(format!(
                "{WATCHDOG_RESET_REASON}: the Pico's watchdog reset it at {at} s; the RP2040 model has no reset (release blocker 74)"
            )),
            _ => None,
        }
    }

    fn show_due(&mut self, now: f64) -> bool {
        let n = self.queued.iter().take_while(|e| e.0 <= now).count();
        let mut changed = false;
        self.ahead = self.ahead.min(self.queued.len() - n);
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
            Due::Core1Launch { entry } => crate::snapshot::HeapBytes::heap_bytes(entry, w),
            Due::WatchdogReset => 0,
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.checkpoint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ahead, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_mark, w); }
        n
    }
}
