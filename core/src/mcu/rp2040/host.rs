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
//! The host's reset (PICO2C-H): the run-ahead may stand past the instant
//! the circuit resets the board. Whatever the interrupt inputs, the host
//! keeps a reset base: the board at a recent run-ahead's start (refreshed
//! every `REFRESH_NANOS` of board time or `REFRESH_LOG` entries) and a log
//! of every run and every input given since. A reset restores the base and
//! replays the log to the reset's instant (the same runs and inputs, so the
//! same program), so SRAM, flash and the USB DPRAM hold what they held
//! there and nothing the program did after it survives.
//!
//! Power: an unpowered board does not run and its clock is lost, so on
//! power-up its time resumes at the power-up instant (as the AVR host).

use super::board::{BoardSnapshot, PicoBoard, Stop, GPIO_PINS};
use super::sio::{PIN_HIGH, PIN_LOW};

/// The longest the board runs ahead without a stop (1 ms of simulated
/// time), as the AVR host's HORIZON_CYCLES.
pub const HORIZON: f64 = 1e-3;

/// PICO2C-H: the reset base is taken afresh at a run-ahead's start once it
/// is this old (board ns) or its log this long, so a reset replays at most
/// about this much program (module doc). PICO2C-I: a base is a clone of
/// the machine (its SRAM shared page by page, R7), and a fresh one at every
/// 1 ms run-ahead cost a one-core program 31-44 M counted work units per
/// corpus run (blink +3.7 %). The replay is the same program however old
/// the base, so the reset stays at its instant; only a reset's own cost
/// (at most about 64 ms of program replayed) grows.
const REFRESH_NANOS: f64 = 64e6;
/// PICO2C-I: one pass of `service`'s loop logs at most a level set, an ADC
/// value and a run after the staleness check, so a base refreshed at this
/// length never fills its in-place log (`Log`).
const REFRESH_LOG: usize = LOG_INLINE - 2;
const LOG_INLINE: usize = 64;

/// PICO2C-H: what the host did to the board since the reset base, in order.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Given {
    /// `PicoBoard::run(end)`.
    Run(f64),
    /// `give_levels`: the GPIOs in the mask set to the bits' levels, in pin
    /// order.
    Levels(u32, u32),
    /// `PicoBoard::set_adc(channel, counts)`.
    Adc(u32, f64),
}

/// PICO2C-I: the reset base's log, held in place so the kernel's clones of
/// the host (a family snapshot, a journal pre-image: one per run-ahead or
/// so) copy it with the host and allocate nothing for it, where a `Vec`
/// cost each clone an allocation. `spill` holds entries past `LOG_INLINE`,
/// which the refresh rule (`REFRESH_LOG`) never makes; it is there so the
/// replay can never miss one.
#[derive(Clone)]
struct Log {
    inline: [Given; LOG_INLINE],
    len: usize,
    spill: Vec<Given>,
}

impl Log {
    fn new() -> Self {
        Log { inline: [Given::Run(0.0); LOG_INLINE], len: 0, spill: Vec::new() }
    }

    fn len(&self) -> usize {
        self.len + self.spill.len()
    }

    fn push(&mut self, g: Given) {
        if self.len < LOG_INLINE {
            self.inline[self.len] = g;
            self.len += 1;
        } else {
            self.spill.push(g);
        }
    }

    fn truncate(&mut self, n: usize) {
        if n <= LOG_INLINE {
            self.len = self.len.min(n);
            self.spill.clear();
        } else {
            self.spill.truncate(n - LOG_INLINE);
        }
    }

    fn iter(&self) -> impl Iterator<Item = &Given> {
        self.inline[..self.len].iter().chain(self.spill.iter())
    }
}

/// PICO2C-H: the board at a run-ahead's start and what was given to it
/// since (module doc). The board is shared (`Rc`): it never changes once
/// taken, so the kernel's family snapshots and journal pre-images (clones
/// of the host) copy only the log.
#[derive(Clone)]
struct ResetBase {
    board: std::rc::Rc<BoardSnapshot>,
    nanos: f64,
    log: Log,
    /// Where the current run-ahead's `Run` is in `log` (a rewind for an
    /// interrupt input takes that run back).
    run_mark: usize,
}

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
    /// The board at the current run-ahead's start, taken while it has an
    /// interrupt input (module doc).
    checkpoint: Option<BoardSnapshot>,
    /// How many of `queued`'s last entries the current run-ahead made.
    ahead: usize,
    /// W7-R7e: the board clock (ns) the CDC text is drained through; a
    /// rewind's replay remakes bytes up to here, which are not given again.
    serial_mark: f64,
    /// PICO2C-H: the host's reset brings the board back to its instant from
    /// here (module doc).
    reset_base: Option<ResetBase>,
    /// PICO2C-I (R-E): RUN reads low: the chip is held in reset (`hold`).
    held: bool,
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
        PicoHost { board, origin_nanos, origin_time: start, pending: None, queued: Vec::new(), shown, off: false, checkpoint: None, ahead: 0, serial_mark: f64::NEG_INFINITY, reset_base: None, held: false }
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
        let (mut mask, mut levels) = (0u32, 0u32);
        for pin in 0..GPIO_PINS {
            let drive = self.board.drive_state(pin);
            if drive == PIN_HIGH || drive == PIN_LOW {
                continue;
            }
            // PICO2C-I: only a level that changed the board is logged: one
            // that did not changes nothing in the replay either (the board
            // stands as it stood then), and logging every read's levels
            // cost a one-core program work per read.
            if let Some(l) = level(pin) {
                if self.board.set_input(pin, l) {
                    mask |= 1 << pin;
                    levels |= u32::from(l) << pin;
                }
            }
        }
        if mask != 0 {
            self.log(Given::Levels(mask, levels));
        }
    }

    fn log(&mut self, g: Given) {
        if let Some(base) = self.reset_base.as_mut() {
            base.log.push(g);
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
        if let Some(base) = self.reset_base.as_mut() {
            base.log.truncate(base.run_mark);
            base.log.push(Given::Run(end));
        }
        // The run-ahead made no stop before `now` (its first is past it),
        // so the replay to `now` makes none either.
        let _ = self.board.run(end);
        for e in self.board.take_edges() {
            let t = self.time_of(e.nanos).max(now);
            self.queued.push((t, e.pin, e.state));
        }
        true
    }

    /// PICO2C-G: the host resets the board at `now` (R-E): a RUN pulse, or
    /// with `upload` the boot ROM's reboot after a UF2 write. PICO2C-H: a
    /// board that ran past `now` is first brought back to `now` from its
    /// reset base (module doc): the log's runs and inputs again, the run
    /// that crossed `now` cut there (it made no stop before `now`, so it is
    /// the run it made). What it ran past `now` (edges, CDC bytes, stores)
    /// is gone, and its clock goes on from the reset at `now`.
    pub fn reset(&mut self, now: f64, upload: bool) {
        let end = self.nanos_at(now);
        if self.board.nanos() > end {
            let base = self.reset_base.take().expect("every run-ahead starts from a reset base");
            self.board.restore(&base.board);
            for g in base.log.iter() {
                match *g {
                    // An earlier run stopped at or before `now` (the next
                    // started there), so the cut changes none but the last.
                    Given::Run(e) => {
                        let _ = self.board.run(e.min(end));
                        if self.board.nanos() >= end {
                            break;
                        }
                    }
                    Given::Levels(mask, levels) => {
                        for pin in (0..GPIO_PINS).filter(|p| mask & (1 << p) != 0) {
                            self.board.set_input(pin, levels & (1 << pin) != 0);
                        }
                    }
                    Given::Adc(ch, v) => self.board.set_adc(ch as usize, v),
                }
            }
        }
        self.reset_base = None;
        self.board.take_edges();
        self.board.drop_serial_after(end);
        self.queued.retain(|e| e.0 <= now);
        self.ahead = 0;
        self.checkpoint = None;
        self.board.host_reset(upload);
        self.origin_nanos = self.board.nanos();
        self.origin_time = now;
        for e in self.board.take_edges() {
            self.queued.push((now, e.pin, e.state));
        }
        // Run on from `now`, the levels there given first; a chip held in
        // reset runs nothing until RUN is released (`hold`).
        self.pending = if self.held { None } else { Some((now, Due::Read)) };
    }

    /// PICO2C-I (R-E): RUN read low (`held`) or high at `now`. RUN "Reset
    /// when driven low, run when driven high" (DS 1.4.2 Table 1 p.13), a
    /// global asynchronous reset: going low resets the whole chip at `now`
    /// (as `reset`, the run pulse: the board brought back to `now`, pins
    /// let go to their reset pulls) and runs neither core while it stays
    /// low; going high resets it again at `now` (nothing ran in between),
    /// so the program boots from the release instant.
    pub fn hold(&mut self, now: f64, held: bool) {
        if held != self.held {
            self.held = held;
            self.reset(now, false);
        }
    }

    pub fn run_held(&self) -> bool {
        self.held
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
        if self.held {
            // PICO2C-I: held in reset, the board does not run; the pins it
            // let go at the hold are shown.
            return self.show_due(now);
        }
        if self.rewind_for_inputs(now, &level) {
            // The board stands at `now`: give it the levels there, then run
            // ahead afresh.
            self.pending = Some((now, Due::Read));
        }
        let mut changed = self.show_due(now);
        loop {
            match self.pending {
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
                            self.log(Given::Adc(ch, v));
                        }
                    }
                }
                Some(_) => break,
                None => {}
            }
            let end = self.nanos_at(now + HORIZON);
            self.checkpoint = if self.board.interrupt_inputs() != 0 { Some(self.board.snapshot()) } else { None };
            let stale = self.reset_base.as_ref().is_none_or(|b| self.board.nanos() - b.nanos >= REFRESH_NANOS || b.log.len() >= REFRESH_LOG);
            if stale {
                let board = match &self.checkpoint {
                    Some(c) => c.clone(),
                    None => self.board.snapshot(),
                };
                self.reset_base = Some(ResetBase { board: std::rc::Rc::new(board), nanos: self.board.nanos(), log: Log::new(), run_mark: 0 });
            }
            if let Some(base) = self.reset_base.as_mut() {
                base.run_mark = base.log.len();
                base.log.push(Given::Run(end));
            }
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

impl crate::snapshot::HeapBytes for Given {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Given::Run(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Given::Levels(f0, f1) => crate::snapshot::HeapBytes::heap_bytes(f0, w) + crate::snapshot::HeapBytes::heap_bytes(f1, w),
            Given::Adc(f0, f1) => crate::snapshot::HeapBytes::heap_bytes(f0, w) + crate::snapshot::HeapBytes::heap_bytes(f1, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Log {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inline, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.len, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.spill, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ResetBase {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nanos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.log, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.run_mark, w); }
        n
    }
}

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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.checkpoint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ahead, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_mark, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reset_base, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held, w); }
        n
    }
}
