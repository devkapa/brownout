//! PICO2C (blocker 69, ruling 61, review R-A): the RP2040's second core.
//!
//! RP2040 Datasheet (build 17/12/2026), "p." the printed page:
//! - 2.3.1 p.28-32: each core has its own CPUID (0 or 1), divider, two
//!   interpolators and RX FIFO; core k's FIFO_WR pushes into the other
//!   core's RX FIFO (2.3.1.4 p.30); the FIFO IRQ of core k is the OR of
//!   VLD, ROE and WOF in its FIFO_ST, on IRQ 15 (core 0) and 16 (core 1).
//! - 2.3.2 p.64: each core has its own NVIC with the same interrupts routed
//!   to it, except the GPIO interrupts (one per bank per core): IO_IRQ_BANK0
//!   (13) to core 1 comes from IO_BANK0's PROC1_INTE/INTF/INTS (Table 284
//!   p.239, `gpiobank.rs`). IO_IRQ_QSPI (14) is the IO_QSPI bank's, whose
//!   interrupt registers the model does not have (it never fires on either
//!   core).
//! - 2.3.3 p.65: the event signals are cross-wired: SEV on one core sets
//!   the other core's event register (sticky until a WFE consumes it).
//! - 2.4.5.1.1 p.77: each core has its own SysTick (and SCR, VTOR, NVIC:
//!   the whole PPB is per core).
//! - 2.8.2 p.132: "both cores start running simultaneously, core 1 goes
//!   into a deep sleep state". Core 1 runs the real boot ROM from its reset
//!   vector (review R-A): bootrom `bootrom_rt0.S` `_start` reads CPUID and
//!   branches to `wait_for_vector`, which sets SCR.SLEEPDEEP, drains its RX
//!   FIFO, pushes a 0 to core 0 and does SEV (`send_and_then`), then WFEs
//!   until core 0 sends the launch sequence `0, 0, 1, VTOR, SP, entry`,
//!   echoing each word. Its timing per word is the ROM's own.
//! - Table 199 p.167: PSM FRCE_OFF.PROC1 holds core 1 in reset; released,
//!   it boots the ROM again.
//!
//! Layout: core 0's state stays in `Rp2040::cpu`/`ppb`/the per-core SIO
//! fields. The parked core's lives in `Rp2040::other`; switching cores swaps
//! them (`switch_to`), so every existing instruction, PPB and SIO path acts
//! on the running core unchanged. `other` is `None` on a bare machine (the
//! rp2040js port the lock-step compares, which has one core); a
//! [`super::board::PicoBoard`] with a boot ROM always has it.
//!
//! Cost: while core 1 sleeps in its WFE, the single-core `step()` runs as
//! before (no per-instruction check). An event that wakes core 1 halts the
//! single-core loop with the internal [`Stop::Core1Wake`]; the board then
//! runs [`crate::mcu::dual::dual_step`] until core 1 sleeps again.

use super::core::{Cpu, SCR_SEVONPEND};
use super::interp::Interpolator;
use super::ppb::Ppb;
use super::sio::{FIFO_DEPTH, FIFO_ST_ROE, FIFO_ST_WOF};
use super::{Rp2040, Stop, CYCLE_NANOS};

/// IO_IRQ_BANK0 and IO_IRQ_QSPI: per core (2.3.2 p.64).
const IRQ_IO_BANK0: u32 = 13;
const IRQ_IO_QSPI: u32 = 14;
/// SIO_IRQ_PROC0; core 1's is the next (Table 81 p.62).
const IRQ_SIO_PROC0: u32 = 15;

/// The state of the core that is not running (module doc).
#[derive(Clone)]
pub struct CoreState {
    pub cpu: Cpu,
    pub ppb: Ppb,
    /// SIO divider: dividend, divisor, quotient, remainder, CSR.
    pub div: [u32; 5],
    pub interp0: Interpolator,
    pub interp1: Interpolator,
    /// This core's RX FIFO, oldest first, and its sticky ROE/WOF.
    pub fifo_rx: [u32; FIFO_DEPTH],
    pub fifo_rx_len: u32,
    pub fifo_sticky: u32,
    /// PICOEXC's per-core request timing (`Rp2040::requests` and friends).
    pub requests: Vec<(u32, f64)>,
    pub before_instruction: (bool, u32, u32),
    pub instruction_nanos: f64,
}

impl CoreState {
    fn new() -> Self {
        let sio = super::sio::Sio::new();
        CoreState {
            cpu: Cpu::new(),
            ppb: Ppb::new(),
            div: [sio.div_dividend, sio.div_divisor, sio.div_quotient, sio.div_remainder, sio.div_csr],
            interp0: Interpolator::new(0),
            interp1: Interpolator::new(1),
            fifo_rx: [0; FIFO_DEPTH],
            fifo_rx_len: 0,
            fifo_sticky: 0,
            requests: Vec::new(),
            before_instruction: (false, 0, 0),
            instruction_nanos: 0.0,
        }
    }
}

impl Rp2040 {
    /// Swaps the running core's state with the parked one's.
    fn swap_cores(&mut self) {
        let Some(o) = self.other.as_deref_mut() else { return };
        std::mem::swap(&mut self.cpu, &mut o.cpu);
        std::mem::swap(&mut self.ppb, &mut o.ppb);
        let s = &mut self.sio;
        std::mem::swap(&mut s.div_dividend, &mut o.div[0]);
        std::mem::swap(&mut s.div_divisor, &mut o.div[1]);
        std::mem::swap(&mut s.div_quotient, &mut o.div[2]);
        std::mem::swap(&mut s.div_remainder, &mut o.div[3]);
        std::mem::swap(&mut s.div_csr, &mut o.div[4]);
        std::mem::swap(&mut s.interp0, &mut o.interp0);
        std::mem::swap(&mut s.interp1, &mut o.interp1);
        std::mem::swap(&mut s.fifo_rx, &mut o.fifo_rx);
        std::mem::swap(&mut s.fifo_rx_len, &mut o.fifo_rx_len);
        std::mem::swap(&mut s.fifo_sticky, &mut o.fifo_sticky);
        std::mem::swap(&mut self.requests, &mut o.requests);
        std::mem::swap(&mut self.before_instruction, &mut o.before_instruction);
        std::mem::swap(&mut self.instruction_nanos, &mut o.instruction_nanos);
        self.active ^= 1;
    }

    /// Makes core `k` the running one (a no-op when it already is, or on a
    /// bare machine).
    pub fn switch_to(&mut self, k: usize) {
        if self.active as usize != k {
            self.swap_cores();
        }
    }

    /// Runs `f` with core `k` running, then switches back.
    pub(crate) fn with_core(&mut self, k: usize, f: impl FnOnce(&mut Self)) {
        if self.active as usize == k || self.other.is_none() {
            f(self);
        } else {
            self.swap_cores();
            f(self);
            self.swap_cores();
        }
    }

    /// The state of core `k`, running or parked.
    fn core_cpu(&self, k: usize) -> Option<&Cpu> {
        if self.active as usize == k {
            Some(&self.cpu)
        } else {
            self.other.as_deref().map(|o| &o.cpu)
        }
    }

    /// Whether core `k` can run an instruction now.
    pub fn core_runnable(&self, k: usize) -> bool {
        if k == 1 && self.core1_held {
            return false;
        }
        self.core_cpu(k).is_some_and(|c| !c.waiting)
    }

    /// Power-on, or core 1 released from PSM FRCE_OFF.PROC1: core 1's
    /// processor (registers, NVIC, SysTick, SCR, VTOR) resets and loads SP
    /// and PC from the boot ROM's vector table (VTOR 0). Its SIO divider,
    /// interpolators and FIFO are the SIO's, which this reset leaves alone.
    pub fn core1_power_on(&mut self) {
        if self.other.is_none() {
            self.other = Some(Box::new(CoreState::new()));
        }
        self.core1_held = false;
        let k = self.active as usize;
        self.switch_to(1);
        self.clock.cancel(super::clock::AlarmId::Systick1);
        self.cpu = Cpu::new();
        self.ppb = Ppb::new();
        self.requests.clear();
        self.before_instruction = (false, 0, 0);
        self.ppb_construct();
        // PICO2C-G: lines still high are pending again (restart.rs).
        self.relatch_lines();
        self.core_reset();
        self.switch_to(k);
        self.core_t[1] = f64::NAN;
    }

    /// PSM FRCE_OFF.PROC1 set: core 1 is held in reset (not runnable, deaf
    /// to events and interrupts) until released.
    pub(crate) fn core1_hold(&mut self) {
        if self.other.is_some() {
            self.core1_held = true;
            self.clock.cancel(super::clock::AlarmId::Systick1);
        }
    }

    /// SEV: sets the other core's event register, or wakes it from a WFE
    /// (consuming the event) (2.3.3 p.65; ARMv6-M WFE).
    pub(crate) fn sev(&mut self) {
        let other_is_held = self.active == 0 && self.core1_held;
        let Some(o) = self.other.as_deref_mut() else { return };
        if other_is_held {
            return;
        }
        if o.cpu.waiting && o.cpu.wfe_wait {
            o.cpu.waiting = false;
            self.halt(Stop::Core1Wake);
        } else {
            o.cpu.event_registered = true;
        }
    }

    /// A peripheral IRQ line reaches the parked core's NVIC too (2.3.2 p.64),
    /// except the per-core GPIO interrupts (`set_core_interrupt`).
    pub(crate) fn fan_out_interrupt(&mut self, irq: u32, value: bool) {
        if irq == IRQ_IO_BANK0 || irq == IRQ_IO_QSPI {
            return;
        }
        self.set_parked_interrupt(irq, value);
    }

    /// A per-core line (IO_IRQ_BANK0) at core `k`'s NVIC only.
    pub(crate) fn set_core_interrupt(&mut self, k: usize, irq: u32, value: bool) {
        if self.active as usize == k {
            self.set_interrupt_one(irq, value);
        } else {
            self.set_parked_interrupt(irq, value);
        }
    }

    /// The line at the parked core's NVIC (none while core 1 is held).
    fn set_parked_interrupt(&mut self, irq: u32, value: bool) {
        if self.active == 0 && self.core1_held {
            return;
        }
        // The parked core's NVIC directly, where `set_interrupt_one` would
        // only change the pending bit: a line falling, a line already pending,
        // or a line this core has not enabled while SEVONPEND is clear (no
        // request to time, no wake, no event: `note_request` and
        // `exception_pended` need an enabled line or SEVONPEND). A parked core
        // never sleeps with a takeable exception pending, so its wake checks
        // would answer as they did. Swapping both cores' state costs about
        // two `Cpu` copies; most lines (USB, timer alarms) are core 0's only.
        if let Some(o) = self.other.as_deref_mut() {
            let bit = 1u32 << (irq & 31);
            if !value {
                o.cpu.pending_interrupts &= !bit;
                return;
            }
            if o.cpu.pending_interrupts & bit != 0 {
                return;
            }
            if o.cpu.enabled_interrupts & bit == 0 && o.cpu.scr & SCR_SEVONPEND == 0 {
                o.cpu.pending_interrupts |= bit;
                o.cpu.interrupts_updated = true;
                return;
            }
        }
        self.swap_cores();
        let was = self.cpu.waiting;
        self.set_interrupt_one(irq, value);
        let woke = was && !self.cpu.waiting;
        self.swap_cores();
        if woke {
            self.halt(Stop::Core1Wake);
        }
    }

    /// FIFO_WR from the running core: into the other core's RX FIFO, or
    /// WOF on this side when it is full (Table 37 p.52). A bare machine has
    /// no core 1 to read it: the word is dropped.
    pub(crate) fn fifo_write(&mut self, value: u32) {
        let Some(o) = self.other.as_deref_mut() else { return };
        if (o.fifo_rx_len as usize) < FIFO_DEPTH {
            o.fifo_rx[o.fifo_rx_len as usize] = value;
            o.fifo_rx_len += 1;
        } else {
            self.sio.fifo_sticky |= FIFO_ST_WOF;
        }
        self.fifo_irq_update();
    }

    /// FIFO_ST.RDY of the running core: the other core's RX FIFO has room.
    pub(crate) fn fifo_tx_ready(&self) -> bool {
        self.other.as_deref().is_none_or(|o| (o.fifo_rx_len as usize) < FIFO_DEPTH)
    }

    /// Drives SIO_IRQ_PROC0/1 from each core's FIFO_ST (2.3.1.4 p.30).
    pub(crate) fn fifo_irq_update(&mut self) {
        let level = |rx_len: u32, sticky: u32| rx_len > 0 || sticky & (FIFO_ST_ROE | FIFO_ST_WOF) != 0;
        let a = self.active as usize;
        let mut lv = self.fifo_irq;
        lv[a] = level(self.sio.fifo_rx_len, self.sio.fifo_sticky);
        if let Some(o) = self.other.as_deref() {
            lv[1 - a] = level(o.fifo_rx_len, o.fifo_sticky);
        }
        for (k, &l) in lv.iter().enumerate() {
            if l != self.fifo_irq[k] {
                self.fifo_irq[k] = l;
                self.set_interrupt(IRQ_SIO_PROC0 + k as u32, l);
            }
        }
    }

    /// Entering the interleave from the single-core loop, where the running
    /// core's time is the clock: each runnable core starts at the clock.
    pub fn dual_enter(&mut self) {
        let now = self.clock.nanos;
        for k in 0..2 {
            self.core_t[k] = if self.core_runnable(k) { now } else { f64::NAN };
        }
    }

    /// One turn of the two-core interleave (`mcu::dual`), with the
    /// scheduled inputs and the host turn of a single-core `step()`.
    /// Returns false, running nothing, when both cores sleep.
    pub fn step_dual(&mut self) -> bool {
        self.apply_due_inputs();
        let ran = crate::mcu::dual::dual_step(self);
        let cut_short = matches!(self.stop, Some(s) if !s.step_completed());
        if ran && !cut_short {
            self.finish_step();
        }
        ran
    }
}

impl crate::mcu::dual::DualCore for Rp2040 {
    fn runnable(&self, k: usize) -> bool {
        self.core_runnable(k)
    }
    fn time(&self, k: usize) -> f64 {
        self.core_t[k]
    }
    fn set_time(&mut self, k: usize, t: f64) {
        self.core_t[k] = t;
    }
    fn switch_to(&mut self, k: usize) {
        Rp2040::switch_to(self, k);
    }
    fn step_active(&mut self) -> Option<f64> {
        // As `step()`: a stop that cuts the instruction short puts the core
        // back as it was before it.
        let before = self.cpu.clone();
        let cycles = self.execute_instruction();
        if let Some(stop) = self.stop {
            if !stop.step_completed() {
                self.cpu = before;
                return None;
            }
        }
        Some(cycles as f64 * CYCLE_NANOS)
    }
    fn now(&self) -> f64 {
        self.clock.nanos
    }
    fn tick_to(&mut self, t: f64) {
        self.clock_tick_to(t);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for CoreState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cpu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ppb, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.div, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.interp0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.interp1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fifo_rx, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fifo_rx_len, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fifo_sticky, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.requests, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.before_instruction, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.instruction_nanos, w); }
        n
    }
}
