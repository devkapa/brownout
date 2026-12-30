//! RP2040 emulator, ported from rp2040js 1.3.3 (MIT, Uri Shaked and
//! contributors; see NOTICE). Upstream: `src/rp2040.ts` (the machine and the
//! memory map) and `src/simulator.ts` (the step loop).
//!
//! Package R1 (plan-1.0.0 section 4.2): the Cortex-M0+ core (`core.rs`), the
//! bus and memory map (`bus.rs`), the PPB with the NVIC and SysTick
//! (`ppb.rs`), and SIO with the divider, spinlocks and interpolators
//! (`sio.rs`, `interp.rs`). The clock and Timer32 (`clock.rs`) are the parts
//! of rp2040js's clock and timer utilities SysTick needs.
//!
//! The port is behaviour-exact against the reference, quirks included: the
//! lock-step harness (`scripts/rp2040-lockstep.mjs`) holds it to zero
//! divergence, so where rp2040js departs from ARMv6-M the port departs the
//! same way, and the unit tests name each such place (`tests.rs`,
//! "reference quirk").
//!
//! Package R2 (the small system blocks every boot touches): clocks, xosc,
//! resets, psm, tbman, syscfg, sysinfo, busctrl and the unimplemented stubs
//! (`periph.rs`), the timer and watchdog (`timer.rs`), the RTC (`rtc.rs`)
//! and the IO and pad banks (`gpiobank.rs`).
//!
//! Every peripheral not yet ported (SSI, the UARTs, SPI, I2C, ADC, PWM, DMA,
//! PIO, the USB controller and its DPRAM hook) halts the machine at its
//! first access with a [`Stop`] naming it, instead of guessing at its
//! behaviour.

#[cfg(feature = "rp2040-test")]
pub mod abi;
pub mod adc;
pub mod board;
pub mod bus;
pub mod clock;
pub mod core;
pub mod dma;
pub mod dualcore;
pub mod gpiobank;
pub mod host;
pub mod i2c;
pub mod interp;
pub mod periph;
pub mod pio;
pub mod ppb;
pub mod pwm;
pub mod restart;
pub mod rtc;
pub mod sio;
pub mod snap;
pub mod spi;
pub mod ssi;
pub mod timer;
pub mod uart;
pub mod usb;

#[cfg(test)]
mod r2_tests;
#[cfg(test)]
mod r2_upstream_tests;
#[cfg(test)]
mod r3_tests;
#[cfg(test)]
mod r4_tests;
#[cfg(test)]
mod r5_tests;
#[cfg(test)]
mod r6_tests;
#[cfg(test)]
mod r7_tests;
#[cfg(test)]
mod r7c_tests;
#[cfg(all(test, feature = "avr"))]
mod r7_kernel_tests;
#[cfg(all(test, feature = "avr"))]
mod r7d_tests;
#[cfg(all(test, feature = "avr"))]
mod r7e_tests;
#[cfg(all(test, feature = "avr"))]
mod r7g_tests;
#[cfg(test)]
mod sleep_tests;
#[cfg(test)]
mod exc_tests;
#[cfg(test)]
mod core1_tests;
#[cfg(test)]
mod watchdog_tests;
#[cfg(test)]
mod reset_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod upstream_tests;

use self::clock::Clock;
use self::core::Cpu;
use self::periph::Periph;
use self::ppb::Ppb;
use self::sio::Sio;

pub const BOOTROM_WORDS: usize = 4 * 1024;
pub const SRAM_BYTES: usize = 264 * 1024;
pub const FLASH_BYTES: usize = 16 * 1024 * 1024;
pub const DPRAM_BYTES: usize = 4 * 1024;

/// rp2040js's Simulator: 125 MHz, so one cycle is exactly 8 ns.
pub const CYCLE_NANOS: f64 = 8.0;

/// Why the machine stopped. Everything except `Break` and `Idle` cuts the
/// instruction that hit it short (the reference either throws there or runs
/// code R1 does not port): the step does not count, the core is put back as
/// it was before that instruction, and the clock does not advance. Memory
/// the instruction wrote before the stop keeps the write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// First access to a peripheral R1 does not port.
    Peripheral { name: &'static str, address: u32, write: bool },
    /// A write to the USB DPRAM, which calls the USB controller (R4).
    UsbDpram { address: u32 },
    /// A misaligned 32-bit read: rp2040js's logger throws on it.
    UnalignedRead { address: u32 },
    /// A DataView access past the end of a memory: rp2040js throws a
    /// RangeError there.
    OutOfRange { address: u32 },
    /// R7: an input read while the board's input trap is armed
    /// (`Rp2040::input_trap`): SIO GPIO_IN or GPIO_HI_IN, or an IO_BANK0
    /// GPIOn_STATUS. The instruction is cut short, so the host can set the
    /// levels it will read at this instant and run it again.
    InputRead { address: u32 },
    /// R7: the ADC's sample alarm is due while the ADC trap is armed
    /// (`Rp2040::adc_trap`). The step completed; the clock stands AT the
    /// sample instant with the alarm not yet fired, and the rest of the
    /// step's tick waits in `tick_resume` (`Rp2040::resume_tick`).
    AdcSample,
    /// BKPT or UDF: the reference calls `onBreak`, which the Simulator
    /// treats as stop. The instruction completed.
    Break { code: u32 },
    /// WFI/WFE with no alarm left to wake it: the reference would spin on a
    /// zero-length tick forever. Nothing executed.
    Idle,
    /// PICO2C (blocker 69): internal, never a halt. An event (SEV, an
    /// interrupt, a release from reset) made the sleeping core 1 runnable:
    /// the board leaves the single-core loop for the two-core interleave
    /// (`dualcore.rs`). The step completed.
    Core1Wake,
}

impl Stop {
    /// Whether the step that hit this stop completed as the reference's did.
    pub fn step_completed(&self) -> bool {
        matches!(self, Stop::Break { .. } | Stop::Idle | Stop::AdcSample | Stop::Core1Wake)
    }
}

/// The write a halting peripheral access would have made: the register
/// offset within the block, the atomic alias (0 normal, 1 XOR, 2 SET,
/// 3 CLEAR) and the 32-bit value the reference passes on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PeripheralWrite {
    pub offset: u32,
    pub atomic: u32,
    pub value: u32,
}

/// A host input applied at a fixed cycle count (clock nanos / 8), before the
/// first step that starts at or after it, on both sides of the harness.
#[derive(Clone, Copy, Debug)]
pub struct ScheduledInput {
    pub at_cycle: f64,
    pub pin: u32,
    pub level: bool,
}

/// A scripted host input of the R6 blocks: kind 0 sets ADC channel `a` to
/// `b` (raw counts), kind 1 feeds byte `b` to UART `a`.
#[derive(Clone, Copy, Debug)]
pub struct ScheduledHost {
    pub at_cycle: f64,
    pub kind: u32,
    pub a: f64,
    pub b: f64,
}

/// REPL bytes the host feeds the CDC at a fixed cycle count, like a pin input.
#[derive(Clone, Debug)]
pub struct ScheduledRepl {
    pub at_cycle: f64,
    pub bytes: Vec<u8>,
}

/// One change of a GPIO's drive state, as rp2040js's pin listeners see it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PinEvent {
    pub pin: u32,
    pub state: u32,
    pub nanos: f64,
}

#[derive(Clone)]
pub struct Rp2040 {
    pub cpu: Cpu,
    /// W7-R7c: shared by every clone (written only by `load_bootrom`).
    pub bootrom: std::rc::Rc<Vec<u32>>,
    /// W7-R7c: copy-on-write pages (`snap::Sram`).
    pub sram: snap::Sram,
    /// R7: SRAM pages (`snap::PAGE` bytes) stored to since the last
    /// snapshot or restore, one bit each; the delta snapshot copies only
    /// these. Every bus store marks its page; code that writes `sram`
    /// directly must call `mark_sram_dirty`.
    pub sram_dirty: [u64; 2],
    /// R7: the flash image, shared with the load-time table and every
    /// snapshot until the first write here copies it (copy-on-write).
    pub flash: std::rc::Rc<Vec<u8>>,
    /// R7: 4 KB flash pages written since the image was loaded (the bus and
    /// the loaders after `snap::seal_flash`); a snapshot keeps only these.
    pub flash_written: std::collections::BTreeSet<u32>,
    /// R7: when set, an input read halts with [`Stop::InputRead`].
    pub input_trap: bool,
    /// GATE3J: when set (every `PicoBoard`, as classic rp2040.ts wraps
    /// rp2040js), a pin's input buffer follows what it drives and a level
    /// latches an edge only when it changes ([`Rp2040::board_set_input_value`]).
    /// Clear, the machine is rp2040js as the lock-step runs it.
    pub pad_loopback: bool,
    /// R7: when set, the ADC sample alarm halts with [`Stop::AdcSample`].
    pub adc_trap: bool,
    /// R7: the clock target of a tick an ADC trap cut short.
    pub tick_resume: Option<f64>,
    /// 4 KB flash pages written through the bus or a loader since the last
    /// flash hash; the harness hashes only these between full hashes.
    pub flash_dirty: std::collections::BTreeSet<u32>,
    pub dpram: Vec<u8>,
    pub clock: Clock,
    pub ppb: Ppb,
    /// PICOEXC: (exception number, ns) of each request raised since the last
    /// instruction that could preempt when raised (`note_request`).
    pub requests: Vec<(u32, f64)>,
    /// PICOEXC: (PRIMASK, IPSR, NVIC enables) and the start time of the last
    /// instruction run.
    pub before_instruction: (bool, u32, u32),
    pub instruction_nanos: f64,
    /// PICOEXC: the time a scheduled input applied late was due at.
    pub raise_nanos: Option<f64>,
    pub sio: Sio,
    pub periph: Periph,
    pub stop: Option<Stop>,
    pub peripheral_write: Option<PeripheralWrite>,
    /// Count of accesses the reference only logs a warning for (invalid
    /// addresses, unimplemented opcodes). Not part of the compared state.
    pub warnings: u64,
    pub steps: u64,
    pub inputs: Vec<ScheduledInput>,
    pub repl_inputs: Vec<ScheduledRepl>,
    pub host_inputs: Vec<ScheduledHost>,
    pub pin_events: Vec<PinEvent>,
    /// When non-zero, [`Rp2040::pio_host_turn`] runs after every this-many
    /// completed steps: the stand-in for the host event loop the harness
    /// uses on both sides (0: the host calls it itself).
    pub host_turn_steps: u64,
    /// W7-R7c: the PIO runs in simulated time from its clock dividers and
    /// enable bits (`pio.rs`, "Simulated time"); off, it is rp2040js's
    /// host-turn reference mode, which the lock-step uses.
    pub pio_sim_time: bool,
    /// W7-R7c: the sys clock of the next PIO clock-enable pulse of any
    /// enabled machine (`u64::MAX`: none, or reference mode).
    pub pio_next_cycle: u64,
    /// PICO2C: the parked core's state (`dualcore.rs`); `None` on a bare
    /// machine, which has core 0 only.
    pub other: Option<Box<dualcore::CoreState>>,
    /// PICO2C: the core whose state is in `cpu`/`ppb`/the SIO (0 or 1).
    pub active: u8,
    /// PICO2C: each core's local time in ns (`mcu::dual`), NaN once seen
    /// asleep.
    pub core_t: [f64; 2],
    /// PICO2C: core 1 held in reset by PSM FRCE_OFF.PROC1.
    pub core1_held: bool,
    /// PICO2C: the levels of SIO_IRQ_PROC0/1 last driven.
    pub fifo_irq: [bool; 2],
}

impl Default for Rp2040 {
    fn default() -> Self {
        Self::new()
    }
}

impl Rp2040 {
    /// `new RP2040()`: every block constructed, then `reset()`, which reads
    /// the vectors from the (still empty) boot ROM.
    pub fn new() -> Self {
        let mut m = Rp2040 {
            cpu: Cpu::new(),
            bootrom: std::rc::Rc::new(vec![0; BOOTROM_WORDS]),
            sram: snap::Sram::new(),
            sram_dirty: [!0; 2],
            flash: std::rc::Rc::new(vec![0; FLASH_BYTES]),
            flash_written: Default::default(),
            input_trap: false,
            pad_loopback: false,
            adc_trap: false,
            tick_resume: None,
            flash_dirty: Default::default(),
            dpram: vec![0; DPRAM_BYTES],
            clock: Clock::new(),
            ppb: Ppb::new(),
            sio: Sio::new(),
            periph: Periph::new(),
            stop: None,
            peripheral_write: None,
            warnings: 0,
            steps: 0,
            inputs: Vec::new(),
            repl_inputs: Vec::new(),
            host_inputs: Vec::new(),
            pin_events: Vec::new(),
            host_turn_steps: 0,
            requests: Vec::new(),
            before_instruction: (false, 0, 0),
            instruction_nanos: 0.0,
            raise_nanos: None,
            pio_sim_time: false,
            pio_next_cycle: u64::MAX,
            other: None,
            active: 0,
            core_t: [0.0, f64::NAN],
            core1_held: false,
            fifo_irq: [false; 2],
        };
        m.dma_reset_channels();
        m.ppb_construct();
        m.reset();
        // Nothing listens to the pins while the reference constructs itself.
        m.pin_events.clear();
        m
    }

    /// `RP2040.reset()`: the core reloads SP and PC from the vector table
    /// and zeroes its cycle count, the PWM block resets, and flash is erased.
    pub fn reset(&mut self) {
        self.core_reset();
        // The real PWM reset. Its visible side effect on the pins is the
        // reference's GPIO1 quirk (see pwm.rs).
        self.pwm_reset();
        std::rc::Rc::make_mut(&mut self.flash).fill(0xff);
    }

    /// Marks the SRAM bytes `[off, off + len)` as stored to (R7 delta
    /// snapshots).
    #[inline]
    pub fn mark_sram_dirty(&mut self, off: usize, len: usize) {
        if len == 0 {
            return;
        }
        let first = off / snap::PAGE;
        let last = (off + len - 1) / snap::PAGE;
        for p in first..=last.min(snap::SRAM_PAGES - 1) {
            self.sram_dirty[p >> 6] |= 1u64 << (p & 63);
        }
    }

    /// The flash image for writing: copies it out of the shared load-time
    /// table on the first write, and records the pages `[off, off + len)`
    /// as written since load.
    pub fn flash_mut(&mut self, off: usize, len: usize) -> &mut Vec<u8> {
        if len > 0 {
            for p in (off >> 12)..=((off + len - 1) >> 12) {
                self.flash_written.insert(p as u32);
            }
        }
        std::rc::Rc::make_mut(&mut self.flash)
    }

    /// `RP2040.loadBootrom()`.
    pub fn load_bootrom(&mut self, words: &[u32]) {
        let n = words.len().min(BOOTROM_WORDS);
        std::rc::Rc::make_mut(&mut self.bootrom)[..n].copy_from_slice(&words[..n]);
        self.reset();
    }

    pub(crate) fn halt(&mut self, stop: Stop) {
        // A real stop replaces the internal wake (the board finds core 1
        // runnable on its own at its next call).
        if self.stop.is_none() || self.stop == Some(Stop::Core1Wake) {
            self.stop = Some(stop);
        }
    }

    /// Applies every scheduled input due at the current clock cycle, in the
    /// order they were scheduled.
    ///
    /// The empty check is inlined into `step` and the work kept out of line:
    /// left to the compiler, a second caller of `step` (the two-core
    /// interleave) moved the whole function out of line, a call on every
    /// instruction (PICO2C cost check, pico-corpus button-pullup +2.9 %).
    #[inline(always)]
    fn apply_due_inputs(&mut self) {
        if self.inputs.is_empty() && self.repl_inputs.is_empty() && self.host_inputs.is_empty() {
            return;
        }
        self.apply_due_inputs_now();
    }

    #[inline(never)]
    fn apply_due_inputs_now(&mut self) {
        let now_cycle = self.clock.nanos / CYCLE_NANOS;
        let mut i = 0;
        while i < self.inputs.len() {
            if self.inputs[i].at_cycle <= now_cycle {
                let inp = self.inputs.remove(i);
                self.raised_at(inp.at_cycle);
                self.set_input_value(inp.pin, inp.level);
            } else {
                i += 1;
            }
        }
        let mut i = 0;
        while i < self.repl_inputs.len() {
            if self.repl_inputs[i].at_cycle <= now_cycle {
                let inp = self.repl_inputs.remove(i);
                self.raised_at(inp.at_cycle);
                self.cdc_send(&inp.bytes);
            } else {
                i += 1;
            }
        }
        let mut i = 0;
        while i < self.host_inputs.len() {
            if self.host_inputs[i].at_cycle <= now_cycle {
                let inp = self.host_inputs.remove(i);
                self.raised_at(inp.at_cycle);
                if inp.kind == 0 {
                    self.adc_set_channel(inp.a as usize, inp.b);
                } else {
                    self.uart_feed_byte(inp.a as usize, inp.b as u8);
                }
            } else {
                i += 1;
            }
        }
        self.raise_nanos = None;
    }

    /// PICOEXC: a running core's requests from a scheduled input date from the
    /// cycle it was due at (mid-instruction), not the boundary that applies it.
    fn raised_at(&mut self, at_cycle: f64) {
        self.raise_nanos = (!self.cpu.waiting).then(|| (at_cycle * CYCLE_NANOS).max(self.instruction_nanos));
    }

    /// The earliest cycle any scheduled input is due at.
    fn next_input_cycle(&self) -> Option<f64> {
        self.inputs
            .iter()
            .map(|i| i.at_cycle)
            .chain(self.repl_inputs.iter().map(|i| i.at_cycle))
            .chain(self.host_inputs.iter().map(|i| i.at_cycle))
            .fold(None, |m: Option<f64>, c| Some(m.map_or(c, |m| m.min(c))))
    }

    /// One iteration of rp2040js's `Simulator.execute` loop: a waiting core
    /// fast-forwards the clock to the next alarm; otherwise one instruction
    /// runs and the clock advances by its cycles.
    pub fn step(&mut self) {
        self.apply_due_inputs();
        if self.cpu.waiting {
            if self.clock.alarms.is_empty() {
                // Nothing is scheduled, but a host input still to come wakes
                // the machine: the clock jumps to it (the wrapper idles its
                // time budget out the same way) and the next step applies it.
                match self.next_input_cycle() {
                    Some(c) if c * CYCLE_NANOS > self.clock.nanos => {
                        let dn = c * CYCLE_NANOS - self.clock.nanos;
                        self.clock_tick(dn);
                        self.finish_step();
                        return;
                    }
                    _ => {
                        self.halt(Stop::Idle);
                        return;
                    }
                }
            }
            let dn = self.clock.nanos_to_next_alarm();
            self.clock_tick(dn);
        } else {
            // A stop that cuts an instruction short leaves the core as it was
            // before it, so the machine halts on a state the reference also
            // reaches (it would go on to run that instruction).
            let before = self.cpu.clone();
            let cycles = self.execute_instruction();
            if let Some(stop) = self.stop {
                if !stop.step_completed() {
                    self.cpu = before;
                    return;
                }
            }
            self.clock_tick(cycles as f64 * CYCLE_NANOS);
        }
        self.finish_step();
    }

    /// Counts a completed step and, when the host turn is automatic, takes
    /// it at the step boundary.
    fn finish_step(&mut self) {
        self.steps += 1;
        if self.host_turn_steps != 0 && self.steps % self.host_turn_steps == 0 {
            self.pio_host_turn();
        }
    }

    /// Runs up to `max_steps` steps; returns how many completed.
    pub fn run(&mut self, max_steps: u64) -> u64 {
        let start = self.steps;
        while self.steps - start < max_steps && self.stop.is_none() {
            self.step();
        }
        self.steps - start
    }

    /// `SimulationClock.tick`: fires every alarm due by the target time, each
    /// at its own time, then lands on the target.
    pub fn clock_tick(&mut self, delta_nanos: f64) {
        let target = self.clock.nanos + delta_nanos;
        self.clock_tick_to(target);
    }

    fn clock_tick_to(&mut self, target: f64) {
        loop {
            let alarm = self.clock.alarms.first().copied();
            // W7-R7c: simulated-time PIO pulses, in time order with the
            // alarms (a pulse first on a tie). A pulse that wakes the
            // sleeping core ends the tick at its instant.
            if self.pio_next_cycle != u64::MAX {
                let pulse = self.pio_next_cycle as f64 * CYCLE_NANOS;
                if pulse <= target && alarm.is_none_or(|(_, at)| pulse <= at) {
                    if self.pio_pulse() {
                        return;
                    }
                    continue;
                }
            }
            let Some((id, at)) = alarm else { break };
            if at > target {
                break;
            }
            if self.adc_trap && id == clock::AlarmId::AdcSample {
                self.clock.nanos = at;
                self.tick_resume = Some(target);
                self.halt(Stop::AdcSample);
                return;
            }
            self.clock.alarms.remove(0);
            self.clock.nanos = at;
            if self.fire_alarm(id) {
                // PICO2C-F: a watchdog reset restarted the cores at this
                // instant; they run on from it, so the tick ends here.
                return;
            }
        }
        self.clock.nanos = target;
    }

    /// R7: after an [`Stop::AdcSample`], fires the sample alarm the trap
    /// held (the host has set the channel by now), then finishes the tick it
    /// cut short, trap armed again for any later sample.
    pub fn resume_tick(&mut self) {
        let Some(target) = self.tick_resume.take() else { return };
        if let Some(&(id, at)) = self.clock.alarms.first() {
            if id == clock::AlarmId::AdcSample && at <= target {
                self.clock.alarms.remove(0);
                self.clock.nanos = at;
                self.fire_alarm(id);
            }
        }
        self.clock_tick_to(target);
    }

    /// Fires alarm `id`; true when it reset a core (the watchdog's, or
    /// AIRCR.SYSRESETREQ's).
    fn fire_alarm(&mut self, id: clock::AlarmId) -> bool {
        // R7: only an instruction's read is the host's turn. An alarm's bus
        // read (a DMA transfer) reads the levels the circuit last set; a
        // trap there would cut no instruction short and report a read no
        // instruction made.
        let trap = std::mem::replace(&mut self.input_trap, false);
        let reset = match id {
            clock::AlarmId::Watchdog => self.watchdog_alarm_fired(),
            clock::AlarmId::WatchdogForce => self.watchdog_system_reset(),
            clock::AlarmId::CoreReset(k) => self.core_reset_request(k as usize),
            _ => {
                self.fire_alarm_untrapped(id);
                false
            }
        };
        self.input_trap = trap;
        reset
    }

    fn fire_alarm_untrapped(&mut self, id: clock::AlarmId) {
        match id {
            clock::AlarmId::Systick => self.with_core(0, |m| m.systick_alarm_fired()),
            clock::AlarmId::Systick1 => self.with_core(1, |m| m.systick_alarm_fired()),
            clock::AlarmId::Timer(i) => self.timer_alarm_fired(i as usize),
            clock::AlarmId::Watchdog | clock::AlarmId::WatchdogForce | clock::AlarmId::CoreReset(_) => {
                unreachable!("fire_alarm handles the reset alarms")
            }
            clock::AlarmId::UsbRead(i) => self.usb_read_alarm_fired(i as usize),
            clock::AlarmId::UsbWrite(i) => self.usb_write_alarm_fired(i as usize),
            clock::AlarmId::UsbReset => self.usb_reset_alarm_fired(),
            clock::AlarmId::UsbSof => self.usb_generate_sof(),
            clock::AlarmId::Dma(i) => self.dma_transfer_alarm_fired(i as usize),
            clock::AlarmId::Pwm(i) => self.pwm_alarm_fired(i as usize),
            clock::AlarmId::AdcSample => self.adc_sample_alarm_fired(),
            clock::AlarmId::AdcMulti => self.adc_multi_alarm_fired(),
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Stop {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Stop::Peripheral { name, address, write } => crate::snapshot::HeapBytes::heap_bytes(name, w) + crate::snapshot::HeapBytes::heap_bytes(address, w) + crate::snapshot::HeapBytes::heap_bytes(write, w),
            Stop::UsbDpram { address } => crate::snapshot::HeapBytes::heap_bytes(address, w),
            Stop::UnalignedRead { address } => crate::snapshot::HeapBytes::heap_bytes(address, w),
            Stop::OutOfRange { address } => crate::snapshot::HeapBytes::heap_bytes(address, w),
            Stop::InputRead { address } => crate::snapshot::HeapBytes::heap_bytes(address, w),
            Stop::AdcSample => 0,
            Stop::Break { code } => crate::snapshot::HeapBytes::heap_bytes(code, w),
            Stop::Idle => 0,
            Stop::Core1Wake => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for PeripheralWrite {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.offset, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.atomic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.value, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ScheduledInput {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.level, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ScheduledHost {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ScheduledRepl {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bytes, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PinEvent {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.state, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nanos, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Rp2040 {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cpu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bootrom, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sram, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sram_dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flash, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flash_written, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.input_trap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pad_loopback, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adc_trap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.tick_resume, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flash_dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dpram, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.clock, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ppb, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.requests, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.before_instruction, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.instruction_nanos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.raise_nanos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sio, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.periph, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stop, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.peripheral_write, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.warnings, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inputs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.repl_inputs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.host_inputs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin_events, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.host_turn_steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pio_sim_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pio_next_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.other, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.active, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.core_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.core1_held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fifo_irq, w); }
        n
    }
}
