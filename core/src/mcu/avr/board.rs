//! An Arduino Uno/Nano's ATmega328P as a co-simulation partner (W4-AVR
//! phase 1, package AVR4a): the CPU with the peripherals `ArduinoMcu`
//! constructs, advanced AHEAD of the circuit to the next moment the circuit
//! and the program can disagree, instead of in lock with every engine step.
//!
//! Between two such moments the program is input-independent: it neither
//! changes what it drives on a board pin nor samples one, so running it
//! there in one go gives the same instructions, cycles and edges as running
//! it step by step. `advance` therefore stops at the first of
//! - the caller's deadline (the circuit's next event, or the end of a run);
//! - an EDGE: an instruction changed the drive state of a board pin (one of
//!   High, Low, Input, InputPullUp), so the circuit must see it at its cycle;
//! - an INPUT READ: the next instruction reads PINB, PINC or PIND. The stop
//!   comes BEFORE the instruction, so the host can solve the circuit to that
//!   cycle and set the pin levels the instruction will read; the next
//!   `advance` runs it unchecked.
//!
//! Classic's `ArduinoMcu` samples every input once per engine step and runs
//! the program to the step's end, so the two agree exactly whenever the
//! circuit's levels change only at the classic step boundaries (the
//! lock-step tests hold them to that, `scripts/avr-board-lockstep.mjs`).
//!
//! - an ADC START: the conversion a store to ADCSRA started (ADSC set)
//!   reaches its sample-and-hold instant (POLL4: `Adc::defer`, ATmega328P
//!   7810D-AVR-01/15 section 23.4 p.209, Table 23-1 p.210: 1.5 ADC clocks
//!   after the conversion's start, 13.5 for the first one). The board stops
//!   at the first instruction boundary at or past it, the host sets the
//!   channel volts of that instant, and the next `advance` takes the sample
//!   (`adc_take_sample`); only the RESULT lands at the later EV_ADC_READ
//!   clock event, as before.
//!
//! Not yet sync points (phase plan P3, ship-logs/w4avr/NOTES.md): an input
//! level change while INT0/INT1 or a pin-change interrupt is enabled (the
//! host must stop the board at the circuit's edge, by deadline), an ADC
//! conversion started by auto-trigger (ADATE) rather than a store, and the
//! timers' external clock pins. The host keeps those exact by giving
//! deadlines at its own input changes.

use super::cpu::{Cpu, DEFAULT_SRAM_BYTES};
use super::gpio::PinState;
use super::instr::{avr_instruction, decode, q_of, Op};
use super::parts::board_pin;

/// D0-D13 then A0-A5, as `parts::board_pin` numbers them (A6/A7 are
/// analog-only: no digital path, never an edge).
pub const BOARD_PINS: usize = 20;

/// PINB, PINC, PIND: the only registers through which the program reads a
/// level the circuit sets.
const PIN_REGISTERS: [i32; 3] = [0x23, 0x26, 0x29];

/// ADCSRA and its ADSC bit: a store setting ADSC starts a conversion, which
/// samples the selected channel at once (`hook_adcsra`).
const ADCSRA: i32 = 0x7a;
const ADSC: u8 = 0x40;

/// A change of a board pin's drive state, at the cycle of the write that
/// made it (`ArduinoMcu`'s `PinEvent.cycle`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    pub cycle: u64,
    /// The board pin, 0-13 for D0-D13 and 14-19 for A0-A5.
    pub pin: u8,
    pub state: PinState,
}

/// Why `advance` returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// `cycles` reached the deadline (the last instruction may end a few
    /// cycles past it, as in `ArduinoMcu.step`).
    Deadline,
    /// The last instruction changed at least one pin's drive state; the
    /// edges are in `take_edges`.
    Edge,
    /// The next instruction reads a PINx register; set the inputs and call
    /// `advance` again.
    InputRead,
    /// The next instruction stores to ADCSRA with ADSC set: set the ADC
    /// channel volts (`cpu.set_adc_channel`) and call `advance` again.
    AdcStart,
    /// W4AVR-17 (0b): the last instruction changed `interrupt_inputs` (a
    /// store to EIMSK or PCMSKn) without changing a drive state, so the
    /// host can checkpoint here and the circuit's watch starts at this
    /// cycle, not at the end of a run-ahead that already covers the next
    /// crossing. A DDRx store that turns a pin into an input is an `Edge`
    /// stop already, which serves the same purpose.
    Watch,
    /// W4AVR-26: a breakpoint or step stop (`debug::Debugger`) is at PC;
    /// the instruction there has not run. Only `advance_debug` stops so.
    Paused,
}

#[derive(Clone)]
pub struct AvrBoard {
    pub cpu: Cpu,
    drive: [PinState; BOARD_PINS],
    edges: Vec<Edge>,
    /// The instruction at PC already caused an `InputRead` or `AdcStart`
    /// stop: run it.
    read_cleared: bool,
    /// Per program word, a set of flags: READ_PIN (an IN, SBIS, SBIC or LDS
    /// of a PINx register), READ_POINTER (a load through X, Y, Z or SP,
    /// decided when it runs), STORE_CHECK (an STS to ADCSRA, or a store
    /// through X, Y or Z, decided when it runs). READ_NEVER is none. Flash
    /// never changes (SPM is a no-op in the reference), so the decode at PC
    /// is done once, not once per instruction.
    read_kind: std::rc::Rc<Vec<u8>>,
    /// UNOIDLE1: per program word, how many NOPs (word 0x0000) run from it
    /// to the next other word or the end of flash (capped at `u16::MAX`).
    /// An empty hex is 16384 of them: `advance` skips such a run whole
    /// (see there), as flash never changes.
    nop_run: std::rc::Rc<Vec<u16>>,
    /// POLL4: the board stopped (`AdcStart`) at a conversion's sample
    /// instant: the next `advance` takes the sample before anything runs.
    adc_held: bool,
    /// `interrupt_inputs` as of the last instruction run, and the EIMSK
    /// (INT0/INT1 bits), PCMSK0, PCMSK1, PCMSK2 and EICRA (ISC bits) bytes it
    /// was worked out from: an IRQ_CHECK store recomputes it only when one of
    /// those moved.
    irq_mask: u32,
    irq_regs: [u8; 5],
    /// W4AVR-43: the board pins (bit per pin) whose level moves only at a
    /// kernel event that evaluates the board (`set_batch_pins`), and the
    /// pins that are inputs (Input or InputPullUp) as of the last
    /// instruction run. While every input is one of `batch_pins`, a PINx
    /// read takes the levels last given, without an `InputRead` stop: any
    /// later change of them comes with an evaluation at its own instant,
    /// whose host rewinds a board that read past it (`BoardHost`).
    batch_pins: u32,
    input_mask: u32,
    /// One past the cycle of the last read served so (0: none).
    batched_read_end: u64,
    /// POLL3: one past the cycle of the last instruction that read the
    /// pins' levels, batched or stopped for (0: none).
    read_end: u64,
}

#[cfg(test)]
thread_local! {
    /// UNOIDLE1: instructions `advance` dispatched one by one on this
    /// thread (tests only: the cost of a run in steps, not wall time).
    pub(crate) static STEPS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

const READ_NEVER: u8 = 0;
const READ_PIN: u8 = 1;
const READ_POINTER: u8 = 2;
const STORE_CHECK: u8 = 4;
/// A store that can reach EIMSK or PCMSKn: OUT, SBI or CBI on EIMSK, an STS
/// to EIMSK or PCMSKn, or a store through a pointer.
const IRQ_CHECK: u8 = 8;
/// An erased (0xFFFF) word: running it is reported (`AvrBoard::note_erased`).
const ERASED_WORD: u8 = 16;
const EIMSK: i32 = 0x3d;
/// INTR3: EICRA, whose ISC bits decide whether INTFn latches while masked.
const EICRA: i32 = 0x69;
const PCMSK: [i32; 3] = [0x6b, 0x6c, 0x6d];

/// W4AVR-17 (0d): `copy_from` is a clone into the target's buffers (a
/// host's checkpoint is refreshed, not reallocated, every run-ahead). The
/// destructuring is exhaustive, so a new field will not compile until it
/// is listed here; derived `clone_from` would allocate a whole clone.
impl AvrBoard {
    pub fn copy_from(&mut self, src: &Self) {
        let AvrBoard { cpu, drive, edges, read_cleared, adc_held, read_kind, nop_run, irq_mask, irq_regs, batch_pins, input_mask, batched_read_end, read_end } = src;
        self.cpu.copy_from(cpu);
        self.drive = *drive;
        self.edges.clone_from(edges);
        self.read_cleared = *read_cleared;
        self.adc_held = *adc_held;
        if !std::rc::Rc::ptr_eq(&self.read_kind, read_kind) {
            self.read_kind = read_kind.clone();
        }
        if !std::rc::Rc::ptr_eq(&self.nop_run, nop_run) {
            self.nop_run = nop_run.clone();
        }
        self.irq_mask = *irq_mask;
        self.irq_regs = *irq_regs;
        self.batch_pins = *batch_pins;
        self.input_mask = *input_mask;
        self.batched_read_end = *batched_read_end;
        self.read_end = *read_end;
    }
}

impl AvrBoard {
    /// `new ArduinoMcu(hex)`'s machine from little-endian program words.
    pub fn new(prog: Vec<u16>) -> Self {
        let mut cpu = Cpu::new(prog, DEFAULT_SRAM_BYTES);
        cpu.attach_arduino_peripherals();
        // POLL4: a pin's conversion takes its volts at its sample-and-hold
        // instant, an `AdcStart` stop there.
        if let Some(adc) = cpu.p.adc.as_mut() {
            adc.defer = true;
            // AVCC1: the AREF capacitor starts discharged; the host gives
            // AVCC (and a wired AREF) at each sample (`set_adc_reference`).
            adc.aref = 0.0;
        }
        let mut drive = [PinState::Input; BOARD_PINS];
        for (pin, d) in drive.iter_mut().enumerate() {
            let (port, bit) = port_bit(pin);
            *d = cpu.pin_state(port as usize, bit);
        }
        let read_kind = std::rc::Rc::new((0..cpu.prog.len() as i32).map(|pc| if cpu.word(pc) == Some(super::boot::ERASED) { ERASED_WORD } else { read_kind(&cpu, pc) }).collect());
        let nop_run = std::rc::Rc::new(nop_runs(&cpu.prog));
        let input_mask = input_mask_of(&drive);
        let mut board = AvrBoard { cpu, drive, edges: Vec::new(), read_cleared: false, adc_held: false, read_kind, nop_run, irq_mask: 0, irq_regs: [0; 5], batch_pins: 0, input_mask, batched_read_end: 0, read_end: 0 };
        board.irq_regs = board.irq_registers();
        board.irq_mask = board.interrupt_inputs();
        board
    }

    fn irq_registers(&self) -> [u8; 5] {
        let d = &self.cpu.data;
        [d[EIMSK as usize] & 3, d[PCMSK[0] as usize], d[PCMSK[1] as usize], d[PCMSK[2] as usize], d[EICRA as usize] & 0xf]
    }

    /// Whether `other` shares this board's per-word read table (a clone
    /// does: flash never changes).
    #[cfg(test)]
    pub fn shares_read_table(&self, other: &AvrBoard) -> bool {
        std::rc::Rc::ptr_eq(&self.read_kind, &other.read_kind)
    }

    /// W4AVR-43: the pins whose reads may be batched (`batch_pins`).
    pub fn set_batch_pins(&mut self, pins: u32) {
        self.batch_pins = pins;
    }

    pub fn batch_pins(&self) -> u32 {
        self.batch_pins
    }

    /// POLL1: the pins that are inputs (Input or InputPullUp) as of the
    /// last instruction run, every one of which the program can read.
    pub fn input_mask(&self) -> u32 {
        self.input_mask
    }

    /// One past the cycle of the last PINx read served without a stop.
    pub fn batched_read_end(&self) -> u64 {
        self.batched_read_end
    }

    /// POLL3: one past the cycle of the last instruction that read the
    /// pins' levels (a PINx read or an IRQ register store, served batched
    /// or by a stop), 0 for none.
    pub fn read_end(&self) -> u64 {
        self.read_end
    }

    /// The drive state of board pin `pin` as of the last instruction run.
    pub fn drive_state(&self, pin: usize) -> PinState {
        self.drive[pin]
    }

    /// The level the circuit puts on board pin `pin` (`ArduinoMcu.setInputBit`).
    pub fn set_input(&mut self, pin: usize, level: bool) {
        let (port, bit) = port_bit(pin);
        self.cpu.set_input_bit(port, bit, level);
    }

    /// W4-AVR P3b: the board pins (bit per pin) whose level change an
    /// interrupt sees, as of the last instruction run: an input (Input or
    /// InputPullUp) with its INT0/INT1 enabled in EIMSK or its ISC bits on
    /// an edge (INTR3), or with its PCMSKn
    /// bit set. avr8js raises PCIFR on a masked pin's change whatever PCICR
    /// holds (`toggleInterrupt`), so the flag is kept on time even before
    /// the sketch enables the group.
    pub fn interrupt_inputs(&self) -> u32 {
        let data = &self.cpu.data;
        let mut mask = 0;
        for pin in 0..BOARD_PINS {
            if !matches!(self.drive[pin], PinState::Input | PinState::InputPullUp) {
                continue;
            }
            let (port, bit) = port_bit(pin);
            let cfg = super::gpio::port_config(port as usize);
            // INTR3 (release blocker 35): INTFn latches the selected edge
            // with EIMSK clear too (7810D 12.2.3), so a pin is watched while
            // its ISC bits select an edge, not only while it is enabled.
            let ext = cfg.external[bit as usize].is_some_and(|e| data[e.eimsk as usize] & (1 << e.index) != 0 || (data[e.eicr as usize] >> e.isc_offset) & 3 != 0);
            let pc = cfg.pin_change.is_some_and(|pc| pc.mask & (1 << bit) != 0 && data[pc.pcmsk as usize] & (1 << (bit + pc.offset)) != 0);
            if ext || pc {
                mask |= 1 << pin;
            }
        }
        mask
    }

    /// The edges since the last call, in the order the program made them.
    pub fn take_edges(&mut self) -> Vec<Edge> {
        std::mem::take(&mut self.edges)
    }

    /// Puts back edges a host took but could not hold, ahead of any newer.
    pub fn requeue_edges(&mut self, mut rest: Vec<Edge>) {
        rest.append(&mut self.edges);
        self.edges = rest;
    }

    /// Runs the program until `end_cycle` or the first edge or input read
    /// (see the module comment). With `stop_at_edges` false, edges are only
    /// collected (a host that needs them dated but not acted on at once).
    pub fn advance(&mut self, end_cycle: u64, stop_at_edges: bool) -> Stop {
        self.advance_in::<false>(end_cycle, stop_at_edges, None)
    }

    /// W4AVR-26: `advance` with `dbg`'s pause checks before each
    /// instruction, as `ArduinoMcu.step`'s debugging loop; a separate
    /// monomorph, so a board with no breakpoint runs the loop it always ran.
    #[cold]
    #[inline(never)]
    pub fn advance_debug(&mut self, end_cycle: u64, stop_at_edges: bool, dbg: &mut super::debug::Debugger) -> Stop {
        self.advance_in::<true>(end_cycle, stop_at_edges, Some(dbg))
    }

    #[inline(always)]
    fn advance_in<const DEBUG: bool>(&mut self, end_cycle: u64, stop_at_edges: bool, mut dbg: Option<&mut super::debug::Debugger>) -> Stop {
        // POLL4: a conversion's sample instant is a deadline of its own;
        // only an ADCSRA store (STORE_CHECK) can start one mid-run.
        let mut stop_at = end_cycle.min(self.cpu.adc_sample_at());
        loop {
            if self.cpu.cycles >= stop_at {
                if self.cpu.cycles >= end_cycle {
                    return Stop::Deadline;
                }
                if !self.adc_held {
                    self.adc_held = true;
                    return Stop::AdcStart;
                }
                self.adc_held = false;
                self.cpu.adc_take_sample();
                stop_at = end_cycle.min(self.cpu.adc_sample_at());
            }
            // SLEEP1: asleep, no instruction runs: the board jumps from one
            // running clock event to the next and wakes at its exact cycle
            // (sleep.rs); a watchdog reset is made here.
            if self.cpu.halted {
                if self.cpu.pw.entering {
                    self.cpu.enter_sleep();
                    stop_at = end_cycle.min(self.cpu.adc_sample_at());
                    continue;
                }
                self.cpu.sleep_advance(stop_at);
                if let Some(at) = self.cpu.pw.reset_at {
                    self.watchdog_reset(at);
                }
                stop_at = end_cycle.min(self.cpu.adc_sample_at());
                if !self.cpu.p.events.is_empty() && self.collect_edges() {
                    self.irq_mask = self.interrupt_inputs();
                    if stop_at_edges {
                        return Stop::Edge;
                    }
                }
                continue;
            }
            // Checked once per instruction: an instruction cleared by an
            // InputRead or AdcStart stop has passed this check already.
            if DEBUG && !self.read_cleared {
                if let Some(d) = dbg.as_deref() {
                    if !d.resuming && d.hits(&self.cpu) {
                        return Stop::Paused;
                    }
                }
            }
            let kind = self.read_kind.get(self.cpu.pc as usize).copied().unwrap_or(READ_NEVER);
            if kind & ERASED_WORD != 0 && self.cpu.pw.erased_run.is_none() {
                self.note_erased();
            }
            // UNOIDLE1: a run of NOPs (all of an empty hex's flash) changes
            // nothing but PC and the cycle count. While no clock event falls
            // due in it (`tick` checks the first only, as here), no interrupt
            // can be taken (I clear or none pending; a NOP raises none) and
            // no pin event waits, its NOPs are skipped together, ending at
            // the PC and cycle one-by-one stepping ends at. `DEBUG` steps
            // each, for its per-instruction pause checks.
            if !DEBUG && !self.read_cleared {
                let run = self.nop_run.get(self.cpu.pc as usize).copied().unwrap_or(0) as u64;
                if run > 1 && self.cpu.p.events.is_empty() && !(self.cpu.interrupts_enabled() && self.cpu.next_interrupt >= 0) {
                    let mut k = run.min(stop_at - self.cpu.cycles);
                    if let Some(ev) = self.cpu.clock_events.first() {
                        k = k.min(ev.cycles.saturating_sub(self.cpu.cycles + 1));
                    }
                    if k > 1 {
                        let len = self.cpu.prog.len() as u64;
                        self.cpu.pc = ((self.cpu.pc as u64 + k) % len) as i32;
                        self.cpu.cycles += k;
                        // AVRCYC2: the first NOP's tick ends an SEI/RETI hold.
                        self.cpu.irq_hold = false;
                        continue;
                    }
                }
            }
            if kind != READ_NEVER && !self.read_cleared {
                if kind & READ_PIN != 0 || (kind & READ_POINTER != 0 && reads_pin_register(&self.cpu)) {
                    // W4AVR-43: every input's level is the one last given
                    // until an evaluation says otherwise; the instruction
                    // runs as if cleared by a stop (no ADC check either).
                    self.read_end = self.cpu.cycles + 1;
                    if self.input_mask & !self.batch_pins != 0 {
                        self.read_cleared = true;
                        return Stop::InputRead;
                    }
                    self.batched_read_end = self.cpu.cycles + 1;
                } else if kind & IRQ_CHECK != 0 && self.input_mask != 0 && stores_irq_register(&self.cpu) {
                    // INTR1: a pin no interrupt sees takes its level only at
                    // an evaluation, so its PINx bit can be stale here. The
                    // store that starts an interrupt watching it must find
                    // the level the pin has then (ATmega328P 7810D section
                    // 12.2.3: an edge before the attach sets no INTF0 while
                    // ISC0 is 00, which attachInterrupt leaves until it
                    // writes EICRA and then EIMSK, so the first interrupt
                    // is the first edge after it), or the watch's first
                    // level is a false edge and a LOW mode fires on a stale
                    // low. The stop gives every input its level, as a read.
                    self.read_end = self.cpu.cycles + 1;
                    if self.input_mask & !self.batch_pins != 0 {
                        self.read_cleared = true;
                        return Stop::InputRead;
                    }
                    // POLL1: with every input batched the store reads the
                    // levels last given, as a batched PINx read does, so a
                    // later evaluation whose level changed before it
                    // rewinds the board to that instant (`take_inputs`).
                    self.batched_read_end = self.cpu.cycles + 1;
                }
            }
            self.read_cleared = false;
            if DEBUG {
                if let Some(d) = dbg.as_deref_mut() {
                    d.resuming = false;
                }
            }
            #[cfg(test)]
            STEPS.with(|s| s.set(s.get() + 1));
            avr_instruction(&mut self.cpu);
            self.cpu.tick();
            if kind & STORE_CHECK != 0 {
                stop_at = end_cycle.min(self.cpu.adc_sample_at());
            }
            let edged = !self.cpu.p.events.is_empty() && self.collect_edges();
            let stored = kind & IRQ_CHECK != 0 && {
                let regs = self.irq_registers();
                let moved = regs != self.irq_regs;
                self.irq_regs = regs;
                moved
            };
            if edged || stored {
                let mask = self.interrupt_inputs();
                let changed = mask != self.irq_mask;
                self.irq_mask = mask;
                if stop_at_edges && (edged || changed) {
                    return if edged { Stop::Edge } else { Stop::Watch };
                }
            }
        }
    }

    /// SLEEP1: a watchdog system reset at cycle `at` (sleep.rs): a new
    /// machine from the same flash, as `BoardHost::reset`'s, whose cycle 0
    /// runs the reset's time-out and start-up later (13.2.2 p.50, Table 13-4
    /// p.52), its clock carried on so the host's timeline holds. The EEPROM,
    /// the parts on the pins and bus, and the serial and bus logs the host
    /// reads by count carry over; MCUSR keeps its flags and gains WDRF, which
    /// holds WDE set (15.9.1, 15.9.2), so the watchdog runs on at 16 ms on a
    /// bare chip; a board's bootloader then runs (SLEEP2, boot.rs). Every
    /// pin that was not an input becomes one at `at`. SRAMKEEP: SRAM keeps
    /// its bytes (the reset sets the I/O registers, 15.1 p.72; the supply
    /// stays), the registers r0-r31 start zeroed as `BoardHost::reset`'s.
    fn watchdog_reset(&mut self, at: u64) {
        let mut fresh = AvrBoard::new((*self.cpu.prog).clone());
        fresh.cpu.eeprom_memory_mut().copy_from_slice(self.cpu.eeprom_memory());
        fresh.cpu.data[super::cpu::REGISTER_SPACE..].copy_from_slice(&self.cpu.data[super::cpu::REGISTER_SPACE..]);
        std::mem::swap(&mut fresh.cpu.p.parts, &mut self.cpu.p.parts);
        std::mem::swap(&mut fresh.cpu.p.bus, &mut self.cpu.p.bus);
        if let (Some(new), Some(old)) = (fresh.cpu.p.usart.as_mut(), self.cpu.p.usart.as_mut()) {
            new.carry_logs(old);
        }
        fresh.cpu.p.listening = self.cpu.p.listening;
        fresh.cpu.p.log_overrides = self.cpu.p.log_overrides;
        fresh.cpu.parts_after_board_reset();
        fresh.cpu.cycles = at + super::host::AVR_START_UP_CYCLES;
        fresh.cpu.data[super::sleep::MCUSR] = self.cpu.data[super::sleep::MCUSR] | super::sleep::WDRF;
        fresh.cpu.data[super::sleep::WDTCSR] = super::sleep::WDE;
        fresh.cpu.wdt_schedule();
        // SLEEP2 / RESETAREF2: the chip restarts at its reset vector (boot.rs
        // `reset_vector_of`): the registered bootloader's own code runs, and
        // what it does with MCUSR and the watchdog is its instructions'.
        fresh.cpu.pw.boot_start = self.cpu.pw.boot_start;
        fresh.cpu.boot_reset();
        // RESETAREF4 item 1: with no bootloader registered this reset ran
        // none; the host reports the first (`BoardHost::boot_skip`).
        fresh.cpu.pw.boot_skip = self.cpu.pw.boot_skip.or((fresh.cpu.pw.boot_start == 0).then_some(at));
        fresh.cpu.watchdog_resets = self.cpu.watchdog_resets;
        fresh.cpu.pw.erased_run = self.cpu.pw.erased_run;
        let mut edges = std::mem::take(&mut self.edges);
        for pin in 0..BOARD_PINS {
            if fresh.drive[pin] != self.drive[pin] {
                edges.push(Edge { cycle: at, pin: pin as u8, state: fresh.drive[pin] });
            }
        }
        fresh.edges = edges;
        fresh.batch_pins = self.batch_pins;
        fresh.batched_read_end = self.batched_read_end;
        fresh.read_end = self.read_end;
        fresh.input_mask = input_mask_of(&fresh.drive);
        *self = fresh;
    }

    /// The PC is at an erased word: recorded once if it is in the application
    /// section (below the boot reset address; all of flash with no
    /// bootloader), where only a sketch that ran off its end or jumped into
    /// unprogrammed flash gets. The boot section's erased words (a Nano's way
    /// to its bootloader) are not the sketch's. A chip with no sketch at all
    /// records `u64::MAX`, which is never reported.
    #[cold]
    #[inline(never)]
    fn note_erased(&mut self) {
        let len = self.cpu.prog.len();
        let end = match self.cpu.pw.boot_start {
            0 => len,
            start => len.min(start as usize),
        };
        if (self.cpu.pc as usize) < end {
            let sketch = self.cpu.prog[..end].iter().any(|&w| w != super::boot::ERASED);
            self.cpu.pw.erased_run = Some(if sketch { self.cpu.cycles } else { u64::MAX });
        }
    }

    /// Turns the ports' write-listener calls into per-pin drive changes, as
    /// `ArduinoMcu._capturePort` does (but keeping Input and InputPullUp
    /// apart: the circuit sees the pull-up). True if any pin changed.
    pub fn collect_edges(&mut self) -> bool {
        let mut any = false;
        for ev in self.cpu.p.events.drain(..) {
            for bit in 0..8u8 {
                let Some(pin) = board_pin(ev.port, bit) else { continue };
                let state = ev.states[bit as usize];
                if state != self.drive[pin] {
                    self.drive[pin] = state;
                    let bit = 1u32 << pin;
                    self.input_mask = if matches!(state, PinState::Input | PinState::InputPullUp) { self.input_mask | bit } else { self.input_mask & !bit };
                    self.edges.push(Edge { cycle: ev.cycle, pin: pin as u8, state });
                    any = true;
                }
            }
        }
        any
    }
}

/// `AvrBoard::nop_run`: from each word, the NOPs and erased words (which run
/// alike, boot.rs) up to the next other word, the first erased word after a
/// NOP (its entry is seen, `note_erased`)
/// or the end of `prog`, capped at `u16::MAX`.
fn nop_runs(prog: &[u16]) -> Vec<u16> {
    let mut run = vec![0u16; prog.len()];
    let mut n: u16 = 0;
    for (i, &w) in prog.iter().enumerate().rev() {
        let erased = w == super::boot::ERASED;
        let into_erased = !erased && prog.get(i + 1) == Some(&super::boot::ERASED);
        n = if !(decode(w) == Op::Nop || erased) { 0 } else if into_erased { 1 } else { n.saturating_add(1) };
        run[i] = n;
    }
    run
}

fn input_mask_of(drive: &[PinState; BOARD_PINS]) -> u32 {
    drive.iter().enumerate().filter(|(_, d)| matches!(d, PinState::Input | PinState::InputPullUp)).fold(0, |m, (pin, _)| m | 1 << pin)
}

fn port_bit(pin: usize) -> (u8, u8) {
    match pin {
        0..=7 => (2, pin as u8),
        8..=13 => (0, pin as u8 - 8),
        _ => (1, pin as u8 - 14),
    }
}

/// What the word at `pc` can read, from its encoding alone (`read_kind`).
fn read_kind(cpu: &Cpu, pc: i32) -> u8 {
    let Some(word) = cpu.word(pc) else { return READ_NEVER };
    let o = word as i32;
    let fixed = |addr: i32| if PIN_REGISTERS.contains(&addr) { READ_PIN } else { READ_NEVER };
    match decode(word) {
        Op::In => fixed(((o & 0xf) | ((o & 0x600) >> 5)) + 32),
        Op::Sbic | Op::Sbis => fixed(((o & 0xf8) >> 3) + 32),
        Op::Lds => cpu.word(pc + 1).map_or(READ_NEVER, |a| fixed(a as i32)),
        Op::Ldx | Op::LdxInc | Op::LdxDec | Op::Ldy | Op::LdyInc | Op::LdyDec | Op::Lddy | Op::Ldz
        | Op::LdzInc | Op::LdzDec | Op::Lddz | Op::Pop => READ_POINTER,
        Op::Lac | Op::Las | Op::Lat | Op::Xch => READ_POINTER | STORE_CHECK | IRQ_CHECK,
        Op::Sts => cpu.word(pc + 1).map_or(READ_NEVER, |a| match a as i32 {
            ADCSRA => STORE_CHECK,
            a if a == EIMSK || a == EICRA || PCMSK.contains(&a) => IRQ_CHECK,
            _ => READ_NEVER,
        }),
        Op::Out => if ((o & 0xf) | ((o & 0x600) >> 5)) + 32 == EIMSK { IRQ_CHECK } else { READ_NEVER },
        Op::Sbi | Op::Cbi => if ((o & 0xf8) >> 3) + 32 == EIMSK { IRQ_CHECK } else { READ_NEVER },
        Op::Stx | Op::StxInc | Op::StxDec | Op::Sty | Op::StyInc | Op::StyDec | Op::Stdy | Op::Stz
        | Op::StzInc | Op::StzDec | Op::Stdz => STORE_CHECK | IRQ_CHECK,
        _ => READ_NEVER,
    }
}

/// Whether the instruction at PC reads PINB, PINC or PIND, worked out from
/// its encoding and the pointer registers before it runs. Every data-space
/// read of `avr_instruction` is here, hooked (`read_data`) or plain (`rd`:
/// XCH, POP). SBI/CBI on a PINx register read it too, but the toggle they
/// write takes only the mask (`hook_port_pin`), so the level read changes
/// nothing and they are not stops.
pub fn reads_pin_register(cpu: &Cpu) -> bool {
    let Some(word) = cpu.word(cpu.pc) else { return false };
    let o = word as i32;
    let x = cpu.get16(26) as i32;
    let y = cpu.get16(28) as i32;
    let z = cpu.get16(30) as i32;
    let addr = match decode(word) {
        Op::In => ((o & 0xf) | ((o & 0x600) >> 5)) + 32,
        Op::Sbic | Op::Sbis => ((o & 0xf8) >> 3) + 32,
        Op::Lds => match cpu.word(cpu.pc + 1) {
            Some(a) => a as i32,
            None => return false,
        },
        Op::Ldx | Op::LdxInc => x,
        Op::LdxDec => x - 1,
        Op::Ldy | Op::LdyInc => y,
        Op::LdyDec => y - 1,
        Op::Lddy => y + q_of(word as u32) as i32,
        Op::Ldz | Op::LdzInc => z,
        Op::LdzDec => z - 1,
        Op::Lddz => z + q_of(word as u32) as i32,
        Op::Lac | Op::Las | Op::Lat | Op::Xch => z,
        Op::Pop => cpu.sp() as i32 + 1,
        _ => return false,
    };
    PIN_REGISTERS.contains(&addr)
}

/// INTR1: whether the instruction at PC stores to EIMSK, a PCMSKn or (INTR3) EICRA (the
/// registers `interrupt_inputs` reads), from its encoding and the pointer
/// registers before it runs: OUT, SBI and CBI on EIMSK, STS, ST/STD through
/// X, Y or Z, and XCH/LAS/LAC/LAT through Z.
pub fn stores_irq_register(cpu: &Cpu) -> bool {
    let Some(word) = cpu.word(cpu.pc) else { return false };
    let o = word as i32;
    let x = cpu.get16(26) as i32;
    let y = cpu.get16(28) as i32;
    let z = cpu.get16(30) as i32;
    let addr = match decode(word) {
        Op::Out => ((o & 0xf) | ((o & 0x600) >> 5)) + 32,
        Op::Sbi | Op::Cbi => ((o & 0xf8) >> 3) + 32,
        Op::Sts => match cpu.word(cpu.pc + 1) {
            Some(a) => a as i32,
            None => return false,
        },
        Op::Stx | Op::StxInc => x,
        Op::StxDec => x - 1,
        Op::Sty | Op::StyInc => y,
        Op::StyDec => y - 1,
        Op::Stdy => y + q_of(word as u32) as i32,
        Op::Stz | Op::StzInc => z,
        Op::StzDec => z - 1,
        Op::Stdz => z + q_of(word as u32) as i32,
        Op::Lac | Op::Las | Op::Lat | Op::Xch => z,
        _ => return false,
    };
    addr == EIMSK || addr == EICRA || PCMSK.contains(&addr)
}

/// Whether the instruction at PC stores to ADCSRA with ADSC set (an ADC
/// START stop), from its encoding and the pointer registers before it runs.
/// OUT, SBI and CBI cannot reach ADCSRA (0x7A is past the I/O space) and
/// PUSH stores unhooked (`cpu.wr`), so the stores that can start a
/// conversion are STS, ST/STD through X, Y or Z, and XCH/LAS/LAC/LAT through
/// Z. The read-modify-writes stop on any ADCSRA target: an extra stop only
/// costs the host one ADC tap.
pub fn starts_adc(cpu: &Cpu) -> bool {
    let Some(word) = cpu.word(cpu.pc) else { return false };
    let o = word as i32;
    let x = cpu.get16(26) as i32;
    let y = cpu.get16(28) as i32;
    let z = cpu.get16(30) as i32;
    let rr = cpu.data[((o & 0x1f0) >> 4) as usize];
    let addr = match decode(word) {
        Op::Sts => match cpu.word(cpu.pc + 1) {
            Some(a) => a as i32,
            None => return false,
        },
        Op::Stx | Op::StxInc => x,
        Op::StxDec => x - 1,
        Op::Sty | Op::StyInc => y,
        Op::StyDec => y - 1,
        Op::Stdy => y + q_of(word as u32) as i32,
        Op::Stz | Op::StzInc => z,
        Op::StzDec => z - 1,
        Op::Stdz => z + q_of(word as u32) as i32,
        Op::Lac | Op::Las | Op::Lat | Op::Xch => return z == ADCSRA,
        _ => return false,
    };
    addr == ADCSRA && rr & ADSC != 0
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Edge {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.state, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Stop {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Stop::Deadline => 0,
            Stop::Edge => 0,
            Stop::InputRead => 0,
            Stop::AdcStart => 0,
            Stop::Watch => 0,
            Stop::Paused => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for AvrBoard {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cpu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.drive, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edges, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.read_cleared, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.read_kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nop_run, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adc_held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.irq_mask, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.irq_regs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.batch_pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.input_mask, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.batched_read_end, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.read_end, w); }
        n
    }
}
