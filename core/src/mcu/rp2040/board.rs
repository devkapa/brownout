//! A Raspberry Pi Pico's RP2040 as a co-simulation partner (W7-R7 phase P1,
//! as `avr/board.rs` is for the Uno/Nano): the machine with every block
//! classic's `RP2040Mcu` constructs, advanced AHEAD of the circuit to the
//! next moment the circuit and the program can disagree.
//!
//! Between two such moments the program neither changes what it drives on a
//! GPIO nor samples one, so running it there in one go gives the same
//! instructions, cycles and edges as running it in lock with the circuit.
//! `advance` stops at the first of
//! - the caller's deadline (the circuit's next event, or the end of a run);
//! - an EDGE: a step changed the drive state of a GPIO (the pin-event stream
//!   rp2040js's pin listeners see), at the clock of the write;
//! - an INPUT READ: the next instruction reads SIO GPIO_IN or an IO_BANK0
//!   GPIOn_STATUS. The read traps (`Stop::InputRead`) and the instruction is
//!   cut short with the core put back (the per-step rollback every halting
//!   access uses; the pending-interrupt state lives in the core, so an
//!   exception taken in that step is taken again, pushing the same frame),
//!   so the host can solve the circuit to this instant and set the levels
//!   the instruction will read; the next `advance` runs it untrapped;
//! - an ADC SAMPLE: the ADC's sample alarm is due. The clock stops AT the
//!   sample instant with the alarm not yet fired, so the host can set the
//!   channel's value for that instant; the next `advance` fires it.
//!
//! Not yet sync points (NOTES.md phase P2+): a GPIO edge interrupt
//! (IO_BANK0 INTR with PROC0_INTE set: the host gives a deadline at its own
//! input changes), the PIO's pin inputs (the PIO pacing decision), and the
//! UART/SPI/I2C receive paths from circuit parts.
//!
//! A WFI/WFE with no alarm left sleeps until the deadline (classic's wrapper
//! idles its budget out the same way); a host input that raises an
//! interrupt wakes it at the next `advance`.

use super::sio::{self, IRQ_LEVEL_LOW};
use super::snap::{PicoSnapshot, Snapshots};
use super::{PinEvent, Rp2040, Stop as MachineStop, CYCLE_NANOS};

/// GP0-GP29; the Pico breaks out GP0-GP22 and GP26-GP28, GP23-GP25 and GP29
/// are on the board (SMPS mode, VBUS sense, the LED, VSYS/3).
pub const GPIO_PINS: usize = 30;

/// The reference's PIO runs from the host event loop: its reference mode
/// (`Rp2040::host_turn_steps`) takes that turn every this-many steps, as
/// `scripts/rp2040-lockstep.mjs` does on both sides. A board does not
/// (W7-R7c: its PIO runs in simulated time).
pub const PIO_HOST_TURN_STEPS: u64 = 1000;

/// RP2040 datasheet 4.9.5 (classic rp2040.ts `ADC_TEMP_SENSOR_COUNTS_27C`):
/// the sensor's Vbe of 0.706 V at 27 C against 3.3 V, `round(0.706 / 3.3 *
/// 4095)` counts.
pub const ADC_TEMP_SENSOR_COUNTS_27C: f64 = 876.0;

/// Why `advance` returned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stop {
    /// The clock reached the deadline.
    Deadline,
    /// One or more edges, collected in the board's edge list.
    Edge,
    /// The next instruction reads the GPIO inputs (the bus address).
    InputRead { address: u32 },
    /// The ADC samples its current channel at the clock's instant.
    AdcSample { channel: u32 },
    /// The machine halted (a break, or an access the port does not
    /// model). The board does not run again until reset.
    Halt(MachineStop),
}

/// W7-R7d: classic rp2040.ts `runScript` and `pumpRepl`. Classic calls
/// `pumpRepl` once at the end of every `step(h)`, and each step runs from
/// where the last one's last instruction left the clock until `h` has passed
/// (`clock.nanos - start < budget`), so the pumps fall at board-clock
/// instants chained one step apart. While connected: until the REPL prompt
/// `>>>` shows, a CR LF on the first pump and every 15th; at the prompt,
/// Ctrl-C Ctrl-A (raw mode); once `raw REPL` shows, the program and Ctrl-D.
#[derive(Clone, Debug)]
pub struct ReplPump {
    source: Vec<u8>,
    step_nanos: f64,
    /// The board clock at the end of the current step, when the next pump is due.
    next: f64,
    phase: u8,
    nudges: u32,
}

impl ReplPump {
    fn due(&self) -> Option<f64> {
        (self.phase < 2).then_some(self.next)
    }
}

const CTRL_A: u8 = 0x01;
const CTRL_C: u8 = 0x03;
const CTRL_D: u8 = 0x04;

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

#[derive(Clone)]
pub struct PicoBoard {
    pub m: Rp2040,
    edges: Vec<PinEvent>,
    /// The instruction the last input trap cut short runs untrapped.
    resume_untrapped: bool,
    snaps: Snapshots,
    halted: Option<MachineStop>,
    repl: Option<ReplPump>,
    /// W7-R7e: the USB CDC bytes not yet drained, each with the board clock
    /// (ns) it was seen at: a rewind takes back those its replay remakes.
    serial: Vec<(f64, u8)>,
    /// How much of the machine's `serial_out` is already in `serial`.
    serial_seen: usize,
}

/// Classic rp2040.ts keeps its CDC text (what `pumpRepl` searches) to the
/// newest 4096 characters once it passes 8192.
const SERIAL_KEEP: usize = 4096;
const SERIAL_CAP: usize = 8192;

/// PICO2C: [`PicoBoard::take_stop`]'s marker for the internal
/// [`MachineStop::Core1Wake`] (core 1 became runnable); never returned.
const CORE1_WAKE: Stop = Stop::Halt(MachineStop::Core1Wake);

impl PicoBoard {
    /// `RP2040Mcu.boot()`: the boot ROM, the firmware's UF2 in flash, the
    /// PC at the flash's XIP base (boot2), and the flash sealed as the
    /// shared load-time table.
    pub fn new(bootrom: &[u32], uf2: &[u8]) -> Self {
        let mut m = Rp2040::new();
        m.load_bootrom(bootrom);
        m.load_uf2(uf2);
        m.cpu.r[15] = 0x1000_0000;
        // The wrapper's CDC policy: an armed OUT read waits for REPL bytes
        // instead of completing empty (BL:1383).
        m.periph.cdc.hold_reads = true;
        Self::from_machine(m)
    }

    /// W7-R7 P2: a board from a kind-102 record's images: the boot ROM
    /// words and the flash image (u32 words from the XIP base), the PC at
    /// the XIP base as [`PicoBoard::new`] has it.
    pub fn from_images(bootrom: &[u32], flash: &[u32]) -> Self {
        let mut m = Rp2040::new();
        m.load_bootrom(bootrom);
        let bytes = m.flash_mut(0, 0);
        for (i, w) in flash.iter().enumerate().take(bytes.len() / 4) {
            bytes[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        m.cpu.r[15] = 0x1000_0000;
        m.periph.cdc.hold_reads = true;
        Self::from_machine(m)
    }

    /// A board around a machine the caller has set up (tests, and images
    /// that are not a UF2): its flash is sealed as it stands.
    pub fn from_machine(mut m: Rp2040) -> Self {
        m.pin_events.clear();
        // Classic rp2040.ts: ADC4, the temperature sensor, held at 27 C
        // (the engine never feeds it; rp2040js starts it at 0 counts). No
        // reset clears a channel value, so the seed holds across resets.
        m.adc_set_channel(4, ADC_TEMP_SENSOR_COUNTS_27C);
        // W7-R7c: the PIO runs in simulated time from its dividers and
        // enable bits (ruling (B)); the host turn is the lock-step's only.
        m.set_pio_sim_time(true);
        // GATE3J (classic rp2040.ts `installListeners`, main's 0dec142b):
        // the pins it wraps start with their level-low status set (which
        // rp2040js leaves blank), read back what they drive, and latch an
        // edge only when their level changes.
        m.pad_loopback = true;
        for (i, p) in m.sio.gpio.iter_mut().enumerate() {
            if sio::board_pin(i) {
                p.irq_status = IRQ_LEVEL_LOW;
            }
        }
        // PICO2C (review R-A): core 1 runs the boot ROM from power-on to
        // its WFE wait for the launch (dualcore.rs). A machine with no ROM
        // (some tests) has no core 1 to run.
        if m.bootrom.get(1).is_some_and(|&v| v != 0) {
            m.core1_power_on();
        }
        let snaps = Snapshots::seal(&mut m);
        m.input_trap = true;
        m.adc_trap = true;
        PicoBoard { m, edges: Vec::new(), resume_untrapped: false, snaps, halted: None, repl: None, serial: Vec::new(), serial_seen: 0 }
    }

    pub fn nanos(&self) -> f64 {
        self.m.clock.nanos
    }

    /// The edges since the last take, in order.
    pub fn take_edges(&mut self) -> Vec<PinEvent> {
        std::mem::take(&mut self.edges)
    }

    /// The level the circuit gives GPIO `pin` (`GPIOPin.setInputValue`).
    /// Whether the level changed anything (PICO2C-I: the host logs only
    /// those for its reset replay).
    pub fn set_input(&mut self, pin: usize, level: bool) -> bool {
        let Some(p) = self.m.sio.gpio.get(pin) else { return false };
        // GATE3J: a level that changes neither the pad nor what its input
        // buffer last passed on is a no-op (classic gives it every step).
        if p.raw_input_value != level || (level && p.pad_value & 0x40 != 0) != p.fed_level {
            self.m.board_set_input_value(pin as u32, level);
            self.collect_edges();
            return true;
        }
        false
    }

    /// The raw value ADC channel `channel` converts (0-4095 counts scale,
    /// as classic's `adc.channelValues`).
    pub fn set_adc(&mut self, channel: usize, value: f64) {
        self.m.adc_set_channel(channel, value);
    }

    /// W7-R7 P2: the GPIOs whose IO_BANK0 interrupt is enabled for the
    /// core (PROC0_INTE, or PROC1_INTE for core 1 (PICO2C), any of level
    /// low/high, edge low/high): a level the
    /// circuit changes there can raise an interrupt, so the host gives it
    /// at the instant it changes, not at the program's next read.
    /// W7-R7c: and the GPIOs a running PIO machine reads
    /// (`Rp2040::pio_input_pins`): the PIO reads pins on its own clock.
    pub fn interrupt_inputs(&self) -> u32 {
        let irq = self.m.sio.gpio.iter().enumerate().filter(|(_, p)| p.irq_enable_mask | p.irq1_enable_mask != 0).fold(0, |m, (i, _)| m | 1 << i);
        irq | self.m.pio_input_pins()
    }

    /// The drive state rp2040js reports for GPIO `pin`: `GPIOPin.value`,
    /// which classic reads. It is computed from the pad and function each
    /// time, not the pin's `last_value`: that starts as Input before any
    /// update, while the pad resets pulled down (datasheet Table 346, p. 292:
    /// PDE resets to 1; W7-R7e).
    pub fn drive_state(&self, pin: usize) -> u32 {
        self.m.pin_state(&self.m.sio.gpio[pin])
    }

    /// W7-R7e: the CDC bytes the firmware wrote since the last look, at
    /// the clock; and classic's cap on the text the REPL pump searches.
    fn collect_serial(&mut self) {
        let out = &mut self.m.periph.cdc.serial_out;
        if out.len() == self.serial_seen {
            return;
        }
        let at = self.m.clock.nanos;
        self.serial.extend(out[self.serial_seen..].iter().map(|&b| (at, b)));
        if out.len() > SERIAL_CAP {
            out.drain(..out.len() - SERIAL_KEEP);
        }
        self.serial_seen = out.len();
    }

    /// W7-R7e: removes and returns the undrained CDC bytes seen at or before
    /// `limit_nanos`, oldest first, with their clock.
    pub fn take_serial(&mut self, limit_nanos: f64) -> Vec<(f64, u8)> {
        let n = self.serial.partition_point(|&(t, _)| t <= limit_nanos);
        self.serial.drain(..n).collect()
    }

    fn collect_edges(&mut self) -> bool {
        self.collect_serial();
        if self.m.pin_events.is_empty() {
            return false;
        }
        self.edges.append(&mut self.m.pin_events);
        true
    }

    /// W7-R7d: queue `source` for the REPL (classic `runScript`), pumped at
    /// the end of each classic step of `step_nanos` from the board's clock now.
    pub fn set_script(&mut self, source: &[u8], step_nanos: f64) {
        self.repl = Some(ReplPump { source: source.to_vec(), step_nanos, next: self.m.clock.nanos + step_nanos, phase: 0, nudges: 0 });
    }

    /// The pump's nudge count and phase (0 nudging, 1 raw mode asked, 2 fed).
    pub fn repl_state(&self) -> Option<(u32, u8)> {
        self.repl.as_ref().map(|r| (r.nudges, r.phase))
    }

    /// [`PicoBoard::advance`] (no edge stops) with the REPL pumped at each
    /// classic step end on the way: what the host runs.
    pub fn run(&mut self, end_nanos: f64) -> Stop {
        // A step that does not move the clock forward pumps nothing (the
        // record's check rejects one; a direct caller gets no endless loop).
        while let Some(at) = self.repl.as_ref().filter(|r| r.step_nanos > 0.0).and_then(ReplPump::due).filter(|&at| at < end_nanos) {
            match self.advance(at, false) {
                Stop::Deadline => self.pump(),
                other => return other,
            }
        }
        self.advance(end_nanos, false)
    }

    /// Classic `pumpRepl`, at the clock that ended a step.
    fn pump(&mut self) {
        let Some(r) = self.repl.as_mut() else { return };
        let now = self.m.clock.nanos;
        r.next = now + r.step_nanos;
        let cdc = &self.m.periph.cdc;
        if !cdc.connected {
            return;
        }
        let send: Vec<u8> = match r.phase {
            0 if contains(&cdc.serial_out, b">>>") => {
                r.phase = 1;
                vec![CTRL_C, CTRL_A]
            }
            0 => {
                let nudge = r.nudges % 15 == 0;
                r.nudges += 1;
                if !nudge {
                    return;
                }
                vec![0x0d, 0x0a]
            }
            1 if contains(&cdc.serial_out, b"raw REPL") => {
                r.phase = 2;
                let mut v = r.source.clone();
                v.push(CTRL_D);
                v
            }
            _ => return,
        };
        self.m.cdc_send(&send);
    }

    /// Runs the program until `end_nanos` or the first stop (module doc).
    /// With `stop_at_edges` false, edges are still collected but do not end
    /// the run.
    pub fn advance(&mut self, end_nanos: f64, stop_at_edges: bool) -> Stop {
        if let Some(h) = self.halted {
            return Stop::Halt(h);
        }
        if self.m.tick_resume.is_some() {
            self.m.resume_tick();
            if let Some(s) = self.take_stop() {
                if s != CORE1_WAKE {
                    return s;
                }
            }
            if self.collect_edges() && stop_at_edges {
                return Stop::Edge;
            }
        }
        // PICO2C: the single-core loop while core 1 sleeps, the interleave
        // while it runs (dualcore.rs); each hands over to the other.
        loop {
            if self.m.core_runnable(1) {
                let s = self.advance_dual(end_nanos, stop_at_edges);
                self.m.switch_to(0);
                if let Some(s) = s {
                    return s;
                }
            }
            let s = self.advance_single(end_nanos, stop_at_edges);
            if s != CORE1_WAKE {
                return s;
            }
        }
    }

    /// PICO2C: both cores interleaved by instruction (`mcu::dual`) until
    /// the deadline, a stop, or core 1 asleep again (`None`).
    fn advance_dual(&mut self, end_nanos: f64, stop_at_edges: bool) -> Option<Stop> {
        self.m.dual_enter();
        while self.m.clock.nanos < end_nanos {
            if !self.m.core_runnable(1) {
                return None;
            }
            let ran = if self.resume_untrapped {
                self.resume_untrapped = false;
                self.m.input_trap = false;
                let ran = self.m.step_dual();
                self.m.input_trap = true;
                ran
            } else {
                self.m.step_dual()
            };
            if let Some(s) = self.take_stop() {
                if s != CORE1_WAKE {
                    return Some(s);
                }
            }
            if !ran {
                return None;
            }
            if self.collect_edges() && stop_at_edges {
                return Some(Stop::Edge);
            }
        }
        self.collect_serial();
        Some(Stop::Deadline)
    }

    /// The single-core loop: core 1 asleep or absent. Returns
    /// [`CORE1_WAKE`] when an event wakes core 1.
    fn advance_single(&mut self, end_nanos: f64, stop_at_edges: bool) -> Stop {
        while self.m.clock.nanos < end_nanos {
            if self.m.cpu.waiting {
                let next = self.m.clock.alarms.first().map(|&(_, at)| at);
                match next {
                    Some(at) if at <= end_nanos => self.m.step(),
                    _ => {
                        // Asleep past the deadline: idle the clock to it.
                        let dn = end_nanos - self.m.clock.nanos;
                        self.m.clock_tick(dn);
                        if let Some(s) = self.take_stop() {
                            return s;
                        }
                        // W7-R7c: a PIO interrupt woke the core before the
                        // deadline: it runs on from that instant.
                        if self.m.clock.nanos >= end_nanos {
                            self.collect_serial();
                            return Stop::Deadline;
                        }
                        if self.collect_edges() && stop_at_edges {
                            return Stop::Edge;
                        }
                        continue;
                    }
                }
            } else {
                if self.resume_untrapped {
                    self.resume_untrapped = false;
                    self.m.input_trap = false;
                    self.m.step();
                    self.m.input_trap = true;
                } else {
                    self.m.step();
                }
            }
            if let Some(s) = self.take_stop() {
                return s;
            }
            if self.collect_edges() && stop_at_edges {
                return Stop::Edge;
            }
        }
        self.collect_serial();
        Stop::Deadline
    }

    /// Converts and clears the machine's stop. A trap is the host's turn;
    /// anything else halts the board.
    fn take_stop(&mut self) -> Option<Stop> {
        let s = self.m.stop.take()?;
        Some(match s {
            MachineStop::InputRead { address } => {
                self.resume_untrapped = true;
                Stop::InputRead { address }
            }
            // PICO2C: not a halt; the caller switches loops.
            MachineStop::Core1Wake => CORE1_WAKE,
            MachineStop::AdcSample => {
                // Edges of the step the sample cut into are already due.
                self.collect_edges();
                Stop::AdcSample { channel: self.m.periph.adc.current_channel }
            }
            other => {
                self.halted = Some(other);
                Stop::Halt(other)
            }
        })
    }

    /// PICO2C-G: the host's reset at the board's clock: a RUN pulse, or with
    /// `upload` the boot ROM's reboot after a UF2 write (`restart.rs`). A
    /// halted board runs again; what the instruction a stop cut short would
    /// have done is gone with the core's state.
    pub fn host_reset(&mut self, upload: bool) {
        self.halted = None;
        self.m.stop = None;
        self.m.tick_resume = None;
        self.resume_untrapped = false;
        if upload {
            self.m.upload_reset();
        } else {
            self.m.run_reset();
        }
        // Core 1's power-on asks the loop to interleave: advance does.
        if matches!(self.m.stop, Some(MachineStop::Core1Wake)) {
            self.m.stop = None;
        }
        self.collect_edges();
    }

    /// PICO2C-G: drops the CDC bytes seen after `limit_nanos` (a reset
    /// took back the run-ahead that wrote them).
    pub fn drop_serial_after(&mut self, limit_nanos: f64) {
        let n = self.serial.partition_point(|&(t, _)| t <= limit_nanos);
        self.serial.truncate(n);
    }

    /// The machine's cycle count at its clock (8 ns per cycle).
    pub fn cycle(&self) -> u64 {
        (self.m.clock.nanos / CYCLE_NANOS) as u64
    }

    /// A snapshot that copies only the SRAM pages stored to since the last
    /// snapshot or restore and the flash pages written since load.
    pub fn snapshot(&mut self) -> BoardSnapshot {
        BoardSnapshot {
            machine: self.snaps.take(&mut self.m),
            edges: self.edges.clone(),
            resume_untrapped: self.resume_untrapped,
            halted: self.halted,
            repl: self.repl.clone(),
            serial: self.serial.clone(),
            serial_seen: self.serial_seen,
        }
    }

    pub fn restore(&mut self, s: &BoardSnapshot) {
        self.snaps.restore(&mut self.m, &s.machine);
        self.edges = s.edges.clone();
        self.resume_untrapped = s.resume_untrapped;
        self.halted = s.halted;
        self.repl = s.repl.clone();
        self.serial = s.serial.clone();
        self.serial_seen = s.serial_seen;
    }

    /// W7-R7c: whether two boards were loaded from the same boot ROM and
    /// flash image (a carry across a reload keeps the board only then).
    pub fn same_image(&self, other: &PicoBoard) -> bool {
        // W7-R7d: and the same script (classic rebuilds the board when
        // `params.script` changes, sim-engine.ts `load`).
        let script = |b: &PicoBoard| b.repl.as_ref().map(|r| r.source.clone());
        (std::rc::Rc::ptr_eq(&self.snaps.base, &other.snaps.base) || *self.snaps.base == *other.snaps.base) && *self.m.bootrom == *other.m.bootrom && script(self) == script(other)
    }

    /// Whether two boards share one load-time flash table.
    pub fn shares_flash_table(&self, other: &PicoBoard) -> bool {
        std::rc::Rc::ptr_eq(&self.snaps.base, &other.snaps.base)
    }

    /// The text the firmware has written to the USB CDC serial so far.
    pub fn serial_out(&self) -> &[u8] {
        &self.m.periph.cdc.serial_out
    }
}

#[derive(Clone)]
pub struct BoardSnapshot {
    pub machine: PicoSnapshot,
    edges: Vec<PinEvent>,
    resume_untrapped: bool,
    halted: Option<MachineStop>,
    repl: Option<ReplPump>,
    serial: Vec<(f64, u8)>,
    serial_seen: usize,
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Stop {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Stop::Deadline => 0,
            Stop::Edge => 0,
            Stop::InputRead { address } => crate::snapshot::HeapBytes::heap_bytes(address, w),
            Stop::AdcSample { channel } => crate::snapshot::HeapBytes::heap_bytes(channel, w),
            Stop::Halt(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for ReplPump {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.source, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_nanos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.next, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.phase, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nudges, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PicoBoard {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.m, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edges, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.resume_untrapped, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.snaps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.halted, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.repl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_seen, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for BoardSnapshot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.machine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edges, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.resume_untrapped, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.halted, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.repl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_seen, w); }
        n
    }
}
