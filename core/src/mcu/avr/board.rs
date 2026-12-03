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
//! Not yet sync points (phase plan P3, ship-logs/w4avr/NOTES.md): an input
//! level change while INT0/INT1 or a pin-change interrupt is enabled (the
//! host must stop the board at the circuit's edge, by deadline), the ADC's
//! sample (it reads its channel at the conversion's clock event) and the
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
}

pub struct AvrBoard {
    pub cpu: Cpu,
    drive: [PinState; BOARD_PINS],
    edges: Vec<Edge>,
    /// The instruction at PC already caused an `InputRead` stop: run it.
    read_cleared: bool,
    /// Per program word: READ_NEVER, READ_PIN (an IN, SBIS, SBIC or LDS of
    /// a PINx register) or READ_POINTER (a load through X, Y, Z or SP, decided
    /// when it runs). Flash never changes (SPM is a no-op in the reference),
    /// so the decode at PC is done once, not once per instruction.
    read_kind: Vec<u8>,
}

const READ_NEVER: u8 = 0;
const READ_PIN: u8 = 1;
const READ_POINTER: u8 = 2;

impl AvrBoard {
    /// `new ArduinoMcu(hex)`'s machine from little-endian program words.
    pub fn new(prog: Vec<u16>) -> Self {
        let mut cpu = Cpu::new(prog, DEFAULT_SRAM_BYTES);
        cpu.attach_arduino_peripherals();
        let mut drive = [PinState::Input; BOARD_PINS];
        for (pin, d) in drive.iter_mut().enumerate() {
            let (port, bit) = port_bit(pin);
            *d = cpu.pin_state(port as usize, bit);
        }
        let read_kind = (0..cpu.prog.len() as i32).map(|pc| read_kind(&cpu, pc)).collect();
        AvrBoard { cpu, drive, edges: Vec::new(), read_cleared: false, read_kind }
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
        loop {
            if self.cpu.cycles >= end_cycle {
                return Stop::Deadline;
            }
            let kind = self.read_kind.get(self.cpu.pc as usize).copied().unwrap_or(READ_NEVER);
            if kind != READ_NEVER
                && !self.read_cleared
                && (kind == READ_PIN || reads_pin_register(&self.cpu))
            {
                self.read_cleared = true;
                return Stop::InputRead;
            }
            self.read_cleared = false;
            avr_instruction(&mut self.cpu);
            self.cpu.tick();
            if !self.cpu.p.events.is_empty() && self.collect_edges() && stop_at_edges {
                return Stop::Edge;
            }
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
                    self.edges.push(Edge { cycle: ev.cycle, pin: pin as u8, state });
                    any = true;
                }
            }
        }
        any
    }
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
        | Op::LdzInc | Op::LdzDec | Op::Lddz | Op::Lac | Op::Las | Op::Lat | Op::Xch | Op::Pop => READ_POINTER,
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
        }
    }
}
