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
//!   `_visitBoardPins`: `v - v(gnd) >= 0.6 * (v(5v) - v(gnd))`, against the
//!   board's own GND, FLOATSRC4 item 1);
//! - `adc_volts(channel)`: the volts on ADC channel `channel` above the
//!   board's GND, clamped to `[0, Vcc]` (`ArduinoMcu.setAnalogVolts`), asked
//!   only at an ADC START.
//!
//! Power (classic `_arduinoPowered`: `v(5v) - v(gnd) > 2.675`, VBOT-): an
//! unpowered board does not run. R176 (EDGEIC6): at or below VBOT- the chip
//! is held in reset until the supply rises above VBOT+, 2.725 V (the BOD's
//! hysteresis, EDGEIC6b; `service_bod`), so when the power returns the board resets at that
//! instant (`reset`: EEPROM kept, data space zero-filled), takes the
//! start-up from reset and runs the sketch from address 0. Whatever it ran
//! ahead of the power loss, and serial or bus output not yet handed out,
//! goes with the old machine, as on classic's `resetArduino`.

use super::board::{AvrBoard, Stop, BOARD_PINS};
use super::cpu::REGISTER_SPACE;
use super::debug::Debugger;
use super::bmp280::Bmp280Given;
use super::ssd1306::{Ssd1306Given, Ssd1306Image};
use super::dht::DhtGiven;
use super::gpio::PinState;

pub const CLOCK_HZ: f64 = 16e6;

/// The Uno's and Nano's low fuse, 0xFF (Arduino AVR boards 1.8.7 boards.txt,
/// `uno.bootloader.low_fuses` and both `nano.menu.cpu.atmega328*` entries):
/// CKSEL[3:0] = 1111, low power crystal 8.0-16.0 MHz, and SUT[1:0] = 11
/// (ATmega328/P datasheet Atmel-42735B 11/2016, Table 31-7 p.349-350, Table
/// 13-3 p.51). EDGEIC5.
pub const AVR_LOW_FUSE: u8 = 0xFF;

/// The start-up from reset a low-power-crystal low fuse selects, in whole
/// cycles at `CLOCK_HZ` and VCC = 5.0 V: ATmega328/P Atmel-42735B Table 13-4
/// p.52, the row CKSEL0 and SUT[1:0] pick, start-up time plus the additional
/// delay from reset. The 65 ms and 4.1 ms are the watchdog-oscillator
/// time-outs (8K and 512 cycles, Table 13-2 p.50), here in microseconds so
/// the sum is exact (65 ms x 16 MHz = 1,040,000 cycles). Sec 13.2.2 p.50: from
/// reset "the start-up sequence for the clock includes both the time-out
/// delay and the start-up time". Only CKSEL[3:1] = 100-111 (low power
/// crystal) is modelled; any other clock source fails the build.
pub const fn avr_start_up_cycles(low_fuse: u8) -> u64 {
    let (start_ck, reset_ck, time_out_us) = table_13_4(low_fuse);
    time_out_us * CLOCK_MHZ + start_ck + reset_ck
}

/// Table 13-4 p.52's row for `low_fuse`: (start-up time from Power-down and
/// Power-save in CK, the reset's extra CK, the reset time-out in us).
const fn table_13_4(low_fuse: u8) -> (u64, u64, u64) {
    assert!((low_fuse & 0x0F) >> 1 >= 0b100, "not a low power crystal CKSEL");
    let cksel0 = low_fuse & 1;
    let sut = (low_fuse >> 4) & 0b11;
    // (start-up CK, reset CK, reset time-out us) per Table 13-4.
    let (start_ck, reset_ck, time_out_us) = match (cksel0, sut) {
        (0, 0b00) => (258, 14, 4100),
        (0, 0b01) => (258, 14, 65_000),
        (0, 0b10) => (1024, 14, 0),
        (0, 0b11) => (1024, 14, 4100),
        (1, 0b00) => (1024, 14, 65_000),
        (1, 0b01) => (16 * 1024, 14, 0),
        (1, 0b10) => (16 * 1024, 14, 4100),
        _ => (16 * 1024, 14, 65_000),
    };
    (start_ck, reset_ck, time_out_us)
}

/// `CLOCK_HZ` in whole MHz, for the exact cycle arithmetic above.
const CLOCK_MHZ: u64 = 16;

/// The board's start-up from reset on its fuses: "Crystal Oscillator, slowly
/// rising power", 16K CK + 14 CK + 65 ms = 1,056,398 cycles at 16 MHz. The
/// board's cycle 0 runs this many cycles after its power-up or reset, its
/// pins inputs until then. Carried as an integer (EDGEIC5c ruling): both
/// engines place the board's cycle origin at this whole cycle and subtract
/// it from their own cycle counts, so floating-point noise in the seconds
/// never reaches a floor or a ceil. Classic's twin is
/// src/sim/engine/arduino.ts AVR_START_UP_CYCLES; the two must agree.
pub const AVR_START_UP_CYCLES: u64 = avr_start_up_cycles(AVR_LOW_FUSE);

/// SLEEP1: the wake-up delay from Power-down and Power-save on the board's
/// fuses, Table 13-4 p.52's "Start-up Time from Power-down and Power-save"
/// column (14.6 p.64: "defined by the same CKSEL Fuses that define the
/// Reset Time-out period"): 16K CK for low fuse 0xFF.
pub const AVR_SLEEP_START_UP_CYCLES: u64 = table_13_4(AVR_LOW_FUSE).0;

/// `AVR_START_UP_CYCLES` in seconds (66.024875 ms), for display and tests
/// only, derived from the integer as classic's AVR_START_UP_S is.
pub const AVR_START_UP_S: f64 = AVR_START_UP_CYCLES as f64 / CLOCK_HZ;

/// The longest the board runs ahead without a stop (1 ms): an idle sketch
/// still comes back to the kernel each millisecond, so a power loss or a
/// later phase's interrupt input is never more than this behind.
pub const HORIZON_CYCLES: u64 = 16_000;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Pending {
    at: f64,
    stop: Stop,
}

/// A checkpoint is refreshed (a whole-board copy) at a run-ahead's start
/// once it is this many cycles old, or once its log is `REFRESH_LOG` long;
/// in between, what the board is given goes on its log (W4AVR-28).
const REFRESH_CYCLES: u64 = 4096;
const REFRESH_LOG: usize = 64;

/// W4-AVR P3b: the board as it stood at an earlier run-ahead's start, so
/// an interrupt input's crossing, typed serial input, a breakpoint set or a
/// debug read at an instant the board has run past can be replayed to that
/// instant. `produced`: the edges made since. W4AVR-28: no longer one copy
/// per run-ahead (a busy board stops at every PIN read, +29 % for its
/// receiver's copy alone): kept for every running board, refreshed only
/// every `REFRESH_CYCLES`, with `log` the inputs given since (each at the
/// cycle the board stood at), which a replay gives again at those cycles,
/// so the replayed board is the one that ran. `bytes`: the serial input
/// the log's `Given::Serial` entries hold.
#[derive(Clone)]
struct Checkpoint {
    board: AvrBoard,
    produced: usize,
    log: Vec<(u64, Given)>,
    bytes: Vec<u8>,
}

/// W4AVR-28: one thing a board was given, as `Checkpoint::log` keeps it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Given {
    /// Input levels, for the pins in `mask` (bit per board pin).
    Pins { mask: u32, levels: u32 },
    /// ADC channel voltages, for the channels in `mask`, with the
    /// reference the sample read them against (AVCC1: AVCC, and AREF when
    /// wired).
    Adc { mask: u8, volts: [f64; 8], avcc: f64, aref: Option<f64> },
    /// `Checkpoint::bytes[from..to]` typed on the receiver.
    Serial { from: u32, to: u32 },
    /// W4AVR-32: a DHT's power and ambient, as the kernel gave it.
    Dht(DhtGiven),
    /// W4AVR-33: a BMP280's power and ambient, as the kernel gave it.
    Bmp280(Bmp280Given),
    /// W4AVR-34: an SSD1306's power, as the kernel gave it.
    Ssd1306(Ssd1306Given),
    /// W4AVR-43: the pins whose reads the board batches from here
    /// (`AvrBoard::set_batch_pins`), so a replay batches the reads the run did.
    Batch(u32),
}

impl Checkpoint {
    fn apply(board: &mut AvrBoard, given: &Given, bytes: &[u8]) {
        match *given {
            Given::Pins { mask, levels } => {
                for pin in 0..BOARD_PINS {
                    if mask & (1 << pin) != 0 {
                        board.set_input(pin, levels & (1 << pin) != 0);
                    }
                }
            }
            Given::Adc { mask, volts, avcc, aref } => {
                for (ch, &v) in volts.iter().enumerate() {
                    if mask & (1 << ch) != 0 {
                        board.cpu.set_adc_channel(ch, v);
                    }
                }
                board.cpu.set_adc_reference(avcc, aref);
            }
            Given::Serial { from, to } => board.cpu.serial_write(&bytes[from as usize..to as usize]),
            Given::Dht(ref dht) => board.cpu.give_dht(dht),
            Given::Bmp280(ref bmp) => board.cpu.give_bmp280(bmp),
            Given::Ssd1306(ref oled) => board.cpu.give_ssd1306(oled),
            Given::Batch(pins) => board.set_batch_pins(pins),
        }
    }

    /// Runs `board` (a copy of this checkpoint's) to the first instruction
    /// boundary at or after `target`, giving it the logged inputs at their
    /// cycles. Returns the stop it ended on: an InputRead or AdcStart short
    /// of `target` that the log never served is the board's due read.
    fn replay(&self, board: &mut AvrBoard, target: u64) -> Stop {
        let mut k = 0;
        // W4AVR-31: the cycle a Pins entry (an InputRead's levels) and an
        // Adc entry (an AdcStart's volts) were last given at; only that
        // kind serves its stop (typed serial input at a read's cycle does
        // not).
        let (mut pins_at, mut adc_at): (Option<u64>, Option<u64>) = (None, None);
        let mut stop = Stop::Deadline;
        loop {
            let at = board.cpu.cycles;
            while let Some((c, g)) = self.log.get(k) {
                if *c > at {
                    break;
                }
                Self::apply(board, g, &self.bytes);
                match g {
                    Given::Pins { .. } => pins_at = Some(at),
                    Given::Adc { .. } => adc_at = Some(at),
                    Given::Serial { .. } | Given::Dht(_) | Given::Bmp280(_) | Given::Ssd1306(_) | Given::Batch(_) => {}
                }
                k += 1;
            }
            let served = match stop {
                Stop::InputRead => pins_at == Some(at),
                Stop::AdcStart => adc_at == Some(at),
                _ => true,
            };
            if !served {
                return stop;
            }
            if at >= target {
                return Stop::Deadline;
            }
            let end = self.log.get(k).map_or(target, |e| e.0.min(target));
            stop = board.advance(end, false);
        }
    }
}

/// W4AVR-31 (3): a replay that reaches a read the run never served stops
/// there, whatever else the log gave at that cycle (typed serial input
/// does not serve a PIN read).
#[cfg(test)]
mod replay_tests {
    use super::{Checkpoint, Given};
    use crate::mcu::avr::board::{AvrBoard, Stop};
    use crate::mcu::avr::periph_tests::hex_words;

    #[test]
    fn a_replay_stops_at_an_unserved_read_with_serial_input_at_its_cycle() {
        let prog = hex_words(include_str!("../../../../test/sim/engine/__fixtures__/busy_serial.hex"));
        let start = AvrBoard::new(prog);
        let mut ahead = start.clone();
        let read = loop {
            if ahead.advance(1_000_000, false) == Stop::InputRead {
                break ahead.cpu.cycles;
            }
        };
        let cp = Checkpoint { board: start.clone(), produced: 0, log: vec![(read, Given::Serial { from: 0, to: 1 })], bytes: vec![b'x'] };
        let mut board = start.clone();
        assert_eq!(cp.replay(&mut board, read + 5000), Stop::InputRead);
        assert_eq!(board.cpu.cycles, read);
    }
}

#[derive(Clone)]
pub struct BoardHost {
    pub board: AvrBoard,
    /// Simulated time at `origin_cycle`; moves on power-up (the lost clock).
    origin_time: f64,
    origin_cycle: u64,
    /// EDGEIC5c: whole cycles of start-up from reset still ahead of
    /// `origin_cycle` (`AVR_START_UP_CYCLES` from a power-up or reset, 0 once
    /// the clock has been re-placed): `origin_cycle` runs `lead` cycles after
    /// `origin_time`. Kept as an integer and taken off the rounded cycle
    /// count, so the hold's end never meets floating-point noise.
    lead: u64,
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
    /// W4AVR-24: the last cycle whose serial output and bus events were
    /// handed out. A replay from the checkpoint makes the events between
    /// the checkpoint and the replay's end again; these marks drop them.
    serial_mark: u64,
    bus_mark: u64,
    /// W4AVR-35: how many of the events (bytes) AT the mark's cycle were
    /// handed out. One made at that cycle after the drain (a byte typed at
    /// the drain's time, or the next instruction of a board standing
    /// there) is still due; a replay's copies of the ones handed out are
    /// not.
    serial_at_mark: u32,
    bus_at_mark: u32,
    /// W4AVR-26: the clock's earlier spans, oldest first: (first cycle,
    /// its time). The current span is `origin_cycle`/`origin_time`. Time
    /// the board loses (unpowered or paused) starts a new span at the
    /// cycle it stood still at, so a bus event made before the loss keeps
    /// its time however late it is drained (classic `_mcuClocks`).
    spans: Vec<(u64, f64)>,
    /// W4AVR-26: breakpoints, step and pause (`ArduinoMcu`'s debugging).
    dbg: Debugger,
    /// When the board paused (the time of the cycle it paused at).
    paused_time: f64,
    /// W4AVR-31: the cycle the board last resumed from a pause at.
    resumed: Option<u64>,
    /// W4AVR-40: the servos on the board's pins (`devices::ics` attaches
    /// them), kept with the board so a reload's carried board keeps them.
    pub servos: Vec<crate::mcu::avr::servo::ServoSlot>,
    /// W4AVR-40: the edges shown on a servo's pin since the board's last
    /// evaluation took them: (time, pin, state), oldest first.
    pub heard: Vec<(f64, u8, PinState)>,
    /// W4AVR-38: the HD44780s whose bus is on the board's pins
    /// (`devices::ics` attaches them), kept with the board as the servos.
    pub lcds: Vec<crate::mcu::avr::hd44780::LcdSlot>,
    /// W4AVR-39: the MAX7219s whose lines are on the board's pins, kept with
    /// the board as the LCDs.
    pub mxs: Vec<crate::mcu::avr::max7219::MxSlot>,
    /// W4AVR-38: the pins whose shown edges go to `heard` (the servos' SIG
    /// pins, the LCDs' bus pins and the MAX7219s' lines), one bit a pin.
    pub heard_mask: u32,
    /// W4AVR-43: the cycle the board stood at when its latest run-ahead
    /// began. Every edge shown so far was made before it (a run-ahead stops
    /// at its first edge and starts again once that is due), so a level a
    /// batched read past it should have seen is given from there.
    ran_from: u64,
    /// AVCC1 (release blocker 61): the ADC reference the device last gave
    /// (`set_adc_reference`): AVCC, and AREF when wired. Served to the board
    /// at each conversion's sample-and-hold instant (`Stop::AdcStart`).
    adc_reference: (f64, Option<f64>),
    /// RESETAREF (blocker 71): the RESET pin read low (`set_external_reset`),
    /// whether that low holds the chip now (released through the reset
    /// vector with MCUSR.EXTRF, `reset`), and whether the chip is held in reset
    /// while powered (RESET low, or the BOD between VBOT- and VBOT+): its
    /// chip load is then the reset supply current (`chip_load`).
    ext_low: bool,
    ext_held: bool,
    held: bool,
    /// RESETAREF3 item 2: bytes whose frames ended by a hold (RESET low or a
    /// brown-out) not yet handed out when the release's new machine replaced
    /// the old one; the next `serial_take` hands them out first.
    carried: Vec<u8>,
    /// RESETAREF4 item 1: the time of the run's first reset that ran no
    /// bootloader (none registered) on a machine since replaced: an
    /// external reset's release, or an old machine's watchdog reset
    /// (`Power::boot_skip`). `boot_skip` reports it, or the present
    /// machine's.
    boot_skip_t: Option<f64>,
    /// The time of the run's first entry into erased application flash, once
    /// a reset has replaced the machine that made it (`erased_run`).
    erased_t: Option<f64>,
    /// BOOTPOR: the MCUSR flag the present power loss will leave (`boot::PORF`
    /// or `BORF`), 0 while the supply has not been lost.
    lost: u8,
    /// BOOTPOR: the time of the run's first power-on or brown-out reset that
    /// ran no bootloader because none is registered (`power_skip`).
    power_skip_t: Option<f64>,
    /// RESETAREF4 item 2: `carried` for the bus events: those whose frames
    /// ended by the hold, with their times, not yet handed out when the
    /// release's new machine replaced the old one.
    carried_bus: Vec<(f64, super::bus::BusEvent)>,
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

impl BoardHost {
    /// POLL3 (release blocker 39): `*self = src.clone()` in place. The
    /// kernel saves a board's pre-image at each evaluation inside an
    /// instant (`IcEvaluator::save`), at each crossing of every polled pin
    /// it watches; a fresh clone allocated the whole board twice (its own
    /// and its checkpoint's) every time. Every field is listed, so a new one
    /// cannot be missed. The spare checkpoint is an allocation kept for
    /// reuse, never state (its clone is empty): each side keeps its own.
    pub fn copy_from(&mut self, src: &Self) {
        let BoardHost { board, origin_time, origin_cycle, lead, pending, shown, queued, off_since, given, checkpoint, spare: _, serial_mark, bus_mark, serial_at_mark, bus_at_mark, spans, dbg, paused_time, resumed, servos, heard, lcds, mxs, heard_mask, ran_from, adc_reference, ext_low, ext_held, held, carried, boot_skip_t, erased_t, lost, power_skip_t, carried_bus } = src;
        self.ext_low = *ext_low;
        self.carried.clone_from(carried);
        self.boot_skip_t = *boot_skip_t;
        self.erased_t = *erased_t;
        self.lost = *lost;
        self.power_skip_t = *power_skip_t;
        self.carried_bus.clone_from(carried_bus);
        self.ext_held = *ext_held;
        self.held = *held;
        self.board.copy_from(board);
        self.origin_time = *origin_time;
        self.origin_cycle = *origin_cycle;
        self.lead = *lead;
        self.pending = *pending;
        self.shown = *shown;
        self.queued.clone_from(queued);
        self.off_since = *off_since;
        self.given = *given;
        match (self.checkpoint.as_mut(), checkpoint.as_ref()) {
            (Some(to), Some(from)) => {
                let Checkpoint { board, produced, log, bytes } = &**from;
                to.board.copy_from(board);
                to.produced = *produced;
                to.log.clone_from(log);
                to.bytes.clone_from(bytes);
            }
            (None, Some(from)) => {
                self.checkpoint = Some(match self.spare.0.take() {
                    Some(mut to) => {
                        let Checkpoint { board, produced, log, bytes } = &**from;
                        to.board.copy_from(board);
                        to.produced = *produced;
                        to.log.clone_from(log);
                        to.bytes.clone_from(bytes);
                        to
                    }
                    None => from.clone(),
                });
            }
            (Some(_), None) => {
                let cp = self.checkpoint.take();
                if self.spare.0.is_none() {
                    self.spare.0 = cp;
                }
            }
            (None, None) => {}
        }
        self.serial_mark = *serial_mark;
        self.bus_mark = *bus_mark;
        self.serial_at_mark = *serial_at_mark;
        self.bus_at_mark = *bus_at_mark;
        self.spans.clone_from(spans);
        self.dbg.clone_from(dbg);
        self.paused_time = *paused_time;
        self.resumed = *resumed;
        self.servos.clone_from(servos);
        self.heard.clone_from(heard);
        self.lcds.clone_from(lcds);
        self.mxs.clone_from(mxs);
        self.heard_mask = *heard_mask;
        self.ran_from = *ran_from;
        self.adc_reference = *adc_reference;
    }
}

impl std::fmt::Debug for BoardHost {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BoardHost").field("cycles", &self.board.cpu.cycles).field("pc", &self.board.cpu.pc).field("pending", &self.pending).field("shown", &self.shown).field("queued", &self.queued).field("off_since", &self.off_since).finish()
    }
}

impl BoardHost {
    /// A board powered from `start` with no start-up delay (host tests, and
    /// the `AVR_RUNNING` test seed: option key 8, AVRLEAD).
    pub fn new(prog: Vec<u16>, start: f64) -> Self {
        let board = AvrBoard::new(prog);
        let mut shown = [PinState::Input; BOARD_PINS];
        for (pin, s) in shown.iter_mut().enumerate() {
            *s = board.drive_state(pin);
        }
        BoardHost { board, origin_time: start, origin_cycle: 0, lead: 0, pending: None, shown, queued: Vec::new(), off_since: None, given: 0, checkpoint: None, spare: CheckpointSpare(None), serial_mark: 0, bus_mark: 0, serial_at_mark: 0, bus_at_mark: 0, spans: Vec::new(), dbg: Debugger::default(), paused_time: 0.0, resumed: None, servos: Vec::new(), heard: Vec::new(), lcds: Vec::new(), mxs: Vec::new(), heard_mask: 0, ran_from: 0, adc_reference: (5.0, None), ext_low: false, ext_held: false, held: false, carried: Vec::new(), boot_skip_t: None, erased_t: None, lost: 0, power_skip_t: None, carried_bus: Vec::new() }
    }

    /// A board powered from `start` (it is checked at the first `service`),
    /// its cycle 0 the start-up from reset later (`AVR_START_UP_CYCLES`).
    pub fn booting(prog: Vec<u16>, start: f64) -> Self {
        BoardHost { lead: AVR_START_UP_CYCLES, ..Self::new(prog, start) }
    }

    /// SLEEP2 / RESETAREF2: the board's reset vector (boot.rs
    /// `reset_vector_of`: the boot reset address when the flash holds a
    /// registered bootloader, else 0), which every reset starts from.
    /// `power_on` is the load's own power-on (BOOTPOR, release blocker 68):
    /// with a bootloader it starts there with MCUSR.PORF. The `AVR_RUNNING`
    /// seed passes false: its sketch is already running.
    pub fn with_boot(mut self, boot_start: u16, power_on: bool) -> Self {
        self.board.cpu.pw.boot_start = boot_start;
        if power_on && boot_start != 0 {
            self.board.cpu.data[super::sleep::MCUSR] = super::boot::PORF;
            self.board.cpu.boot_reset();
        }
        self
    }

    pub fn time_of(&self, cycle: u64) -> f64 {
        if cycle >= self.origin_cycle {
            // The lead joins the cycle count before the one division, so a
            // board booted at 0 times cycle c exactly as (c + lead) / CLOCK_HZ.
            return self.origin_time + (cycle - self.origin_cycle + self.lead) as f64 / CLOCK_HZ;
        }
        // Cold: only an event older than the last lost time lands here.
        match self.spans.iter().rev().find(|s| s.0 <= cycle) {
            Some(&(from, t)) => t + (cycle - from) as f64 / CLOCK_HZ,
            None => self.origin_time + (self.lead as f64 - (self.origin_cycle - cycle) as f64) / CLOCK_HZ,
        }
    }

    /// W4AVR-32: a bus event's time, as classic's `drainMcuBusEvents` places
    /// it: a span starts after the cycle the board stood still at, so an
    /// event logged at that very cycle (a byte typed while it was unpowered,
    /// where the board stands) came before the loss and keeps the earlier
    /// span's time. `time_of` gives that cycle the new time, as the board's
    /// next instruction runs then.
    fn event_time(&self, cycle: u64) -> f64 {
        match self.spans.last() {
            Some(&(from, t)) if cycle == self.origin_cycle => t + (cycle - from) as f64 / CLOCK_HZ,
            _ if cycle > self.origin_cycle => self.time_of(cycle),
            _ => match self.spans.iter().rev().find(|s| s.0 < cycle) {
                Some(&(from, t)) => t + (cycle - from) as f64 / CLOCK_HZ,
                None => self.time_of(cycle),
            },
        }
    }

    /// The board stood still at `cycle`, which now runs at `time`: a new
    /// span from there (`_mcuClockLost`).
    fn lose_clock(&mut self, cycle: u64, time: f64) {
        if cycle != self.origin_cycle {
            self.spans.push((self.origin_cycle, self.time_of(self.origin_cycle)));
        }
        self.origin_cycle = cycle;
        self.origin_time = time;
        self.lead = 0;
    }

    /// The whole cycles past `origin_cycle` a rounded cycle count `c`
    /// (counted from `origin_time`) stands for: the start-up still ahead is
    /// taken off exactly (EDGEIC5c).
    fn past_lead(&self, c: f64) -> u64 {
        if c > self.lead as f64 { c as u64 - self.lead } else { 0 }
    }

    /// The first cycle at or after `t`.
    pub(super) fn cycle_at(&self, t: f64) -> u64 {
        let c = ((t - self.origin_time) * CLOCK_HZ).ceil();
        self.origin_cycle + self.past_lead(c)
    }

    /// The drive state the circuit sees on board pin `pin`.
    pub fn shown(&self, pin: usize) -> PinState {
        self.shown[pin]
    }

    /// POLL4 (release blocker 39): the ADC channel whose sample is due by
    /// `now`: the board stands at a conversion's sample-and-hold instant
    /// (`Stop::AdcStart`) not yet served. `None` while unpowered or paused.
    pub fn adc_due(&self, now: f64) -> Option<usize> {
        match self.adc_input_due(now) {
            Some(super::adc::MuxInput::SingleEnded(ch)) => Some(ch),
            _ => None,
        }
    }

    /// AVCC1 (release blocker 61): the input of the conversion whose
    /// sample is due by `now`, any input (the bandgap reads against the
    /// reference at its sample too). `None` while unpowered or paused.
    pub fn adc_input_due(&self, now: f64) -> Option<super::adc::MuxInput> {
        if self.off_since.is_some() || self.dbg.paused_at().is_some() {
            return None;
        }
        match (self.pending, self.board.cpu.p.adc.as_ref().and_then(|a| a.sample)) {
            (Some(Pending { at, stop: Stop::AdcStart }), Some(s)) if at <= now => Some(s.input),
            _ => None,
        }
    }

    /// AVCC1 (release blocker 61): the ADC reference the device sees now:
    /// `avcc` the board's AVCC (its 5 V rail above its GND), `aref` the
    /// AREF pin's volts when wired, `None` unwired. The board takes it at
    /// the next sample served (`Stop::AdcStart`), as it takes the channels.
    pub fn set_adc_reference(&mut self, avcc: f64, aref: Option<f64>) {
        self.adc_reference = (avcc, aref);
    }

    /// RESETAREF (blocker 71): the RESET pin's level at the next service:
    /// `low` holds the chip in reset (Atmel-42735B 15.4 p.74: "An External
    /// Reset is generated by a low level on the RESET pin"), its pins
    /// tri-stated and nothing run; the release starts the delay counter
    /// (the start-up of Table 13-4), then the chip runs from its reset
    /// vector: the registered bootloader, or the sketch with none.
    pub fn set_external_reset(&mut self, low: bool) {
        self.ext_low = low;
    }

    /// RESETAREF3: the RESET level last given (`set_external_reset`): the
    /// input's hysteresis reads from it.
    pub fn external_reset(&self) -> bool {
        self.ext_low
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
        self.service_bod(now, powered, powered, level, adc_volts)
    }

    /// [`Self::service`] with the brown-out detector's hysteresis (EDGEIC6b;
    /// ATmega328/P 42735B section 15.5 p.74, VHYST Table 32-7 p.370):
    /// `powered` is the supply above VBOT-, `released` above VBOT+. Falling
    /// to or below VBOT- holds the chip in reset; a held chip is released
    /// only above VBOT+, and between the two it stays held, its pins
    /// tri-stated (inputs, as a reset leaves them) and nothing run. A
    /// running chip between the two runs on.
    pub fn service_bod(&mut self, now: f64, powered: bool, released: bool, level: impl Fn(usize) -> bool, adc_volts: impl Fn(usize) -> Option<f64>) -> bool {
        if !powered {
            if self.off_since.is_none() {
                self.off_since = Some(now);
            }
            // BOOTPOR: which reset this outage ends in. A chip not yet run
            // since the load is powering on, however high its supply stands.
            let never_run = self.board.cpu.cycles == 0 && self.off_since.is_some_and(|off| off <= self.origin_time);
            if never_run || self.adc_reference.0 <= crate::digital::power::AVR_VPOT_FALLING {
                self.lost = super::boot::PORF;
            } else if self.lost == 0 {
                self.lost = super::boot::BORF;
            }
            self.held = false;
            return false;
        }
        // BOOTPOR: a booting board's first start with no bootloader
        // registered runs the sketch directly; reported, not warned.
        if self.power_skip_t.is_none() && self.lead > 0 && self.board.cpu.pw.boot_start == 0 && (released || self.off_since.is_none()) {
            self.power_skip_t = Some(now);
        }
        // RESETAREF: RESET low holds the chip from this instant, whatever the
        // BOD says (a pulse of no time is none: `off < now` below).
        if self.ext_low {
            if self.off_since.is_none() {
                self.off_since = Some(now);
            }
            self.ext_held = true;
            self.held = true;
            let mut changed = false;
            for s in self.shown.iter_mut() {
                if *s != PinState::Input {
                    *s = PinState::Input;
                    changed = true;
                }
            }
            return changed;
        }
        if self.off_since.is_some_and(|off| off < now) && !released {
            self.held = true;
            let mut changed = false;
            for s in self.shown.iter_mut() {
                if *s != PinState::Input {
                    *s = PinState::Input;
                    changed = true;
                }
            }
            return changed;
        }
        self.held = false;
        if let Some(off) = self.off_since.take() {
            let lost = std::mem::take(&mut self.lost);
            // R176 (EDGEIC6): at or below VBOT the chip was held in reset;
            // power back, it takes the start-up from reset and runs the
            // sketch from address 0, its EEPROM kept (`reset`). This
            // replaces freeze-and-resume. EDGEIC6b: an outage of no time is
            // none: a load settle's frozen passes evaluate the board before
            // its supply is solved, so a reload reads it unpowered and then
            // powered at the same instant; classic, which judges the solved
            // step, sees no outage there.
            if off < now {
                // RESETAREF3 item 2: the bytes sent by the hold outlive the
                // old machine; the rest it never sent.
                let kept = self.sent_by(off).map_or_else(Vec::new, |limit| self.serial_take_to(limit));
                // RESETAREF4 item 2: and the bus events of those frames.
                let off_cycle = self.cycle_by(off).min(self.board.cpu.cycles);
                let kept_bus = self.bus_take_to(off_cycle, Some(off_cycle));
                // RESETAREF4 item 1: the old machine's first bootloader-less
                // watchdog reset outlives it if it came by the hold.
                self.carry_boot_skip(self.cycle_by(off));
                // DECAP1: under the `AVR_RUNNING` seed (`new`: no lead) a
                // board unpowered from the load on and never run since (a
                // decoupling capacitor on its supply starts at 0 V) is
                // powered up by this load, which the seed puts past the
                // start-up: classic's avrRunningEngine() clears the hold at
                // the load and judges the board after a step's solve. Any
                // other outage, and every booting board, waits it out.
                let load_power_up = self.lead == 0 && self.pending.is_none() && self.board.cpu.cycles == 0 && off <= self.origin_time;
                self.reset(now, lost, self.cycle_by(off));
                self.carried.extend(kept);
                self.carried_bus.extend(kept_bus);
                if load_power_up {
                    // The seed's sketch is already running: no bootloader.
                    self.lead = 0;
                    self.board.cpu.pc = 0;
                    self.board.cpu.data[super::sleep::MCUSR] = 0;
                }
            }
        }
        self.take_inputs(now, &level);
        let mut changed = self.show_due(now);
        loop {
            if self.dbg.paused_at().is_some() {
                break;
            }
            // W4AVR-31: a pause that fell due pauses only if the board's
            // checks still stop there (classic's step checks the breakpoints
            // it has then); otherwise the board runs on from it.
            if let Some(p) = self.pending.filter(|p| p.stop == Stop::Paused && p.at <= now && self.dbg.hits(&self.board.cpu)) {
                // The board stands before the instruction it paused on; it
                // runs nothing (and keeps no checkpoint) until resumed.
                self.dbg.pause((self.board.cpu.pc as u32) * 2);
                self.paused_time = p.at;
                self.pending = None;
                if let Some(cp) = self.checkpoint.take() {
                    self.spare.0 = Some(cp);
                }
                break;
            }
            match self.pending {
                Some(p) if p.at > now => break,
                Some(p) => match p.stop {
                    Stop::InputRead => {
                        let mut mask = 0u32;
                        for pin in 0..BOARD_PINS {
                            if matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                                let v = level(pin);
                                self.board.set_input(pin, v);
                                self.given = (self.given & !(1 << pin)) | (u32::from(v) << pin);
                                mask |= 1 << pin;
                            }
                        }
                        self.log(Given::Pins { mask, levels: self.given & mask });
                    }
                    Stop::AdcStart => {
                        // A channel with no pin (the Uno's a6/a7 are not
                        // bonded out) is never set, as classic never sets
                        // it: it keeps avr8js's default `channelValues`.
                        let (mut mask, mut volts) = (0u8, [0.0; 8]);
                        for ch in 0..8 {
                            if let Some(v) = adc_volts(ch) {
                                self.board.cpu.set_adc_channel(ch, v);
                                mask |= 1 << ch;
                                volts[ch] = v;
                            }
                        }
                        // AVCC1 (release blocker 61): the reference the
                        // device gave for this instant (`set_adc_reference`).
                        let (avcc, aref) = self.adc_reference;
                        self.board.cpu.set_adc_reference(avcc, aref);
                        self.log(Given::Adc { mask, volts, avcc, aref });
                    }
                    Stop::Edge | Stop::Deadline | Stop::Watch | Stop::Paused => {}
                },
                None => {}
            }
            let end = self.cycle_at(now).max(self.board.cpu.cycles) + HORIZON_CYCLES;
            // W4AVR-28: every running board keeps a checkpoint (an input
            // crossing, typed serial input, a breakpoint or a debug read can
            // come at any instant), refreshed only when it is old: in
            // between, the log carries it forward. W4AVR-31: an edge still
            // queued does not hold a refresh off (`rewind_to` keeps the edges
            // queued before the checkpoint), so the log's cap holds.
            let fresh = match self.checkpoint.as_ref() {
                None => true,
                Some(cp) => self.board.cpu.cycles >= cp.board.cpu.cycles + REFRESH_CYCLES || cp.log.len() >= REFRESH_LOG,
            };
            if fresh {
                let cp = match self.checkpoint.take().or_else(|| self.spare.0.take()) {
                    Some(mut cp) => {
                        cp.board.copy_from(&self.board);
                        cp.produced = 0;
                        cp.log.clear();
                        cp.bytes.clear();
                        cp
                    }
                    None => Box::new(Checkpoint { board: self.board.clone(), produced: 0, log: Vec::new(), bytes: Vec::new() }),
                };
                self.checkpoint = Some(cp);
            }
            self.ran_from = self.board.cpu.cycles;
            let stop = if self.dbg.active() {
                self.board.advance_debug(end, true, &mut self.dbg)
            } else {
                self.dbg.resuming = false;
                self.board.advance(end, true)
            };
            let edges = self.board.take_edges();
            if let Some(cp) = self.checkpoint.as_mut() {
                cp.produced += edges.len();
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
        let mut plain = 0u32;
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
                plain |= 1 << pin;
            }
        }
        if plain != 0 {
            self.log(Given::Pins { mask: plain, levels: self.given & plain });
        }
        if crossed == 0 {
            // W4AVR-43: a batched read at or after `now` took the old level;
            // the board goes back to where it stood at `now` (never before
            // its latest run-ahead's start, past the edges already shown) and
            // takes the new one there, as a read stop due then would have.
            if plain != 0 {
                // AVRCYC2: a read whose instant is `now` itself was served
                // before this change, as a read stop due then is (the stop
                // is served at `now` with the level the circuit had before
                // the change was made at that instant), so only reads after
                // `now` go back: the first cycle timed after it.
                let c = self.cycle_at(now);
                let after = if self.time_of(c) <= now { c + 1 } else { c };
                let target = after.max(self.ran_from);
                if self.board.batched_read_end() > target {
                    self.rewind_to(target, 0);
                }
            }
            return;
        }
        // INTR3 (blocker 34 bug 3): never before the checkpoint. The board's
        // own edge is queued at the cycle its store wrote the pin, but the
        // board stands past that instruction when it next runs ahead, and the
        // checkpoint is taken there; a crossing that edge makes on a watched
        // pin (its own output into its own INT0 pin) comes at the edge's
        // instant, before the checkpoint, and fell back to where the board
        // stood, one run-ahead (the next edge) later. The checkpoint is the
        // instruction boundary right after the store, where the AVR would
        // first act on a flag the edge set inside it (7810D 6.7, p.15).
        let floor = self.checkpoint.as_ref().map_or(0, |cp| cp.board.cpu.cycles);
        self.rewind_to(self.cycle_at(now).max(floor), crossed);
        for pin in 0..BOARD_PINS {
            if crossed & (1 << pin) != 0 {
                self.board.set_input(pin, level(pin));
                self.given ^= 1 << pin;
            }
        }
        // A board that had not run past `now` keeps its checkpoint.
        self.log(Given::Pins { mask: crossed, levels: self.given & crossed });
    }

    /// The checkpoint log's length (tests: W4AVR-31's bound).
    #[cfg(test)]
    pub(super) fn log_len(&self) -> usize {
        self.checkpoint.as_ref().map_or(0, |cp| cp.log.len())
    }

    /// POLL3 (release blocker 39): the window the board has run through
    /// without reading a pin: from its last PINx read (or IRQ register
    /// store, which reads the levels as one does), batched or stopped for,
    /// to where it stands, and the pins it covers: inputs no interrupt
    /// sees, on a board with no part model on its pins (a DHT or a bus part
    /// takes the circuit's level as it runs). A board stopped at a read
    /// stands at it, so the window ends there. A level given anywhere
    /// inside the window reaches the program as it would at any other
    /// instant there (`take_inputs` rewinds only for a batched read at or
    /// after the instant given, and a stopped read takes the level of its
    /// own instant). `None` while unpowered, paused or debugged.
    pub fn read_free_window(&self) -> Option<(f64, f64, u32)> {
        if self.off_since.is_some() || self.dbg.active() || self.dbg.paused_at().is_some() || !self.board.cpu.p.parts.pins.is_empty() {
            return None;
        }
        let pins = self.board.input_mask() & !self.board.interrupt_inputs();
        if pins == 0 {
            return None;
        }
        let end = self.board.read_end();
        let from = if end == 0 { f64::NEG_INFINITY } else { self.time_of(end) };
        Some((from, self.time_of(self.board.cpu.cycles), pins))
    }

    /// W4AVR-32: a DHT on the board's pins takes `given` (its power and
    /// ambient at this evaluation) where the board stands; a change that
    /// matters goes on the checkpoint's log, so a replay gives it again
    /// (before, a rewind put back the sensor the checkpoint held).
    pub fn give_dht(&mut self, given: &DhtGiven) {
        let changed = self.board.cpu.p.parts.pins.get(given.slot as usize).is_some_and(|s| s.dht.changed_by(given));
        self.board.cpu.give_dht(given);
        if changed {
            self.log(Given::Dht(*given));
        }
    }

    /// W4AVR-33: a BMP280 on the board's bus takes `given` where the board
    /// stands, logged when it changes the sensor, as [`Self::give_dht`].
    /// W4AVR-34: an SSD1306 on the board's bus takes `given` where the board
    /// stands, logged when it changes the panel, as [`Self::give_bmp280`].
    pub fn give_ssd1306(&mut self, given: &Ssd1306Given) {
        use super::parts::I2cPart;
        let changed = matches!(self.board.cpu.p.parts.i2c.get(given.index as usize), Some(I2cPart::Ssd1306(d)) if d.changed_by(given));
        self.board.cpu.give_ssd1306(given);
        if changed {
            self.log(Given::Ssd1306(*given));
        }
    }

    /// W4AVR-34: each SSD1306 on the bus as it stood at `now` (a board that
    /// ran ahead, its checkpoint replayed there, as the debug reads): its
    /// bus place, the bytes written to it, its power and its image. Cold: the
    /// renderer's read.
    pub fn ssd1306_images(&self, now: f64) -> Vec<(usize, u32, bool, Ssd1306Image)> {
        use super::parts::I2cPart;
        let at = self.board_at(now);
        let cpu = &at.as_ref().unwrap_or(&self.board).cpu;
        cpu.p.parts.i2c.iter().enumerate().filter_map(|(k, d)| match d {
            I2cPart::Ssd1306(d) => Some((k, d.writes, d.powered, d.image())),
            _ => None,
        }).collect()
    }

    /// W4AVR-34: whether the SSD1306 at bus place `k` is lit, and the bytes
    /// written to it where the board stands. AVRCYC4: lit at `now`, not where
    /// the board's run-ahead has got to: a byte that turns it over counts
    /// from its own time (the display-on byte at its cycle, as the circuit
    /// sees a pin's edge at the edge's), with the time of the next such byte
    /// still ahead, the board's to come back at. An unpowered board's run
    /// past the loss has not happened (`drain_limit`). The bytes heard by
    /// `now` are dropped from the panel's list.
    pub fn ssd1306_lit(&mut self, k: usize, now: f64) -> Option<(bool, u32, Option<f64>)> {
        use super::parts::I2cPart;
        let by = self.off_since.map_or(now, |off| off.min(now));
        let (heard, next) = match self.board.cpu.p.parts.i2c.get(k) {
            Some(I2cPart::Ssd1306(d)) => {
                let heard = d.lit_moves.iter().take_while(|&&c| self.time_of(c) <= by).count();
                let next = if self.off_since.is_none() { d.lit_moves.get(heard).map(|&c| self.time_of(c)) } else { None };
                (heard, next)
            }
            _ => return None,
        };
        let Some(I2cPart::Ssd1306(d)) = self.board.cpu.p.parts.i2c.get_mut(k) else { return None };
        d.lit_moves.drain(..heard);
        let later = d.lit_moves.len();
        Some((d.lit() != (later % 2 == 1), d.writes, next))
    }

    /// SLEEP3: the chip load (`Cpu::chip_load`) as of `now`, `None` when no
    /// sleep or wake the board has run came at or before it (the load shown
    /// stands), and the next sleep's or wake's instant still ahead.
    pub fn chip_load(&mut self, now: f64) -> (Option<u16>, Option<f64>) {
        // RESETAREF (blocker 71): held in reset, and through the start-up
        // from a reset (the internal reset stays active for the time-out,
        // Figures 15-2..15-4), the chip draws the reset supply current.
        if self.held {
            return (Some(super::sleep::LOAD_RESET), None);
        }
        if self.off_since.is_none() && self.lead > 0 && self.origin_cycle == 0 {
            let t0 = self.time_of(0);
            if now < t0 {
                return (Some(super::sleep::LOAD_RESET), Some(t0));
            }
        }
        let by = self.off_since.map_or(now, |off| off.min(now));
        let moves = &self.board.cpu.pw.load_moves;
        let heard = moves.iter().take_while(|m| self.time_of(m.0) <= by).count();
        let load = if heard == moves.len() { Some(self.board.cpu.chip_load()) } else { heard.checked_sub(1).map(|k| moves[k].1) };
        let next = if self.off_since.is_none() { moves.get(heard).map(|m| self.time_of(m.0)) } else { None };
        self.board.cpu.pw.load_moves.drain(..heard);
        (load, next)
    }

    pub fn give_bmp280(&mut self, given: &Bmp280Given) {
        use super::parts::I2cPart;
        let changed = matches!(self.board.cpu.p.parts.i2c.get(given.index as usize), Some(I2cPart::Bmp280(b)) if b.changed_by(given));
        self.board.cpu.give_bmp280(given);
        if changed {
            self.log(Given::Bmp280(*given));
        }
    }

    /// W4AVR-43: the board pins whose level moves only at a kernel event
    /// that evaluates the board (`PartitionSolver::board_event_node`): while
    /// every input is one of them, the board reads without stopping.
    pub fn set_event_pins(&mut self, pins: u32) {
        if self.board.batch_pins() != pins {
            self.board.set_batch_pins(pins);
            self.log(Given::Batch(pins));
        }
    }

    pub fn event_pins(&self) -> u32 {
        self.board.batch_pins()
    }

    /// W4AVR-28: `given` goes on the checkpoint's log at the cycle the
    /// board stands at.
    fn log(&mut self, given: Given) {
        if let Some(cp) = self.checkpoint.as_mut() {
            cp.log.push((self.board.cpu.cycles, given));
        }
    }

    /// Brings a board that has run past `target` back to it, by replaying
    /// its checkpoint (when that is at or before `target`); a board with no
    /// checkpoint that old stays where it stands. Input levels given since
    /// the checkpoint are given again, except the pins in `skip`.
    fn rewind_to(&mut self, target: u64, skip: u32) {
        if self.board.cpu.cycles <= target || !self.checkpoint.as_ref().is_some_and(|cp| cp.board.cpu.cycles <= target) {
            return;
        }
        let mut cp = self.checkpoint.take().expect("checked just above");
        // W4AVR-31: the queue holds, oldest first, edges made before the
        // checkpoint (a replay's last instruction past its target, or a
        // refresh with an edge not yet due), then those of the `produced`
        // since it that are not yet shown (none of which shows before every
        // earlier one has). The earlier ones stay; the replay makes the
        // later ones again in order, of which the first `shown` already are.
        let unshown = self.queued.len().min(cp.produced);
        let shown = cp.produced - unshown;
        std::mem::swap(&mut self.board, &mut cp.board);
        self.queued.truncate(self.queued.len() - unshown);
        let stop = cp.replay(&mut self.board, target);
        // W4AVR-32: a DHT update logged past where the replay ended went
        // with the discarded run as well; the sensor has it from here (the
        // kernel gave it at an instant this board's clock has not reached
        // again, as the levels below). W4AVR-33: a BMP280's likewise.
        for (c, g) in &cp.log {
            if *c > self.board.cpu.cycles {
                match g {
                    Given::Dht(dht) => self.board.cpu.give_dht(dht),
                    Given::Bmp280(bmp) => self.board.cpu.give_bmp280(bmp),
                    Given::Ssd1306(oled) => self.board.cpu.give_ssd1306(oled),
                    // W4AVR-45: a reload's mask (logged at the cycle the
                    // carried board ran ahead to) is the circuit's from
                    // here, whatever the checkpoint's board batched.
                    Given::Batch(pins) => self.board.set_batch_pins(*pins),
                    _ => {}
                }
            }
        }
        self.spare.0 = Some(cp);
        // W4AVR-31: replayed to the very cycle a resume left from, the
        // instruction there runs unchecked again (it is the one resumed).
        if self.resumed == Some(self.board.cpu.cycles) {
            self.dbg.resuming = true;
        }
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
            if skip & (1 << pin) == 0 && matches!(self.board.drive_state(pin), PinState::Input | PinState::InputPullUp) {
                self.board.set_input(pin, self.given & (1 << pin) != 0);
            }
        }
    }

    /// The board's cycle count at `now` as classic's lock-stepped board has
    /// it, whose steps of `dt` are whole cycles: a time a rounding error past
    /// a whole cycle (0.0202 s is 323200.00000000006 cycles) is that cycle.
    pub(super) fn cycle_near(&self, now: f64) -> u64 {
        let c = ((now - self.origin_time) * CLOCK_HZ - 1e-6).ceil();
        self.origin_cycle + self.past_lead(c)
    }

    /// The last cycle a drain at `now` hands out: the last whose time has
    /// come, but never past where the board stands (a paused or unpowered
    /// board's clock has not moved on yet: its next cycles run later).
    /// W4AVR-46: an unpowered board stands at the power loss (classic's
    /// steps no more); what it ran ahead past it has not happened yet and
    /// comes out, slid by the outage, once the power is back.
    fn drain_limit(&self, now: f64) -> u64 {
        self.cycle_by(self.off_since.map_or(now, |off| off.min(now))).min(self.board.cpu.cycles)
    }

    /// The last cycle whose time has come at `now` (the same tolerance).
    pub(super) fn cycle_by(&self, now: f64) -> u64 {
        let c = ((now - self.origin_time) * CLOCK_HZ + 1e-6).floor();
        self.origin_cycle + self.past_lead(c)
    }

    /// W4AVR-24, `ArduinoMcu.drainSerialOutput`: the bytes the sketch sent
    /// whose time has come at `now`, oldest first. A board that ran ahead
    /// keeps the later ones for a later call.
    ///
    /// RESETAREF3 item 2: held in reset or unpowered since `off`, only the
    /// bytes whose frames ended by then (`sent_by`): "The I/O ports of the
    /// AVR are immediately reset to their initial state when a reset source
    /// goes active" (Atmel-42735B 15.1 p.72), so the transmitter loses the
    /// TxD pin it overrides (24.7 p.231) mid-frame, the tri-stated pin (the
    /// hold's `shown`) leaving the frame cut short of its stop bit; that
    /// byte, and any the board ran ahead to past the hold, was never sent.
    pub fn serial_take(&mut self, now: f64) -> Vec<u8> {
        let limit = match self.off_since {
            Some(off) if off <= now => self.sent_by(off),
            _ => Some(self.drain_limit(now)),
        };
        let mut out = std::mem::take(&mut self.carried);
        if let Some(limit) = limit {
            out.extend(self.serial_take_to(limit));
        }
        out
    }

    /// RESETAREF4 item 1: the time of the run's first reset that ran no
    /// bootloader because none is registered (a watchdog reset, or an
    /// external reset's release; a power-on or brown-out is `power_skip`'s), once its time has come at `now`; `None` while there is none.
    /// The host raises the `bootloader_not_run` warning from it (op 17) and
    /// reports it in the debug snapshot (op 9).
    pub fn boot_skip(&self, now: f64) -> Option<f64> {
        self.boot_skip_t.or_else(|| {
            let c = self.board.cpu.pw.boot_skip?;
            (c <= self.drain_limit(now)).then(|| self.event_time(c))
        })
    }

    /// The time the sketch first ran into erased application flash, once it
    /// has come at `now`; `None` while it has not. The host raises the
    /// `avr_erased_flash_executed` warning from it (op 19).
    pub fn erased_run(&self, now: f64) -> Option<f64> {
        self.erased_t.or_else(|| {
            let c = self.board.cpu.pw.erased_run?;
            (c <= self.drain_limit(now)).then(|| self.event_time(c))
        })
    }

    /// BOOTPOR: the time of the run's first power-on or brown-out reset that
    /// ran no bootloader because none is registered (op 18). No warning: a
    /// board's bootloader hands a power-on straight to the sketch, so the run
    /// differs only by its cycles.
    pub fn power_skip(&self) -> Option<f64> {
        self.power_skip_t
    }

    /// RESETAREF4 item 1: before a reset replaces the machine, its first
    /// bootloader-less watchdog reset at or before cycle `by` (and where the
    /// board stands) becomes the run's (`boot_skip_t`).
    fn carry_boot_skip(&mut self, by: u64) {
        if self.boot_skip_t.is_none() {
            self.boot_skip_t = self.board.cpu.pw.boot_skip.filter(|&c| c <= by.min(self.board.cpu.cycles)).map(|c| self.event_time(c));
        }
    }

    /// RESETAREF3 item 2: the last start cycle of a byte whose frame ended
    /// by `off`'s cycle; `None` while no queued byte's has. RESETAREF4 item
    /// 3: each byte by its own frame (`Usart::tx_ends`, the frame the baud
    /// rate made when it went out), not the rate at the hold.
    fn sent_by(&self, off: f64) -> Option<u64> {
        let off_cycle = self.cycle_by(off).min(self.board.cpu.cycles);
        let u = self.board.cpu.p.usart.as_ref()?;
        u.tx_cycles.iter().zip(&u.tx_ends).take_while(|&(_, &end)| end <= off_cycle).last().map(|(&start, _)| start)
    }

    /// The bytes whose start cycle is at or before `limit`, past the marks.
    fn serial_take_to(&mut self, limit: u64) -> Vec<u8> {
        let mark = self.serial_mark;
        let Some(u) = self.board.cpu.p.usart.as_mut() else { return Vec::new() };
        let mut out = Vec::new();
        let mut at = MarkCount::new(mark, self.serial_at_mark, limit);
        while let Some(&c) = u.tx_cycles.front() {
            if c > limit {
                break;
            }
            u.tx_cycles.pop_front();
            u.tx_ends.pop_front();
            let b = u.tx.pop_front().expect("tx and tx_cycles move together");
            if at.due(c) {
                out.push(b);
            }
        }
        self.serial_mark = self.serial_mark.max(limit);
        self.serial_at_mark = at.count;
        out
    }

    /// W4AVR-24: the host calls (`DeviceEvaluator::board_call`), as flat
    /// values: 1 serial drain (the bytes), 2 bus drain (`dropped`, then 8
    /// values per event: t, cycle, bus, a, b, c, d, cycles; bus 0 UART
    /// (a tx, b value), 1 I2C (a kind 0 start 1 restart 2 stop 3 address
    /// 4 write 5 read, b address or value, c read, d ack), 2 SPI (a mosi,
    /// b miso)), 3 serial input (`args` the bytes; returns true: evaluate
    /// the board again), 4 EEPROM (the bytes).
    /// W4AVR-26, debugging (`ArduinoMcu`'s): 5 set breakpoints (`args` the
    /// program byte addresses), 6 step (`args` min SP, then the addresses),
    /// 7 resume, 11 reset, each returning true (evaluate again); 8 paused
    /// at (the address, or nothing while running), 9 debug snapshot (pc,
    /// sp, sreg, cycles, r0..r31, then RESETAREF4's `boot_skip` time or
    /// NaN), 17 the `boot_skip` time (nothing while none), 10 read data (`args` address, length:
    /// the bytes).
    pub fn call(&mut self, now: f64, op: u32, args: &[f64], out: &mut Vec<f64>) -> Result<bool, String> {
        use super::bus::{BusEvent, I2cKind};
        match op {
            1 => out.extend(self.serial_take(now).into_iter().map(f64::from)),
            2 => {
                let (events, dropped) = self.bus_take(now);
                out.push(dropped as f64);
                for (t, e) in events {
                    let b = |x: bool| if x { 1.0 } else { 0.0 };
                    let row = match e {
                        BusEvent::Uart { cycle, tx, value, cycles } => [t, cycle as f64, 0.0, b(tx), value as f64, 0.0, 0.0, cycles as f64],
                        BusEvent::I2c { cycle, cycles, kind } => {
                            let (k, v, r, a) = match kind {
                                I2cKind::Start => (0.0, 0.0, 0.0, 0.0),
                                I2cKind::Restart => (1.0, 0.0, 0.0, 0.0),
                                I2cKind::Stop => (2.0, 0.0, 0.0, 0.0),
                                I2cKind::Address { address, read, ack } => (3.0, address as f64, b(read), b(ack)),
                                I2cKind::Write { value, ack } => (4.0, value as f64, 0.0, b(ack)),
                                I2cKind::Read { value, ack } => (5.0, value as f64, 0.0, b(ack)),
                            };
                            [t, cycle as f64, 1.0, k, v, r, a, cycles as f64]
                        }
                        BusEvent::Spi { cycle, mosi, miso, cycles } => [t, cycle as f64, 2.0, mosi as f64, miso as f64, 0.0, 0.0, cycles as f64],
                    };
                    out.extend_from_slice(&row);
                }
            }
            3 => {
                if args.iter().any(|&v| !(0.0..=255.0).contains(&v) || v.fract() != 0.0) {
                    return Err("serial input: each value must be a byte".to_string());
                }
                let bytes: Vec<u8> = args.iter().map(|&v| v as u8).collect();
                self.serial_input(now, &bytes);
                return Ok(true);
            }
            4 => out.extend(self.eeprom().into_iter().map(f64::from)),
            5 | 6 => {
                if args.iter().any(|&v| !(0.0..=f64::from(u32::MAX)).contains(&v) || v.fract() != 0.0) {
                    return Err("debug: addresses and the stack floor must be whole and not negative".to_string());
                }
                let words: Vec<u32> = args.iter().map(|&v| v as u32).collect();
                if op == 5 {
                    self.dbg.set_breakpoints(&words);
                    self.debug_from(now);
                } else {
                    let Some((&min_sp, addresses)) = words.split_first() else { return Err("debug step: no stack floor".to_string()) };
                    let paused = self.dbg.paused_at().is_some();
                    self.dbg.step_to(addresses, min_sp.min(u32::from(u16::MAX)) as u16);
                    if paused {
                        self.unpause(now);
                    } else {
                        self.debug_from(now);
                    }
                }
                return Ok(true);
            }
            7 => {
                if self.dbg.paused_at().is_some() {
                    self.dbg.resume();
                    self.unpause(now);
                }
                return Ok(true);
            }
            8 => out.extend(self.dbg.paused_at().map(f64::from)),
            9 => {
                let at = self.board_at(now);
                let cpu = &at.as_ref().unwrap_or(&self.board).cpu;
                out.extend_from_slice(&[f64::from(cpu.pc as u32 * 2), f64::from(cpu.sp()), f64::from(cpu.sreg()), cpu.cycles as f64]);
                out.extend(cpu.data[..32].iter().map(|&b| f64::from(b)));
                out.push(self.boot_skip(now).unwrap_or(f64::NAN));
            }
            10 => {
                let n = |k: usize| args.get(k).copied().unwrap_or(0.0).max(0.0).min(1e9) as usize;
                let at = self.board_at(now);
                out.extend(at.as_ref().unwrap_or(&self.board).cpu.read_data_range(n(0), n(1)).into_iter().map(f64::from));
            }
            11 => {
                match args.first() {
                    Some(&c) if c == 1.0 || c == 2.0 => self.caused_reset(now, c == 2.0),
                    _ => {
                        self.carry_boot_skip(self.cycle_by(now));
                        self.reset(now, 0, self.cycle_by(now));
                    }
                }
                return Ok(true);
            }
            17 => out.extend(self.boot_skip(now)),
            18 => out.extend(self.power_skip()),
            19 => out.extend(self.erased_run(now)),
            _ => return Err(format!("board call: unknown op {op}")),
        }
        Ok(false)
    }

    /// W4AVR-24, `ArduinoMcu.drainBusEvents`: the bus events whose time has
    /// come at `now`, each with its start time, and the board's dropped count.
    ///
    /// RESETAREF4 item 2: held in reset or unpowered since `off`, as the
    /// serial bytes (`serial_take`): a UART frame the program sent that had
    /// not ended by the hold was cut (TxD tri-stated, Atmel-42735B 15.1 p.72,
    /// 24.7 p.231) and is never handed out; one that had ended is, however
    /// late the host drains (`carried_bus` past the release).
    pub fn bus_take(&mut self, now: f64) -> (Vec<(f64, super::bus::BusEvent)>, u64) {
        let (limit, cut) = match self.off_since {
            Some(off) if off <= now => {
                let off_cycle = self.cycle_by(off).min(self.board.cpu.cycles);
                (off_cycle, Some(off_cycle))
            }
            _ => (self.drain_limit(now), None),
        };
        let mut out = std::mem::take(&mut self.carried_bus);
        out.extend(self.bus_take_to(limit, cut));
        (out, self.board.cpu.bus_dropped())
    }

    /// The bus events starting at or before `limit`, past the marks, less
    /// the program's UART frames still on the wire at cycle `cut`.
    fn bus_take_to(&mut self, limit: u64, cut: Option<u64>) -> Vec<(f64, super::bus::BusEvent)> {
        use super::bus::BusEvent;
        let mark = self.bus_mark;
        let mut out = Vec::new();
        let n = self.board.cpu.p.bus.events.iter().take_while(|e| e.cycle() <= limit).count();
        let taken: Vec<_> = self.board.cpu.p.bus.events.drain(..n).collect();
        let mut at = MarkCount::new(mark, self.bus_at_mark, limit);
        for e in taken {
            let cut_short = matches!(e, BusEvent::Uart { tx: true, cycle, cycles, .. } if cut.is_some_and(|c| cycle + cycles.max(0) as u64 > c));
            if at.due(e.cycle()) && !cut_short {
                out.push((self.event_time(e.cycle()), e));
            }
        }
        self.bus_mark = self.bus_mark.max(limit);
        self.bus_at_mark = at.count;
        // Spans no event still held (nor a replay from the checkpoint) can
        // fall in are dropped.
        let keep = self.checkpoint.as_ref().map_or(self.bus_mark, |cp| cp.board.cpu.cycles.min(self.bus_mark));
        let old = self.spans.iter().enumerate().take_while(|&(k, _)| self.spans.get(k + 1).map_or(self.origin_cycle, |n| n.0) <= keep).count();
        self.spans.drain(..old);
        out
    }

    /// W4AVR-28: a running board that has run past `now`, as it stood at
    /// `now` (classic's lock-stepped board): a copy of its checkpoint
    /// replayed there (cold, only for a debug read). `None`: the board
    /// itself stands there (paused, unpowered, or not ahead).
    #[cold]
    fn board_at(&self, now: f64) -> Option<AvrBoard> {
        if self.off_since.is_some() || self.dbg.paused_at().is_some() {
            return None;
        }
        let target = self.cycle_near(now);
        let cp = self.checkpoint.as_ref().filter(|_| self.board.cpu.cycles > target)?;
        let mut board = cp.board.clone();
        // W4AVR-45: a checkpoint past `target` was made where a rewind to it
        // ended, at the first instruction boundary after it: that is the
        // board at `now` (a board stopping at every read stands there
        // itself), not the run-ahead past it.
        if cp.board.cpu.cycles <= target {
            cp.replay(&mut board, target);
        }
        Some(board)
    }

    /// SRAMKEEP: the board as it stood at `target` when it has run past it
    /// (its checkpoint replayed there, as `board_at`), powered or not;
    /// `None`: the board itself stands there.
    #[cold]
    fn board_by_cycle(&self, target: u64) -> Option<AvrBoard> {
        let cp = self.checkpoint.as_ref().filter(|_| self.board.cpu.cycles > target)?;
        let mut board = cp.board.clone();
        if cp.board.cpu.cycles <= target {
            cp.replay(&mut board, target);
        }
        Some(board)
    }

    /// Breakpoints or a step set while the board runs take effect from
    /// `now`: a board that ran past it is brought back (its checkpoint) so
    /// the checks run from there; with no checkpoint, from where it stands.
    fn debug_from(&mut self, now: f64) {
        if self.off_since.is_none() && self.dbg.paused_at().is_none() {
            self.rewind_to(self.cycle_near(now), 0);
        }
    }

    /// A paused board resumed at `now`: the cycle it stood at runs at `now`
    /// (the time paused is lost, as classic's), from the evaluation the
    /// caller makes at `now`.
    fn unpause(&mut self, now: f64) {
        let c = self.board.cpu.cycles;
        self.resumed = Some(c);
        if now > self.paused_time {
            self.lose_clock(c, now);
        }
        // W4AVR-28: resumed while unpowered, the board still stands until
        // the power comes back; the outage it then makes up starts here,
        // not at the power loss (the paused time is already lost above).
        if self.off_since.is_some_and(|off| off < now) {
            self.off_since = Some(now);
        }
        self.pending = Some(Pending { at: now.max(self.paused_time), stop: Stop::Deadline });
    }

    /// `SimEngine.resetArduino`: a new machine from the same flash, its
    /// clock booted at `now` (cycle 0), its serial and bus buffers empty,
    /// its pins inputs; breakpoints stay, a pause and a step do not.
    ///
    /// R176 (EDGEIC6): also the reset a power outage (VCC at or below VBOT)
    /// makes. The EEPROM is non-volatile and keeps its bytes, and the parts
    /// on the board's pins and bus stay wired (classic's `reset()` keeps its
    /// `eepromBackend` and its pin and TWI targets). The data space starts
    /// zero-filled, the new machine's deterministic fill: real SRAM holds
    /// undefined values after power-up (the datasheet gives none).
    ///
    /// BOOTPOR: `lost` is the MCUSR flag of the power loss that ended (0 for
    /// none: the host's own reset, or an external reset alone).
    ///
    /// SRAMKEEP: a reset sets the I/O registers to their initial values
    /// (Atmel-42735B 15.1 p.72), not SRAM: unless the supply fell to VPOT (a
    /// power-on reset, `lost` PORF), SRAM keeps what it held at cycle `at`,
    /// the reset's moment (the board may have run past it). A brown-out's
    /// supply stays above VPOT, and the chip's MCUSR flags survive it
    /// (15.9.1 p.79): SRAM is kept there too. The registers r0-r31 start
    /// zeroed as before (the datasheet gives them no reset value either).
    fn reset(&mut self, now: f64, lost: u8, at: u64) {
        // RESETAREF2: released from an external reset, MCUSR keeps its flags
        // and gains EXTRF (Atmel-42735B 15.9.1 p.79: only a power-on reset
        // or a written zero clears a flag), and the chip starts at its reset
        // vector: the registered bootloader in the boot section, or the
        // sketch at word 0 with none (boot.rs `reset_vector_of`).
        let ext = std::mem::take(&mut self.ext_held);
        // The old machine's entry into erased flash outlives it, if it came by
        // this reset.
        if self.erased_t.is_none() {
            let by = at.min(self.board.cpu.cycles);
            self.erased_t = self.board.cpu.pw.erased_run.filter(|&c| c <= by).map(|c| self.event_time(c));
        }
        let mut fresh = AvrBoard::new((*self.board.cpu.prog).clone());
        fresh.cpu.eeprom_memory_mut().copy_from_slice(self.board.cpu.eeprom_memory());
        if lost != super::boot::PORF {
            let then = self.board_by_cycle(at);
            let sram = &then.as_ref().unwrap_or(&self.board).cpu.data[REGISTER_SPACE..];
            fresh.cpu.data[REGISTER_SPACE..].copy_from_slice(sram);
        }
        std::mem::swap(&mut fresh.cpu.p.parts, &mut self.board.cpu.p.parts);
        fresh.cpu.parts_after_board_reset();
        // SLEEP2: the reset vector carries.
        fresh.cpu.pw.boot_start = self.board.cpu.pw.boot_start;
        // BOOTPOR (15.9.1): a power-on leaves PORF alone, a brown-out adds
        // BORF; then the chip starts at its reset vector. With no bootloader
        // MCUSR stays 0, what a board's bootloader hands the sketch.
        if lost != 0 && fresh.cpu.pw.boot_start != 0 {
            let kept = if lost == super::boot::PORF { 0 } else { self.board.cpu.data[super::sleep::MCUSR] };
            fresh.cpu.data[super::sleep::MCUSR] = kept | lost;
            fresh.cpu.boot_reset();
        }
        if ext {
            let kept = if lost != 0 && fresh.cpu.pw.boot_start != 0 { fresh.cpu.data[super::sleep::MCUSR] } else { self.board.cpu.data[super::sleep::MCUSR] };
            fresh.cpu.data[super::sleep::MCUSR] = kept | super::boot::EXTRF;
            fresh.cpu.boot_reset();
            // RESETAREF4 item 1: an external reset with no bootloader
            // registered starts the sketch directly, at the release.
            if fresh.cpu.pw.boot_start == 0 && self.boot_skip_t.is_none() {
                self.boot_skip_t = Some(now);
            }
        }
        self.board = fresh;
        for (pin, s) in self.shown.iter_mut().enumerate() {
            *s = self.board.drive_state(pin);
        }
        // The reset time-out and start-up (EDGEIC5): cycle 0 runs then.
        self.origin_time = now;
        self.lead = AVR_START_UP_CYCLES;
        self.origin_cycle = 0;
        self.spans.clear();
        self.pending = Some(Pending { at: now, stop: Stop::Deadline });
        self.queued.clear();
        self.given = 0;
        self.checkpoint = None;
        self.spare.0 = None;
        self.serial_mark = 0;
        self.bus_mark = 0;
        self.serial_at_mark = 0;
        self.bus_at_mark = 0;
        self.dbg.on_reset();
        self.resumed = None;
        if self.off_since.is_some() {
            self.off_since = Some(now);
        }
    }

    /// RESETCAUSE (op 11 with a cause): the reset a real board's button
    /// (`upload` false) or an upload makes. With a bootloader registered, on
    /// a powered board not held in reset, the chip starts at its reset vector
    /// after the start-up: a button as an external reset released (MCUSR
    /// gains EXTRF, 15.9.1 p.79), an upload as the watchdog reset the
    /// bootloader ends it with (WDRF, WDE forced on, 15.9.2 p.81). What was
    /// sent by `now` is kept, as across a RESET hold. Otherwise the reset is
    /// the one without a cause; with no bootloader it also counts as a reset
    /// that ran none (`boot_skip`), which the one without a cause does not.
    fn caused_reset(&mut self, now: f64, upload: bool) {
        let image = self.board.cpu.pw.boot_start != 0;
        let running = self.off_since.is_none();
        if !(image && running) {
            self.carry_boot_skip(self.cycle_by(now));
            self.reset(now, 0, self.cycle_by(now));
            if !image && running && self.boot_skip_t.is_none() {
                self.boot_skip_t = Some(now);
            }
            return;
        }
        self.rewind_to(self.cycle_near(now), 0);
        let kept = self.sent_by(now).map_or_else(Vec::new, |limit| self.serial_take_to(limit));
        let off_cycle = self.cycle_by(now).min(self.board.cpu.cycles);
        let kept_bus = self.bus_take_to(off_cycle, Some(off_cycle));
        let flag = if upload { super::sleep::WDRF } else { super::boot::EXTRF };
        let mcusr = self.board.cpu.data[super::sleep::MCUSR] | flag;
        self.reset(now, 0, self.cycle_by(now));
        self.carried.extend(kept);
        self.carried_bus.extend(kept_bus);
        let cpu = &mut self.board.cpu;
        cpu.data[super::sleep::MCUSR] = mcusr;
        if upload {
            cpu.data[super::sleep::WDTCSR] = super::sleep::WDE;
            cpu.wdt_schedule();
        }
        cpu.boot_reset();
    }

    /// W4AVR-24, `ArduinoMcu.writeSerialInput`: `bytes` queue on the
    /// receiver at `now`, the board brought back there first when it has
    /// run ahead. The caller evaluates the board again at `now`.
    pub fn serial_input(&mut self, now: f64, bytes: &[u8]) {
        // W4AVR-31: while unpowered, classic's board stands where the power
        // went (it steps no more), so the bytes land there, not at the cycle
        // this board ran ahead to (a later rewind to before that would drop
        // them).
        let at = self.off_since.unwrap_or(now);
        self.rewind_to(self.cycle_near(at), 0);
        if let Some(cp) = self.checkpoint.as_mut() {
            let from = cp.bytes.len() as u32;
            cp.bytes.extend_from_slice(bytes);
            let to = cp.bytes.len() as u32;
            cp.log.push((self.board.cpu.cycles, Given::Serial { from, to }));
        }
        self.board.cpu.serial_write(bytes);
    }

    /// `ArduinoMcu.readEeprom`: the 1 KB EEPROM (a copy).
    pub fn eeprom(&self) -> Vec<u8> {
        self.board.cpu.eeprom_memory().to_vec()
    }

    /// Whether the board is unpowered (its clock stopped).
    pub fn is_off(&self) -> bool {
        self.off_since.is_some()
    }

    fn show_due(&mut self, now: f64) -> bool {
        let n = self.queued.iter().take_while(|e| e.0 <= now).count();
        let mut changed = false;
        for (at, pin, state) in self.queued.drain(..n) {
            changed |= self.shown[pin as usize] != state;
            self.shown[pin as usize] = state;
            if self.heard_mask & (1 << pin) != 0 {
                self.heard.push((at, pin, state));
            }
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
/// W7-R7c: the Pico's host rides the same store and tokens (one token space,
/// so a release never needs the board's kind).
mod carried {
    use super::BoardHost;
    use std::cell::{Cell, RefCell};
    use std::collections::BTreeMap;

    enum Carried {
        Avr(BoardHost),
        #[cfg(feature = "rp2040")]
        Pico(crate::mcu::rp2040::host::PicoHost),
    }

    thread_local! {
        static STORE: RefCell<BTreeMap<u32, Carried>> = const { RefCell::new(BTreeMap::new()) };
        static NEXT: Cell<u32> = const { Cell::new(1) };
    }

    fn put(board: Carried) -> u32 {
        let token = NEXT.with(|n| {
            let t = n.get();
            n.set(t.checked_add(1).expect("board carry tokens exhausted"));
            t
        });
        STORE.with(|s| s.borrow_mut().insert(token, board));
        token
    }

    /// Holds `host` and returns its token (never `0`, never reused).
    pub fn stash(host: BoardHost) -> u32 {
        put(Carried::Avr(host))
    }

    /// A copy of the board under `token`; the store keeps it until the load
    /// commits (`carry::release_loaded_boards`) or its owner releases it, so
    /// a load that fails after seeding leaves it for a retry.
    pub fn claim(token: u32) -> Option<BoardHost> {
        STORE.with(|s| match s.borrow().get(&token) {
            Some(Carried::Avr(h)) => Some(h.clone()),
            _ => None,
        })
    }

    /// W7-R7c: holds a Pico's host (as [`stash`]).
    #[cfg(feature = "rp2040")]
    pub fn stash_pico(host: crate::mcu::rp2040::host::PicoHost) -> u32 {
        put(Carried::Pico(host))
    }

    /// W7-R7c: a copy of the Pico under `token` (as [`claim`]); its SRAM
    /// and boot ROM pages are shared copy-on-write with the stored one.
    #[cfg(feature = "rp2040")]
    pub fn claim_pico(token: u32) -> Option<crate::mcu::rp2040::host::PicoHost> {
        STORE.with(|s| match s.borrow().get(&token) {
            Some(Carried::Pico(h)) => Some(h.clone()),
            _ => None,
        })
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
#[cfg(feature = "rp2040")]
pub use carried::{claim_pico as claim_carried_pico, stash_pico as stash_carried_pico};
#[cfg(test)]
pub use carried::held as carried_held;

/// W4AVR-35: a drain's dedup against its mark (the last cycle handed out
/// before) and the count already handed out AT that cycle: an item before
/// the mark was handed out, the first `count` at it were, the rest are
/// due. `count` ends as the number handed out at the new mark (`limit`,
/// when it moves past the old one).
struct MarkCount {
    mark: u64,
    skip: u32,
    limit: u64,
    count: u32,
}

impl MarkCount {
    fn new(mark: u64, at_mark: u32, limit: u64) -> Self {
        let count = if limit > mark { 0 } else { at_mark };
        MarkCount { mark, skip: at_mark, limit, count }
    }

    /// Whether an item at `cycle` (in order, `cycle <= limit`) is due.
    fn due(&mut self, cycle: u64) -> bool {
        let due = if cycle < self.mark {
            false
        } else if cycle == self.mark && self.skip > 0 {
            self.skip -= 1;
            false
        } else {
            true
        };
        if due && cycle == self.limit.max(self.mark) {
            self.count += 1;
        }
        due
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

impl crate::snapshot::HeapBytes for Checkpoint {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.produced, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.log, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bytes, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Given {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Given::Pins { mask, levels } => crate::snapshot::HeapBytes::heap_bytes(mask, w) + crate::snapshot::HeapBytes::heap_bytes(levels, w),
            Given::Adc { mask, volts, avcc, aref } => crate::snapshot::HeapBytes::heap_bytes(mask, w) + crate::snapshot::HeapBytes::heap_bytes(volts, w) + crate::snapshot::HeapBytes::heap_bytes(avcc, w) + crate::snapshot::HeapBytes::heap_bytes(aref, w),
            Given::Serial { from, to } => crate::snapshot::HeapBytes::heap_bytes(from, w) + crate::snapshot::HeapBytes::heap_bytes(to, w),
            Given::Dht(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Given::Bmp280(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Given::Ssd1306(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Given::Batch(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for BoardHost {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.origin_cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lead, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pending, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shown, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.queued, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.off_since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.given, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.checkpoint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.spare, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_mark, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bus_mark, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.serial_at_mark, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bus_at_mark, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.spans, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dbg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.paused_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.resumed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.servos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.heard, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lcds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mxs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.heard_mask, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ran_from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adc_reference, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ext_low, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ext_held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.carried, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.boot_skip_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.erased_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lost, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power_skip_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.carried_bus, w); }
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
