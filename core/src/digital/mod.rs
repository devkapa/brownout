//! The digital core (core/README.md, "Kernel semantics: the digital core
//! (W1c)"). Orchestrator-owned: this file holds the typed view of an IC record
//! every submodule shares; the submodules belong to their W1c/W1d workers.
//!
//! - `power`, `levels`, `floating`: IC power, pin reads and the floating model
//!   (W1c worker C1). Pure functions of an [`IcRecord`] and voltages.
//! - `combinational`, `delay`: the 11 truth tables and the mapping of an
//!   evaluation onto driver requests (W1c worker C2).
//! - `sequential`, `memory`: the W1d register/memory families' own state and
//!   per-kind evaluators (D1/D2) — [`FamilyOutput`] is the interface
//!   `devices::ics`'s dispatcher (W1d worker K1) turns into `DriverRequest`s
//!   and digital-slot writes, mirroring `delay::driver_requests`'s job for
//!   the combinational family.
//! - `shift`, `counters`, `decoder`: the W1h logic ICs (74hc595/165, cd4017/
//!   cd4060, cd4511), each the seam of its own item: record layout and reader
//!   checks now, state and evaluators when the item lands. They register through
//!   [`is_sequential_ic`] and [`output_capable`] below, which ask each module
//!   (`handles`, `output_capable`) instead of listing its kinds, so an item
//!   never edits this file.
//! - `ne555`: the NE555's comparators, latch, output stages, element current
//!   and crossing thresholds (W1e worker E1). Pure functions of an
//!   [`IcRecord`], its latch and voltages.

pub mod combinational;
pub mod counters;
pub mod decoder;
pub mod delay;
pub mod floating;
pub mod levels;
pub mod memory;
pub mod ne555;
pub mod power;
pub mod sag;
pub mod sequential;
pub mod shift;

use crate::drivers::DelaySet;
use crate::events::Mode;
use crate::kinds::{self, ic_param};
use crate::program::{Device, PIN_FLAG_OPEN, PIN_FLAG_OPEN_HIGH};

/// One logic pin of an IC record, in `icPinMap` order (core/README.md, "IC
/// logic pins").
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcPin {
    pub node: usize,
    /// Classic's open-pin rule (pin record flag bit 0).
    pub open: bool,
    /// In `IC_OPEN_HIGH_PINS` (pin record flag bit 1).
    pub open_high: bool,
    /// FNV-1a state after `${id}:${pin}:` and after `${id}:${pin}:undefined:`.
    pub open_hash: u32,
    pub dead_hash: u32,
    /// Blob flag `FLOATING_INPUT`: an open pin of this kind gets a pull.
    pub floating_input: bool,
    /// Blob flag `OPEN_COLLECTOR`: a committed HIGH releases the pin.
    pub open_collector: bool,
}

/// A combinational IC record, validated by `program.rs` and typed here.
#[derive(Debug, Clone, PartialEq)]
pub struct IcRecord {
    pub kind: u32,
    pub vcc: IcPin,
    pub gnd: IcPin,
    pub logic: Vec<IcPin>,
    pub vcc_min: f64,
    pub vcc_max: f64,
    pub ttl: bool,
    /// Set on an MCU board's record too (W4AVR-8): `power::thresholds_for`
    /// and `threshold_kinks` ask for a board only inside this branch, so a
    /// logic IC's path carries no board test.
    pub cmos_ratio: bool,
    /// Both supply pins wired and not a board (W4AVR-8): `power::powered`'s
    /// verdict is then the window, one byte tested where `!vcc.open &&
    /// !gnd.open` tested two; anything else is a board's rule or unpowered.
    pub plain: bool,
    pub vil: Option<f64>,
    pub vih: Option<f64>,
    /// `(vtPlus, vtMinus)` for a Schmitt part.
    pub schmitt: Option<(f64, f64)>,
    pub nominal: f64,
    /// `None` means classic's plain 50 ohm output.
    pub io_max: Option<f64>,
    pub delay: f64,
    /// The first of this IC's digital slots.
    pub slot_base: usize,
    /// The delay tail's `(dH, dL)` pairs, in the kind's pair order
    /// (core/README.md, "IC delay tail"); empty for a kind without a tail.
    pub delays: Vec<(f64, f64)>,
    /// Params after the tail (the EEPROMs' `tWC`, `sdp`); empty otherwise.
    pub extra: Vec<f64>,
    /// An NE555 with something on its CTL pin: both comparator references are
    /// read from that pin ([`ne555::references`]). `false` with CTL alone on
    /// its net, where they are 1/3 and 2/3 of the supply, and on any other
    /// kind.
    pub ctl: bool,
    /// The node a 555's comparators read as pin 1, where that is a tap of its
    /// own (`partition::expand_control_taps`): the record's ninth pin.
    pub sense: Option<usize>,
}

impl IcRecord {
    /// What a 555's TRIG, THR and CTL are measured from: pin 1.
    pub fn reference(&self) -> usize {
        self.sense.unwrap_or(self.gnd.node)
    }
}

/// Whether `kind` is a sequential IC: the W1d registers (codes 70-72) and the
/// W1h shift registers, counters and decoder, each of which answers for its own
/// kinds (`handles` is `false` until its item lands).
pub fn is_sequential_ic(kind: u32) -> bool {
    matches!(kind, kinds::IC_74LS161 | kinds::IC_74LS173 | kinds::IC_74HC74) || shift::handles(kind) || counters::handles(kind) || decoder::handles(kind)
}

/// Whether `kind` is a W1d memory (codes 80-82).
pub fn is_memory_ic(kind: u32) -> bool {
    matches!(kind, kinds::IC_74LS189 | kinds::IC_28C16 | kinds::IC_28C256)
}

/// Whether `kind` is the NE555 (code 40), an IC for W1c points 1-3, 8 and 9
/// with its own evaluator (core/README.md, "Kernel semantics: NE555").
pub fn is_ne555(kind: u32) -> bool {
    kind == kinds::NE555
}

/// Whether `kind` is any IC with an `IcRecord`: combinational, sequential,
/// memory or the NE555. W1c's call sites that meant "an IC" use this.
pub fn is_ic(kind: u32) -> bool {
    is_combinational_ic(kind) || is_sequential_ic(kind) || is_memory_ic(kind) || is_ne555(kind) || is_mcu_board(kind) || is_board_part(kind)
}

/// Whether `kind` is a board part's electrical side (W4AVR-30: the DHT,
/// `kinds::DHT`; W4AVR-33: the BMP280, `kinds::BMP280`; W4AVR-34: the SSD1306,
/// `kinds::SSD1306`; W4AVR-40: the servo, `kinds::SERVO`; W4AVR-38: the
/// HD44780, `kinds::HD44780`; W4AVR-39: the MAX7219, `kinds::MAX7219`, at
/// 94 so the block stays contiguous): an IC-family record
/// with no logic output, whose one driver is its power-gated supply load
/// (`devices::ics`, `Family::Part`). One compare (the block is contiguous).
/// Always false without the `avr` feature.
pub fn is_board_part(kind: u32) -> bool {
    cfg!(feature = "avr") && kind.wrapping_sub(kinds::MAX7219) <= kinds::HD44780 - kinds::MAX7219
}

/// EDGEIC6c: the logic pins an IC stamps a pull-up branch on besides its
/// output-capable ones (their nodes join its supply's partition as theirs
/// do): an HD44780's connected lines but E (`[rs, e, d0..d7, rw]`; HD44780U
/// ADE-207-272(Z) note 5, p.54), in pin order. None for any other kind.
pub fn pullup_pins(ic: &IcRecord) -> impl Iterator<Item = usize> + '_ {
    let count = if ic.kind == kinds::HD44780 { ic.logic.len() } else { 0 };
    (0..count).filter(move |&i| i != 1 && !ic.logic[i].open)
}

/// Whether `kind` is an MCU board (codes 100-101, W4-AVR P2): an IC-family
/// device whose supply is `5v`/`gnd` and whose logic pins are both read and
/// driven by the running program (`devices::ics`, `Family::Avr`). Always
/// false without the `avr` feature, where the codes have no shape.
pub fn is_mcu_board(kind: u32) -> bool {
    cfg!(feature = "avr") && matches!(kind, kinds::ARDUINO_UNO | kinds::ARDUINO_NANO) || is_pico_board(kind)
}

/// W7-R7 P2: whether `kind` is the Pico (`Family::Pico`): an MCU board whose
/// supply pin is `3v3` and whose program runs on `mcu::rp2040`. Needs both
/// `avr` (the board machinery) and `rp2040`.
pub fn is_pico_board(kind: u32) -> bool {
    cfg!(all(feature = "avr", feature = "rp2040")) && kind == kinds::RASPBERRY_PI_PICO
}

/// Whether `kind` is one of the W1c combinational IC codes.
pub fn is_combinational_ic(kind: u32) -> bool {
    matches!(
        kind,
        kinds::IC_74LS00
            | kinds::IC_74LS04
            | kinds::IC_74LS08
            | kinds::IC_74LS32
            | kinds::IC_74LS86
            | kinds::IC_74LS157
            | kinds::IC_74LS153
            | kinds::IC_74LS283
            | kinds::IC_74HC138
            | kinds::IC_74HC14
            | kinds::IC_74LS47
            | kinds::IC_74LS245
            | kinds::IC_74LS02
            | kinds::IC_74HC00
            | kinds::IC_74HC02
            | kinds::IC_74HC04
            | kinds::IC_74HC08
            | kinds::IC_74HC32
            | kinds::IC_74HC86
            | kinds::IC_74HC283
    )
}

/// Whether `kind`'s output-capable pins are also READ, not driven-only (W1c
/// contract point 3's 74ls245 rule, generalised by W1d memories point 1 to
/// the EEPROMs' `io0..io7`): such a pin can never be crossing-watched (its
/// own IC's commit would race the watch — `solve::mod`'s
/// `register_ic_read_pin_watches` already excludes every output-capable pin
/// uniformly) and forces any dynamic partition holding one to be stepped
/// instead of closed-form (`partition::build`). The 74ls189's `/o` pins are
/// driven only (its address/data lines are separate read pins), so it is
/// NOT included here.
pub fn is_read_and_driven(kind: u32) -> bool {
    matches!(kind, kinds::IC_74LS245 | kinds::IC_28C16 | kinds::IC_28C256) || is_mcu_board(kind)
}

// ---- output_capable: every IC kind's driver footprint ---------------------
//
// Moved here from `combinational.rs` (W1d): this is the one table describing
// which logic-pin indices own a digital slot and a `Driver`, across every IC
// kind this crate knows, combinational and W1d sequential/memory alike.
// `combinational::output_capable` now just forwards to this copy, so its many
// existing call sites (and its own tests) keep compiling unchanged.

const OUT_QUAD3: [usize; 4] = [2, 5, 8, 11];
const OUT_HEX2: [usize; 6] = [1, 3, 5, 7, 9, 11];
const OUT_157: [usize; 4] = [4, 7, 10, 13];
/// `74ls153` logic pins `a b /1g /2g 1c0 1c1 1c2 1c3 1y 2c0 2c1 2c2 2c3 2y` (classic's `icPinMap` order): `1y` and `2y`.
const OUT_153: [usize; 2] = [8, 13];
const OUT_283: [usize; 5] = [9, 10, 11, 12, 13];
const OUT_138: [usize; 8] = [6, 7, 8, 9, 10, 11, 12, 13];
const OUT_47: [usize; 7] = [7, 8, 9, 10, 11, 12, 13];
const OUT_245: [usize; 16] = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
/// 74ls161: `/clr clk /load enp ent a b c d` (0-8, `r`), `qa qb qc qd rco`
/// (9-13, `o`) — core/README.md's sequential pin table.
const OUT_161: [usize; 5] = [9, 10, 11, 12, 13];
/// 74ls173: `/clr clk m n g1 g2 d1 d2 d3 d4` (0-9, `r`), `q1 q2 q3 q4` (10-13,
/// `o`).
const OUT_173: [usize; 4] = [10, 11, 12, 13];
/// 74hc74: `clr1_n d1 clk1 pre1_n` (0-3, `r`), `q1 q1_n q2_n q2` (4-7, `o`),
/// `pre2_n clk2 d2 clr2_n` (8-11, `r`).
const OUT_74HC74: [usize; 4] = [4, 5, 6, 7];
/// 74ls189: `a0 a1 a2 a3 d1 d2 d3 d4 /cs /we` (0-9, `r`), `/o1 /o2 /o3 /o4`
/// (10-13, `o`).
const OUT_189: [usize; 4] = [10, 11, 12, 13];
/// 28c16: `a0..a10 /oe /ce /we` (0-13, `r`), `io0..io7` (14-21, `o`/`r`).
const OUT_28C16: [usize; 8] = [14, 15, 16, 17, 18, 19, 20, 21];
/// 28c256: `a0..a14 /oe /ce /we` (0-17, `r`), `io0..io7` (18-25, `o`/`r`).
const OUT_28C256: [usize; 8] = [18, 19, 20, 21, 22, 23, 24, 25];
/// An MCU board: `d0..d13 a0..a5` (0-19, `o`/`r`); the Nano's `a6 a7` (20-21)
/// are analog-only and have no driver.
const OUT_BOARD: [usize; 20] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19];
/// W7-R7 P2: every Pico logic pin is a GPIO (`kinds::PICO_LOGIC_PINS`).
const OUT_PICO: [usize; 27] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26];

// NE555 logic indices, in the record's pin order after `8` and `1`
// (core/README.md, "NE555 record"). `digital::ne555` re-exports them under
// its locked names (`TRIG`, `OUT`, ...); they live here so this table and
// the evaluator share one definition.
pub const NE555_TRIG: usize = 0;
pub const NE555_OUT: usize = 1;
pub const NE555_RST: usize = 2;
pub const NE555_CV: usize = 3;
pub const NE555_THR: usize = 4;
pub const NE555_DIS: usize = 5;
/// OUT and DIS: each is its own driver stage, not a logic output.
const OUT_555: [usize; 2] = [NE555_OUT, NE555_DIS];

/// The logic pins (indices, pin order) output `out` of an IC of `kind` is a
/// function of, where the model computes each output from its own gate's
/// inputs (the quad two-input gates, the hex inverters); `None` for any
/// other kind, whose outputs read every input as far as this crate states.
pub fn output_inputs(kind: u32, out: usize) -> Option<&'static [usize]> {
    const QUAD: [[usize; 2]; 4] = [[0, 1], [3, 4], [6, 7], [9, 10]];
    const HEX: [[usize; 1]; 6] = [[0], [2], [4], [6], [8], [10]];
    match kind {
        kinds::IC_74LS00 | kinds::IC_74LS08 | kinds::IC_74LS32 | kinds::IC_74LS86 | kinds::IC_74LS02 | kinds::IC_74HC00 | kinds::IC_74HC02 | kinds::IC_74HC08 | kinds::IC_74HC32 | kinds::IC_74HC86 => OUT_QUAD3.iter().position(|&o| o == out).map(|k| &QUAD[k][..]),
        kinds::IC_74LS04 | kinds::IC_74HC14 | kinds::IC_74HC04 => OUT_HEX2.iter().position(|&o| o == out).map(|k| &HEX[k][..]),
        _ => None,
    }
}

/// Indices into an IC's logic pins (pin order) that own a digital slot and a
/// `Driver`, across every IC kind — combinational (README's "IC logic pins"
/// table) and W1d sequential/memory (README's "Sequential and memory IC
/// logic pins" table) alike. `&[]` for a kind this crate does not know.
pub fn output_capable(kind: u32) -> &'static [usize] {
    match kind {
        kinds::IC_74LS00 | kinds::IC_74LS08 | kinds::IC_74LS32 | kinds::IC_74LS86 | kinds::IC_74LS02 | kinds::IC_74HC00 | kinds::IC_74HC02 | kinds::IC_74HC08 | kinds::IC_74HC32 | kinds::IC_74HC86 => &OUT_QUAD3,
        kinds::IC_74LS04 | kinds::IC_74HC14 | kinds::IC_74HC04 => &OUT_HEX2,
        kinds::IC_74LS157 => &OUT_157,
        kinds::IC_74LS153 => &OUT_153,
        kinds::IC_74LS283 | kinds::IC_74HC283 => &OUT_283,
        kinds::IC_74HC138 => &OUT_138,
        kinds::IC_74LS47 => &OUT_47,
        kinds::IC_74LS245 => &OUT_245,
        kinds::IC_74LS161 => &OUT_161,
        kinds::IC_74LS173 => &OUT_173,
        kinds::IC_74HC74 => &OUT_74HC74,
        kinds::IC_74LS189 => &OUT_189,
        kinds::IC_28C16 => &OUT_28C16,
        kinds::IC_28C256 => &OUT_28C256,
        kinds::NE555 => &OUT_555,
        kinds::ARDUINO_UNO | kinds::ARDUINO_NANO if is_mcu_board(kind) => &OUT_BOARD,
        kinds::RASPBERRY_PI_PICO if is_pico_board(kind) => &OUT_PICO,
        // The W1h modules answer for their own kinds, `&[]` for any other.
        _ => match shift::output_capable(kind) {
            [] => match counters::output_capable(kind) {
                [] => decoder::output_capable(kind),
                out => out,
            },
            out => out,
        },
    }
}

/// One family evaluator's per-delta output (W1d contract, "Kernel semantics:
/// sequential ICs"/"...memories") — what `devices::ics`'s dispatcher turns
/// into `DriverRequest`s and digital-slot writes, the W1d counterpart of
/// `delay::driver_requests` for the combinational family.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FamilyOutput {
    /// One `(level, delays)` per [`output_capable`]`(kind)` pin, in that same
    /// order — always a concrete [`Mode`] (`Hiz` included: W1d delays point
    /// 4, "no IC requests a reset any more" past the combinational family).
    pub requests: Vec<(Mode, DelaySet)>,
    /// One entry per this kind's digital slot (`kinds::shape(kind).digital_slots`),
    /// `NaN` meaning absent — a DIFFERENT indexing from `requests`: the
    /// README's per-kind readout tables map some slots to state that has no
    /// driver of its own (a 161's bare `<id>` count) and leave some drivers
    /// with no slot at all (its `rco` pin).
    pub slots: Vec<f64>,
    /// `(at, tag)` pairs for `DriverRequest::Timer` — the EEPROMs' pending
    /// write-completion deadline (W1d, "Kernel semantics: memories", point
    /// 4.2 and point 5) is the one producer.
    pub timers: Vec<(f64, u64)>,
}

impl IcRecord {
    /// Types a device the reader already validated against its IC shape
    /// (pin, param and blob counts, flag codes, slot range), so nothing here
    /// can fail.
    pub fn from_device(device: &Device) -> IcRecord {
        let pin = |i: usize, blob_flags: u32| {
            let p = &device.pins[i];
            IcPin {
                node: p.node,
                open: p.flags & PIN_FLAG_OPEN != 0,
                open_high: p.flags & PIN_FLAG_OPEN_HIGH != 0,
                open_hash: p.open_hash,
                dead_hash: p.dead_hash,
                floating_input: blob_flags & kinds::PIN_FLOATING_INPUT != 0,
                open_collector: blob_flags & kinds::PIN_OPEN_COLLECTOR != 0,
            }
        };
        let p = &device.params;
        if is_mcu_board(device.kind) {
            // A board's params are `[vcc, usb_power, idle_current]`, not the
            // IC table: its power window and thresholds are its own
            // (`power::powered`/`ic_power`'s board branch), its outputs
            // classic's plain 50 ohm, and the params ride along in `extra`.
            return IcRecord {
                kind: device.kind,
                vcc: pin(0, 0),
                gnd: pin(1, 0),
                logic: (2..device.pins.len()).map(|i| pin(i, device.blob[i - 1] as u32)).collect(),
                // The window's floor is the strict 3 V verdict, its ceiling
                // none (`levels::power_window`, P3-a).
                // W7-R7 P2: a Pico runs while USB-powered, whatever its
                // `3v3` (classic `_mcuPowered`): a window always or never met.
                vcc_min: if !is_pico_board(device.kind) {
                    power::BOARD_VCC_MIN
                } else if p[kinds::board_param::USB_POWER] != 0.0 {
                    f64::NEG_INFINITY
                } else {
                    f64::INFINITY
                },
                vcc_max: f64::INFINITY,
                ttl: false,
                // Not a CMOS part: the branch where `power` asks for a board
                // (its one threshold, no kinks), off every logic IC's path.
                cmos_ratio: true,
                // A board's verdict is its own (`power::powered`).
                plain: false,
                // Never read: `power::thresholds_for` answers a board first.
                vil: None,
                vih: None,
                schmitt: None,
                nominal: p[kinds::board_param::VCC],
                io_max: None,
                delay: 0.0,
                slot_base: device.blob[0] as usize,
                delays: Vec::new(),
                extra: p.clone(),
                ctl: false,
                sense: None,
            };
        }
        let fam = p[ic_param::FAM_FLAGS] as u32;
        let (vcc, gnd) = (pin(0, 0), pin(1, 0));
        let pins = if is_ne555(device.kind) { device.pins.len().min(8) } else { device.pins.len() };
        IcRecord {
            kind: device.kind,
            vcc,
            gnd,
            logic: (2..pins).map(|i| pin(i, device.blob[i - 1] as u32)).collect(),
            vcc_min: p[ic_param::VCC_MIN],
            vcc_max: p[ic_param::VCC_MAX],
            ttl: fam & kinds::FAM_TTL != 0,
            cmos_ratio: fam & kinds::FAM_CMOS_RATIO != 0,
            plain: !vcc.open && !gnd.open,
            vil: (p[ic_param::VIL_FIXED] == 1.0).then_some(p[ic_param::VIL]),
            vih: (p[ic_param::VIH_FIXED] == 1.0).then_some(p[ic_param::VIH]),
            schmitt: (p[ic_param::SCHMITT] == 1.0).then_some((p[ic_param::VT_PLUS], p[ic_param::VT_MINUS])),
            nominal: p[ic_param::NOMINAL],
            io_max: (p[ic_param::IO_MAX] > 0.0).then_some(p[ic_param::IO_MAX]),
            delay: p[ic_param::DELAY],
            slot_base: device.blob[0] as usize,
            // A loaded program always carries the whole tail (the kind's shape checks the param count); a record
            // built by hand without it (a test written before R167 phase 2 gave the gates a tail) gets the pairs it
            // has, and `delay::delay_set` times a missing pair with param 12.
            delays: (0..kinds::delay_pairs(device.kind))
                .take_while(|k| ic_param::COUNT + 2 * k + 1 < p.len())
                .map(|k| (p[ic_param::COUNT + 2 * k], p[ic_param::COUNT + 2 * k + 1]))
                .collect(),
            extra: p.get(ic_param::COUNT + 2 * kinds::delay_pairs(device.kind)..).unwrap_or(&[]).to_vec(),
            ctl: is_ne555(device.kind) && device.blob[1 + NE555_CV] as u32 & kinds::PIN_CONTROL_WIRED != 0,
            sense: device.pins.get(pins).map(|p| p.node),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::program::{Device, PinRecord};

    #[test]
    fn types_a_74ls47_record() {
        let pin = |node: usize, flags: u32| PinRecord { node, flags, open_hash: 7, dead_hash: 9 };
        let mut pins = vec![pin(1, 0), pin(0, 0)];
        pins.extend((0..14).map(|i| pin(2 + i, if i == 3 { PIN_FLAG_OPEN | PIN_FLAG_OPEN_HIGH } else { 0 })));
        let mut blob = vec![5.0];
        blob.extend((0..14).map(|i| if i >= 7 { kinds::PIN_OPEN_COLLECTOR as f64 } else { kinds::PIN_FLOATING_INPUT as f64 }));
        let device = Device {
            kind: kinds::IC_74LS47,
            component_index: 0,
            pins,
            params: vec![4.75, 5.25, 1.0, 1.0, 0.8, 1.0, 2.0, 0.0, 0.0, 0.0, 5.0, 0.024, 35e-9],
            blob,
        };
        let ic = IcRecord::from_device(&device);
        assert_eq!(ic.logic.len(), 14);
        assert_eq!((ic.vcc.node, ic.gnd.node), (1, 0));
        assert!(ic.logic[3].open && ic.logic[3].open_high, "rbo_n is open and open-high");
        assert!(ic.logic[0].floating_input && !ic.logic[0].open_collector);
        assert!(ic.logic[7].open_collector, "e_out is open-collector");
        assert!(ic.ttl && !ic.cmos_ratio);
        assert_eq!((ic.vil, ic.vih), (Some(0.8), Some(2.0)));
        assert_eq!(ic.schmitt, None);
        assert_eq!(ic.io_max, Some(0.024));
        assert_eq!(ic.slot_base, 5);
        assert!(is_combinational_ic(ic.kind));
    }

    #[test]
    fn types_a_28c256_record_with_its_delay_pairs_and_extras() {
        let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
        let mut pins = vec![pin(1), pin(0)];
        pins.extend((0..26).map(|_| pin(2)));
        let mut params = vec![4.5, 5.5, 0.0, 1.0, 0.8, 1.0, 2.0, 0.0, 0.0, 0.0, 5.0, 0.004, 0.0];
        params.extend([150e-9, 150e-9, 150e-9, 150e-9, 50e-9, 50e-9, 70e-9, 70e-9, 50e-9, 50e-9, 10e-3, 1.0]);
        let mut blob = vec![3.0];
        blob.extend(std::iter::repeat(1.0).take(26));
        blob.extend(std::iter::repeat(0.0).take(8192));
        let ic = IcRecord::from_device(&Device { kind: kinds::IC_28C256, component_index: 0, pins, params, blob });
        assert_eq!(ic.logic.len(), 26);
        assert_eq!(ic.delays.len(), 5);
        assert_eq!(ic.delays[3], (70e-9, 70e-9), "oeEnable is the fourth pair");
        assert_eq!(ic.extra, vec![10e-3, 1.0], "tWC then sdp");
        assert!(is_memory_ic(ic.kind) && is_ic(ic.kind) && !is_combinational_ic(ic.kind));
    }

    #[test]
    fn the_ne555_is_an_ic_driving_out_and_dis_only() {
        assert!(is_ne555(kinds::NE555) && is_ic(kinds::NE555));
        assert!(!is_combinational_ic(kinds::NE555) && !is_sequential_ic(kinds::NE555) && !is_memory_ic(kinds::NE555));
        assert_eq!(output_capable(kinds::NE555), &[1, 5]);
        assert_eq!(output_capable(kinds::NE555), &[ne555::OUT, ne555::DIS]);
        assert!(!is_read_and_driven(kinds::NE555), "DIS is driven, and THR is a separate read pin");
        assert_eq!((ne555::TRIG, ne555::RST, ne555::CV, ne555::THR), (0, 2, 3, 4));
        assert!(!is_ic(kinds::LED) && output_capable(kinds::SEG7_CA).is_empty());
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for IcPin {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.open, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.open_high, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.open_hash, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dead_hash, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.floating_input, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.open_collector, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for IcRecord {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gnd, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.logic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcc_min, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcc_max, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ttl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cmos_ratio, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.plain, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vil, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vih, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.schmitt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nominal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.io_max, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.delay, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slot_base, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.delays, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.extra, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ctl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sense, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for FamilyOutput {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.requests, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.timers, w); }
        n
    }
}
