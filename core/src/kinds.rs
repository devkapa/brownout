//! Kind codes and per-kind record shapes (core/README.md, "Kind codes and
//! records"). The orchestrator owns this file: before a sub-wave that ports a
//! kind is dispatched, its code gets a shape here and a row in the README's
//! record-layout table, and workers never edit either. A code with no shape is
//! reserved, and the reader rejects it as `-2` (unknown kind).

use crate::devices::{passives, variable};
use crate::digital;
use crate::waveform;

pub const RESISTOR: u32 = 1;
pub const VOLTAGE_SOURCE: u32 = 2;
pub const CAPACITOR: u32 = 3;
pub const SWITCH: u32 = 4;
pub const PUSH_BUTTON: u32 = 5;
pub const SPDT_SWITCH: u32 = 6;
pub const DIP_SWITCH: u32 = 7;
pub const POTENTIOMETER: u32 = 8;
pub const TRIMMER: u32 = 9;
pub const FUSE: u32 = 10;
pub const LDR: u32 = 11;
pub const THERMISTOR: u32 = 12;
pub const PTC_FUSE: u32 = 13;
// W1h (core/README.md W1h contract, w1h-contract-draft.md). Codes 14
// (`ferrite_bead`) and 19 (`crystal`) are deliberately NOT assigned: a bead
// compiles to a plain `resistor` record and a crystal to capacitor and
// inductor records plus an internal node (R56 3), so neither has a code of
// its own. Do not reuse them.
pub const INDUCTOR: u32 = 15;
pub const RESISTOR_ARRAY: u32 = 16;
pub const COUPLED_INDUCTOR: u32 = 17;
pub const PUSH_DPDT: u32 = 18;

pub const BATTERY_PACK: u32 = 20;
pub const BENCH_PSU: u32 = 21;
pub const CLOCK: u32 = 22;
pub const CLOCK_GEN: u32 = 23;
pub const PULSE_SOURCE: u32 = 24;
pub const PULSE_GEN: u32 = 25;
/// Synthetic: the compiler emits one per isolated section, never a component
/// kind (core/README.md, "Section anchor record").
pub const SECTION_ANCHOR: u32 = 26;
pub const SIGNAL_GEN: u32 = 27;
pub const CURRENT_SOURCE: u32 = 28;

pub const LED: u32 = 30;
pub const RGB_LED: u32 = 31;
pub const BICOLOR_LED: u32 = 32;
pub const SEG7_CC: u32 = 33;
pub const SEG7_CA: u32 = 34;
/// W3-D1: the plain diode and the Schottky. Classic's `diodeModel` runs the
/// `led` case body with the diode defaults, so both carry the `led` record
/// (`led_param`, positional pins, no blob).
pub const DIODE: u32 = 35;
pub const SCHOTTKY_DIODE: u32 = 36;
/// W3-D2: the zener and the TVS. Classic's `zenerDiodeModel` and
/// `tvsDiodeModel` run the breakdown law (`stampBreakdownDiode`, EL:886-945;
/// the bidirectional TVS its own symmetric body, SC:235-270), so both carry
/// the `zener` record (`zener_param`, positional pins, no blob).
pub const ZENER_DIODE: u32 = 37;
pub const TVS_DIODE: u32 = 38;
/// W3-T1: the bipolar transistors, the first catalog kinds on the device
/// kernel (devices/bjt.rs, family `Bjt`): pins `[C, B, E]` positional,
/// `bjt_param`, no blob. A transistor block 110-119 (40-89 is the IC range
/// the compiler's slow scan reads, 100-109 the MCU boards'); 112 and 113 are
/// W3-T2's `nmos` and `pmos`.
pub const BJT_NPN: u32 = 110;
pub const BJT_PNP: u32 = 111;
/// W3-T2: the MOSFETs (devices/mosfet.rs, family `Mos`): pins `[D, G, S]`
/// positional, `mos_param`, no blob.
pub const NMOS: u32 = 112;
pub const PMOS: u32 = 113;

pub const NE555: u32 = 40;
/// W3-C: the lm393 comparator, a device kernel (`devices::comparator`; D-K).
/// It is an IC with a VCC pin, so it stays in the 40-89 IC block
/// (compile/thermal.ts reads `vcc_range` for every code there). 41-43 are
/// W3-O's op-amps.
pub const LM393: u32 = 44;
/// W3-O: the op-amps, one smooth device kernel (`devices::opamp`; D-K).
pub const LM358: u32 = 41;
pub const MCP6002: u32 = 42;
pub const LM386: u32 = 43;

pub const IC_74LS00: u32 = 50;
pub const IC_74LS04: u32 = 51;
pub const IC_74LS08: u32 = 52;
pub const IC_74LS32: u32 = 53;
pub const IC_74LS86: u32 = 54;
pub const IC_74LS157: u32 = 55;
pub const IC_74LS283: u32 = 56;
pub const IC_74HC138: u32 = 57;
pub const IC_74HC14: u32 = 58;
pub const IC_74LS47: u32 = 59;
pub const IC_CD4511: u32 = 60;
pub const IC_74LS245: u32 = 61;
/// P0-IC: the dual 4-to-1 multiplexer, a combinational kind with a one-pair tail like the 157. Code 62 is the next free
/// one of the combinational range (50-61); codes 63-69 stay free.
pub const IC_74LS153: u32 = 62;
// HC: the 7402 quad NOR and the 74HC gates fill the combinational block (63-69);
// the 74HC283 takes 77, the first free code after it (70-76 are sequential).
pub const IC_74LS02: u32 = 63;
pub const IC_74HC00: u32 = 64;
pub const IC_74HC02: u32 = 65;
pub const IC_74HC04: u32 = 66;
pub const IC_74HC08: u32 = 67;
pub const IC_74HC32: u32 = 68;
pub const IC_74HC86: u32 = 69;
pub const IC_74HC283: u32 = 77;

pub const IC_74LS161: u32 = 70;
pub const IC_74LS173: u32 = 71;
pub const IC_74HC74: u32 = 72;
pub const IC_74HC595: u32 = 73;
pub const IC_74HC165: u32 = 74;
pub const IC_CD4017: u32 = 75;
pub const IC_CD4060: u32 = 76;

pub const IC_74LS189: u32 = 80;
pub const IC_28C16: u32 = 81;
pub const IC_28C256: u32 = 82;
// W1g's synthetic records (core/README.md, "Rating record" and "Thermal
// record"): no pins, published nothing, read only by the slow state.
pub const RATING: u32 = 90;
pub const THERMAL: u32 = 91;

/// MCU boards (block 100-109; 102-109 reserved). W4-AVR P2: the board is an
/// IC-family device (`devices::ics`, `Family::Avr`) whose program is the
/// record's flash image. Only with the `avr` feature: without it the codes
/// have no shape and the reader rejects them as unknown kinds.
pub const ARDUINO_UNO: u32 = 100;
pub const ARDUINO_NANO: u32 = 101;
/// RESETAREF (release blockers 66, 71): the ATmega328P's own pins an Uno or
/// Nano record carries after its logic pins when the document declares them
/// (compile/boards.ts `BOARD_CHIP_PINS`): AREF, then RESET. A record with
/// them has two more pins (and two more pin flags) than one without.
pub const BOARD_CHIP_PINS: usize = 2;

/// RESETAREF: an Uno's or Nano's I/O pins (`d0..d13`, `a0..a5`, the Nano's
/// `a6 a7`): the record's logic pins before [`BOARD_CHIP_PINS`].
pub fn board_io_pins(kind: u32) -> usize {
    if kind == ARDUINO_NANO {
        22
    } else {
        20
    }
}
/// W7-R7 P2: the Raspberry Pi Pico (`Family::Pico`, `mcu::rp2040`). Only with
/// both `avr` (the board machinery) and `rp2040` (the machine).
pub const RASPBERRY_PI_PICO: u32 = 102;
/// W4-A: the telemetry-only audio parts and the ranger (block 126-128,
/// core/README.md "Kind codes and records"; W4-A numbered them 120-122, and
/// they moved at INT3 since W3-F's 120-125 landed first). A buzzer and a speaker stamp a
/// fixed resistance and report through `devices::audio::Bank`, an observer of
/// the committed trajectory that loads nothing (W4A2 ruling 1).
pub const BUZZER: u32 = 126;
pub const SPEAKER: u32 = 127;
/// The HC-SR04 ranger (`devices::hcsr04`).
pub const HCSR04: u32 = 128;
/// FLOATSRC2: an ideal source with no terminal reachable from the datum,
/// carried by its branch unknown (`devices::floating_source`). Internal: only
/// `partition::expand_floating_sources` writes it, and the program reader
/// refuses it (`program.rs`), so no program names it. Records `[pos, neg, w,
/// X]`: `w` the node its value is fixed on, `X` the branch unknown.
pub const FLOATING_SOURCE: u32 = 129;

/// W3-C2: the tl431 shunt reference, a device kernel (`devices::shunt_ref`;
/// D-K). It has no supply range, so it is outside the 40-89 IC block, where
/// compile/thermal.ts would decline it for want of `vcc_range` (as it did the
/// BJT). 112 and 113 are W3-T2's MOSFETs.
pub const TL431: u32 = 114;
/// W3-X: the dc-dc converter module, a regime kernel (`devices::dcdc`; D-K).
/// Records `[in+, in-, out+, out-, X]` (`X` the branch unknown's internal
/// node), params `[vout, eta, iLimit, vinMin, vinMax, vdropout, hysteresis]`.
/// 115 and 116 are W3-R's regulators. CONFIRM (the orchestrator owns the codes).
pub const DCDC_CONVERTER: u32 = 117;

/// W3-R: the three-terminal linear regulators, one regime kernel
/// (`devices::regulator`; D-K): `linear_reg` (7805, AMS1117) and `lm317`.
/// Records `[in, ref, out, datum]` (`ref` is the `gnd` or `adj` pin; the
/// datum is node 0, the LM317's adjust pull-down return), params
/// `[vreg, vdropout, iLimit, iq, r_pull]`. No supply range: outside the
/// 40-89 IC block. CONFIRM (the orchestrator owns the codes).
pub const LINEAR_REG: u32 = 115;
pub const LM317: u32 = 116;

// W3-F: the JFETs, the optocoupler, the thyristors and the analog switch,
// device kernels outside the 40-89 IC block (no supply range). 115 and 116
// are W3-R's regulators, 117 W3-X's dc-dc converter; 118 and 119 stay free.
/// `njfet` (`devices::jfet`): pins `[d, g, s]` by id, `jfet::param`.
pub const NJFET: u32 = 120;
/// `pjfet`: as `njfet`, the mirrored law.
pub const PJFET: u32 = 121;
/// `opto_npn` (`devices::opto`): pins `[led_a, led_k, c, e, b]` by id, `b` the compiler's internal node.
pub const OPTO_NPN: u32 = 122;
/// `scr` (`devices::thyristor`): pins `[a, k, g]` by id, `thyristor::param`.
pub const SCR: u32 = 123;
/// `triac` (`devices::thyristor`): pins `[mt1, mt2, g]` by id, `thyristor::param`.
pub const TRIAC: u32 = 124;
/// `analog_switch` (`devices::analog_switch`): pins `[a, b, ctrl]` by id, `analog_switch::param`.
pub const ANALOG_SWITCH: u32 = 125;

/// A board part's electrical side (W4AVR-30, block 94-99 under the boards'
/// 100, which `digital::power::is_board` reads as one compare): the DHT11 or
/// DHT22 module, an IC-family record `[vcc, gnd, data]` whose params are the
/// 13 IC params then [`dht_param`]'s, and whose blob is `[slotBase,
/// dataFlags, board, boardPin]`: `board` is the board's component index + 1
/// (0: on no board), `boardPin` the board's logic pin its DATA shares a net
/// with (classic `_routeI2cBuses`' first `ARDUINO_IO_PINS` match). The board
/// attaches the sensor itself (`mcu::avr::parts`) to that pin. Only with the
/// `avr` feature.
pub const DHT: u32 = 95;

/// W4AVR-33: the BMP280 module, the second board part: an IC-family record
/// `[vcc, gnd]` (its SDA and SCL carry no circuit, as on classic) whose
/// params are the 13 IC params then [`bmp280_param`]'s, and whose blob is
/// `[slotBase, board]`: `board` is the component index + 1 of the board
/// whose A4 and A5 share nets with its SDA and SCL (classic
/// `_routeI2cBuses`), 0 on no bus. That board puts the sensor on its I2C
/// bus (`mcu::avr::parts`). Only with the `avr` feature.
pub const BMP280: u32 = 96;

/// W4AVR-34: the SSD1306 OLED module, the third board part: an IC-family
/// record `[vcc, gnd]` as the BMP280's, params the 13 IC params then
/// [`ssd1306_param`]'s, blob `[slotBase, board...]` as the BMP280's. Its
/// supply load is two drivers: the asleep 500 kohm, and the rest of the lit
/// 250 ohm, which the board whose copy of the controller changed it last
/// switches (`devices::ics`). Only with the `avr` feature.
pub const SSD1306: u32 = 97;

/// W4AVR-40: the hobby servo, the fourth board part: an IC-family record
/// `[vplus, gnd, sig]` as the DHT's `[vcc, gnd, data]`, params the 13 IC
/// params (a power window that always holds: classic stamps the idle load
/// unpowered too) then [`servo_param`]'s, blob `[slotBase, pinFlag, board
/// + 1, pin]`: the board whose pin drives SIG. Its supply load is two
/// drivers: the idle resistor and the moving one, which that board switches
/// (one or the other, W4AVR-42) as its copy of the shaft moves powered
/// (`devices::ics`). Only with the `avr` feature.
pub const SERVO: u32 = 98;

/// W4AVR-38: the HD44780 16x2 character LCD, the fifth board part: an
/// IC-family record `[vdd, vss, rs, e, d0..d7, rw]` (params the 13 IC params:
/// its catalog power window gates the 200 ohm supply load and, EDGEIC6c, the
/// line pull-ups, classic's `icPowerInfo`), blob `[slotBase, pinFlags x11,
/// board + 1, pin x10]`: the board whose pins carry the bus and, per bus line
/// in the record's order (R/W is no bus line: only its pull-up), its pin
/// there (20: an open line). That board decodes the bus from the edges its
/// host shows (`mcu::avr::hd44780`). Only with the `avr` feature.
pub const HD44780: u32 = 99;

/// W4AVR-39: the MAX7219 LED driver, the sixth board part: an IC-family
/// record `[vcc, gnd, din, clk, cs]` (params the 13 IC params: its power
/// window gates the 150 ohm supply load, classic's `icPowerInfo`), blob
/// `[slotBase, pinFlags x3, board + 1, pin x3]`: the board whose pins carry
/// the three lines and each line's pin there. That board decodes the frames
/// from the edges its host shows (`mcu::avr::max7219`). Code 94, the free
/// code just under the DHT's 95, keeps the board parts one contiguous block
/// (94-99) for `digital::is_board_part`'s single compare: kind codes live
/// only in a compiled program (the TS compile writes them per load; no saved
/// circuit or snapshot holds one), but moving five codes to make room above
/// would touch both sides' tables for nothing. Only with the `avr` feature.
pub const MAX7219: u32 = 94;

/// How many blob values a kind's record carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlobShape {
    Exact(usize),
    /// One of two exact lengths: a record with an optional tail (the
    /// 74ls189's preload), absent or whole. A program written before the
    /// tail existed has the first length and still loads (ruling R100's
    /// rule for an addition).
    Either(usize, usize),
    /// Variable length with a floor, for contents such as ROM bytes.
    AtLeast(usize),
    /// `blob[0] = n`, then `n` pairs: length exactly `1 + 2n` with `n >= 1`
    /// (the battery's OCV table). The reader checks this shape; the kind's
    /// `check` checks the values.
    Table,
}

/// The record shape the program reader enforces for one kind.
#[derive(Debug, Clone, Copy)]
pub struct KindShape {
    pub code: u32,
    pub name: &'static str,
    /// Allowed pin-count range, inclusive. Most kinds have `pins == pins_max`;
    /// a kind whose pin count follows a param (dip_switch) has a range and
    /// pins it down exactly in `check`.
    pub pins: usize,
    pub pins_max: usize,
    pub params: usize,
    pub blob: BlobShape,
    /// Kind-specific checks on the pin count and the already-finite params
    /// and blob. `Err` names the problem; the reader reports it as `-1`.
    pub check: fn(usize, &[f64], &[f64]) -> Result<(), String>,
    /// Param indices `bo_engine_set_params` may change after load (owner
    /// decision 1). Anything else is `-8`.
    pub live_params: &'static [usize],
    /// How many digital readout slots a record with this pin count
    /// publishes. When non-zero, `blob[0]` is the first slot and the reader
    /// checks `blob[0] + count <= S` (core/README.md, "Slot indices").
    pub digital_slots: fn(usize) -> usize,
    /// How many channel readout slots a record with this pin count
    /// publishes. When non-zero, the blob carries the first channel slot
    /// right after the digital base (or at `blob[0]` with no digital slots),
    /// and the reader checks `base + count <= C`.
    pub channel_slots: fn(usize) -> usize,
}

pub(crate) fn no_checks(_: usize, _: &[f64], _: &[f64]) -> Result<(), String> {
    Ok(())
}

fn no_slots(_: usize) -> usize {
    0
}

fn is_switch_value(v: f64) -> bool {
    v == 0.0 || v == 1.0
}

/// A non-positive R cannot come from the compiler (it clamps to 1e-3), only
/// from a hand-built program, and it would divide by zero in the stamp.
fn resistor_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if params[0] > 0.0 {
        Ok(())
    } else {
        Err(format!("resistor R must be > 0, got {}", params[0]))
    }
}

/// Params `[C, esr, leakage]`. Leakage `0` is the explicit code for "no
/// leakage" (classic's infinite parallel resistance), since params are
/// always finite.
fn capacitor_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if !(params[0] > 0.0) {
        return Err(format!("capacitor C must be > 0, got {}", params[0]));
    }
    if params[1] < 0.0 || params[2] < 0.0 {
        return Err(format!("capacitor esr and leakage must be >= 0, got {} and {}", params[1], params[2]));
    }
    Ok(())
}

pub(crate) fn single_switch_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if is_switch_value(params[0]) {
        Ok(())
    } else {
        Err(format!("switch state must be 0 or 1, got {}", params[0]))
    }
}

/// Params `[k, sw1..sw8]`: `k` positions in `[2, 8]` and exactly `2k` pins
/// (`a1, b1, ..., ak, bk`). Every `sw` value is 0 or 1; those past `k` are
/// inert, as in classic.
fn dip_switch_check(pins: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    let k = params[0];
    if !(2.0..=8.0).contains(&k) || k.fract() != 0.0 {
        return Err(format!("dip_switch positions must be an integer in [2, 8], got {k}"));
    }
    if pins != 2 * (k as usize) {
        return Err(format!("dip_switch with {k} positions needs {} pins, got {pins}", 2 * (k as usize)));
    }
    if let Some(bad) = params[1..].iter().find(|v| !is_switch_value(**v)) {
        return Err(format!("dip_switch sw values must be 0 or 1, got {bad}"));
    }
    Ok(())
}

/// The params every W1c combinational IC carries, in order (core/README.md,
/// "IC params").
pub mod ic_param {
    pub const VCC_MIN: usize = 0;
    pub const VCC_MAX: usize = 1;
    pub const FAM_FLAGS: usize = 2;
    pub const VIL_FIXED: usize = 3;
    pub const VIL: usize = 4;
    pub const VIH_FIXED: usize = 5;
    pub const VIH: usize = 6;
    pub const SCHMITT: usize = 7;
    pub const VT_PLUS: usize = 8;
    pub const VT_MINUS: usize = 9;
    pub const NOMINAL: usize = 10;
    pub const IO_MAX: usize = 11;
    pub const DELAY: usize = 12;
    pub const COUNT: usize = 13;
}

/// `famFlags` bits.
pub const FAM_TTL: u32 = 1;
pub const FAM_CMOS_RATIO: u32 = 2;
/// Per-logic-pin blob flag bits.
pub const PIN_FLOATING_INPUT: u32 = 1;
pub const PIN_OPEN_COLLECTOR: u32 = 2;
/// An `ne555`'s CV pin only: something else is on CTL's net, so the pin's own
/// voltage sets both comparator references (`digital::ne555`).
pub const PIN_CONTROL_WIRED: u32 = 4;

fn is_code_in(v: f64, max: u32) -> bool {
    v.fract() == 0.0 && (0.0..=max as f64).contains(&v)
}

/// The shared IC checks: the flag params are codes, the physical ones are
/// in range, and every per-pin blob flag uses only the two defined bits.
/// The blob's slot base is checked by the reader against `S`. Pin flags sit
/// at `blob[1..=L]`, `L = pin_count - 2`; an EEPROM's ROM words follow them
/// and are checked as words by [`eeprom_check`].
fn ic_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use ic_param::*;
    if !is_code_in(params[FAM_FLAGS], FAM_TTL | FAM_CMOS_RATIO) {
        return Err(format!("famFlags must be an integer in [0, 3], got {}", params[FAM_FLAGS]));
    }
    for (i, name) in [(VIL_FIXED, "vilFixed"), (VIH_FIXED, "vihFixed"), (SCHMITT, "schmitt")] {
        if !is_switch_value(params[i]) {
            return Err(format!("{name} must be 0 or 1, got {}", params[i]));
        }
    }
    for (i, name) in [(VIL, "vil"), (VIH, "vih"), (IO_MAX, "ioMax"), (DELAY, "delay")] {
        if params[i] < 0.0 {
            return Err(format!("{name} must be >= 0, got {}", params[i]));
        }
    }
    let logic = pin_count.saturating_sub(2);
    if let Some(bad) = blob.get(1..=logic).unwrap_or(&[]).iter().find(|v| !is_code_in(**v, PIN_FLOATING_INPUT | PIN_OPEN_COLLECTOR)) {
        return Err(format!("pin flags must be an integer in [0, 3], got {bad}"));
    }
    Ok(())
}

/// A combinational IC with a datasheet delay tail (W1d retrofit: 74ls157,
/// 74ls245) on top of [`ic_check`]: every tail value (`params[13..]`) must be
/// `>= 0`, the same rule [`seq_check`] applies to the W1d kinds' tails. Every
/// param is already checked finite for every kind (`program.rs`, "every
/// param and blob value finite"), so only the range is this function's job.
fn ic_tail_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    if let Some(bad) = params[ic_param::COUNT..].iter().find(|v| **v < 0.0) {
        return Err(format!("delay-tail values must be >= 0, got {bad}"));
    }
    Ok(())
}

/// Delay pairs in each IC kind's tail (core/README.md, "IC delay tail"):
/// params `13 + 2k` and `14 + 2k`. Kinds without a tail return 0.
pub fn delay_pairs(kind: u32) -> usize {
    match kind {
        // R167: the 157 times select apart from data (strobe, select); the 153 keeps its strobe pair.
        IC_74LS157 => 2,
        // R167 phase 2 (DLY2): the 153 times strobe, data and select apart (strobe, data, select); the gates whose
        // datasheet tPLH/tPHL differ carry a `data` pair, the 86 a second for "other input HIGH", the 283 its sum and
        // carry rows. A gate whose figure is the same both ways rides param 12 (the table's data row).
        IC_74LS153 => 3,
        IC_74LS00 | IC_74LS04 | IC_74LS08 => 1,
        IC_74LS86 | IC_74LS283 => 2,
        // HC: the 74HC283 times sum and carry apart (its sheet's An,Bn to Sn and to COUT rows).
        IC_74HC283 => 2,
        IC_74LS245 => 2,
        IC_74LS161 | IC_74LS173 => 4,
        IC_74HC74 => 2,
        IC_74LS189 | IC_28C16 | IC_28C256 => 5,
        // W1h (R56 10): the datasheet pairs of w1-datasheet-delays.md.
        IC_74HC595 => 5,
        IC_74HC165 | IC_CD4017 | IC_CD4060 => 3,
        // dataSeg, blSeg, ltSeg (R58 a: BL and LT carry their own verified pairs).
        IC_CD4511 => 3,
        _ => 0,
    }
}

/// The EEPROMs' further params, after their delay tail.
pub mod eeprom_param {
    pub const TWC: usize = 23;
    pub const SDP: usize = 24;
    pub const COUNT: usize = 25;
}

/// ROM words per EEPROM image: 4 bytes per word (core/README.md, "ROM
/// image").
pub fn eeprom_words(kind: u32) -> usize {
    match kind {
        IC_28C16 => 2048 / 4,
        IC_28C256 => 32768 / 4,
        _ => 0,
    }
}

/// Words in a 74ls189's optional preload, which follows its pin flags in the
/// blob (core/README.md, "RAM preload"): one value per address, each the
/// nibble stored there in true sense. 0 for any other kind.
pub fn ram_preload_words(kind: u32) -> usize {
    match kind {
        IC_74LS189 => 16,
        _ => 0,
    }
}

/// The sequential and memory kinds (codes 70-82) on top of [`ic_check`]:
/// classic reads them with no Schmitt branch and drives them push-pull, so
/// `schmitt` and `OPEN_COLLECTOR` must be clear; every delay-tail value is
/// `>= 0`. The W1h kinds 60 and 73-75 share it through their item modules.
pub(crate) fn seq_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    seq_check_with(pin_count, params, blob, false)
}

/// [`seq_check`] with the Schmitt rule chosen by the kind: `allow_schmitt`
/// admits `schmitt = 1` (the counters: the cd4060, whose `clk_in` alone reads
/// through the params 8 and 9 thresholds, W1h contract, and since CD4017C the
/// cd4017, whose `clk` alone does) and then requires
/// `vtPlus > vtMinus`. Every other rule is `seq_check`'s.
pub(crate) fn seq_check_with(pin_count: usize, params: &[f64], blob: &[f64], allow_schmitt: bool) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    if params[ic_param::SCHMITT] != 0.0 {
        if !allow_schmitt {
            return Err("schmitt must be 0 for a sequential or memory IC".to_string());
        }
        if !(params[ic_param::VT_PLUS] > params[ic_param::VT_MINUS]) {
            return Err(format!("vtPlus must be > vtMinus, got {} and {}", params[ic_param::VT_PLUS], params[ic_param::VT_MINUS]));
        }
    }
    let logic = pin_count.saturating_sub(2);
    if blob.get(1..=logic).unwrap_or(&[]).iter().any(|v| (*v as u32) & PIN_OPEN_COLLECTOR != 0) {
        return Err("OPEN_COLLECTOR is not allowed on a sequential or memory IC".to_string());
    }
    // The tail is every param after 12, except an EEPROM's tWC and sdp,
    // which follow it and are checked by `eeprom_check`.
    let tail_end = if params.len() == eeprom_param::COUNT { eeprom_param::TWC } else { params.len() };
    if let Some(bad) = params[ic_param::COUNT..tail_end].iter().find(|v| **v < 0.0) {
        return Err(format!("delay-tail values must be >= 0, got {bad}"));
    }
    Ok(())
}

/// An EEPROM (codes 81, 82) on top of [`seq_check`]: `tWC > 0`, `sdp` is 0
/// or 1, and every ROM word after the pin flags is an integer in `[0, 2^32)`.
/// `sdp = 1` on a 28c16 is rejected by [`eeprom_28c16_check`].
fn eeprom_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    seq_check(pin_count, params, blob)?;
    if !(params[eeprom_param::TWC] > 0.0) {
        return Err(format!("tWC must be > 0, got {}", params[eeprom_param::TWC]));
    }
    if !is_switch_value(params[eeprom_param::SDP]) {
        return Err(format!("sdp must be 0 or 1, got {}", params[eeprom_param::SDP]));
    }
    let words_from = 1 + pin_count.saturating_sub(2);
    if let Some(bad) = blob.get(words_from..).unwrap_or(&[]).iter().find(|v| !(v.fract() == 0.0 && (0.0..4_294_967_296.0).contains(*v))) {
        return Err(format!("ROM words must be integers in [0, 2^32), got {bad}"));
    }
    Ok(())
}

/// The 74ls189 (code 80) on top of [`seq_check`]: every preload value after
/// the pin flags (none, or sixteen; the reader checks the count) is an
/// integer in `[0, 15]`.
fn ram_189_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    seq_check(pin_count, params, blob)?;
    let words_from = 1 + pin_count.saturating_sub(2);
    if let Some(bad) = blob.get(words_from..).unwrap_or(&[]).iter().find(|v| !is_code_in(**v, 15)) {
        return Err(format!("preload words must be integers in [0, 15], got {bad}"));
    }
    Ok(())
}

fn eeprom_28c16_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    eeprom_check(pin_count, params, blob)?;
    if params[eeprom_param::SDP] != 0.0 {
        return Err("sdp must be 0 on a 28c16 (classic applies SDP to the 28c256 only)".to_string());
    }
    Ok(())
}

/// MCU board params (core/README.md, "MCU boards"), in order. Later phases
/// (the polyfuse state, overvoltage) append under R100's addition rule.
pub mod board_param {
    /// The USB host EMF (classic `params.vcc`, 5 V).
    pub const VCC: usize = 0;
    /// 1 while the board is USB-powered (classic `usb_power`).
    pub const USB_POWER: usize = 1;
    /// Classic `MCU_BOARD_IDLE_CURRENT_A` (or the component's `idleCurrent`).
    pub const IDLE_CURRENT: usize = 2;
    pub const COUNT: usize = 3;
    /// None: a `usb_power` toggle is a reload that carries the running board
    /// (orchestrator, option (a): classic keeps the board through it and only
    /// a hex change reboots it), not a live edit.
    pub const LIVE: &[usize] = &[];
}

/// A Pico's params (W7-R7d): [`board_param`]'s three, then classic's step.
pub mod pico_param {
    /// Classic's step `h`, seconds: `RP2040Mcu.step(h)` pumps the REPL once
    /// at the end of each step, so the board pumps the record's script at
    /// that cadence on its own clock (`PicoBoard::set_script`).
    pub const STEP_S: usize = 3;
    pub const COUNT: usize = 4;
}

/// A DHT record's params after the 13 IC params (W4AVR-30), in order.
pub mod dht_param {
    /// 22 or 11.
    pub const VARIANT: usize = 13;
    /// The ambient relative humidity (%RH) and temperature (degC) the next
    /// measurement reads (classic `dhtAmbient`).
    pub const HUMIDITY: usize = 14;
    pub const CELSIUS: usize = 15;
    pub const COUNT: usize = 16;
}

/// A BMP280 record's params after the 13 IC params (W4AVR-33), in order.
pub mod bmp280_param {
    /// The 7-bit I2C address (classic `params.address`, 0x77 by default).
    pub const ADDRESS: usize = 13;
    /// The ambient temperature (degC) and pressure (Pa) the next conversion
    /// measures (classic `bmp280Ambient`, already clamped to the range).
    pub const CELSIUS: usize = 14;
    pub const PASCALS: usize = 15;
    pub const COUNT: usize = 16;
}

/// An SSD1306 record's params after the 13 IC params (W4AVR-34), in order:
/// classic sim-engine.ts's module build (`address ?? 0x3c`, `height` 32 or
/// 64, `supply == "external"`).
pub mod ssd1306_param {
    pub const ADDRESS: usize = 13;
    pub const HEIGHT: usize = 14;
    /// 1: the panel's VCC is supplied from outside (no charge pump needed).
    pub const EXTERNAL_VCC: usize = 15;
    pub const COUNT: usize = 16;
}

/// A servo record's params after the 13 IC params (W4AVR-40), in order:
/// classic servoModel's, its defaults applied by the compiler.
pub mod servo_param {
    /// `idleR` (330 ohm, at least 1).
    pub const IDLE_R: usize = 13;
    /// `nominalVoltage / movingCurrent` (32 ohm), or `idleR` with no
    /// moving current.
    pub const MOVING_R: usize = 14;
    pub const NOMINAL_V: usize = 15;
    pub const MIN_OP_V: usize = 16;
    pub const MIN_PULSE_MS: usize = 17;
    pub const MAX_PULSE_MS: usize = 18;
    pub const MIN_ANGLE: usize = 19;
    pub const MAX_ANGLE: usize = 20;
    pub const MAX_SPEED: usize = 21;
    /// W4AVR-42: the classic step `h` the run mirrors (the compiler's
    /// `stepS`, 1e-4 by default): a move from rest one such step finishes is
    /// snapped (`mcu::avr::servo::ServoState::settle`).
    pub const STEP_S: usize = 22;
    pub const COUNT: usize = 23;
}

/// A servo record: [`ic_check`]'s rules, positive loads and nominal
/// supply, a non-negative speed and operating minimum, and the blob's board
/// link `[board + 1, pin]`.
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn servo_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use servo_param::*;
    ic_check(pin_count, params, blob)?;
    for (i, name) in [(IDLE_R, "idleR"), (MOVING_R, "movingR"), (NOMINAL_V, "nominalVoltage"), (STEP_S, "stepS")] {
        if params[i] <= 0.0 {
            return Err(format!("{name} must be > 0, got {}", params[i]));
        }
    }
    for (i, name) in [(MIN_OP_V, "minimumOperatingVoltage"), (MAX_SPEED, "maxSpeedDegPerSecond")] {
        if params[i] < 0.0 {
            return Err(format!("{name} must be >= 0, got {}", params[i]));
        }
    }
    if !is_code_in(blob[2], u32::MAX) || blob[2] == 0.0 || !is_code_in(blob[3], 19) {
        return Err(format!("board link must be a component index + 1 and a pin in [0, 19], got {} {}", blob[2], blob[3]));
    }
    Ok(())
}

/// An HD44780 record (W4AVR-38): [`ic_check`]'s rules and the blob's board
/// link: a component index + 1, then each line's pin in [0, 21] (20: open;
/// W4AVR-42, 21: a data line on a rail).
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn hd44780_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    let link = &blob[pin_count - 1..];
    if !is_code_in(link[0], u32::MAX) || link[0] == 0.0 {
        return Err(format!("board link must be a component index + 1, got {}", link[0]));
    }
    if let Some(bad) = link[1..].iter().find(|v| !is_code_in(**v, 21)) {
        return Err(format!("bus pins must be board pins in [0, 19], 20 (open) or 21 (a rail), got {bad}"));
    }
    Ok(())
}

/// A MAX7219 record (W4AVR-39): [`ic_check`]'s rules and the blob's board
/// link: a component index + 1, then each line's pin in [0, 19] (no open
/// line: the compile declines one).
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn max7219_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    let link = &blob[pin_count - 1..];
    if !is_code_in(link[0], u32::MAX) || link[0] == 0.0 {
        return Err(format!("board link must be a component index + 1, got {}", link[0]));
    }
    if let Some(bad) = link[1..].iter().find(|v| !is_code_in(**v, 19)) {
        return Err(format!("bus pins must be board pins in [0, 19], got {bad}"));
    }
    Ok(())
}

/// The board links of a bus part's blob (W4AVR-34): every value after the
/// slot base a component index + 1 (0 alone: on no bus).
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn bus_links_check(blob: &[f64]) -> Result<(), String> {
    match blob[1..].iter().find(|&&b| !is_code_in(b, u32::MAX)) {
        Some(b) => Err(format!("board link must be a component index + 1, got {b}")),
        None => Ok(()),
    }
}

/// An SSD1306 record: [`ic_check`]'s rules, a 7-bit address, a height of 32
/// or 64, a 0/1 supply flag and the board links.
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn ssd1306_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use ssd1306_param::*;
    ic_check(pin_count, params, blob)?;
    if !is_code_in(params[ADDRESS], 0x7f) {
        return Err(format!("address must be an integer in [0, 127], got {}", params[ADDRESS]));
    }
    if !(params[HEIGHT] == 32.0 || params[HEIGHT] == 64.0) {
        return Err(format!("height must be 32 or 64, got {}", params[HEIGHT]));
    }
    if !is_code_in(params[EXTERNAL_VCC], 1) {
        return Err(format!("external supply must be 0 or 1, got {}", params[EXTERNAL_VCC]));
    }
    bus_links_check(blob)
}

/// A BMP280 record: [`ic_check`]'s rules, a 7-bit address and the blob's
/// board link as a non-negative integer.
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn bmp280_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    if !is_code_in(params[bmp280_param::ADDRESS], 0x7f) {
        return Err(format!("address must be an integer in [0, 127], got {}", params[bmp280_param::ADDRESS]));
    }
    bus_links_check(blob)
}

/// A DHT record: [`ic_check`]'s rules, `variant` 22 or 11, and the blob's
/// board link as non-negative integers (`boardPin` one of the 20 I/O pins).
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn dht_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    ic_check(pin_count, params, blob)?;
    if !(params[dht_param::VARIANT] == 22.0 || params[dht_param::VARIANT] == 11.0) {
        return Err(format!("variant must be 22 or 11, got {}", params[dht_param::VARIANT]));
    }
    // W4AVR-34: `[board + 1, pin]` per board with an I/O pin on DATA.
    if blob.len() % 2 != 0 {
        return Err(format!("board links must come in (board, pin) pairs, got {} values", blob.len() - 2));
    }
    for pair in blob[2..].chunks(2) {
        if !is_code_in(pair[0], u32::MAX) || !is_code_in(pair[1], 19) {
            return Err(format!("board link must be a component index + 1 and a pin in [0, 19], got {} {}", pair[0], pair[1]));
        }
    }
    Ok(())
}

/// The most flash words a board record carries (32 KiB of ATmega328P flash).
pub const BOARD_FLASH_WORDS: usize = 16384;

/// Logic pins of a board record: `d0..d13 a0..a5` (20), plus `a6 a7` on the
/// Nano (analog-only).
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
pub fn board_logic_pins(kind: u32) -> usize {
    if kind == ARDUINO_NANO {
        22
    } else {
        20
    }
}

/// An MCU board: `vcc > 0`, `usb_power` 0 or 1, `idle_current >= 0`; the blob
/// is `[slotBase, pinFlags x L]` as an IC's (`ic_check`'s flag rule), then at
/// most [`BOARD_FLASH_WORDS`] program words, each an integer in `[0, 65535]`.
#[cfg_attr(not(feature = "avr"), allow(dead_code))]
fn board_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use board_param::*;
    if !(params[VCC] > 0.0) {
        return Err(format!("vcc must be > 0, got {}", params[VCC]));
    }
    if !is_switch_value(params[USB_POWER]) {
        return Err(format!("usb_power must be 0 or 1, got {}", params[USB_POWER]));
    }
    if params[IDLE_CURRENT] < 0.0 {
        return Err(format!("idle_current must be >= 0, got {}", params[IDLE_CURRENT]));
    }
    if !is_code_in(blob[0], u32::MAX) {
        return Err(format!("slot base must be a non-negative integer, got {}", blob[0]));
    }
    let logic = pin_count.saturating_sub(2);
    // RESETAREF: the I/O pins (an even count, 20 or 22), and AREF with RESET or neither.
    if logic % 2 != 0 {
        return Err(format!("a board has its I/O pins and AREF with RESET or neither, got {logic} logic pins"));
    }
    if let Some(bad) = blob[1..=logic].iter().find(|v| !is_code_in(**v, PIN_FLOATING_INPUT | PIN_OPEN_COLLECTOR)) {
        return Err(format!("pin flags must be an integer in [0, 3], got {bad}"));
    }
    let words = &blob[1 + logic..];
    if words.len() > BOARD_FLASH_WORDS {
        return Err(format!("at most {BOARD_FLASH_WORDS} flash words, got {}", words.len()));
    }
    if let Some(bad) = words.iter().find(|v| !is_code_in(**v, 65535)) {
        return Err(format!("flash words must be integers in [0, 65535], got {bad}"));
    }
    Ok(())
}

/// The Pico's logic pins (classic rp2040.ts `PIN_MAP` order): `gp0..gp22`,
/// `gp25` (the LED), `gp26..gp28` (ADC0-2).
pub const PICO_LOGIC_PINS: usize = 27;

/// The GPIO behind Pico logic pin `i`.
pub fn pico_gpio(i: usize) -> usize {
    match i {
        0..=22 => i,
        23 => 25,
        _ => i + 2,
    }
}

/// PICO2C-I (R-E, blocker 74): the RP2040's RUN pin, the logic pin a Pico
/// record carries after its [`PICO_LOGIC_PINS`] when the document declares
/// it (compile/boards.ts); it is read, never driven (not in the board's
/// output-capable pins), so the solver watches it.
pub const PICO_RUN: usize = PICO_LOGIC_PINS;

/// The most boot ROM words a Pico record carries (16 KiB).
pub const PICO_BOOTROM_WORDS: usize = 4096;
/// The most flash words a Pico record carries (2 MiB, the Pico's W25Q16JV).
pub const PICO_FLASH_WORDS: usize = 1 << 19;

/// A Pico (W7-R7 P2): `3v3`, `gnd`, then [`PICO_LOGIC_PINS`] (and RUN,
/// [`PICO_RUN`], when declared: one more pin and pin flag); params
/// [`pico_param`] (`vcc` is the regulator's setpoint, 3.3 V; the step is
/// finite and > 0); the blob is `[slotBase, pinFlags x 27, n, bootrom words
/// x n, m, flash words x m, script bytes...]`, each word a u32 (the flash
/// image from its XIP base, little-endian), each script byte in [0, 255]
/// (classic's `charCodeAt(i) & 0xff`; none: no program is fed).
#[cfg_attr(not(all(feature = "avr", feature = "rp2040")), allow(dead_code))]
fn pico_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    let logic = pin_count.saturating_sub(2);
    if logic != PICO_LOGIC_PINS && logic != PICO_RUN + 1 {
        return Err(format!("a Pico has {PICO_LOGIC_PINS} logic pins, and RUN or not, got {logic}"));
    }
    let head = &blob[..=logic];
    board_flags_check(params, head)?;
    let step = params[pico_param::STEP_S];
    if !(step.is_finite() && step > 0.0) {
        return Err(format!("step must be finite and > 0, got {step}"));
    }
    let n = blob.get(1 + logic).copied().unwrap_or(-1.0);
    if !is_code_in(n, PICO_BOOTROM_WORDS as u32) {
        return Err(format!("boot ROM length must be an integer in [0, {PICO_BOOTROM_WORDS}], got {n}"));
    }
    let at = 2 + logic + n as usize;
    let m = blob.get(at).copied().unwrap_or(-1.0);
    if !is_code_in(m, PICO_FLASH_WORDS as u32) {
        return Err(format!("expected {n} boot ROM words, then a flash length in [0, {PICO_FLASH_WORDS}], got {m}"));
    }
    let script = at + 1 + m as usize;
    if blob.len() < script {
        return Err(format!("expected {m} flash words, got {}", blob.len() - at - 1));
    }
    if let Some(bad) = blob[2 + logic..script].iter().find(|v| !is_code_in(**v, u32::MAX)) {
        return Err(format!("boot ROM and flash words must be u32 integers, got {bad}"));
    }
    if let Some(bad) = blob[script..].iter().find(|v| !is_code_in(**v, 255)) {
        return Err(format!("script bytes must be integers in [0, 255], got {bad}"));
    }
    Ok(())
}

/// A Pico record's images and script (the blob of [`pico_check`]).
#[cfg_attr(not(all(feature = "avr", feature = "rp2040")), allow(dead_code))]
pub fn pico_blob_parts(blob: &[f64], logic: usize) -> (&[f64], &[f64], &[f64]) {
    let n = blob[1 + logic] as usize;
    let at = 2 + logic + n;
    let m = blob[at] as usize;
    (&blob[2 + logic..at], &blob[at + 1..at + 1 + m], &blob[at + 1 + m..])
}

/// A board's params and its `[slotBase, pinFlags...]` head ([`board_check`]'s
/// first rules, shared with [`pico_check`]).
#[cfg_attr(not(all(feature = "avr", feature = "rp2040")), allow(dead_code))]
fn board_flags_check(params: &[f64], head: &[f64]) -> Result<(), String> {
    use board_param::*;
    if !(params[VCC] > 0.0) {
        return Err(format!("vcc must be > 0, got {}", params[VCC]));
    }
    if !is_switch_value(params[USB_POWER]) {
        return Err(format!("usb_power must be 0 or 1, got {}", params[USB_POWER]));
    }
    if params[IDLE_CURRENT] < 0.0 {
        return Err(format!("idle_current must be >= 0, got {}", params[IDLE_CURRENT]));
    }
    if !is_code_in(head[0], u32::MAX) {
        return Err(format!("slot base must be a non-negative integer, got {}", head[0]));
    }
    if let Some(bad) = head[1..].iter().find(|v| !is_code_in(**v, PIN_FLOATING_INPUT | PIN_OPEN_COLLECTOR)) {
        return Err(format!("pin flags must be an integer in [0, 3], got {bad}"));
    }
    Ok(())
}

/// `led` params (core/README.md, "LED and display records").
pub mod led_param {
    pub const VF: usize = 0;
    pub const N: usize = 1;
    /// Also the Q-O24 damage limit: for `led` the two resolve identically.
    pub const I_RATED: usize = 2;
    pub const IS_SET: usize = 3;
    pub const IS: usize = 4;
    pub const BURNT: usize = 5;
    /// Series resistance, ohm (LEDs point 18); 0 for a diode.
    pub const RS: usize = 6;
    pub const COUNT: usize = 7;
}

/// `bjt_npn` / `bjt_pnp` params (W3-T1), classic's `bjtModel` reads
/// resolved by the compiler (w3-classic-semantics.md 3.1): `Is` at 25 C,
/// the two betas and emission coefficients, the Early voltage (0 or less:
/// none), and (W3-T2c) the overcurrent warning's `i_c_max` (A; 0: no rating,
/// no warning), classic's `ctx.electricalSpecs(comp)?.i_c_max` (SC:712: the
/// catalog part's `electrical_specs.i_c_max`, e.g. `bjt-npn` 0.6 A), as
/// `mos_param::I_C_MAX` carries it.
pub mod bjt_param {
    pub const IS: usize = 0;
    pub const BETA_F: usize = 1;
    pub const BETA_R: usize = 2;
    pub const N_F: usize = 3;
    pub const N_R: usize = 4;
    pub const EARLY: usize = 5;
    pub const I_C_MAX: usize = 6;
    pub const COUNT: usize = 7;
}

/// `nmos` / `pmos` params (W3-T2), classic's `mosfetModel` reads resolved
/// by the compiler (w3-classic-semantics.md 4.1): `vto` (a positive
/// magnitude for both polarities), `k` (A/V^2), `lambda` (1/V), the gate
/// capacitances `cgs` and `cgd` (F, `>= 0`), the body diode's `Vf` at 1 A
/// and 25 C, and the overcurrent warning's `i_c_max` (A; 0: no rating, no
/// warning).
pub mod mos_param {
    pub const VTO: usize = 0;
    pub const K: usize = 1;
    pub const LAMBDA: usize = 2;
    pub const CGS: usize = 3;
    pub const CGD: usize = 4;
    pub const BODY_VF: usize = 5;
    pub const I_C_MAX: usize = 6;
    pub const COUNT: usize = 7;
}

/// `rgb_led` params.
pub mod rgb_param {
    pub const VF_R: usize = 0;
    pub const VF_G: usize = 1;
    pub const VF_B: usize = 2;
    pub const I_RATED: usize = 3;
    /// The Q-O24 damage limit, which reads specs where the stamp does not.
    pub const IF_MAX: usize = 4;
    pub const BURNT: usize = 5;
    /// Each channel's series resistance, ohm (LEDs point 18).
    pub const RS_R: usize = 6;
    pub const RS_G: usize = 7;
    pub const RS_B: usize = 8;
    pub const COUNT: usize = 9;
}

/// `bicolor_led` params.
/// `zener_diode` and `tvs_diode` params (W3-D2). The TVS carries its literal
/// forward drop (`junctionVf(1.1)`, SC:232) in `VF` and `n` 1 in `N`, and
/// `vbr` in `VZ`; the zener has `BIDIRECTIONAL` 0.
pub mod zener_param {
    pub const VF: usize = 0;
    pub const N: usize = 1;
    pub const I_RATED: usize = 2;
    pub const VZ: usize = 3;
    pub const IZ_KNEE: usize = 4;
    pub const BIDIRECTIONAL: usize = 5;
    pub const BURNT: usize = 6;
    pub const COUNT: usize = 7;
}

pub mod bicolor_param {
    pub const VF1: usize = 0;
    pub const VF2: usize = 1;
    pub const I_RATED: usize = 2;
    /// The Q-O24 damage limit, as `rgb_param::IF_MAX`.
    pub const IF_MAX: usize = 3;
    pub const BURNT: usize = 4;
    /// Each channel's series resistance, ohm (LEDs point 18).
    pub const RS1: usize = 5;
    pub const RS2: usize = 6;
    pub const COUNT: usize = 7;
}

/// `seg7_cc` / `seg7_ca` params. No `burnt` and no damage limit: classic
/// gives `seg7` no failure surface (Q-O22).
pub mod seg7_param {
    pub const VF: usize = 0;
    pub const I_RATED: usize = 1;
    /// Each segment's series resistance, ohm (LEDs point 18).
    pub const RS: usize = 2;
    pub const COUNT: usize = 3;
}

fn zener_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    use zener_param::*;
    if !(params[N] > 0.0) {
        return Err(format!("zener n must be > 0, got {}", params[N]));
    }
    if !is_switch_value(params[BIDIRECTIONAL]) {
        return Err(format!("zener bidirectional must be 0 or 1, got {}", params[BIDIRECTIONAL]));
    }
    burnt_check(params[BURNT])
}

fn burnt_check(burnt: f64) -> Result<(), String> {
    if is_switch_value(burnt) {
        Ok(())
    } else {
        Err(format!("burnt must be 0 or 1, got {burnt}"))
    }
}

/// The series resistances at the end of an LED-family record.
fn series_r_check(rs: &[f64]) -> Result<(), String> {
    match rs.iter().find(|r| !(**r >= 0.0)) {
        Some(r) => Err(format!("led series resistance must be >= 0, got {r}")),
        None => Ok(()),
    }
}

fn seg7_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    series_r_check(&params[seg7_param::RS..])
}

/// `n <= 0` would divide by `n·Vt = 0` or invert the junction, which classic
/// fails to solve; the compiler declines it, so only a hand-built program
/// reaches here with one. `is` is 0 unless the `Is` override is set, so a
/// record has one encoding per value.
fn led_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    use led_param::*;
    if !(params[N] > 0.0) {
        return Err(format!("led n must be > 0, got {}", params[N]));
    }
    if !is_switch_value(params[IS_SET]) {
        return Err(format!("led isSet must be 0 or 1, got {}", params[IS_SET]));
    }
    if params[IS_SET] == 0.0 && params[IS] != 0.0 {
        return Err(format!("led is must be 0 when isSet is 0, got {}", params[IS]));
    }
    series_r_check(&params[RS..])?;
    burnt_check(params[BURNT])
}

fn bjt_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    use bjt_param::*;
    // Classic divides by each: a zero or negative one is no transistor.
    for (name, i) in [("betaF", BETA_F), ("betaR", BETA_R), ("nF", N_F), ("nR", N_R)] {
        if !(params[i] > 0.0) {
            return Err(format!("bjt {name} must be > 0, got {}", params[i]));
        }
    }
    if !(params[IS] >= 0.0) {
        return Err(format!("bjt is must be >= 0, got {}", params[IS]));
    }
    if !(params[I_C_MAX] >= 0.0 && params[I_C_MAX].is_finite()) {
        return Err(format!("bjt i_c_max must be finite and >= 0, got {}", params[I_C_MAX]));
    }
    Ok(())
}

fn mos_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    use mos_param::*;
    for (name, i) in [("vto", VTO), ("k", K), ("lambda", LAMBDA), ("bodyDiodeVf", BODY_VF)] {
        if !params[i].is_finite() {
            return Err(format!("mos {name} must be finite, got {}", params[i]));
        }
    }
    // Classic clamps each capacitance to `max(0, finite)`; the compiler
    // writes the clamped value, so a record has one encoding per value.
    for (name, i) in [("cgs", CGS), ("cgd", CGD), ("i_c_max", I_C_MAX)] {
        if !(params[i] >= 0.0 && params[i].is_finite()) {
            return Err(format!("mos {name} must be finite and >= 0, got {}", params[i]));
        }
    }
    Ok(())
}

fn rgb_led_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    series_r_check(&params[rgb_param::RS_R..])?;
    burnt_check(params[rgb_param::BURNT])
}

fn bicolor_led_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    series_r_check(&params[bicolor_param::RS1..])?;
    burnt_check(params[bicolor_param::BURNT])
}

fn rgb_channels(_: usize) -> usize {
    3
}

fn bicolor_channels(_: usize) -> usize {
    2
}

fn seg7_channels(_: usize) -> usize {
    8
}

fn one_slot(_: usize) -> usize {
    1
}

/// Pins after `8` and `1` on an `ne555` (core/README.md, "NE555 record").
const NE555_LOGIC_PINS: usize = 6;

/// The NE555 on top of [`ic_check`]: params 7-9, 11 and 12 must be 0
/// (classic computes a Schmitt read, an `io_max` output resistance and a
/// package delay it never uses for this kind, so the record carries none),
/// and every per-pin flag must be 0 (no floating pull, and DIS is its own
/// driver stage rather than an open-collector logic output) but CV's, which
/// may be [`PIN_CONTROL_WIRED`].
fn ne555_check(pin_count: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use ic_param::*;
    let cv = 1 + crate::digital::NE555_CV;
    let mut plain = blob.to_vec();
    if plain.get(cv) == Some(&(PIN_CONTROL_WIRED as f64)) {
        plain[cv] = 0.0;
    }
    let blob = &plain[..];
    ic_check(pin_count, params, blob)?;
    for (i, name) in [(SCHMITT, "schmitt"), (VT_PLUS, "vtPlus"), (VT_MINUS, "vtMinus"), (IO_MAX, "ioMax"), (DELAY, "delay")] {
        if params[i] != 0.0 {
            return Err(format!("{name} must be 0 on an ne555, got {}", params[i]));
        }
    }
    if let Some(bad) = blob[1..=NE555_LOGIC_PINS].iter().find(|v| **v != 0.0) {
        return Err(format!("pin flags must be 0 on an ne555, got {bad}"));
    }
    Ok(())
}

/// `fuse` params (core/README.md, "Fuse and PTC records"): `[rNormal,
/// iRating]`. The compiler floors `rNormal` at 0.001, so the stamp's
/// `1/rNormal` is finite; `iRating <= 0` is legal and means no limit.
pub mod fuse_param {
    pub const R_NORMAL: usize = 0;
    pub const I_RATING: usize = 1;
    pub const COUNT: usize = 2;
}

/// `buzzer` params: `[resistance, passive]`. The compiler applies classic's
/// rule (`max(1, resistance ?? 32)`, `devices::audio::buzzer_resistance`), so
/// the stamp's `1/R` is finite; `passive` is 0 (active) or 1 (passive).
pub mod buzzer_param {
    pub const R: usize = 0;
    pub const PASSIVE: usize = 1;
    pub const COUNT: usize = 2;
}

/// `speaker` params: `[resistance]`, `max(1, resistance ?? 8)` from the compiler.
pub mod speaker_param {
    pub const R: usize = 0;
    pub const COUNT: usize = 1;
}

fn audio_r_check(name: &str, r: f64) -> Result<(), String> {
    if !(r >= 1.0 && r.is_finite()) {
        return Err(format!("{name} resistance must be finite and >= 1, got {r}"));
    }
    Ok(())
}

fn buzzer_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    audio_r_check("buzzer", params[buzzer_param::R])?;
    let passive = params[buzzer_param::PASSIVE];
    if passive != 0.0 && passive != 1.0 {
        return Err(format!("buzzer passive must be 0 or 1, got {passive}"));
    }
    Ok(())
}

fn speaker_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    audio_r_check("speaker", params[speaker_param::R])
}

/// `ptc_fuse` params: `[rNormal, iHold]`, both floored by the compiler.
pub mod ptc_param {
    pub const R_NORMAL: usize = 0;
    pub const I_HOLD: usize = 1;
    pub const COUNT: usize = 2;
}

/// The compiler's floors (PA:694, 755, 774), repeated so a hand-built program
/// cannot divide by zero in a stamp or a trip threshold.
pub const FUSE_MIN_R_NORMAL: f64 = 0.001;
pub const PTC_MIN_I_HOLD: f64 = 1e-6;

fn fuse_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if !(params[fuse_param::R_NORMAL] >= FUSE_MIN_R_NORMAL) {
        return Err(format!("fuse rNormal must be >= {FUSE_MIN_R_NORMAL}, got {}", params[fuse_param::R_NORMAL]));
    }
    Ok(())
}

fn ptc_fuse_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if !(params[ptc_param::R_NORMAL] >= FUSE_MIN_R_NORMAL) {
        return Err(format!("ptc_fuse rNormal must be >= {FUSE_MIN_R_NORMAL}, got {}", params[ptc_param::R_NORMAL]));
    }
    if !(params[ptc_param::I_HOLD] >= PTC_MIN_I_HOLD) {
        return Err(format!("ptc_fuse iHold must be >= {PTC_MIN_I_HOLD:e}, got {}", params[ptc_param::I_HOLD]));
    }
    Ok(())
}

/// `rating` params (code 90): `[device, pMax, rPower]`. `device` is checked
/// against the other records by `program.rs` (it spans records); here only
/// that it is an index at all.
pub mod rating_param {
    pub const DEVICE: usize = 0;
    pub const P_MAX: usize = 1;
    pub const R_POWER: usize = 2;
    pub const COUNT: usize = 3;
}

/// `thermal` params (code 91): `[device, rThetaJA, tauS, hasShutdown, tripC,
/// restartC]`.
pub mod thermal_param {
    pub const DEVICE: usize = 0;
    pub const R_THETA: usize = 1;
    pub const TAU_S: usize = 2;
    pub const HAS_SHUTDOWN: usize = 3;
    pub const TRIP_C: usize = 4;
    pub const RESTART_C: usize = 5;
    pub const COUNT: usize = 6;
}

fn device_ref_check(device: f64) -> Result<(), String> {
    if device >= 0.0 && device.fract() == 0.0 && device <= u32::MAX as f64 {
        Ok(())
    } else {
        Err(format!("device must be a record index, got {device}"))
    }
}

fn rating_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    device_ref_check(params[rating_param::DEVICE])
}

fn thermal_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    use thermal_param::*;
    device_ref_check(params[DEVICE])?;
    if !(params[R_THETA] > 0.0) {
        return Err(format!("thermal rThetaJA must be > 0, got {}", params[R_THETA]));
    }
    if !(params[TAU_S] > 0.0) {
        return Err(format!("thermal tauS must be > 0, got {}", params[TAU_S]));
    }
    match params[HAS_SHUTDOWN] {
        0.0 => {
            if params[TRIP_C] != 0.0 || params[RESTART_C] != 0.0 {
                return Err(format!("thermal tripC and restartC must be 0 without a shutdown, got {} and {}", params[TRIP_C], params[RESTART_C]));
            }
        }
        1.0 => {
            if !(params[RESTART_C] < params[TRIP_C]) {
                return Err(format!("thermal restartC must be below tripC, got {} and {}", params[RESTART_C], params[TRIP_C]));
            }
        }
        other => return Err(format!("thermal hasShutdown must be 0 or 1, got {other}")),
    }
    Ok(())
}

/// `battery_pack` params (core/README.md, "Battery record"). The last is
/// the profile code, which Rust ignores and the facade reads back.
pub mod battery_param {
    pub const OCV_SCALE: usize = 0;
    pub const R_BASE: usize = 1;
    pub const TEMP_FACTOR: usize = 2;
    pub const DEP_A: usize = 3;
    pub const DEP_P: usize = 4;
    pub const DEP_K: usize = 5;
    pub const CAPACITY_AH: usize = 6;
    pub const SOC0: usize = 7;
    pub const PROFILE_CODE: usize = 8;
    pub const COUNT: usize = 9;
}

/// The smallest capacity the compiler emits (`max(1e-12, ...)`), which keeps
/// `capacityAh * 3600` a divisor.
pub const BATTERY_MIN_CAPACITY_AH: f64 = 1e-12;
/// Profile codes: 0 generic, 1 alkaline-aa-4s, 2 alkaline-pp3-9v, 3
/// lithium-cr2032.
const BATTERY_MAX_PROFILE_CODE: u32 = 3;

/// The values of a `battery_pack` record on top of the shape check (core/README.md,
/// "Battery record", Validation). Written to stand alone: it does not lean on
/// the reader having checked the blob's length.
///
/// `depP >= 0` is not in the contract's list. A negative exponent makes
/// `(1 - soc)^depP` infinite at full charge, so `R` would be infinite; no
/// profile has one.
fn battery_check(_: usize, params: &[f64], blob: &[f64]) -> Result<(), String> {
    use battery_param::*;
    if !(params[OCV_SCALE] >= 0.0) {
        return Err(format!("battery ocvScale must be >= 0, got {}", params[OCV_SCALE]));
    }
    if !(params[R_BASE] >= 0.0) {
        return Err(format!("battery rBase must be >= 0, got {}", params[R_BASE]));
    }
    if !(params[TEMP_FACTOR] > 0.0) {
        return Err(format!("battery tempFactor must be > 0, got {}", params[TEMP_FACTOR]));
    }
    if !(params[DEP_A] >= 0.0) {
        return Err(format!("battery depA must be >= 0, got {}", params[DEP_A]));
    }
    if !(params[DEP_P] >= 0.0) {
        return Err(format!("battery depP must be >= 0, got {}", params[DEP_P]));
    }
    if !(params[DEP_K] > 0.0) {
        return Err(format!("battery depK must be > 0, got {}", params[DEP_K]));
    }
    if !(params[CAPACITY_AH] >= BATTERY_MIN_CAPACITY_AH) {
        return Err(format!("battery capacityAh must be >= {BATTERY_MIN_CAPACITY_AH:e}, got {}", params[CAPACITY_AH]));
    }
    if !(0.0..=1.0).contains(&params[SOC0]) {
        return Err(format!("battery soc0 must be in [0, 1], got {}", params[SOC0]));
    }
    if !is_code_in(params[PROFILE_CODE], BATTERY_MAX_PROFILE_CODE) {
        return Err(format!("battery profileCode must be an integer in [0, {BATTERY_MAX_PROFILE_CODE}], got {}", params[PROFILE_CODE]));
    }
    let n = blob.first().copied().ok_or_else(|| "battery OCV table is empty".to_string())?;
    if !(n >= 1.0 && n.fract() == 0.0) {
        return Err(format!("battery OCV table point count must be a positive integer, got {n}"));
    }
    if (blob.len() - 1) as f64 != 2.0 * n {
        return Err(format!("battery OCV table of {n} point(s) needs {} blob value(s), got {}", 1.0 + 2.0 * n, blob.len()));
    }
    let mut previous = 0.0;
    for (i, pair) in blob[1..].chunks_exact(2).enumerate() {
        let soc = pair[0];
        if !(0.0..=1.0).contains(&soc) {
            return Err(format!("battery OCV table soc_{i} must be in [0, 1], got {soc}"));
        }
        if soc < previous {
            return Err(format!("battery OCV table soc_{i} = {soc} is below soc_{} = {previous}", i.saturating_sub(1)));
        }
        previous = soc;
    }
    Ok(())
}

/// `bench_psu` params `[V, iLimit]`. `iLimit` is 0 for an ideal source and
/// positive for a current-limited one; the compiler emits 0 for anything
/// that is not `> 0`, so a negative value has no encoding here.
fn bench_psu_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if !(params[1] >= 0.0) {
        return Err(format!("bench_psu iLimit must be >= 0, got {}", params[1]));
    }
    Ok(())
}

/// `clock`, `clock_gen` params `[freq, duty, vHigh, vLow, delay]`: the
/// compiler emits `max(1e-6, frequency)`, so the period `1 / freq` is finite.
pub const CLOCK_MIN_FREQ: f64 = 1e-6;

fn clock_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    if !(params[0] >= CLOCK_MIN_FREQ) {
        return Err(format!("clock freq must be >= {CLOCK_MIN_FREQ:e}, got {}", params[0]));
    }
    Ok(())
}

/// `pulse_source`, `pulse_gen` params `[v1, v2, td, tr, tf, pw, per]`
/// (core/README.md, "Waveform source records"): the compiler's declines,
/// repeated. `per` is 0 for a one-shot, so a negative one has no encoding.
fn pulse_check(_: usize, params: &[f64], _: &[f64]) -> Result<(), String> {
    let (tr, tf, pw, per) = (params[3], params[4], params[5], params[6]);
    for (name, v) in [("tr", tr), ("tf", tf), ("pw", pw), ("per", per)] {
        if !(v >= 0.0) {
            return Err(format!("pulse {name} must be >= 0, got {v}"));
        }
    }
    if per > 0.0 && per < tr + pw + tf {
        return Err(format!("truncated pulse: per {per} < tr + pw + tf = {}", tr + pw + tf));
    }
    Ok(())
}

/// Declares one combinational IC: `logic` pins after `vcc` and `gnd`, and
/// `outputs` of them publish a digital slot each. The 4-arg form is a plain
/// W1c kind (13 params, no tail); the 6-arg form is a kind with a W1d
/// datasheet delay tail of `pairs` pairs (13 + 2*pairs params) and its own
/// tail-checking `check` function (74ls157, 74ls245: [`ic_tail_check`]).
macro_rules! ic_shape {
    ($code:expr, $name:expr, $logic:expr, $outputs:expr) => {
        ic_shape!($code, $name, $logic, $outputs, 0, ic_check)
    };
    ($code:expr, $name:expr, $logic:expr, $outputs:expr, $pairs:expr, $check:expr) => {{
        fn slots(_: usize) -> usize {
            $outputs
        }
        KindShape {
            code: $code,
            name: $name,
            pins: 2 + $logic,
            pins_max: 2 + $logic,
            params: ic_param::COUNT + 2 * $pairs,
            blob: BlobShape::Exact(1 + $logic),
            check: $check,
            live_params: &[],
            digital_slots: slots,
            channel_slots: no_slots,
        }
    }};
}

/// Declares one sequential or memory IC (codes 70-82): `logic` pins after
/// `vcc` and `gnd`, `params` in all (13 + the tail + any extras), `blob`
/// values in all, and `slots` digital slots.
macro_rules! w1d_shape {
    ($code:expr, $name:expr, $logic:expr, $params:expr, $blob:expr, $slots:expr, $check:expr) => {
        w1d_shape!($code, $name, $logic, $params, BlobShape::Exact($blob), $slots, $check, shaped)
    };
    ($code:expr, $name:expr, $logic:expr, $params:expr, $blob:expr, $slots:expr, $check:expr, shaped) => {{
        fn slots(_: usize) -> usize {
            $slots
        }
        KindShape {
            code: $code,
            name: $name,
            pins: 2 + $logic,
            pins_max: 2 + $logic,
            params: $params,
            blob: $blob,
            check: $check,
            live_params: &[],
            digital_slots: slots,
            channel_slots: no_slots,
        }
    }};
}

// ---- W1h param layouts (core/README.md W1h contract; w1h-contract-draft.md) ----
//
// Index constants for the nine non-IC kinds W1h adds. A kind's reader check
// lives with its item (`devices::variable`, `devices::passives`, `waveform`)
// so the item can tighten it without touching this file; the layout below is
// the contract and does not move.

/// `potentiometer` and `trimmer` params `[rCw, rCcw, pMax]` (R56 1: the
/// segments are resolved in TS by classic's `potentiometerSegments`, floors
/// included). `rCw` and `rCcw` are live (the knob); `pMax` is the part's
/// rating in W for the per-segment overload latch, 0 for none.
pub mod pot_param {
    pub const R_CW: usize = 0;
    pub const R_CCW: usize = 1;
    pub const P_MAX: usize = 2;
    pub const COUNT: usize = 3;
    pub const LIVE: &[usize] = &[R_CW, R_CCW];
}

/// `resistor_array` params `[R, pMax]`, `R` per channel and `pMax` per
/// channel in W (0 for none). Four isolated channels `a1/b1 .. a4/b4`.
pub mod array_param {
    pub const R: usize = 0;
    pub const P_MAX: usize = 1;
    pub const COUNT: usize = 2;
    /// Channel readout slots, one per channel (signed `a_i -> b_i` current).
    pub const CHANNELS: usize = 4;
}

/// `ldr` params `[R]` (R56 4): the resistance classic's `ldrResistance`
/// gives for the lux in force, resolved in TS and live so a facade
/// `setEnvironment` can move it without a load.
pub mod ldr_param {
    pub const R: usize = 0;
    pub const COUNT: usize = 1;
    pub const LIVE: &[usize] = &[R];
}

/// `thermistor` params `[rNominal, beta, dissipationFactor, thermalTau,
/// ambientC]` (R56 4 and 5; classic `passives.ts:1068-1170`). The body
/// temperature is a stepped-partition state with classic's explicit lag; the
/// ambient is live. `dissipationFactor` and `thermalTau` carry classic's
/// `1e-6` floors.
pub mod thermistor_param {
    pub const R_NOMINAL: usize = 0;
    pub const BETA: usize = 1;
    pub const DISSIPATION: usize = 2;
    pub const TAU: usize = 3;
    pub const AMBIENT_C: usize = 4;
    pub const COUNT: usize = 5;
    pub const LIVE: &[usize] = &[AMBIENT_C];
}

/// `inductor` params `[L, dcr, coreLossResistance]` (classic `passives.ts:
/// 333-439`; `dcr` and `coreLossResistance` by the exact-uid `modelParam`
/// rule, resolved in TS). `dcr = 0` is none and `coreLossResistance = 0` is
/// none, the capacitor's `esr` and `leakage` convention.
pub mod inductor_param {
    pub const L: usize = 0;
    pub const DCR: usize = 1;
    pub const CORE_LOSS: usize = 2;
    pub const COUNT: usize = 3;
}

/// `coupled_inductor` params `[l1, l2, k, dcr1, dcr2]` (classic
/// `model-families.ts:141-156`), `k` already clamped to `[0, COUPLING_K_MAX]`.
pub mod coupled_param {
    pub const L1: usize = 0;
    pub const L2: usize = 1;
    pub const K: usize = 2;
    pub const DCR1: usize = 3;
    pub const DCR2: usize = 4;
    pub const COUNT: usize = 5;
}

/// Classic's `COUPLING_K_MAX`: `k = 1` would make the 2x2 block singular.
pub const COUPLING_K_MAX: f64 = 0.9999;

/// `push_dpdt` params `[position]`, 0 (left throws) or 1 (right), live.
pub mod dpdt_param {
    pub const POSITION: usize = 0;
    pub const COUNT: usize = 1;
    pub const LIVE: &[usize] = &[POSITION];
}

/// `signal_gen` params, in classic's `parseSignalGenParams` order with the
/// clamps already applied (classic `waveform.ts:112-131`). `waveform` is the
/// shape code below; `enabled` and the form follow `enabled` and `rSource`
/// (`rSource <= 0` is the ideal form). The blob is the parsed PWL table
/// `[n, t0, v0, ..., t(n-1), v(n-1)]`, `n <= PWL_MAX_POINTS`, sorted by time,
/// and `n = 0` for every shape but `pwl`.
pub mod signal_gen_param {
    pub const WAVEFORM: usize = 0;
    pub const AMPLITUDE: usize = 1;
    pub const OFFSET: usize = 2;
    pub const FREQUENCY: usize = 3;
    pub const PHASE_DEG: usize = 4;
    pub const DUTY: usize = 5;
    pub const DELAY: usize = 6;
    pub const TR: usize = 7;
    pub const TF: usize = 8;
    pub const PW: usize = 9;
    pub const SEED: usize = 10;
    pub const ENABLED: usize = 11;
    pub const R_SOURCE: usize = 12;
    pub const COUNT: usize = 13;
    /// `waveform` codes, in classic's `WAVEFORMS` order.
    pub const SHAPE_DC: u32 = 0;
    pub const SHAPE_SINE: u32 = 1;
    pub const SHAPE_SQUARE: u32 = 2;
    pub const SHAPE_PULSE: u32 = 3;
    pub const SHAPE_TRIANGLE: u32 = 4;
    pub const SHAPE_RAMP: u32 = 5;
    pub const SHAPE_PWL: u32 = 6;
    pub const SHAPE_NOISE: u32 = 7;
    /// Classic keeps the first 64 points after sorting.
    pub const PWL_MAX_POINTS: usize = 64;
}

/// `current_source` params `[current, rParallel]`, both live (R56 9).
/// `rParallel = 0` is no shunt (classic stamps it only when finite and
/// `> 0`, so the compiler writes 0 for anything else).
pub mod current_source_param {
    pub const CURRENT: usize = 0;
    pub const R_PARALLEL: usize = 1;
    pub const COUNT: usize = 2;
    pub const LIVE: &[usize] = &[CURRENT, R_PARALLEL];
}

fn array_channels(_: usize) -> usize {
    array_param::CHANNELS
}

const SHAPES: &[KindShape] = &[
    // MCU boards (block 100-109): `5v`, `gnd`, then the logic pins; the board
    // publishes no digital slot in P2 (its slot base is carried, unread).
    #[cfg(feature = "avr")]
    KindShape { code: ARDUINO_UNO, name: "arduino_uno", pins: 22, pins_max: 22 + BOARD_CHIP_PINS, params: board_param::COUNT, blob: BlobShape::AtLeast(1 + 20), check: board_check, live_params: board_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: ARDUINO_NANO, name: "arduino_nano", pins: 24, pins_max: 24 + BOARD_CHIP_PINS, params: board_param::COUNT, blob: BlobShape::AtLeast(1 + 22), check: board_check, live_params: board_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(all(feature = "avr", feature = "rp2040"))]
    KindShape { code: RASPBERRY_PI_PICO, name: "raspberry_pi_pico", pins: 2 + PICO_LOGIC_PINS, pins_max: 3 + PICO_LOGIC_PINS, params: pico_param::COUNT, blob: BlobShape::AtLeast(3 + PICO_LOGIC_PINS), check: pico_check, live_params: board_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: DHT, name: "dht", pins: 3, pins_max: 3, params: dht_param::COUNT, blob: BlobShape::AtLeast(4), check: dht_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: BMP280, name: "bmp280", pins: 2, pins_max: 2, params: bmp280_param::COUNT, blob: BlobShape::AtLeast(2), check: bmp280_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: HD44780, name: "hd44780", pins: 13, pins_max: 13, params: ic_param::COUNT, blob: BlobShape::Exact(23), check: hd44780_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: MAX7219, name: "max7219", pins: 5, pins_max: 5, params: ic_param::COUNT, blob: BlobShape::Exact(8), check: max7219_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: SERVO, name: "servo", pins: 3, pins_max: 3, params: servo_param::COUNT, blob: BlobShape::Exact(4), check: servo_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    #[cfg(feature = "avr")]
    KindShape { code: SSD1306, name: "ssd1306", pins: 2, pins_max: 2, params: ssd1306_param::COUNT, blob: BlobShape::AtLeast(2), check: ssd1306_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: RESISTOR, name: "resistor", pins: 2, pins_max: 2, params: 1, blob: BlobShape::Exact(0), check: resistor_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: VOLTAGE_SOURCE, name: "voltage_source", pins: 2, pins_max: 2, params: 1, blob: BlobShape::Exact(0), check: no_checks, live_params: &[0], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: CAPACITOR, name: "capacitor", pins: 2, pins_max: 2, params: 3, blob: BlobShape::Exact(0), check: capacitor_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SWITCH, name: "switch", pins: 2, pins_max: 2, params: 1, blob: BlobShape::Exact(0), check: single_switch_check, live_params: &[0], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: PUSH_BUTTON, name: "push_button", pins: 2, pins_max: 2, params: 1, blob: BlobShape::Exact(0), check: single_switch_check, live_params: &[0], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SPDT_SWITCH, name: "spdt_switch", pins: 3, pins_max: 3, params: 1, blob: BlobShape::Exact(0), check: single_switch_check, live_params: &[0], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: BUZZER, name: "buzzer", pins: 2, pins_max: 2, params: buzzer_param::COUNT, blob: BlobShape::Exact(0), check: buzzer_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SPEAKER, name: "speaker", pins: 2, pins_max: 2, params: speaker_param::COUNT, blob: BlobShape::Exact(0), check: speaker_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: FUSE, name: "fuse", pins: 2, pins_max: 2, params: fuse_param::COUNT, blob: BlobShape::Exact(0), check: fuse_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: PTC_FUSE, name: "ptc_fuse", pins: 2, pins_max: 2, params: ptc_param::COUNT, blob: BlobShape::Exact(0), check: ptc_fuse_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: DIP_SWITCH, name: "dip_switch", pins: 4, pins_max: 16, params: 9, blob: BlobShape::Exact(0), check: dip_switch_check, live_params: &[1, 2, 3, 4, 5, 6, 7, 8], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: BATTERY_PACK, name: "battery_pack", pins: 2, pins_max: 2, params: battery_param::COUNT, blob: BlobShape::Table, check: battery_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: BENCH_PSU, name: "bench_psu", pins: 2, pins_max: 2, params: 2, blob: BlobShape::Exact(0), check: bench_psu_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: CLOCK, name: "clock", pins: 2, pins_max: 2, params: 5, blob: BlobShape::Exact(1), check: clock_check, live_params: &[], digital_slots: one_slot, channel_slots: no_slots },
    KindShape { code: CLOCK_GEN, name: "clock_gen", pins: 2, pins_max: 2, params: 5, blob: BlobShape::Exact(1), check: clock_check, live_params: &[], digital_slots: one_slot, channel_slots: no_slots },
    KindShape { code: PULSE_SOURCE, name: "pulse_source", pins: 2, pins_max: 2, params: 7, blob: BlobShape::Exact(1), check: pulse_check, live_params: &[], digital_slots: one_slot, channel_slots: no_slots },
    KindShape { code: PULSE_GEN, name: "pulse_gen", pins: 2, pins_max: 2, params: 7, blob: BlobShape::Exact(1), check: pulse_check, live_params: &[], digital_slots: one_slot, channel_slots: no_slots },
    KindShape { code: SECTION_ANCHOR, name: "section_anchor", pins: 1, pins_max: 1, params: 0, blob: BlobShape::Exact(0), check: no_checks, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LED, name: "led", pins: 2, pins_max: 2, params: led_param::COUNT, blob: BlobShape::Exact(0), check: led_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: DIODE, name: "diode", pins: 2, pins_max: 2, params: led_param::COUNT, blob: BlobShape::Exact(0), check: led_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SCHOTTKY_DIODE, name: "schottky_diode", pins: 2, pins_max: 2, params: led_param::COUNT, blob: BlobShape::Exact(0), check: led_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LM393, name: "lm393", pins: 8, pins_max: 8, params: crate::devices::comparator::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::comparator::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: TL431, name: "tl431", pins: 3, pins_max: 3, params: crate::devices::shunt_ref::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::shunt_ref::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LINEAR_REG, name: "linear_reg", pins: 5, pins_max: 5, params: crate::devices::regulator::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::regulator::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LM317, name: "lm317", pins: 5, pins_max: 5, params: crate::devices::regulator::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::regulator::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: DCDC_CONVERTER, name: "dcdc_converter", pins: 5, pins_max: 5, params: crate::devices::dcdc::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::dcdc::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: ZENER_DIODE, name: "zener_diode", pins: 2, pins_max: 2, params: zener_param::COUNT, blob: BlobShape::Exact(0), check: zener_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: TVS_DIODE, name: "tvs_diode", pins: 2, pins_max: 2, params: zener_param::COUNT, blob: BlobShape::Exact(0), check: zener_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: BJT_NPN, name: "bjt_npn", pins: 3, pins_max: 3, params: bjt_param::COUNT, blob: BlobShape::Exact(0), check: bjt_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: BJT_PNP, name: "bjt_pnp", pins: 3, pins_max: 3, params: bjt_param::COUNT, blob: BlobShape::Exact(0), check: bjt_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LM358, name: "lm358", pins: 8, pins_max: 8, params: crate::devices::opamp::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::opamp::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: MCP6002, name: "mcp6002", pins: 8, pins_max: 8, params: crate::devices::opamp::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::opamp::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LM386, name: "lm386", pins: 8, pins_max: 8, params: crate::devices::opamp::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::opamp::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: NMOS, name: "nmos", pins: 3, pins_max: 3, params: mos_param::COUNT, blob: BlobShape::Exact(0), check: mos_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: PMOS, name: "pmos", pins: 3, pins_max: 3, params: mos_param::COUNT, blob: BlobShape::Exact(0), check: mos_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: NJFET, name: "njfet", pins: 3, pins_max: 3, params: crate::devices::jfet::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::jfet::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: PJFET, name: "pjfet", pins: 3, pins_max: 3, params: crate::devices::jfet::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::jfet::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: OPTO_NPN, name: "opto_npn", pins: 5, pins_max: 5, params: crate::devices::opto::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::opto::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SCR, name: "scr", pins: 3, pins_max: 3, params: crate::devices::thyristor::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::thyristor::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: TRIAC, name: "triac", pins: 3, pins_max: 3, params: crate::devices::thyristor::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::thyristor::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: ANALOG_SWITCH, name: "analog_switch", pins: 3, pins_max: 3, params: crate::devices::analog_switch::param::COUNT, blob: BlobShape::Exact(0), check: crate::devices::analog_switch::check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: FLOATING_SOURCE, name: "floating_source", pins: 3, pins_max: 4, params: 0, blob: BlobShape::Exact(0), check: no_checks, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: RGB_LED, name: "rgb_led", pins: 4, pins_max: 4, params: rgb_param::COUNT, blob: BlobShape::Exact(1), check: rgb_led_check, live_params: &[], digital_slots: no_slots, channel_slots: rgb_channels },
    KindShape { code: BICOLOR_LED, name: "bicolor_led", pins: 3, pins_max: 3, params: bicolor_param::COUNT, blob: BlobShape::Exact(1), check: bicolor_led_check, live_params: &[], digital_slots: no_slots, channel_slots: bicolor_channels },
    KindShape { code: SEG7_CC, name: "seg7_cc", pins: 10, pins_max: 10, params: seg7_param::COUNT, blob: BlobShape::Exact(1), check: seg7_check, live_params: &[], digital_slots: no_slots, channel_slots: seg7_channels },
    KindShape { code: SEG7_CA, name: "seg7_ca", pins: 10, pins_max: 10, params: seg7_param::COUNT, blob: BlobShape::Exact(1), check: seg7_check, live_params: &[], digital_slots: no_slots, channel_slots: seg7_channels },
    KindShape { code: NE555, name: "ne555", pins: 2 + NE555_LOGIC_PINS, pins_max: 2 + NE555_LOGIC_PINS, params: ic_param::COUNT, blob: BlobShape::Exact(1 + NE555_LOGIC_PINS), check: ne555_check, live_params: &[], digital_slots: one_slot, channel_slots: no_slots },
    ic_shape!(IC_74LS00, "74ls00", 12, 4, 1, ic_tail_check),
    ic_shape!(IC_74LS04, "74ls04", 12, 6, 1, ic_tail_check),
    ic_shape!(IC_74LS08, "74ls08", 12, 4, 1, ic_tail_check),
    ic_shape!(IC_74LS32, "74ls32", 12, 4),
    ic_shape!(IC_74LS86, "74ls86", 12, 4, 2, ic_tail_check),
    ic_shape!(IC_74LS157, "74ls157", 14, 4, 2, ic_tail_check),
    ic_shape!(IC_74LS283, "74ls283", 14, 5, 2, ic_tail_check),
    ic_shape!(IC_74HC138, "74hc138", 14, 8),
    ic_shape!(IC_74HC14, "74hc14", 12, 6),
    ic_shape!(IC_74LS47, "74ls47", 14, 7),
    ic_shape!(IC_74LS245, "74ls245", 18, 16, 2, ic_tail_check),
    ic_shape!(IC_74LS153, "74ls153", 14, 2, 3, ic_tail_check),
    // HC: one tpd each way (param 12), except the 74HC283's sum and carry pairs.
    ic_shape!(IC_74LS02, "74ls02", 12, 4),
    ic_shape!(IC_74HC00, "74hc00", 12, 4),
    ic_shape!(IC_74HC02, "74hc02", 12, 4),
    ic_shape!(IC_74HC04, "74hc04", 12, 6),
    ic_shape!(IC_74HC08, "74hc08", 12, 4),
    ic_shape!(IC_74HC32, "74hc32", 12, 4),
    ic_shape!(IC_74HC86, "74hc86", 12, 4),
    ic_shape!(IC_74HC283, "74hc283", 14, 5, 2, ic_tail_check),
    w1d_shape!(IC_74LS161, "74ls161", 14, 21, 1 + 14, 5, seq_check),
    w1d_shape!(IC_74LS173, "74ls173", 14, 21, 1 + 14, 4, seq_check),
    w1d_shape!(IC_74HC74, "74hc74", 12, 17, 1 + 12, 4, seq_check),
    w1d_shape!(IC_74LS189, "74ls189", 14, 23, BlobShape::Either(1 + 14, 1 + 14 + 16), 4, ram_189_check, shaped),
    w1d_shape!(IC_28C16, "28c16", 22, eeprom_param::COUNT, 1 + 22 + 2048 / 4, 8, eeprom_28c16_check),
    w1d_shape!(IC_28C256, "28c256", 26, eeprom_param::COUNT, 1 + 26 + 32768 / 4, 8, eeprom_check),
    // ---- W1h (core/README.md W1h contract) -------------------------------------
    // Shapes only: none of these kinds stamps or publishes anything until its item
    // lands (their dispatch arms are stubs), and none is in CORE_IMPLEMENTED_KINDS.
    KindShape { code: POTENTIOMETER, name: "potentiometer", pins: 3, pins_max: 3, params: pot_param::COUNT, blob: BlobShape::Exact(0), check: variable::pot_check, live_params: pot_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: TRIMMER, name: "trimmer", pins: 3, pins_max: 3, params: pot_param::COUNT, blob: BlobShape::Exact(0), check: variable::pot_check, live_params: pot_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: LDR, name: "ldr", pins: 2, pins_max: 2, params: ldr_param::COUNT, blob: BlobShape::Exact(0), check: variable::ldr_check, live_params: ldr_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: THERMISTOR, name: "thermistor", pins: 2, pins_max: 2, params: thermistor_param::COUNT, blob: BlobShape::Exact(0), check: passives::thermistor_check, live_params: thermistor_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: INDUCTOR, name: "inductor", pins: 2, pins_max: 2, params: inductor_param::COUNT, blob: BlobShape::Exact(0), check: passives::inductor_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: RESISTOR_ARRAY, name: "resistor_array", pins: 8, pins_max: 8, params: array_param::COUNT, blob: BlobShape::Exact(1), check: variable::array_check, live_params: &[], digital_slots: no_slots, channel_slots: array_channels },
    KindShape { code: COUPLED_INDUCTOR, name: "coupled_inductor", pins: 4, pins_max: 4, params: coupled_param::COUNT, blob: BlobShape::Exact(0), check: passives::coupled_inductor_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: PUSH_DPDT, name: "push_dpdt", pins: 6, pins_max: 6, params: dpdt_param::COUNT, blob: BlobShape::Exact(0), check: single_switch_check, live_params: dpdt_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: SIGNAL_GEN, name: "signal_gen", pins: 2, pins_max: 2, params: signal_gen_param::COUNT, blob: BlobShape::AtLeast(1), check: waveform::signal_gen_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: CURRENT_SOURCE, name: "current_source", pins: 2, pins_max: 2, params: current_source_param::COUNT, blob: BlobShape::Exact(0), check: variable::current_source_check, live_params: current_source_param::LIVE, digital_slots: no_slots, channel_slots: no_slots },
    // The five logic ICs: `vcc`, `gnd`, 14 logic pins, blob `[slotBase, pinFlags x 14]`. Pin orders,
    // output tables and slot keys are in the per-item modules (digital::{shift, counters, decoder}).
    w1d_shape!(IC_CD4511, "cd4511", 14, 13 + 2 * 3, 1 + 14, 7, digital::decoder::check),
    w1d_shape!(IC_74HC595, "74hc595", 14, 13 + 2 * 5, 1 + 14, 9, digital::shift::check),
    w1d_shape!(IC_74HC165, "74hc165", 14, 13 + 2 * 3, 1 + 14, 2, digital::shift::check),
    w1d_shape!(IC_CD4017, "cd4017", 14, 13 + 2 * 3, 1 + 14, 12, digital::counters::check_cd4017),
    w1d_shape!(IC_CD4060, "cd4060", 14, 13 + 2 * 3, 1 + 14, 13, digital::counters::check_cd4060),
    KindShape { code: RATING, name: "rating", pins: 0, pins_max: 0, params: rating_param::COUNT, blob: BlobShape::Exact(0), check: rating_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
    KindShape { code: THERMAL, name: "thermal", pins: 0, pins_max: 0, params: thermal_param::COUNT, blob: BlobShape::Exact(0), check: thermal_check, live_params: &[], digital_slots: no_slots, channel_slots: no_slots },
];

/// The terminal at which a chip's kernel takes its supply current: the kinds
/// whose own (quiescent or conversion) draw is modelled. A logic IC, an lm393
/// and a driver draw only what their outputs deliver, so they have none here
/// rather than a supply current of about nothing. A 555's is its output
/// stage's (`PartitionedSolver::ne555_supply_current`), not a kernel's.
pub fn supply_terminal(kind: u32) -> Option<usize> {
    match kind {
        LM358 | MCP6002 => Some(crate::devices::opamp::dual::VCC),
        LM386 => Some(crate::devices::opamp::single::VS),
        LINEAR_REG | LM317 => Some(crate::devices::regulator::IN),
        DCDC_CONVERTER => Some(crate::devices::dcdc::IP),
        _ => None,
    }
}

/// Whether `kind` is one of W1g's synthetic records (codes 90 and 91), which
/// stamp and publish nothing.
pub fn is_synthetic_slow(kind: u32) -> bool {
    matches!(kind, RATING | THERMAL)
}

/// The shape for `code`, or `None` when the code is unknown or reserved.
pub fn shape(code: u32) -> Option<&'static KindShape> {
    SHAPES.iter().find(|s| s.code == code)
}

#[cfg(test)]
mod tests {
    //! The W1f source records (codes 20-26) through the program reader: what
    //! it accepts, and that each malformed record is refused as `-1` by the
    //! rule it breaks, not by some other one (every rejection asserts its
    //! message names the field).
    use super::*;
    use crate::error::ERR_MALFORMED;
    use crate::program::{Program, MAGIC, VERSION_3};

    /// `[ocvScale, rBase, tempFactor, depA, depP, depK, capacityAh, soc0,
    /// profileCode]`: a `{5 V, 0.9 ohm}` generic battery.
    fn battery_params() -> Vec<f64> {
        vec![1.0, 0.9, 1.0, 0.5, 2.0, 0.05, 1.0, 1.0, 0.0]
    }

    fn generic_table() -> Vec<f64> {
        vec![2.0, 0.0, 0.0, 1.0, 5.0]
    }

    fn record(kind: u32, nodes: &[f64], params: &[f64], blob: &[f64]) -> Vec<f64> {
        let mut out = vec![kind as f64, 0.0, nodes.len() as f64];
        for &n in nodes {
            out.extend([n, 0.0, 0.0, 0.0]);
        }
        out.push(params.len() as f64);
        out.extend_from_slice(params);
        out.push(blob.len() as f64);
        out.extend_from_slice(blob);
        out
    }

    fn program(digital_slots: f64, devices: &[Vec<f64>]) -> Vec<f64> {
        let mut out = vec![MAGIC, VERSION_3, 4.0, devices.len() as f64, 0.0, digital_slots, 0.0];
        for d in devices {
            out.extend_from_slice(d);
        }
        out.push(MAGIC);
        out
    }

    fn parse_one(digital_slots: f64, device: Vec<f64>) -> Result<Program, crate::error::BoError> {
        Program::parse(&program(digital_slots, &[device]))
    }

    /// Asserts the record is refused as `-1` and the message names `field`.
    fn assert_refused(digital_slots: f64, device: Vec<f64>, field: &str) {
        let err = parse_one(digital_slots, device).expect_err(&format!("a record with a bad {field} must be refused"));
        assert_eq!(err.code, ERR_MALFORMED, "{field}: {}", err.message);
        assert!(err.message.contains(field), "the message should name `{field}`: {}", err.message);
    }

    fn battery_with(edit: impl FnOnce(&mut Vec<f64>)) -> Vec<f64> {
        let mut params = battery_params();
        edit(&mut params);
        record(BATTERY_PACK, &[1.0, 0.0], &params, &generic_table())
    }

    fn battery_with_table(blob: &[f64]) -> Vec<f64> {
        record(BATTERY_PACK, &[1.0, 0.0], &battery_params(), blob)
    }

    fn psu(v: f64, i_limit: f64) -> Vec<f64> {
        record(BENCH_PSU, &[1.0, 0.0], &[v, i_limit], &[])
    }

    fn clock_record(kind: u32, freq: f64, base: f64) -> Vec<f64> {
        record(kind, &[1.0, 0.0], &[freq, 0.5, 5.0, 0.0, 0.0], &[base])
    }

    fn pulse_record(kind: u32, params: [f64; 7], base: f64) -> Vec<f64> {
        record(kind, &[1.0, 0.0], &params, &[base])
    }

    const CATALOG_PULSE: [f64; 7] = [0.0, 5.0, 0.0, 1e-6, 1e-6, 5e-4, 1e-3];

    // ---- what is accepted -------------------------------------------------

    #[test]
    fn every_well_formed_source_record_parses_and_claims_its_slots() {
        let devices = [
            record(BATTERY_PACK, &[1.0, 0.0], &battery_params(), &generic_table()),
            psu(5.0, 0.0),
            psu(-5.0, 0.1),
            clock_record(CLOCK, 1000.0, 0.0),
            clock_record(CLOCK_GEN, 1000.0, 1.0),
            pulse_record(PULSE_SOURCE, CATALOG_PULSE, 2.0),
            pulse_record(PULSE_GEN, CATALOG_PULSE, 3.0),
            record(SECTION_ANCHOR, &[2.0], &[], &[]),
        ];
        let p = Program::parse(&program(4.0, &devices)).expect("all seven kinds parse together");
        let kinds: Vec<u32> = p.devices.iter().map(|d| d.kind).collect();
        assert_eq!(kinds, [BATTERY_PACK, BENCH_PSU, BENCH_PSU, CLOCK, CLOCK_GEN, PULSE_SOURCE, PULSE_GEN, SECTION_ANCHOR]);
        assert_eq!(p.devices[0].blob, generic_table());
        assert_eq!(p.devices[7].pins.len(), 1);
        assert_eq!(p.devices[7].pins[0].node, 2);
    }

    #[test]
    fn the_shapes_match_the_readme_table() {
        for (code, name, pins, params) in [
            (BATTERY_PACK, "battery_pack", 2, 9),
            (BENCH_PSU, "bench_psu", 2, 2),
            (CLOCK, "clock", 2, 5),
            (CLOCK_GEN, "clock_gen", 2, 5),
            (PULSE_SOURCE, "pulse_source", 2, 7),
            (PULSE_GEN, "pulse_gen", 2, 7),
            (SECTION_ANCHOR, "section_anchor", 1, 0),
        ] {
            let s = shape(code).unwrap_or_else(|| panic!("{name} has a shape"));
            assert_eq!((s.name, s.pins, s.pins_max, s.params), (name, pins, pins, params));
            assert!(s.live_params.is_empty(), "{name}: no live params");
            assert_eq!((s.channel_slots)(pins), 0, "{name}: no channel slots");
            let digital = if matches!(code, CLOCK | CLOCK_GEN | PULSE_SOURCE | PULSE_GEN) { 1 } else { 0 };
            assert_eq!((s.digital_slots)(pins), digital, "{name}: digital slots");
        }
        assert_eq!(shape(BATTERY_PACK).unwrap().blob, BlobShape::Table);
        assert_eq!(shape(BENCH_PSU).unwrap().blob, BlobShape::Exact(0));
        assert_eq!(shape(CLOCK).unwrap().blob, BlobShape::Exact(1));
        assert_eq!(shape(PULSE_GEN).unwrap().blob, BlobShape::Exact(1));
        assert_eq!(shape(SECTION_ANCHOR).unwrap().blob, BlobShape::Exact(0));
        assert_eq!(SECTION_ANCHOR, 26);
    }

    #[test]
    fn no_two_shapes_share_a_code_and_the_bead_and_crystal_codes_stay_free() {
        let mut codes: Vec<u32> = SHAPES.iter().map(|s| s.code).collect();
        let count = codes.len();
        codes.sort_unstable();
        codes.dedup();
        assert_eq!(codes.len(), count, "a code was assigned twice");
        // R56 3: a ferrite bead is a resistor record and a crystal is capacitor
        // and inductor records plus an internal node; neither has a code, so
        // 14 and 19 must never be handed to another kind by accident.
        for free in [14, 19] {
            assert!(shape(free).is_none(), "code {free} is deliberately unassigned");
        }
    }

    #[test]
    fn the_w1h_shapes_are_the_contract() {
        // (code, name, pins, params, live params, channel slots, digital slots)
        for (code, name, pins, params, live, channels, digital) in [
            (POTENTIOMETER, "potentiometer", 3, 3, &[0usize, 1][..], 0, 0),
            (TRIMMER, "trimmer", 3, 3, &[0, 1][..], 0, 0),
            (LDR, "ldr", 2, 1, &[0][..], 0, 0),
            (THERMISTOR, "thermistor", 2, 5, &[4][..], 0, 0),
            (INDUCTOR, "inductor", 2, 3, &[][..], 0, 0),
            (RESISTOR_ARRAY, "resistor_array", 8, 2, &[][..], 4, 0),
            (COUPLED_INDUCTOR, "coupled_inductor", 4, 5, &[][..], 0, 0),
            (PUSH_DPDT, "push_dpdt", 6, 1, &[0][..], 0, 0),
            (SIGNAL_GEN, "signal_gen", 2, 13, &[][..], 0, 0),
            (CURRENT_SOURCE, "current_source", 2, 2, &[0, 1][..], 0, 0),
            (IC_CD4511, "cd4511", 16, 19, &[][..], 0, 7),
            (IC_74HC595, "74hc595", 16, 23, &[][..], 0, 9),
            (IC_74HC165, "74hc165", 16, 19, &[][..], 0, 2),
            (IC_CD4017, "cd4017", 16, 19, &[][..], 0, 12),
            (IC_CD4060, "cd4060", 16, 19, &[][..], 0, 13),
        ] {
            let s = shape(code).unwrap_or_else(|| panic!("{name} has a shape"));
            assert_eq!((s.name, s.pins, s.pins_max, s.params), (name, pins, pins, params));
            assert_eq!(s.live_params, live, "{name}: live params");
            assert_eq!((s.channel_slots)(pins), channels, "{name}: channel slots");
            assert_eq!((s.digital_slots)(pins), digital, "{name}: digital slots");
        }
        assert_eq!(shape(SIGNAL_GEN).unwrap().blob, BlobShape::AtLeast(1));
        assert_eq!(shape(RESISTOR_ARRAY).unwrap().blob, BlobShape::Exact(1));
        for ic in [IC_CD4511, IC_74HC595, IC_74HC165, IC_CD4017, IC_CD4060] {
            assert_eq!(shape(ic).unwrap().blob, BlobShape::Exact(15), "slotBase and 14 pin flags");
            assert_eq!(shape(ic).unwrap().params, ic_param::COUNT + 2 * delay_pairs(ic), "13 IC params and the delay tail");
        }
    }

    #[test]
    fn an_unassigned_code_is_unknown_kind() {
        // 9999 is far above every planned kind (the table runs in decade
        // bands, 1-19, 20-28, 30-34, 40, 50-61, 70-76, 80-82), so no later
        // wave assigns it and this check outlives them. A code a wave does
        // assign must not be pinned here as "reserved".
        const FAR_UNASSIGNED: u32 = 9999;
        assert!(shape(FAR_UNASSIGNED).is_none());
        let err = parse_one(0.0, record(FAR_UNASSIGNED, &[1.0], &[], &[])).unwrap_err();
        assert_eq!(err.code, crate::error::ERR_UNKNOWN_KIND);
    }

    // ---- battery ---------------------------------------------------------------

    #[test]
    fn a_battery_with_every_value_at_its_bound_is_accepted() {
        // ocvScale 0, rBase 0, depA 0, depP 0, capacity at its floor, soc0 at
        // both ends, the last profile code, a one-point table.
        for soc0 in [0.0, 1.0] {
            let d = battery_with(|p| {
                *p = vec![0.0, 0.0, f64::MIN_POSITIVE, 0.0, 0.0, f64::MIN_POSITIVE, BATTERY_MIN_CAPACITY_AH, soc0, 3.0];
            });
            parse_one(0.0, d).unwrap_or_else(|e| panic!("soc0 {soc0}: {}", e.message));
        }
        parse_one(0.0, battery_with_table(&[1.0, 0.5, 3.3])).expect("one point");
        parse_one(0.0, battery_with_table(&[3.0, 0.0, 0.0, 0.5, 1.0, 0.5, 2.0])).expect("a repeated soc is a step, not a violation");
        parse_one(0.0, battery_with_table(&[2.0, 0.0, -1.0, 1.0, 4.0])).expect("negative volts are the table's business");
    }

    #[test]
    fn a_battery_refuses_each_bad_param() {
        use battery_param::*;
        for (index, bad, field) in [
            (OCV_SCALE, -0.1, "ocvScale"),
            (R_BASE, -1e-9, "rBase"),
            (TEMP_FACTOR, 0.0, "tempFactor"),
            (TEMP_FACTOR, -1.0, "tempFactor"),
            (DEP_A, -0.5, "depA"),
            (DEP_P, -2.0, "depP"),
            (DEP_K, 0.0, "depK"),
            (DEP_K, -0.05, "depK"),
            (CAPACITY_AH, 0.0, "capacityAh"),
            (CAPACITY_AH, 1e-13, "capacityAh"),
            (SOC0, -0.01, "soc0"),
            (SOC0, 1.01, "soc0"),
            (PROFILE_CODE, 4.0, "profileCode"),
            (PROFILE_CODE, -1.0, "profileCode"),
            (PROFILE_CODE, 1.5, "profileCode"),
        ] {
            assert_refused(0.0, battery_with(|p| p[index] = bad), field);
        }
    }

    #[test]
    fn a_battery_refuses_a_non_finite_param_and_a_wrong_param_count() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_refused(0.0, battery_with(|p| p[battery_param::R_BASE] = bad), "not finite");
        }
        let mut short = battery_params();
        short.pop();
        assert_refused(0.0, record(BATTERY_PACK, &[1.0, 0.0], &short, &generic_table()), "param");
    }

    #[test]
    fn a_battery_refuses_each_bad_table() {
        assert_refused(0.0, battery_with_table(&[]), "blob");
        assert_refused(0.0, battery_with_table(&[0.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[-1.0, 0.0, 0.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[1.5, 0.0, 0.0, 1.0, 5.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[2.0, 0.0, 0.0, 1.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[2.0, 0.0, 0.0, 1.0, 5.0, 9.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[3.0, 0.0, 0.0, 1.0, 5.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[1e300, 0.0, 0.0]), "n >= 1");
        assert_refused(0.0, battery_with_table(&[1.0, 0.0, 0.0, 9.0]), "n >= 1");
        // Values: soc outside [0, 1] and a table that goes back down.
        assert_refused(0.0, battery_with_table(&[2.0, -0.1, 0.0, 1.0, 5.0]), "soc_0");
        assert_refused(0.0, battery_with_table(&[2.0, 0.0, 0.0, 1.1, 5.0]), "soc_1");
        assert_refused(0.0, battery_with_table(&[3.0, 0.0, 0.0, 0.6, 3.0, 0.5, 4.0]), "below");
    }

    #[test]
    fn battery_check_stands_alone_on_a_table_the_reader_never_shaped() {
        // The reader's `Table` shape check rejects these first; `check` is also
        // reachable without it and must not index past the blob.
        let params = battery_params();
        for blob in [&[][..], &[0.0], &[-2.0, 0.0, 0.0], &[1.5, 0.0, 0.0, 1.0, 5.0], &[2.0, 0.0, 0.0], &[1.0, 0.0, 0.0, 1.0, 5.0], &[1e300, 0.0, 0.0]] {
            let err = battery_check(2, &params, blob).expect_err(&format!("{blob:?}"));
            assert!(err.contains("OCV table"), "{blob:?}: {err}");
        }
        assert!(battery_check(2, &params, &generic_table()).is_ok());
    }

    #[test]
    fn a_battery_refuses_the_wrong_pin_count() {
        assert_refused(0.0, record(BATTERY_PACK, &[1.0], &battery_params(), &generic_table()), "pin");
        assert_refused(0.0, record(BATTERY_PACK, &[1.0, 0.0, 2.0], &battery_params(), &generic_table()), "pin");
    }

    // ---- bench psu ---------------------------------------------------------------

    #[test]
    fn a_bench_psu_accepts_both_forms_and_refuses_a_negative_limit() {
        parse_one(0.0, psu(5.0, 0.0)).expect("ideal");
        parse_one(0.0, psu(5.0, 2.0)).expect("limited");
        parse_one(0.0, psu(-12.0, 0.5)).expect("a negative setpoint");
        parse_one(0.0, psu(0.0, 0.5)).expect("a zero setpoint");
        assert_refused(0.0, psu(5.0, -0.1), "iLimit");
        assert_refused(0.0, psu(5.0, -f64::MIN_POSITIVE), "iLimit");
        assert_refused(0.0, psu(f64::NAN, 0.1), "not finite");
        assert_refused(0.0, psu(5.0, f64::INFINITY), "not finite");
    }

    #[test]
    fn a_bench_psu_carries_no_blob_and_two_pins() {
        assert_refused(0.0, record(BENCH_PSU, &[1.0, 0.0], &[5.0, 0.1], &[0.0]), "blob");
        assert_refused(0.0, record(BENCH_PSU, &[1.0], &[5.0, 0.1], &[]), "pin");
        assert_refused(0.0, record(BENCH_PSU, &[1.0, 0.0], &[5.0], &[]), "param");
    }

    // ---- clocks and pulses ---------------------------------------------------------

    #[test]
    fn a_clock_needs_a_period_the_compiler_could_have_emitted() {
        for kind in [CLOCK, CLOCK_GEN] {
            parse_one(1.0, clock_record(kind, 1e-6, 0.0)).expect("the compiler's floor");
            parse_one(1.0, clock_record(kind, 1e9, 0.0)).expect("a fast clock");
            assert_refused(1.0, clock_record(kind, 0.0, 0.0), "freq");
            assert_refused(1.0, clock_record(kind, 9e-7, 0.0), "freq");
            assert_refused(1.0, clock_record(kind, -1000.0, 0.0), "freq");
        }
        // Duty and levels are free: duty outside [0, 1] is a valid always-on
        // or always-off source (classic's clockVoltage compares only).
        parse_one(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, 7.0, 5.0, 0.0, -1.0], &[0.0])).expect("duty 7, negative delay");
        parse_one(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, -2.0, 0.0, 5.0, 0.0], &[0.0])).expect("duty -2, inverted levels");
        assert_refused(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, f64::NAN, 5.0, 0.0, 0.0], &[0.0]), "not finite");
    }

    #[test]
    fn a_pulse_refuses_negative_ramps_widths_and_periods() {
        for kind in [PULSE_SOURCE, PULSE_GEN] {
            for (index, field) in [(3, "pulse tr must"), (4, "pulse tf must"), (5, "pulse pw must"), (6, "pulse per must")] {
                let mut p = CATALOG_PULSE;
                p[index] = -1e-6;
                assert_refused(1.0, pulse_record(kind, p, 0.0), field);
            }
            let mut nan = CATALOG_PULSE;
            nan[1] = f64::NAN;
            assert_refused(1.0, pulse_record(kind, nan, 0.0), "not finite");
        }
    }

    #[test]
    fn a_pulse_refuses_a_truncated_cycle_and_accepts_every_other_period() {
        // per < tr + pw + tf cuts the cycle short (WF:52-56).
        for kind in [PULSE_SOURCE, PULSE_GEN] {
            assert_refused(1.0, pulse_record(kind, [0.0, 5.0, 0.0, 1e-6, 1e-6, 5e-4, 4e-4], 0.0), "truncated");
            assert_refused(1.0, pulse_record(kind, [0.0, 5.0, 0.0, 1e-6, 1e-6, 5e-4, 5.01e-4], 0.0), "truncated");
            // Exactly tr + pw + tf is a full cycle with no gap, and per 0 is a
            // one-shot whatever the widths.
            let exact = 1e-6 + 5e-4 + 1e-6;
            parse_one(1.0, pulse_record(kind, [0.0, 5.0, 0.0, 1e-6, 1e-6, 5e-4, exact], 0.0)).expect("no gap");
            parse_one(1.0, pulse_record(kind, [0.0, 5.0, 0.0, 1e-6, 1e-6, 5e-4, 0.0], 0.0)).expect("one-shot");
            parse_one(1.0, pulse_record(kind, [1.0, 1.0, -1e-3, 0.0, 0.0, 0.0, 1e-3], 0.0)).expect("a negative td, zero widths, v1 = v2");
        }
    }

    #[test]
    fn a_waveform_source_owns_one_digital_slot_that_must_exist() {
        for device in [clock_record(CLOCK, 1000.0, 3.0), pulse_record(PULSE_SOURCE, CATALOG_PULSE, 3.0)] {
            parse_one(4.0, device.clone()).expect("slot 3 of 4");
            assert_refused(3.0, device.clone(), "outside S");
            assert_refused(0.0, device, "outside S");
        }
        assert_refused(4.0, clock_record(CLOCK, 1000.0, 1.5), "outside S");
        assert_refused(4.0, clock_record(CLOCK, 1000.0, -1.0), "outside S");
        // Two sources cannot share a slot.
        let err = Program::parse(&program(4.0, &[clock_record(CLOCK, 1000.0, 2.0), pulse_record(PULSE_GEN, CATALOG_PULSE, 2.0)])).unwrap_err();
        assert_eq!(err.code, ERR_MALFORMED);
    }

    #[test]
    fn a_waveform_source_carries_exactly_its_params_blob_and_pins() {
        assert_refused(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, 0.5, 5.0, 0.0], &[0.0]), "param");
        assert_refused(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, 0.5, 5.0, 0.0, 0.0], &[]), "blob");
        assert_refused(1.0, record(CLOCK, &[1.0, 0.0], &[1000.0, 0.5, 5.0, 0.0, 0.0], &[0.0, 0.0]), "blob");
        assert_refused(1.0, record(PULSE_SOURCE, &[1.0, 0.0], &CATALOG_PULSE[..6], &[0.0]), "param");
        assert_refused(1.0, record(PULSE_SOURCE, &[1.0], &CATALOG_PULSE, &[0.0]), "pin");
        assert_refused(1.0, record(CLOCK_GEN, &[1.0, 0.0, 2.0], &[1000.0, 0.5, 5.0, 0.0, 0.0], &[0.0]), "pin");
    }

    // ---- section anchor -----------------------------------------------------------------

    #[test]
    fn a_section_anchor_is_one_pin_and_nothing_else() {
        parse_one(0.0, record(SECTION_ANCHOR, &[3.0], &[], &[])).expect("the well-formed record");
        assert_refused(0.0, record(SECTION_ANCHOR, &[], &[], &[]), "pin");
        assert_refused(0.0, record(SECTION_ANCHOR, &[1.0, 2.0], &[], &[]), "pin");
        assert_refused(0.0, record(SECTION_ANCHOR, &[1.0], &[0.0], &[]), "param");
        assert_refused(0.0, record(SECTION_ANCHOR, &[1.0], &[], &[0.0]), "blob");
    }
}

