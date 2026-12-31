//! Pin reads (core/README.md, "Kernel semantics: the digital core (W1c)",
//! point 4; spec §1.4, `_logicHigh`/`_logicHighH`/`_schmittLogicHigh`
//! sim-engine.ts:5060-5139). Owned by W1c worker C1.

use crate::digital::floating;
use crate::digital::power::IcPower;
use crate::digital::{IcPin, IcRecord};

/// One pin's logic level, in classic's precedence order (spec §1.4,
/// `_logicPinMap` sim-engine.ts:5141-5165 dispatching to `_schmittLogicHigh`/
/// `_logicHigh`):
///
/// 1. An `OPEN_HIGH` pin that is `OPEN` reads 1 — ahead of everything else,
///    including Schmitt: classic tests this case before it branches on
///    `useSchmitt`.
/// 2. Otherwise, on a Schmitt part (`power.schmitt.is_some()` — classic's
///    `useSchmitt` is a whole-part flag from the catalog, applied to *every*
///    pin, not just the ones with hysteresis specs of their own): an open
///    pin reads the floating model on its open key; a driven pin compares
///    against the scaled thresholds and holds `*schmitt_state` in the dead
///    band, writing it back only on a change (classic's `commit = true`).
/// 3. Otherwise: an open pin reads the floating model on its open key;
///    a driven pin compares against `power.vil`/`power.vih` and reads the
///    floating model on the *dead* key in between.
///
/// `v_pin` is the pin's raw (absolute) node voltage; it is read relative to
/// `power.v_gnd` internally, exactly as classic reads `V(pin) - power.gnd`.
pub fn read(ic: &IcRecord, power: &IcPower, pin: &IcPin, v_pin: f64, t: f64, schmitt_state: &mut bool) -> bool {
    if pin.open_high && pin.open {
        return true;
    }

    if let Some((vt_minus, vt_plus)) = power.schmitt {
        if pin.open {
            return floating::open_high(ic, pin, t);
        }
        let v = v_pin - power.v_gnd;
        let next = if v >= vt_plus {
            true
        } else if v <= vt_minus {
            false
        } else {
            *schmitt_state
        };
        if next != *schmitt_state {
            *schmitt_state = next;
        }
        return next;
    }

    if pin.open {
        return floating::open_high(ic, pin, t);
    }

    let v = v_pin - power.v_gnd;
    if v >= power.vih {
        true
    } else if v <= power.vil {
        false
    } else {
        floating::floating_high(pin.dead_hash, t, ic.ttl)
    }
}

/// Every logic pin of `ic`, in pin order, read exactly as [`read`] reads it
/// when `power` has no Schmitt pair, appended to `out`: the same three
/// branches per pin, with the Schmitt test, the thresholds and the ground
/// offset lifted out of the per-pin loop. `voltages` is indexed by each pin's
/// node, `t` the current time (the floating model's argument).
///
/// A Schmitt part (`power.schmitt.is_some()`) has per-pin hysteresis state and
/// goes through [`read`] pin by pin instead.
pub fn read_plain_into(ic: &IcRecord, power: &IcPower, voltages: &[f64], t: f64, out: &mut Vec<bool>) {
    debug_assert!(power.schmitt.is_none(), "a Schmitt part reads through `read`, which keeps its hysteresis state");
    let (v_gnd, vil, vih) = (power.v_gnd, power.vil, power.vih);
    out.extend(ic.logic.iter().map(|pin| {
        if pin.open {
            // `read`'s first branch, then its open branch.
            pin.open_high || floating::open_high(ic, pin, t)
        } else {
            let v = voltages[pin.node] - v_gnd;
            // Most levels are decided by one comparison each and are as
            // random as the data, so the verdict is the first comparison
            // itself; only the rare dead-band read takes a branch.
            let high = v >= vih;
            if high | (v <= vil) {
                high
            } else {
                floating::floating_high(pin.dead_hash, t, ic.ttl)
            }
        }
    }));
}

/// The absolute node voltages at which this pin's [`read`] can change —
/// crossing watches for the solver (spec §1.4: "A reader ... registers that
/// pin's live thresholds ... with the partition's crossing watch"). Empty
/// for an open pin, since an open pin's read never depends on its node
/// voltage at all (it is either forced by `OPEN_HIGH`, or purely the
/// floating model). Whether this pin is Schmitt-governed is `power.schmitt`
/// (a whole-part flag, see [`read`]) except on a counter, where only its clock
/// is ([`reads_through_schmitt`]).
pub fn watch_thresholds(ic: &IcRecord, power: &IcPower, pin: &IcPin) -> Vec<f64> {
    if pin.open {
        return Vec::new();
    }
    // RESETAREF3 item 1: an Uno's or Nano's RESET is watched at its own
    // thresholds (`reset_thresholds`), the levels `devices::ics` reads it at,
    // so an RC on RESET holds and releases the chip at the crossing instant.
    if is_board_reset(ic, pin) {
        let (vil, vih) = reset_thresholds(power.vs);
        return vec![power.v_gnd + vil, power.v_gnd + vih];
    }
    // PICO2C-I (R-E): a Pico's RUN at its own levels (`run_thresholds`), so
    // a circuit holds and releases the chip at the crossing instant.
    if is_pico_run(ic, pin) {
        let (vil, vih) = run_thresholds(power.vs);
        return vec![power.v_gnd + vil, power.v_gnd + vih];
    }
    match power.schmitt {
        Some((vt_minus, vt_plus)) if reads_through_schmitt(ic, pin) => vec![power.v_gnd + vt_minus, power.v_gnd + vt_plus],
        _ => vec![power.v_gnd + power.vil, power.v_gnd + power.vih],
    }
}

/// RESETAREF3: whether `pin` is the RESET of an Uno or Nano record that
/// carries the chip pins (`kinds::BOARD_CHIP_PINS`: AREF, then RESET).
fn is_board_reset(ic: &IcRecord, pin: &IcPin) -> bool {
    matches!(ic.kind, crate::kinds::ARDUINO_UNO | crate::kinds::ARDUINO_NANO) && {
        let io = crate::kinds::board_io_pins(ic.kind);
        ic.logic.len() == io + crate::kinds::BOARD_CHIP_PINS && ic.logic[io + 1] == *pin
    }
}

/// PICO2C-I: whether `pin` is the RUN of a Pico record that carries it
/// (`kinds::PICO_RUN`).
fn is_pico_run(ic: &IcRecord, pin: &IcPin) -> bool {
    ic.kind == crate::kinds::RASPBERRY_PI_PICO && ic.logic.len() == crate::kinds::PICO_RUN + 1 && ic.logic[crate::kinds::PICO_RUN] == *pin
}

/// PICO2C-I (R-E): RUN is a "Digital In (FT)" pin (RP2040 datasheet, build
/// of 17 December 2026, Table 640 p.590), so it reads at the FT pads'
/// input levels, Table 646 "Digital IO characteristics - Standard and FT"
/// p.591: VIL at most 0.35 x IOVDD / 0.7 V / 0.8 V and VIH at least 0.65 x
/// IOVDD / 1.7 V / 2 V at IOVDD 1.8 / 2.5 / 3.3 V. The datasheet gives no
/// typical threshold, so a high RUN reads low (reset) only below VIL and a
/// low one high (run) only above VIH: the levels it guarantees. Columns:
/// IOVDD, VIL, VIH.
const RUN_THRESHOLDS: [(f64, f64, f64); 3] = [(1.8, 0.35 * 1.8, 0.65 * 1.8), (2.5, 0.7, 1.7), (3.3, 0.8, 2.0)];

/// PICO2C-I: RUN's (VIL, VIH) above the board's GND at IOVDD `vs` (the
/// Pico's 3V3 rail), linear between Table 646's columns and in proportion
/// to `vs` past either end.
pub(crate) fn run_thresholds(vs: f64) -> (f64, f64) {
    let t = &RUN_THRESHOLDS;
    let (first, last) = (t[0], t[t.len() - 1]);
    if vs <= first.0 {
        return (first.1 * vs / first.0, first.2 * vs / first.0);
    }
    if vs >= last.0 {
        return (last.1 * vs / last.0, last.2 * vs / last.0);
    }
    let k = t.iter().position(|r| r.0 >= vs).unwrap_or(t.len() - 1).max(1);
    let (a, b) = (t[k - 1], t[k]);
    let f = (vs - a.0) / (b.0 - a.0);
    (a.1 + f * (b.1 - a.1), a.2 + f * (b.2 - a.2))
}

/// RESETAREF3 item 3: the RESET input's typical thresholds against VCC,
/// 25 C, read off Atmel-42735B Figure 34-28 (VIH, "Reset Input Threshold
/// Voltage vs. VCC", read as '1') and Figure 34-29 (VIL, read as '0'), both
/// p.418, at the grid's VCC columns: +-0.02 V at 4.0-5.5 V (the four
/// temperature curves overlap there), +-0.03 V below (the 25 C curve picked
/// as the one whose VIH - VIL matches Figure 34-30's 25 C hysteresis).
/// Columns: VCC, VIL, VIH.
const RESET_THRESHOLDS: [(f64, f64, f64); 9] = [
    (1.8, 0.77, 1.18),
    (2.0, 0.86, 1.23),
    (2.5, 1.07, 1.35),
    (3.0, 1.28, 1.45),
    (3.5, 1.49, 1.57),
    (4.0, 1.70, 1.79),
    (4.5, 1.91, 1.99),
    (5.0, 2.12, 2.20),
    (5.5, 2.33, 2.41),
];

/// RESETAREF3 item 3: RESET's (VIL, VIH) above the board's GND at supply
/// `vs`, linear between Figure 34-28/29's columns and in proportion to `vs`
/// past either end (the figures stop at 1.8 and 5.5 V).
pub(crate) fn reset_thresholds(vs: f64) -> (f64, f64) {
    let t = &RESET_THRESHOLDS;
    let (first, last) = (t[0], t[t.len() - 1]);
    if vs <= first.0 {
        return (first.1 * vs / first.0, first.2 * vs / first.0);
    }
    if vs >= last.0 {
        return (last.1 * vs / last.0, last.2 * vs / last.0);
    }
    let k = t.iter().position(|r| r.0 >= vs).unwrap_or(t.len() - 1).max(1);
    let (a, b) = (t[k - 1], t[k]);
    let f = (vs - a.0) / (b.0 - a.0);
    (a.1 + f * (b.1 - a.1), a.2 + f * (b.2 - a.2))
}

/// Whether `pin` reads through the Schmitt thresholds of a part that has them:
/// every pin of a Schmitt part, except that a counter's `schmitt` params apply
/// to its clock alone (the cd4060's `clk_in`, the cd4017's `clk`:
/// `counters::schmitt_pin`; `devices::ics` reads the rest plainly), so a watch at
/// the Schmitt pair on its `reset` would fire inside that pin's dead band and
/// never at the level it reads HIGH at. Pins are told apart by value: each
/// pin's open and dead hashes carry its own id.
pub(crate) fn reads_through_schmitt(ic: &IcRecord, pin: &IcPin) -> bool {
    super::counters::schmitt_pin(ic.kind).is_none_or(|at| ic.logic.get(at) == Some(pin))
}

/// `minV*0.9`/`maxV*1.1` on the raw supply difference — the powered window
/// `power::ic_power` gates on (spec §1.3). Split out here, over the IC
/// record alone, so a partition can register the crossing watch on its
/// `vcc`/`gnd` nodes without first computing a full [`IcPower`].
///
/// An MCU board's verdict is strictly above VBOT-, 2.675 V, with no upper bound (P3-a):
/// its record's `vcc_min` is [`super::power::BOARD_VCC_MIN`], so its floor
/// is [`super::power::BOARD_POWER_FLOOR`] (`v >= floor` is exactly
/// `v > VBOT-`), and its `vcc_max` is infinite, so its ceiling is too. Kept
/// as one multiply, no branch: a logic IC's window compiles as it did
/// before boards (W4AVR-14). An infinite ceiling decides every nearer-edge
/// and crossing test the way "no ceiling" would; each site that registers
/// an edge in a list skips it.
pub fn power_window(ic: &IcRecord) -> (f64, f64) {
    (ic.vcc_min * 0.9, ic.vcc_max * 1.1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinds;

    fn ic_with(ttl: bool, schmitt_unscaled: Option<(f64, f64)>) -> IcRecord {
        IcRecord {
            kind: 50,
            vcc: pin(1, false, false),
            gnd: pin(0, false, false),
            logic: Vec::new(),
            vcc_min: 4.75,
            vcc_max: 5.25,
            ttl,
            cmos_ratio: false,
            plain: true,
            vil: Some(0.8),
            vih: Some(2.0),
            schmitt: schmitt_unscaled,
            nominal: 5.0,
            io_max: Some(0.008),
            delay: 20e-9,
            slot_base: 0,
            delays: Vec::new(),
            extra: Vec::new(),
            ctl: false,
            sense: None,
        }
    }

    fn pin(node: usize, open: bool, open_high: bool) -> IcPin {
        IcPin { node, open, open_high, open_hash: 0, dead_hash: 0, floating_input: false, open_collector: false }
    }

    fn power_plain(v_gnd: f64, vs: f64) -> IcPower {
        IcPower { powered: true, v_gnd, vs, r_out: 156.25, vil: 0.8, vih: 2.0, schmitt: None, weight: 1.0 }
    }

    fn power_schmitt(v_gnd: f64, vs: f64, vt_minus: f64, vt_plus: f64) -> IcPower {
        IcPower { powered: true, v_gnd, vs, r_out: 62.5, vil: 0.8, vih: 2.0, schmitt: Some((vt_minus, vt_plus)), weight: 1.0 }
    }

    #[test]
    fn open_high_pin_that_is_open_reads_high_even_on_a_schmitt_part() {
        let ic = ic_with(true, Some((2.7, 1.6)));
        let power = power_schmitt(0.0, 5.0, 1.6, 2.7);
        let p = pin(1, true, true);
        let mut state = false;
        assert!(read(&ic, &power, &p, 0.0, 0.0, &mut state));
        assert!(!state, "open-high never touches schmitt state");
    }

    #[test]
    fn a_ttl_open_pin_reads_high_in_every_bucket_and_a_cmos_one_floats() {
        // Bipolar TTL sources current out of an open input, which reads HIGH;
        // a CMOS open input floats (the 50/50 seeded model). Same key, both reads.
        let prefix = "u1:1b:".bytes().fold(0x811c_9dc5u32, |h, b| (h ^ b as u32).wrapping_mul(0x0100_0193));
        let power = power_plain(0.0, 5.0);
        let mut p = pin(1, true, false);
        p.open_hash = prefix;
        let mut state = false;
        let mut cmos_lows = 0;
        for i in 0..100 {
            let t = i as f64 * 0.01;
            let ttl = ic_with(true, None);
            assert!(read(&ttl, &power, &p, 0.0, t, &mut state), "TTL open reads HIGH at t={t}");
            let mut ttl_one = ttl.clone();
            ttl_one.logic = vec![p.clone()];
            let mut out = Vec::new();
            read_plain_into(&ttl_one, &power, &[0.0, 0.0], t, &mut out);
            assert_eq!(out, vec![true], "read_plain_into agrees at t={t}");
            if !read(&ic_with(false, None), &power, &p, 0.0, t, &mut state) {
                cmos_lows += 1;
            }
        }
        assert!(cmos_lows > 0, "a CMOS open pin is not pinned HIGH");
    }

    #[test]
    fn plain_thresholds_high_low_and_dead_band() {
        let ic = ic_with(true, None);
        let power = power_plain(0.0, 5.0); // vil=0.8, vih=2.0
        let mut state = false;

        assert!(read(&ic, &power, &pin(1, false, false), 2.0, 0.0, &mut state), "v == vih is HIGH");
        assert!(!read(&ic, &power, &pin(1, false, false), 0.8, 0.0, &mut state), "v == vil is LOW");
    }

    #[test]
    fn dead_band_uses_the_dead_key_not_the_open_key() {
        // Golden vector "u1:1b:undefined:0": n=0.68912 -> CMOS LOW, TTL HIGH.
        let dead_key_prefix = {
            // Build the ":undefined:" prefix state the same way the compiler
            // does, so this test exercises the real dead_hash field, not a
            // hand-picked number.
            "u1:1b:undefined:".bytes().fold(0x811c_9dc5u32, |h, b| (h ^ b as u32).wrapping_mul(0x0100_0193))
        };
        let mut ic = ic_with(false, None); // CMOS: dead-band verdict is LOW
        ic.vil = Some(0.8);
        ic.vih = Some(2.0);
        let power = power_plain(0.0, 5.0);
        let mut p = pin(1, false, false);
        p.dead_hash = dead_key_prefix;
        p.open_hash = 0xdead_beef; // must not be consulted for a driven pin
        let mut state = false;

        assert!(!read(&ic, &power, &p, 1.4, 0.0, &mut state), "v=1.4 is in [vil, vih]: CMOS reads LOW");
    }

    #[test]
    fn open_pin_uses_the_open_key_not_the_dead_key() {
        let open_key_prefix = {
            "u1:1b:".bytes().fold(0x811c_9dc5u32, |h, b| (h ^ b as u32).wrapping_mul(0x0100_0193))
        };
        let ic = ic_with(true, None); // TTL: open-key vector 0 is HIGH
        let power = power_plain(0.0, 5.0);
        let mut p = pin(1, true, false);
        p.open_hash = open_key_prefix;
        p.dead_hash = 0xdead_beef; // must not be consulted for an open pin
        let mut state = false;

        assert!(read(&ic, &power, &p, 0.0, 0.0, &mut state));
    }

    #[test]
    fn schmitt_holds_state_in_the_band_and_writes_only_on_change() {
        let ic = ic_with(true, Some((2.7, 1.6)));
        let power = power_schmitt(0.0, 5.0, 1.6, 2.7); // already scaled: 1.6/2.7
        let mut state = false; // starts LOW

        // In the dead band (1.6 < v < 2.7): holds the previous state.
        assert!(!read(&ic, &power, &pin(1, false, false), 2.0, 0.0, &mut state));
        assert!(!state);

        // Cross above vtPlus: commits HIGH.
        assert!(read(&ic, &power, &pin(1, false, false), 3.0, 0.0, &mut state));
        assert!(state);

        // Back in the dead band: holds the now-HIGH state (hysteresis).
        assert!(read(&ic, &power, &pin(1, false, false), 2.0, 0.0, &mut state));
        assert!(state);

        // Cross below vtMinus: commits LOW.
        assert!(!read(&ic, &power, &pin(1, false, false), 1.0, 0.0, &mut state));
        assert!(!state);
    }

    #[test]
    fn schmitt_open_pin_reads_the_open_key_and_never_touches_state() {
        let open_key_prefix = {
            "u1:1b:".bytes().fold(0x811c_9dc5u32, |h, b| (h ^ b as u32).wrapping_mul(0x0100_0193))
        };
        let ic = ic_with(true, Some((2.7, 1.6))); // TTL: open-key vector 0 is HIGH
        let power = power_schmitt(0.0, 5.0, 1.6, 2.7);
        let mut p = pin(1, true, false);
        p.open_hash = open_key_prefix;
        let mut state = false;

        assert!(read(&ic, &power, &p, 0.0, 0.0, &mut state));
        assert!(!state, "the open branch never reads or writes schmitt_state");
    }

    #[test]
    fn watch_thresholds_empty_for_open_pin() {
        let ic = ic_with(true, None);
        let power = power_plain(0.0, 5.0);
        assert!(watch_thresholds(&ic, &power, &pin(1, true, false)).is_empty());
    }

    #[test]
    fn watch_thresholds_plain() {
        let ic = ic_with(true, None);
        let power = power_plain(1.5, 5.0); // vil=0.8, vih=2.0, gnd offset 1.5
        let watches = watch_thresholds(&ic, &power, &pin(1, false, false));
        assert_eq!(watches, vec![1.5 + 0.8, 1.5 + 2.0]);
    }

    #[test]
    fn watch_thresholds_schmitt() {
        let ic = ic_with(true, Some((2.7, 1.6)));
        let power = power_schmitt(1.5, 5.0, 1.6, 2.7);
        let watches = watch_thresholds(&ic, &power, &pin(1, false, false));
        assert_eq!(watches, vec![1.5 + 1.6, 1.5 + 2.7]);
    }

    #[test]
    fn a_cd4060_watches_only_clk_in_at_the_schmitt_pair_and_reset_at_the_plain_thresholds() {
        // The cd4060's `schmitt` params apply to `clk_in` alone (W1h H2b); `reset` reads
        // plainly, so a watch at the Schmitt pair would fire inside its dead band and
        // never at the 0.7 * Vs it has to be HIGH at.
        let mut ic = ic_with(false, Some((2.75, 2.25)));
        ic.kind = kinds::IC_CD4060;
        ic.cmos_ratio = true;
        ic.vil = None;
        ic.vih = None;
        ic.logic = vec![pin(2, false, false), pin(3, false, false)];
        ic.logic[1].open_hash = 7;
        let power = IcPower { powered: true, v_gnd: 0.5, vs: 5.0, r_out: 62.5, vil: 1.5, vih: 3.5, schmitt: Some((2.25, 2.75)), weight: 1.0 };
        assert_eq!(watch_thresholds(&ic, &power, &ic.logic[0]), vec![0.5 + 2.25, 0.5 + 2.75], "clk_in");
        assert_eq!(watch_thresholds(&ic, &power, &ic.logic[1]), vec![0.5 + 1.5, 0.5 + 3.5], "reset");
        // The cd4017's `clk` is its first logic pin too: the same split (CD4017C).
        ic.kind = kinds::IC_CD4017;
        assert_eq!(watch_thresholds(&ic, &power, &ic.logic[0]), vec![0.5 + 2.25, 0.5 + 2.75], "clk");
        assert_eq!(watch_thresholds(&ic, &power, &ic.logic[1]), vec![0.5 + 1.5, 0.5 + 3.5], "clkinh");
        // Any other Schmitt part keeps the pair on every pin.
        ic.kind = kinds::IC_74HC14;
        assert_eq!(watch_thresholds(&ic, &power, &ic.logic[1]), vec![0.5 + 2.25, 0.5 + 2.75]);
    }

    #[test]
    fn power_window_edges() {
        // LS: 4.75/5.25 -> 4.275/5.775.
        let mut ls = ic_with(true, None);
        ls.vcc_min = 4.75;
        ls.vcc_max = 5.25;
        let (lo, hi) = power_window(&ls);
        assert!((lo - 4.275).abs() < 1e-12);
        assert!((hi - 5.775).abs() < 1e-12);

        // HC: 2.0/6.0 -> 1.8/6.6.
        let mut hc = ic_with(true, None);
        hc.vcc_min = 2.0;
        hc.vcc_max = 6.0;
        let (lo, hi) = power_window(&hc);
        assert!((lo - 1.8).abs() < 1e-12);
        assert!((hi - 6.6).abs() < 1e-12);

        // CMOS-4000: 3.0/15.0 -> 2.7/16.5.
        let mut cmos = ic_with(true, None);
        cmos.vcc_min = 3.0;
        cmos.vcc_max = 15.0;
        let (lo, hi) = power_window(&cmos);
        assert!((lo - 2.7).abs() < 1e-12);
        assert!((hi - 16.5).abs() < 1e-12);
    }
    #[test]
    fn read_plain_into_reads_every_pin_exactly_as_read_does() {
        // Every combination of open / open-high / TTL-vs-CMOS pin, and
        // voltages on both sides of both thresholds, at the thresholds
        // themselves, and inside the dead band (where the floating model,
        // keyed by each pin's own hash, decides). A tiny deterministic
        // generator picks hashes and times.
        let mut seed = 0x2545_f491u32;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        let voltages_pool = [-0.3, 0.0, 0.79, 0.8, 0.81, 1.4, 1.99, 2.0, 2.01, 3.3, 5.0, 5.4];
        let mut dead_band_pins = 0;
        for ttl in [false, true] {
            for (v_gnd, vil, vih) in [(0.0, 0.8, 2.0), (0.4, 0.8, 2.0), (0.0, 1.5, 3.5)] {
                let mut ic = ic_with(ttl, None);
                let mut voltages = Vec::new();
                for i in 0..48u32 {
                    let flags = next() % 4;
                    let mut p = pin(voltages.len(), flags & 1 != 0, flags & 2 != 0);
                    p.open_hash = next();
                    p.dead_hash = next();
                    ic.logic.push(p);
                    voltages.push(voltages_pool[(next() as usize + i as usize) % voltages_pool.len()]);
                }
                let power = IcPower { powered: true, v_gnd, vs: 5.0, r_out: 50.0, vil, vih, schmitt: None, weight: 1.0 };
                for t in [0.0, 1.0e-3, 0.137, 12.5] {
                    let mut got = Vec::new();
                    read_plain_into(&ic, &power, &voltages, t, &mut got);
                    let expected: Vec<bool> = ic.logic.iter().map(|p| read(&ic, &power, p, voltages[p.node], t, &mut false)).collect();
                    assert_eq!(got, expected, "ttl {ttl}, ground {v_gnd}, t {t}");
                    dead_band_pins += ic.logic.iter().filter(|p| !p.open && (voltages[p.node] - v_gnd) > vil && (voltages[p.node] - v_gnd) < vih).count();
                }
            }
        }
        assert!(dead_band_pins > 100, "the dead band was exercised: {dead_band_pins} pin reads");
    }
}
