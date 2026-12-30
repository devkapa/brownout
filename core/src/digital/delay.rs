//! Maps one [`combinational::evaluate`] result onto the driver-level requests
//! the event kernel applies (core/README.md, "Kernel semantics: the digital
//! core (W1c)", point 7, and "...: datasheet delays and enables (W1d)",
//! points 1-6; `core/spec/w1-classic-semantics.md` §2.4, §3.7-3.8). Owned by
//! W1c worker C2; retrofitted for W1d datasheet delays by worker R8.
//!
//! `evaluate`'s `None`/`Some` result and `driver_requests`' own `reads`/
//! `last_reads` cause detection are the only combinational-family pieces
//! that changed for W1d: the FSM itself (`drivers::fsm`), `DelaySet` and the
//! `Level`/`Hiz` vocabulary were already in place (K1's kernel-infrastructure
//! wave).

use crate::drivers::{DelaySet, Driver};
use crate::events::{DriverId, Mode};
use crate::kernel::DriverRequest;
use crate::kinds;

use super::IcRecord;

/// The [`DelaySet`] every output-capable pin of `ic` uses this evaluation,
/// from `ic`'s own delay tail (contract, "datasheet delays and enables
/// (W1d)", point 3's table) and, for the 157, which pin (`output_index`,
/// `output_capable(ic.kind)`'s index — 0..4, one per mux group) is being
/// requested.
///
/// - The nine kinds with no tail (`ic.delays` empty) get [`DelaySet::uniform`]
///   `(ic.delay)`: unchanged W1c timing, identical for every pin.
/// - **74ls245**: `lh`/`hl` are always param 12 (data); `zh`/`zl` are the
///   `oeEnable` pair and `hz`/`lz` the `oeDisable` pair, whichever cause (an
///   `/oe` edge or a `dir` flip) produced the HIZ transition — the kind has
///   only one enable pair and one disable pair, so there is nothing to pick
///   between. `zh`/`zl`/`hz`/`lz` never apply to `lh`/`hl` requests and vice
///   versa: `fsm::pick` only reads the pair for the transition actually
///   requested (contract point 2).
/// - **74ls157**: the strobe `/oe` is not an enable/disable pin (Q-O64: the
///   part is always driven, never HIZ), so its one tail pair (`strobe`)
///   times `lh`/`hl` instead. `lastReads` identifies the cause per the
///   contract's cause rule (point 3): `strobe` when this group's `/oe` read
///   differs from `last_reads`, else param 12; when a `sel` or this group's
///   own `a`/`b` read ALSO changed, the larger figure per direction wins
///   (point 3: "a datasheet's output-valid time is the latest of its
///   constraints"). No `last_reads` (the first powered evaluation) is no
///   identified cause, so param 12 — not `strobe`, `ic.delays[0]`'s literal
///   position notwithstanding: the contract's per-kind table lists param 12
///   as this kind's baseline cause and `strobe` as the exception.
fn delay_set(ic: &IcRecord, reads: &[bool], last_reads: Option<&[bool]>, output_index: usize) -> DelaySet {
    match ic.kind {
        kinds::IC_74LS245 => {
            let (zh, zl) = ic.delays[0]; // oeEnable
            let (hz, lz) = ic.delays[1]; // oeDisable
            DelaySet { lh: ic.delay, hl: ic.delay, zh, zl, hz, lz }
        }
        kinds::IC_74LS157 => {
            // R167: each identified cause times the move with its own datasheet path (strobe pair 0, select pair 1,
            // A/B data param 12) and the latest of them wins per direction; no identified cause (the first powered
            // evaluation, or a move with no read change) is the data path.
            let (strobe_h, strobe_l) = ic.delays[0]; // strobe: dH release, dL force
            let (sel_h, sel_l) = ic.delays.get(1).copied().unwrap_or((ic.delay, ic.delay));
            let changed = |i: usize| last_reads.is_some_and(|lr| lr[i] != reads[i]);
            let group = output_index; // 1y..4y -> groups 0..3, README's icPinMap order
            let mut lh: Option<f64> = None;
            let mut hl: Option<f64> = None;
            let mut cause = |h: f64, l: f64| {
                lh = Some(lh.map_or(h, |v: f64| v.max(h)));
                hl = Some(hl.map_or(l, |v: f64| v.max(l)));
            };
            if changed(1) {
                cause(strobe_h, strobe_l);
            }
            if changed(0) {
                cause(sel_h, sel_l);
            }
            if changed(2 + group * 3) || changed(3 + group * 3) {
                cause(ic.delay, ic.delay);
            }
            let (lh, hl) = (lh.unwrap_or(ic.delay), hl.unwrap_or(ic.delay));
            // The 157 never goes HIZ (Q-O64): these fields are unread by
            // `fsm::pick` for this kind, kept at the neutral param-12 figure
            // rather than left meaningless.
            DelaySet { lh, hl, zh: ic.delay, zl: ic.delay, hz: ic.delay, lz: ic.delay }
        }
        kinds::IC_74LS153 => {
            // Same rule as the 157 with a section's own strobe (pin 2 + section): each changed cause times the move
            // with its own path (strobe pair 0, this section's data pair 1, select `a`/`b` pair 2, R167 phase 2) and
            // the latest per direction wins; no identified cause is the data path. A record without the data/select
            // pairs (a pre-DLY2 test record) times them with param 12.
            let (strobe_h, strobe_l) = ic.delays[0];
            let (data_h, data_l) = ic.delays.get(1).copied().unwrap_or((ic.delay, ic.delay));
            let (sel_h, sel_l) = ic.delays.get(2).copied().unwrap_or((ic.delay, ic.delay));
            let changed = |i: usize| last_reads.is_some_and(|lr| lr[i] != reads[i]);
            let base = if output_index == 0 { 4 } else { 9 };
            let mut lh: Option<f64> = None;
            let mut hl: Option<f64> = None;
            let mut cause = |h: f64, l: f64| {
                lh = Some(lh.map_or(h, |v: f64| v.max(h)));
                hl = Some(hl.map_or(l, |v: f64| v.max(l)));
            };
            if changed(2 + output_index) {
                cause(strobe_h, strobe_l);
            }
            if changed(0) || changed(1) {
                cause(sel_h, sel_l);
            }
            if (base..base + 4).any(changed) {
                cause(data_h, data_l);
            }
            let (lh, hl) = (lh.unwrap_or(data_h), hl.unwrap_or(data_l));
            DelaySet { lh, hl, zh: ic.delay, zl: ic.delay, hz: ic.delay, lz: ic.delay }
        }
        kinds::IC_74LS00 | kinds::IC_74LS04 | kinds::IC_74LS08 | kinds::IC_74LS283 | kinds::IC_74HC283 => {
            // R167 phase 2: the datasheet's tPLH/tPHL (pair 0; the 283's C4 output, index 4, its carry pair 1). A
            // record without the tail (a pre-DLY2 test record) keeps param 12 both ways.
            // HC: the 74HC283 reads its sum/carry pairs the same way.
            let pair = if matches!(ic.kind, kinds::IC_74LS283 | kinds::IC_74HC283) && output_index == 4 { 1 } else { 0 };
            let (lh, hl) = ic.delays.get(pair).copied().unwrap_or((ic.delay, ic.delay));
            DelaySet { lh, hl, zh: ic.delay, zl: ic.delay, hz: ic.delay, lz: ic.delay }
        }
        kinds::IC_74LS86 => {
            // R167 phase 2: the 86's datasheet times an input edge by the OTHER input's level (pair 0 other LOW,
            // pair 1 other HIGH). Gate g reads pins 3g, 3g + 1. Both inputs changed: the larger figure per
            // direction; no identified cause (first evaluation): the other-LOW row.
            let low = ic.delays.first().copied().unwrap_or((ic.delay, ic.delay));
            let high = ic.delays.get(1).copied().unwrap_or(low);
            let (a, b) = (3 * output_index, 3 * output_index + 1);
            let changed = |i: usize| last_reads.is_some_and(|lr| lr[i] != reads[i]);
            let row = |other: usize| if reads[other] { high } else { low };
            let (lh, hl) = match (changed(a), changed(b)) {
                (true, true) => {
                    let (x, y) = (row(b), row(a));
                    (x.0.max(y.0), x.1.max(y.1))
                }
                (true, false) => row(b),
                (false, true) => row(a),
                (false, false) => low,
            };
            DelaySet { lh, hl, zh: ic.delay, zl: ic.delay, hz: ic.delay, lz: ic.delay }
        }
        _ => DelaySet::uniform(ic.delay),
    }
}

/// Turns `result` (an [`combinational::evaluate`] return, one entry per
/// `output_capable(ic.kind)` pin, `drivers[i]` its driver) into the requests
/// `Kernel`'s delta cycle applies: every entry reaches its level — `Some`
/// HIGH/LOW, or `None` as [`Mode::Hiz`] (contract, "datasheet delays and
/// enables (W1d)", point 4: "tri-state is a HIZ request, never a reset" —
/// only the 74ls245 ever produces `None` now that the 157's strobe drives
/// every `Y`, Q-O64) — through the inertial FSM at the [`delay_set`] this
/// pin's cause picks out. `reads` is this evaluation's logic-pin reads (the
/// same slice `combinational::evaluate` was called with) and `last_reads`
/// this IC's reads at its previous powered evaluation (`None` before the
/// first), both needed only for the 157's cause rule.
///
/// Open-collector release is stamped by the SOLVER, not requested here: a
/// released 74LS47 segment is `Some(true)` in `result` (the evaluator already
/// inverted sinking to electrical HIGH — `combinational.rs`'s own doc), so it
/// takes the ordinary `Level { level: Mode::High, .. }` branch below exactly
/// like a push-pull HIGH. The solver's output-stage stamp is what turns a
/// committed HIGH on an `OPEN_COLLECTOR` pin into "stamp nothing" instead of
/// "stamp `1/R_out` to `vcc`" (contract point 8) — this function has no
/// `open_collector` branch on purpose.
pub fn driver_requests(
    ic: &IcRecord,
    drivers: &[DriverId],
    result: &[Option<bool>],
    reads: &[bool],
    last_reads: Option<&[bool]>,
) -> Vec<DriverRequest> {
    let mut requests = Vec::with_capacity(drivers.len());
    driver_requests_into(ic, drivers, result, reads, last_reads, None, &mut requests);
    requests
}

/// [`driver_requests`], appending to `out` (the evaluator's reusable buffer)
/// instead of returning a fresh `Vec`. With `live` (the kernel's driver
/// table) a request the driver would ignore (`Driver::request_is_noop`) is
/// left out rather than built, which is most of them; `None` keeps every one.
pub fn driver_requests_into(
    ic: &IcRecord,
    drivers: &[DriverId],
    result: &[Option<bool>],
    reads: &[bool],
    last_reads: Option<&[bool]>,
    live: Option<&[Driver]>,
    out: &mut Vec<DriverRequest>,
) {
    debug_assert_eq!(drivers.len(), result.len(), "one driver per output-capable pin, in the same order");
    for (i, (&driver, level)) in drivers.iter().zip(result.iter()).enumerate() {
        let mode = match level {
            Some(true) => Mode::High,
            Some(false) => Mode::Low,
            None => Mode::Hiz,
        };
        if live.is_some_and(|live| live[driver.0 as usize].request_is_noop(mode)) {
            continue;
        }
        out.push(DriverRequest::Level { driver, level: mode, delays: delay_set(ic, reads, last_reads, i) });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::IcPin;

    /// A minimal `IcRecord` naming only what `driver_requests`/`delay_set`
    /// read (`kind`, `delay`, `delays`) — every other field belongs to
    /// `power.rs`/`levels.rs`'s read/power path, not this mapping, so it is
    /// zeroed/defaulted.
    fn ic_with(kind: u32, delay: f64, delays: Vec<(f64, f64)>) -> IcRecord {
        let no_pin = IcPin {
            node: 0,
            open: false,
            open_high: false,
            open_hash: 0,
            dead_hash: 0,
            floating_input: false,
            open_collector: false,
        };
        IcRecord {
            kind,
            vcc: no_pin,
            gnd: no_pin,
            logic: Vec::new(),
            vcc_min: 0.0,
            vcc_max: 0.0,
            ttl: false,
            cmos_ratio: false,
            plain: true,
            vil: None,
            vih: None,
            schmitt: None,
            nominal: 0.0,
            io_max: None,
            delay,
            slot_base: 0,
            delays,
            extra: Vec::new(),
            ctl: false,
            sense: None,
        }
    }

    /// A tailless kind (any of the nine W1c kinds without a delay tail):
    /// `driver_requests` never reads `reads`/`last_reads` for these, so the
    /// non-157/245 tests below pass empty/`None` for both.
    fn ic_with_delay(delay: f64) -> IcRecord {
        ic_with(crate::kinds::IC_74LS00, delay, Vec::new())
    }

    #[test]
    fn a_high_result_requests_level_high_at_the_ics_delay() {
        let ic = ic_with_delay(20e-9);
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[Some(true)], &[], None);
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::High, delays: DelaySet::uniform(20e-9) }]);
    }

    #[test]
    fn a_low_result_requests_level_low_at_the_ics_delay() {
        let ic = ic_with_delay(35e-9);
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[Some(false)], &[], None);
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::Low, delays: DelaySet::uniform(35e-9) }]);
    }

    #[test]
    fn an_absent_result_requests_hiz_instead_of_resetting_the_driver() {
        // W1d point 4: "tri-state is a HIZ request, never a reset" -- no IC
        // requests DriverRequest::Reset any more.
        let ic = ic_with_delay(20e-9);
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[None], &[], None);
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::Hiz, delays: DelaySet::uniform(20e-9) }]);
    }

    #[test]
    fn an_open_collector_high_still_requests_level_high_release_is_the_solvers_job() {
        // The doc comment's claim, exercised directly: driver_requests has no
        // open_collector branch, so a released 74LS47 segment (Some(true))
        // takes the exact same path as an ordinary push-pull HIGH. Whether
        // that commit then stamps 1/R_out or nothing is the solver's read of
        // the pin's own `open_collector` flag at STAMP time, not something
        // this function ever inspects.
        let ic = ic_with_delay(35e-9);
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[Some(true)], &[], None);
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::High, delays: DelaySet::uniform(35e-9) }]);
    }

    #[test]
    fn maps_several_pins_in_order_matching_drivers_to_results_positionally() {
        let ic = ic_with_delay(0.0);
        let drivers = [DriverId(0), DriverId(1), DriverId(2), DriverId(3)];
        let result = [Some(true), None, Some(false), Some(true)];
        let reqs = driver_requests(&ic, &drivers, &result, &[], None);
        assert_eq!(
            reqs,
            vec![
                DriverRequest::Level { driver: DriverId(0), level: Mode::High, delays: DelaySet::uniform(0.0) },
                DriverRequest::Level { driver: DriverId(1), level: Mode::Hiz, delays: DelaySet::uniform(0.0) },
                DriverRequest::Level { driver: DriverId(2), level: Mode::Low, delays: DelaySet::uniform(0.0) },
                DriverRequest::Level { driver: DriverId(3), level: Mode::High, delays: DelaySet::uniform(0.0) },
            ]
        );
    }

    // ---- 74ls245: lh/hl always param 12, zh/zl/hz/lz always the oe pairs --

    fn ic_245() -> IcRecord {
        // param 12 = 20 ns; oeEnable (zh, zl) = 25/27 ns; oeDisable (hz, lz) = 15/15 ns
        // (core/README.md's "IC delay tail" typical figures).
        ic_with(crate::kinds::IC_74LS245, 20e-9, vec![(25e-9, 27e-9), (15e-9, 15e-9)])
    }

    #[test]
    fn a_245_level_request_carries_param_12_for_lh_hl_and_the_oe_pairs_for_enable_disable() {
        let ic = ic_245();
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[Some(true)], &[], None);
        let expected = DelaySet { lh: 20e-9, hl: 20e-9, zh: 25e-9, zl: 27e-9, hz: 15e-9, lz: 15e-9 };
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::High, delays: expected }]);
    }

    #[test]
    fn a_245_hiz_request_carries_the_same_delay_set_as_a_level_request() {
        // driver_requests never picks which of zh/zl/hz/lz applies -- that is
        // fsm::pick's job, downstream, once it knows the committed level. It
        // only has to hand over the full set, unchanged by which pin/side is
        // undriven this evaluation.
        let ic = ic_245();
        let d0 = DriverId(0);
        let reqs = driver_requests(&ic, &[d0], &[None], &[], None);
        let expected = DelaySet { lh: 20e-9, hl: 20e-9, zh: 25e-9, zl: 27e-9, hz: 15e-9, lz: 15e-9 };
        assert_eq!(reqs, vec![DriverRequest::Level { driver: d0, level: Mode::Hiz, delays: expected }]);
    }

    // ---- 74ls157: strobe cause detection against lastReads ----------------

    // Pin order: sel(0) /oe(1) 1a(2) 1b(3) 1y(4) 2a(5) 2b(6) 2y(7) 3a(8) 3b(9)
    // 3y(10) 4a(11) 4b(12) 4y(13) -- README's icPinMap order, mirrored by
    // combinational.rs's mux157.
    fn ic_157() -> IcRecord {
        // param 12 = 20 ns; strobe (dH release, dL force) = 13/14 ns.
        ic_with(crate::kinds::IC_74LS157, 20e-9, vec![(13e-9, 14e-9)])
    }

    fn levels157(sel: bool, oe: bool, ab: [(bool, bool); 4]) -> [bool; 14] {
        let mut l = [false; 14];
        l[0] = sel;
        l[1] = oe;
        for (g, &(a, b)) in ab.iter().enumerate() {
            l[2 + g * 3] = a;
            l[3 + g * 3] = b;
        }
        l
    }

    #[test]
    fn mux157_first_powered_evaluation_has_no_cause_so_every_group_gets_param_12() {
        // No last_reads at all: contract point 3's "no last_reads (first
        // powered evaluation) means no identified cause, so param 12" --
        // not the strobe pair, even though it is this kind's only tail pair.
        let ic = ic_157();
        let reads = levels157(false, true, [(true, false); 4]); // /oe HIGH: strobed
        let drivers = [DriverId(0), DriverId(1), DriverId(2), DriverId(3)];
        let result = [Some(false), Some(false), Some(false), Some(false)];
        let reqs = driver_requests(&ic, &drivers, &result, &reads, None);
        for req in &reqs {
            match req {
                DriverRequest::Level { delays, .. } => assert_eq!(*delays, DelaySet::uniform(20e-9)),
                other => panic!("expected a Level request, got {other:?}"),
            }
        }
    }

    #[test]
    fn mux157_oe_changed_alone_uses_the_strobe_pair_for_every_group() {
        let ic = ic_157();
        let last = levels157(false, false, [(false, false); 4]); // /oe LOW
        let reads = levels157(false, true, [(false, false); 4]); // /oe rose, nothing else moved
        let drivers = [DriverId(0), DriverId(1), DriverId(2), DriverId(3)];
        let result = [Some(false), Some(false), Some(false), Some(false)];
        let reqs = driver_requests(&ic, &drivers, &result, &reads, Some(&last));
        for req in &reqs {
            match req {
                DriverRequest::Level { delays, .. } => {
                    assert_eq!(*delays, DelaySet { lh: 13e-9, hl: 14e-9, zh: 20e-9, zl: 20e-9, hz: 20e-9, lz: 20e-9 });
                }
                other => panic!("expected a Level request, got {other:?}"),
            }
        }
    }

    #[test]
    fn mux157_data_changed_without_oe_uses_param_12_not_strobe() {
        let ic = ic_157();
        let last = levels157(false, false, [(false, false); 4]);
        let reads = levels157(false, false, [(true, false), (false, false), (false, false), (false, false)]);
        let drivers = [DriverId(0)];
        let result = [Some(true)];
        let reqs = driver_requests(&ic, &drivers, &result, &reads, Some(&last));
        assert_eq!(reqs, vec![DriverRequest::Level { driver: DriverId(0), level: Mode::High, delays: DelaySet::uniform(20e-9) }]);
    }

    #[test]
    fn mux157_oe_and_this_groups_data_both_changed_uses_the_larger_figure_per_direction() {
        // Here the datasheet's own 20 ns package delay (param 12) is larger
        // than either strobe figure, so it wins both directions -- the point
        // is that the code picks the larger, not that 20 always beats 13/14.
        let ic = ic_157();
        let last = levels157(false, false, [(false, false); 4]);
        let reads = levels157(false, true, [(true, false), (false, false), (false, false), (false, false)]);
        let drivers = [DriverId(0), DriverId(1)];
        let result = [Some(false), Some(false)];
        let reqs = driver_requests(&ic, &drivers, &result, &reads, Some(&last));
        let expected_group0 = DelaySet { lh: 20e-9, hl: 20e-9, zh: 20e-9, zl: 20e-9, hz: 20e-9, lz: 20e-9 };
        assert_eq!(reqs[0], DriverRequest::Level { driver: DriverId(0), level: Mode::Low, delays: expected_group0 });
        // Group 1's own data did not change, only the shared /oe: strobe alone.
        let expected_group1 = DelaySet { lh: 13e-9, hl: 14e-9, zh: 20e-9, zl: 20e-9, hz: 20e-9, lz: 20e-9 };
        assert_eq!(reqs[1], DriverRequest::Level { driver: DriverId(1), level: Mode::Low, delays: expected_group1 });
    }

    #[test]
    fn mux157_r167_select_has_its_own_pair_and_the_latest_cause_wins() {
        // R167: strobe 13/14, select 15/18, A/B data (param 12) 9 ns -- SN74LS157 typicals.
        let ic = ic_with(crate::kinds::IC_74LS157, 9e-9, vec![(13e-9, 14e-9), (15e-9, 18e-9)]);
        let drivers = [DriverId(0)];
        let result = [Some(true)];
        let req = |last: [bool; 14], reads: [bool; 14]| match driver_requests(&ic, &drivers, &result, &reads, Some(&last))[0] {
            DriverRequest::Level { delays, .. } => (delays.lh, delays.hl),
            ref other => panic!("expected a Level request, got {other:?}"),
        };
        let base = levels157(false, false, [(false, true); 4]);
        // select alone: the select path.
        assert_eq!(req(base, levels157(true, false, [(false, true); 4])), (15e-9, 18e-9));
        // data alone: param 12.
        assert_eq!(req(base, levels157(false, false, [(true, true), (false, true), (false, true), (false, true)])), (9e-9, 9e-9));
        // select and strobe together: the later per direction.
        assert_eq!(req(base, levels157(true, true, [(false, true); 4])), (15e-9, 18e-9));
        // no read change: the data path.
        assert_eq!(req(base, base), (9e-9, 9e-9));
    }

    #[test]
    fn mux157_sel_changed_counts_as_a_shared_cause_like_data() {
        // sel is read by every group, so an /oe + sel combination takes the
        // "both a level cause and the strobe fired" branch for every group,
        // even though no single group's own a/b pins moved.
        let ic = ic_157();
        let last = levels157(false, false, [(false, false); 4]);
        let reads = levels157(true, true, [(false, false); 4]);
        let drivers = [DriverId(0)];
        let result = [Some(false)];
        let reqs = driver_requests(&ic, &drivers, &result, &reads, Some(&last));
        assert_eq!(
            reqs,
            vec![DriverRequest::Level {
                driver: DriverId(0),
                level: Mode::Low,
                delays: DelaySet { lh: 20e-9, hl: 20e-9, zh: 20e-9, zl: 20e-9, hz: 20e-9, lz: 20e-9 },
            }]
        );
    }

    // ---- 74ls153: each section's own strobe against lastReads -------------

    // Pin order: a(0) b(1) /1g(2) /2g(3) 1c0..1c3(4..8) 1y(8) 2c0..2c3(9..13) 2y(13).
    fn ic_153() -> IcRecord {
        // param 12 = 30 ns; strobe (dH release, dL force) = 16/21 ns (SDLS055A p.5).
        ic_with(crate::kinds::IC_74LS153, 30e-9, vec![(16e-9, 21e-9)])
    }

    fn levels153(a: bool, g1_n: bool, g2_n: bool, c1_0: bool, c2_0: bool) -> [bool; 14] {
        let mut l = [false; 14];
        l[0] = a;
        l[2] = g1_n;
        l[3] = g2_n;
        l[4] = c1_0;
        l[9] = c2_0;
        l
    }

    fn request153(ic: &IcRecord, last: &[bool; 14], reads: &[bool; 14], section: usize) -> DelaySet {
        let drivers = [DriverId(0), DriverId(1)];
        let result = [Some(false), Some(false)];
        match &driver_requests(ic, &drivers, &result, reads, Some(last))[section] {
            DriverRequest::Level { delays, .. } => *delays,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn mux153_a_section_strobe_edge_alone_takes_the_strobe_pair_and_only_that_section() {
        let ic = ic_153();
        let last = levels153(false, false, false, false, false);
        let reads = levels153(false, true, false, false, false); // /1g rose
        let neutral = |lh, hl| DelaySet { lh, hl, zh: 30e-9, zl: 30e-9, hz: 30e-9, lz: 30e-9 };
        assert_eq!(request153(&ic, &last, &reads, 0), neutral(16e-9, 21e-9), "section 1 follows its own strobe");
        assert_eq!(request153(&ic, &last, &reads, 1), DelaySet::uniform(30e-9), "section 2's strobe did not move");
    }

    #[test]
    fn mux153_strobe_with_select_or_the_sections_own_data_takes_the_larger_figure_and_the_other_sections_data_is_no_cause() {
        let ic = ic_153();
        let last = levels153(false, false, false, false, false);
        // Strobe 1 and select A together: both sections' select moved, section 1's strobe did: 30 ns beats 16/21.
        let both = levels153(true, true, false, false, false);
        assert_eq!(request153(&ic, &last, &both, 0), DelaySet::uniform(30e-9));
        // Strobe 1 with only section 2's data moving: section 2's data is no cause of section 1.
        let other = levels153(false, true, false, false, true);
        assert_eq!(request153(&ic, &last, &other, 0), DelaySet { lh: 16e-9, hl: 21e-9, zh: 30e-9, zl: 30e-9, hz: 30e-9, lz: 30e-9 });
        // Section 2's own data moved without a strobe edge: the package delay.
        assert_eq!(request153(&ic, &last, &levels153(false, false, false, false, true), 1), DelaySet::uniform(30e-9));
    }

    /// The delay set `ic` requests for output `index` of `n` (all LOW results), reads `reads`, last reads `last`.
    fn request(ic: &IcRecord, n: usize, index: usize, last: &[bool], reads: &[bool]) -> DelaySet {
        let drivers: Vec<DriverId> = (0..n as u32).map(DriverId).collect();
        let result = vec![Some(false); n];
        match &driver_requests(ic, &drivers, &result, reads, Some(last))[index] {
            DriverRequest::Level { delays, .. } => *delays,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn r167_phase2_gates_time_each_direction_with_their_data_pair_and_the_153_each_cause_with_its_own() {
        let ic = ic_with(crate::kinds::IC_74LS08, 10e-9, vec![(8e-9, 10e-9)]);
        let d = request(&ic, 4, 0, &[false; 12], &[true; 12]);
        assert_eq!((d.lh, d.hl), (8e-9, 10e-9));
        // 283: the sums take pair 0, C4 (output 4) the carry pair.
        let adder = ic_with(crate::kinds::IC_74LS283, 16e-9, vec![(16e-9, 15e-9), (11e-9, 12e-9)]);
        let sum = request(&adder, 5, 0, &[false; 14], &[true; 14]);
        let carry = request(&adder, 5, 4, &[false; 14], &[true; 14]);
        assert_eq!(((sum.lh, sum.hl), (carry.lh, carry.hl)), ((16e-9, 15e-9), (11e-9, 12e-9)));
        // HC: the 74HC283 the same way (sum 18, carry 16, CD74HC283 SCHS176E).
        let hc = ic_with(crate::kinds::IC_74HC283, 15e-9, vec![(18e-9, 18e-9), (16e-9, 16e-9)]);
        let (sum, carry) = (request(&hc, 5, 0, &[false; 14], &[true; 14]), request(&hc, 5, 4, &[false; 14], &[true; 14]));
        assert_eq!(((sum.lh, sum.hl), (carry.lh, carry.hl)), ((18e-9, 18e-9), (16e-9, 16e-9)));
        // The HC gates and the 7402 carry no tail: param 12 both ways.
        let nor = ic_with(crate::kinds::IC_74LS02, 10e-9, vec![]);
        let d = request(&nor, 4, 0, &[false; 12], &[true; 12]);
        assert_eq!((d.lh, d.hl), (10e-9, 10e-9));
        // 153: strobe 16/21, data 10/17, select 19/25; select and data together: the larger per direction.
        let mux = ic_with(crate::kinds::IC_74LS153, 17e-9, vec![(16e-9, 21e-9), (10e-9, 17e-9), (19e-9, 25e-9)]);
        let last = levels153(false, false, false, false, false);
        let data = request153(&mux, &last, &levels153(false, false, false, true, false), 0);
        assert_eq!((data.lh, data.hl), (10e-9, 17e-9));
        let both = request153(&mux, &last, &levels153(true, false, false, true, false), 0);
        assert_eq!((both.lh, both.hl), (19e-9, 25e-9));
    }

    #[test]
    fn r167_phase2_the_86_times_an_input_edge_by_the_other_inputs_level() {
        // Pair 0 other input LOW (12/10), pair 1 other input HIGH (20/13); gate 0 reads pins 0 (a) and 1 (b).
        let ic = ic_with(crate::kinds::IC_74LS86, 12e-9, vec![(12e-9, 10e-9), (20e-9, 13e-9)]);
        let mut last = [false; 12];
        let mut reads = [false; 12];
        reads[0] = true; // a rises, b LOW
        let d = request(&ic, 4, 0, &last, &reads);
        assert_eq!((d.lh, d.hl), (12e-9, 10e-9));
        last[1] = true;
        reads[1] = true; // a rises, b HIGH
        let d = request(&ic, 4, 0, &last, &reads);
        assert_eq!((d.lh, d.hl), (20e-9, 13e-9));
        // Both moved: a 0 -> 1 with b 0 -> 1, each the other's row: the larger per direction.
        let d = request(&ic, 4, 0, &[false; 12], &reads);
        assert_eq!((d.lh, d.hl), (20e-9, 13e-9));
    }
}
