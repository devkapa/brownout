//! W3-D1: `diode` and `schottky_diode` through the whole solver, driven
//! through a real `Engine` (w3-classic-semantics.md 2.1).
//!
//! Every expected number is an independent computation in this file: the
//! one-node KCL `(V - v)/R = Is (exp(v/VtN) - 1) + GMIN v + G_SHUNT v`
//! solved by bisection, with `Is`, `VtN` and `vSat` written out from the
//! spec's formulas (section 1.1, 2.1.2), not taken from `JunctionLaw`.
//! Tolerances are led_tests.rs's (the polished static solve).

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

const V_TOL: f64 = 1e-7;
const I_TOL: f64 = 2e-8;
const GMIN: f64 = 1e-12;
const G_SHUNT: f64 = 1e-12;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

/// `[vf, n, iRated, isSet, is, burnt]`, the `led` record.
fn diode(kind: u32, ci: usize, anode: usize, cathode: usize, vf: f64, n: f64, i_rated: f64) -> Device {
    Device { kind, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![vf, n, i_rated, 0.0, 0.0, 0.0], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>, ambient_c: f64) -> Program {
    let mut options = Options::default();
    options.ambient_c = ambient_c;
    Program { carry: Vec::new(), node_count, options, digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn load(p: &Program) -> Engine {
    Engine::load(p).expect("the program loads")
}

fn assert_close(name: &str, got: f64, want: f64, tol: f64) {
    assert!((got - want).abs() <= tol, "{name}: got {got:e}, expected {want:e} (tolerance {tol:e}, off by {:e})", (got - want).abs());
}

/// The spec's law, written out (2.1.2): `(Is, VtN, vSat)` from `vf` at 25 C,
/// `iRated`, `n`, ambient `t`.
fn law(vf25: f64, n: f64, i_rated: f64, t: f64) -> (f64, f64, f64) {
    let vt = 8.617333262145e-5 * (t + 273.15).max(1.0);
    let vf = (vf25 - 0.002 * (t - 25.0)).max(0.05);
    let vtn = n * vt;
    (i_rated * (-vf / vtn).exp(), vtn, (40.0 * vtn).max(vf + 5.0 * vtn).min(80.0 * vtn))
}

fn current(v: f64, (is, vtn, vsat): (f64, f64, f64)) -> f64 {
    let c = v.min(vsat);
    is * ((c / vtn).exp() - 1.0) + is * (c / vtn).exp() / vtn * (v - vsat).max(0.0)
}

/// `V --R-- anode --D-- gnd`, solved by bisection on the anode's KCL.
fn one_node(vs: f64, r: f64, l: (f64, f64, f64)) -> f64 {
    let f = |v: f64| (vs - v) / r - current(v, l) - GMIN * v - G_SHUNT * v;
    let (mut lo, mut hi) = (vs.min(0.0) - 1.0, vs.max(0.0) + 1.0);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Source 0, resistor 1, diode 2; node 1 the rail, node 2 the anode.
fn one_node_program(kind: u32, vs: f64, r: f64, vf: f64, n: f64, i_rated: f64, t: f64) -> Program {
    program(3, vec![source(0, 1, 0, vs), resistor(1, 1, 2, r), diode(kind, 2, 2, 0, vf, n, i_rated)], t)
}

#[test]
fn d1_both_kinds_forward_and_reverse_on_a_resistor_match_the_bisection() {
    for (kind, vf) in [(kinds::DIODE, 0.7), (kinds::SCHOTTKY_DIODE, 0.3)] {
        for vs in [5.0, 1.0, -3.0] {
            let l = law(vf, 1.0, 0.1, 25.0);
            let want = one_node(vs, 1000.0, l);
            let e = load(&one_node_program(kind, vs, 1000.0, vf, 1.0, 0.1, 25.0));
            assert_close(&format!("kind {kind} at {vs} V: anode"), e.voltages()[2], want, V_TOL);
            assert_close(&format!("kind {kind} at {vs} V: elementI"), e.currents()[2], current(want, l), I_TOL);
            // The reported current excludes GMIN (spec 2.1.2): reverse, it is -Is.
            if vs < 0.0 {
                assert!((e.currents()[2] + l.0).abs() < 1e-15, "kind {kind}: reverse elementI {} is -Is {}", e.currents()[2], l.0);
            }
        }
    }
}

#[test]
fn d2_the_forward_drop_falls_by_0_33_v_from_minus_40_to_125_c() {
    // physics-reference-benchmarks "silicon diode forward drop falls ...":
    // 5 V, 430 ohm, vf 0.7 at iRated 0.01, n 1.
    let mut drops = Vec::new();
    for t in [-40.0, 125.0] {
        let want = one_node(5.0, 430.0, law(0.7, 1.0, 0.01, t));
        let e = load(&one_node_program(kinds::DIODE, 5.0, 430.0, 0.7, 1.0, 0.01, t));
        assert_close(&format!("anode at {t} C"), e.voltages()[2], want, V_TOL);
        drops.push(e.voltages()[2]);
    }
    let shift = drops[0] - drops[1];
    assert!((shift - 0.33).abs() <= 0.03, "shift {shift}");
}

#[test]
fn d3_a_diode_across_an_ideal_source_runs_on_the_tangent_and_its_current_is_the_branchs() {
    // physics-reference-benchmarks "guarded junction overdrive": 1.2 V
    // straight across vf 0.7 / iRated 0.1 / n 1; vSat is 1.0277 V, so the
    // point is on the tangent. The source's branch carries the law's current
    // plus GMIN * 1.2 V.
    let l = law(0.7, 1.0, 0.1, 25.0);
    assert!(1.2 > l.2);
    let e = load(&program(2, vec![source(0, 1, 0, 1.2), diode(kinds::DIODE, 1, 1, 0, 0.7, 1.0, 0.1)], 25.0));
    let i = e.currents()[1];
    assert!(i > 1.0, "{i}");
    assert!((i / current(1.2, l) - 1.0).abs() < 1e-12, "elementI {i} vs law {}", current(1.2, l));
    assert!((i + e.currents()[0]).abs() / i <= 1e-9, "source {} vs diode {i}", e.currents()[0]);
}

#[test]
fn d4_a_node_held_only_by_a_reverse_diode_sits_where_gmin_and_the_shunt_put_it() {
    // Q-W3-2: anode on a free node, cathode on a 5 V rail. The diode passes
    // -Is + GMIN (v - 5) into the rail and the node shunt G_SHUNT v to ground,
    // so v = (5 GMIN + Is) / (GMIN + G_SHUNT), the midpoint plus Is / 2e-12.
    let (is, _, _) = law(0.7, 1.0, 0.1, 25.0);
    let want = (5.0 * GMIN + is) / (GMIN + G_SHUNT);
    let e = load(&program(3, vec![source(0, 1, 0, 5.0), diode(kinds::DIODE, 1, 2, 1, 0.7, 1.0, 0.1)], 25.0));
    assert_close("floating anode", e.voltages()[2], want, 1e-6);
}

#[test]
fn d5_a_burnt_diode_is_open_and_reads_zero() {
    let mut p = one_node_program(kinds::SCHOTTKY_DIODE, 5.0, 1000.0, 0.3, 1.0, 0.1, 25.0);
    p.devices[2].params[kinds::led_param::BURNT] = 1.0;
    let e = load(&p);
    assert_eq!(e.currents()[2], 0.0);
    assert_close("anode follows the rail", e.voltages()[2], 5.0, 1e-6);
}
