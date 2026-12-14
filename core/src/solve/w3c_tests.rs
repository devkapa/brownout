//! W3-C: the lm393 and tl431 kernels on the core.
//!
//! 1. Goldens: classic's own `tl431Model` / `lm393Model` on stub contexts
//!    (`scripts/gen-w3c-golden.ts`, `devices/w3c_golden.rs`) against the
//!    kernels' eval / `regime_of`.
//! 2. The wave4-comparator-shunt cases (classic `test/sim/engine/
//!    wave4-comparator-shunt.test.ts`) as boards on the core.
//! 3. An lm393 Schmitt-trigger relaxation oscillator against its piecewise
//!    closed form at six cadences.
//! 4. A tl431 2.5 V shunt regulator (REF tied to the cathode) and the
//!    divider-programmed regulator against their closed forms.

use crate::devices::comparator::Lm393;
use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::shunt_ref::Tl431;
use crate::devices::w3c_golden::{LM393_ROWS, TL431_ROWS};
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::stepped::{REGIME_HOLD_LOG, REGIME_LOG};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * a.abs().max(b.abs()) + 1e-24
}

const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];
const LM393_PARAMS: [f64; 4] = [2.0, 36.0, 0.016, 0.0];

#[test]
fn w3c_tl431_kernel_matches_classics_stamp_and_reported_current() {
    for &(t, vr, va, vk, a, b, current) in TL431_ROWS {
        let k = Tl431::from_params(&[t]);
        let v = [vr, va, vk];
        let mut e = Eval::ZERO;
        k.eval(&v, &(), 0, Want::STAMP, &mut e);
        for i in 0..3 {
            // Classic solves A x = b; the kernel's companion is
            // g x = g x0 - i(x0).
            let rhs: f64 = (0..3).map(|j| e.g[i][j] * v[j]).sum::<f64>() - e.i[i];
            assert!((rhs - b[i]).abs() <= 1e-12 * (b[i].abs() + e.i[i].abs() + 1e-15), "t {t} v {v:?}: row {i} rhs {rhs:e}, classic {:e}", b[i]);
            for j in 0..3 {
                assert!(close(e.g[i][j], a[i * 3 + j]), "t {t} v {v:?}: g[{i}][{j}] {:e}, classic {:e}", e.g[i][j], a[i * 3 + j]);
            }
        }
        assert!(close(k.element_current(&v, &e), current), "t {t} v {v:?}: current {:e}, classic {current:e}", k.element_current(&v, &e));
    }
    println!("tl431 golden: {} rows", TL431_ROWS.len());
}

#[test]
fn w3c_lm393_regime_and_stamp_match_classics_commit_and_stamp() {
    let k = Lm393::from_params(&LM393_PARAMS);
    let bits = |s: [f64; 2]| -> u8 { (if s[0] == 0.0 { 1 } else { 0 }) | (if s[1] == 0.0 { 2 } else { 0 }) };
    for (v, prev, st, a) in LM393_ROWS {
        let r = k.regime_of(v, &(), bits(*prev));
        assert_eq!(r, bits(*st), "v {v:?} prev {prev:?}: regime {r}, classic {st:?}");
        let mut e = Eval::ZERO;
        k.eval(v, &(), r, Want::STAMP, &mut e);
        // Classic's resistor rows: the kernel's current at each output and
        // at GND is the classic matrix row times v (a resistor stamp has no
        // source), and its self-conductance is classic's.
        for row in [0usize, 3, 6] {
            // GND's self-conductance carries the kernel's exact supply slope
            // of `R_out` (classic's is frozen per iterate): the currents agree.
            let want: f64 = (0..8).map(|j| a[row * 8 + j] * v[j]).sum();
            assert!((e.i[row] - want).abs() <= 1e-15 + 1e-12 * want.abs(), "v {v:?} row {row}: i {:e}, classic {want:e}", e.i[row]);
            assert!(row == 3 || close(e.g[row][row], a[row * 8 + row]), "v {v:?}: g[{row}][{row}] {:e}, classic {:e}", e.g[row][row], a[row * 8 + row]);
        }
    }
    println!("lm393 golden: {} rows", LM393_ROWS.len());
}

/// An lm393 with unit 2's pins on ground: `[out1, in1-, in1+, gnd, in2+, in2-, out2, vcc]`.
fn lm393(component_index: usize, out1: usize, in_m: usize, in_p: usize, vcc: usize) -> Device {
    Device { kind: kinds::LM393, component_index, pins: vec![pin(out1), pin(in_m), pin(in_p), pin(0), pin(0), pin(0), pin(0), pin(vcc)], params: LM393_PARAMS.to_vec(), blob: vec![] }
}

fn vsrc(component_index: usize, node: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index, pins: vec![pin(node), pin(0)], params: vec![v], blob: vec![] }
}

fn res(component_index: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// wave4 `:83`, `:143`, `:342`: vs 5 V on node 1 (or `vcc` absent: unpowered),
/// IN1+ on node 2, IN1- on node 3, a 10k pull-up from node 1 to OUT1 (node 4).
fn wave4_board(vp: f64, vm: f64, powered: bool) -> Program {
    let vcc = if powered { 1 } else { 5 };
    let mut devices = vec![vsrc(0, 1, 5.0), vsrc(1, 2, vp), vsrc(2, 3, vm), res(3, 1, 4, 1e4), lm393(4, 4, 3, 2, vcc)];
    if !powered {
        // The supply pin on its own node, 1 V: below the 1.8 V window.
        devices.push(vsrc(5, 5, 1.0));
    }
    program(6, devices)
}

#[test]
fn w3c_wave4_lm393_released_sinking_and_unpowered_on_the_core() {
    let r_sink = 5.0 / (0.016 * 4.0);
    let sink = 5.0 * r_sink / (1e4 + r_sink);
    for (vp, vm, powered, want, what) in [(3.0, 1.0, true, 5.0, "released"), (1.0, 3.0, true, sink, "sinking"), (1.0, 3.0, false, 5.0, "unpowered")] {
        for host in HOST_CADENCES {
            let mut e = Engine::load(&wave4_board(vp, vm, powered)).expect("the board loads");
            let mut t = 0.0;
            for _ in 0..20 {
                t = if host > 0.0 { t + host } else { e.next_event_time().min(0.02).max(t + 1e-6) };
                e.advance(t).expect("the board advances");
                let o = e.voltages()[4];
                assert!((o - want).abs() <= w0(want), "{what}, host {host}: OUT1 {o} V at {t:e}, want {want} V");
            }
            if what == "sinking" {
                let i = e.currents()[4];
                let want_i = 5.0 / (1e4 + r_sink);
                assert!((i - want_i).abs() <= 1e-9 + 1e-3 * want_i, "host {host}: the sink current {i:e}, want {want_i:e}");
            }
        }
    }
}

/// wave4 `:238`: a dither inside +-1 mV keeps the committed state; `:183`:
/// crossing past it flips. IN1- on 2.5 V; IN1+ a source stepped through
/// 2.5 + {+5 mV, +0.5 mV, -0.5 mV, -5 mV} by live params.
#[test]
fn w3c_wave4_lm393_hysteresis_band_keeps_and_a_crossing_flips() {
    let r_sink = 5.0 / (0.016 * 4.0);
    let sink = 5.0 * r_sink / (1e4 + r_sink);
    let mut e = Engine::load(&wave4_board(2.505, 2.5, true)).expect("the board loads");
    let mut t = 0.0;
    let mut step = |e: &mut Engine, vp: f64, want: f64| {
        e.set_params(&[(1, 0, vp)]).expect("live voltage");
        for _ in 0..5 {
            t += 1e-4;
            e.advance(t).expect("advances");
        }
        let o = e.voltages()[4];
        assert!((o - want).abs() <= w0(want), "IN1+ {vp}: OUT1 {o} V, want {want} V");
    };
    step(&mut e, 2.505, 5.0);
    step(&mut e, 2.5005, 5.0);
    step(&mut e, 2.4995, 5.0);
    step(&mut e, 2.495, sink);
    step(&mut e, 2.4995, sink);
    step(&mut e, 2.5005, sink);
    step(&mut e, 2.505, 5.0);
}

// ---- the Schmitt-trigger relaxation oscillator ----
// vs 5 V (node 1); pull-up RPU 1 -> o (2); R1 1 -> p (3), R2 p -> 0, R3 o -> p
// (positive feedback, hysteresis); RF o -> a (4), C a -> 0; lm393 IN1+ = p,
// IN1- = a, OUT1 = o. Released (o high) charges a until a > p + 1 mV, then the
// unit sinks (o low) and a discharges until a < p - 1 mV.
const RPU: f64 = 1e4;
const R1: f64 = 1e4;
const R2: f64 = 1e4;
const R3: f64 = 1e5;
const RF: f64 = 1e5;
const CF: f64 = 1e-8;

fn schmitt_board() -> Program {
    program(5, vec![
        vsrc(0, 1, 5.0),
        res(1, 1, 2, RPU),
        res(2, 1, 3, R1),
        res(3, 3, 0, R2),
        res(4, 2, 3, R3),
        res(5, 2, 4, RF),
        Device { kind: kinds::CAPACITOR, component_index: 6, pins: vec![pin(4), pin(0)], params: vec![CF, 0.0, 0.0], blob: vec![] },
        lm393(7, 2, 4, 3, 1),
    ])
}

/// `(o, p)` at `a` in a regime: the 2x2 resistive network.
fn op_at(a: f64, sinking: bool) -> (f64, f64) {
    let g_out = if sinking { 0.016 * 4.0 / 5.0 } else { 0.0 };
    // [go_o, -1/R3; -1/R3, gp] [o; p] = [5/RPU + a/RF; 5/R1]
    let m00 = 1.0 / RPU + 1.0 / R3 + 1.0 / RF + g_out;
    let m01 = -1.0 / R3;
    let m11 = 1.0 / R1 + 1.0 / R2 + 1.0 / R3;
    let (b0, b1) = (5.0 / RPU + a / RF, 5.0 / R1);
    let det = m00 * m11 - m01 * m01;
    ((b0 * m11 - m01 * b1) / det, (m00 * b1 - m01 * b0) / det)
}

/// The phase law in a regime: `a' = (o(a) - a) / (RF C)`, `o` affine in `a`:
/// `(a_inf, tau)`; and the crossing `a*` where `p(a) - a = -+1 mV`.
fn phase(sinking: bool) -> ((f64, f64), f64) {
    let (o0, p0) = op_at(0.0, sinking);
    let (o1, p1) = op_at(1.0, sinking);
    let (do_, dp) = (o1 - o0, p1 - p0);
    let a_inf = o0 / (1.0 - do_);
    let tau = RF * CF / (1.0 - do_);
    // Released: sinks at p - a < -1 mV; sinking: releases at p - a > +1 mV.
    let off = if sinking { 1e-3 } else { -1e-3 };
    let a_star = (p0 - off) / (1.0 - dp);
    ((a_inf, tau), a_star)
}

/// The first `n` edges `(t, sinking after)` and a sampler `a(t)`.
fn schmitt_truth(n: usize) -> Vec<(f64, f64, bool)> {
    let mut edges = Vec::new();
    let (mut t0, mut a0, mut sinking) = (0.0, 0.0, false);
    for _ in 0..n {
        let ((a_inf, tau), a_star) = phase(sinking);
        let dt = -tau * ((a_star - a_inf) / (a0 - a_inf)).ln();
        t0 += dt;
        a0 = a_star;
        sinking = !sinking;
        edges.push((t0, a0, sinking));
    }
    edges
}

fn schmitt_a(t: f64, edges: &[(f64, f64, bool)]) -> (f64, bool) {
    let (mut t0, mut a0, mut sinking) = (0.0, 0.0, false);
    for &(te, ae, s) in edges {
        if t < te {
            break;
        }
        (t0, a0, sinking) = (te, ae, s);
    }
    let ((a_inf, tau), _) = phase(sinking);
    (a_inf + (a0 - a_inf) * (-(t - t0) / tau).exp(), sinking)
}

#[test]
fn w3c3_lm393_schmitt_oscillator_against_its_closed_form_within_w0_at_six_cadences() {
    let edges = schmitt_truth(5);
    let t_end = edges[3].0 + 0.5 * (edges[4].0 - edges[3].0);
    let mut worst_edge: f64 = 0.0;
    let mut worst_level: f64 = 0.0;
    let mut edge_fail: Option<Vec<String>> = None;
    let mut fine_level: f64 = 0.0;
    for host in HOST_CADENCES {
        let mut host_level: f64 = 0.0;
        REGIME_LOG.with(|l| l.borrow_mut().clear());
        crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&schmitt_board()).expect("the board loads");
        let mut t = 0.0;
        let mut samples = Vec::new();
        while t < t_end {
            t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-9) };
            e.advance(t).expect("the board advances");
            samples.push((t, e.voltages().to_vec()));
        }
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        assert!(flips.len() >= 4, "host {host}: four edges by {t_end:e}: {flips:?}");
        for (k, &(tf, _, r)) in flips.iter().take(4).enumerate() {
            let (te, _, s) = edges[k];
            let span = te - if k == 0 { 0.0 } else { edges[k - 1].0 };
            let off = (tf - te) / span;
            worst_edge = worst_edge.max(off.abs());
            assert_eq!(r & 1 != 0, s, "host {host}: edge {k} commits the closed form's state");
            edge_fail.get_or_insert_with(Vec::new);
            // W3-C3: an edge's lateness read as `a`'s distance from its
            // crossing (the slope there, in the regime before the edge): at
            // most W0 of the crossing.
            let ((a_inf, tau), a_star) = phase(!s);
            let miss = (tf - te).abs() * (a_inf - a_star).abs() / tau;
            if miss > w0(a_star) {
                edge_fail.as_mut().unwrap().push(format!("host {host}: edge {k} at {tf:e}, the closed form's {te:e} ({off:+e} of its phase, {:.3} W0 of a)", miss / w0(a_star)));
            }
        }
        let mut skipped = 0;
        for (t, v) in &samples {
            // A sample between an engine edge and its closed-form edge (the
            // edge's own allowance above) sees the other regime: skipped.
            if flips.iter().zip(edges.iter()).any(|(f, e)| *t >= f.0.min(e.0) && *t <= f.0.max(e.0)) {
                skipped += 1;
                continue;
            }
            let (a, sinking) = schmitt_a(*t, &edges);
            let (o, p) = op_at(a, sinking);
            for (got, want, name) in [(v[4], a, "a"), (v[2], o, "o"), (v[3], p, "p")] {
                worst_level = worst_level.max((got - want).abs() / w0(want));
                host_level = host_level.max((got - want).abs() / w0(want));
            }
        }
        if host == 1e-5 {
            fine_level = host_level;
        }
        println!("host {host}: worst level {host_level:.3} W0, edges {:?}", flips.iter().take(4).zip(edges.iter()).map(|(f, e)| (f.0 - e.0) / e.0).collect::<Vec<_>>());
        println!("host {host}: {} samples, {skipped} between an edge pair, {} regime cuts", samples.len(), crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow().len()));
    }
    // W3-C measured every cadence coarser than 10 us drifting (levels up to
    // 2.46 W0, edges up to 2.7e-2 of their phase by the fourth edge): the
    // step after each flip was backward Euler, its local error up to the
    // tolerance itself, compounding over the edges. W3-C3: the flip instant
    // carries the capacitor currents of the flipped regime, so the step after
    // it is the trapezoid's (TR-BDF2's) like any other (`regime_instant`).
    // R174: every sample within W0 at every cadence, every edge within W0
    // of `a` at its crossing.
    let fails = edge_fail.unwrap_or_default();
    assert!(fails.is_empty(), "edges: {fails:#?}");
    assert!(fine_level <= 1.0 && worst_level <= 1.0, "levels: worst {worst_level:.3} W0 (10 us: {fine_level:.3} W0)");
    println!("W3-C schmitt: worst edge {worst_edge:e} of its phase, worst level {worst_level:.3} W0, six cadences");
}

// ---- tl431 ----

/// The closed form: `f(v) = 0` by bisection to the last bit.
fn bisect(f: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}

fn tl431(component_index: usize, r: usize, a: usize, k: usize) -> Device {
    Device { kind: kinds::TL431, component_index, pins: vec![pin(r), pin(a), pin(k)], params: vec![25.0], blob: vec![] }
}

#[test]
fn w3c_tl431_shunt_regulators_follow_their_closed_forms_at_six_cadences() {
    let k = Tl431::from_params(&[25.0]);
    let law = |vrk: f64| k.law(vrk).0 + 1e-12 * vrk;
    let rshunt = crate::solve::static_part::NODE_RSHUNT_G;
    // (a) REF tied to the cathode, 5 V through 1k (wave4 `:459`): cathode k,
    // KCL (5 - k)/1k = I(k) + k/1M + shunt.
    let tied = bisect(|v| law(v) + v / 1e6 + rshunt * v - (5.0 - v) / 1e3, 0.0, 5.0);
    // (b) Vout = Vref (1 + R1/R2) (wave4 `:402`): 12 V through 1k to the
    // cathode k, R1 = R2 = 10k divider to REF; the REF node r = k/2 adjusted
    // by the bias: (k - r)/R1 = r/R2 + r/1M  -> r = k / (1 + R1 (1/R2 + 1/1M)).
    let rf = |vk: f64| vk / (1.0 + 1e4 * (1.0 / 1e4 + 1.0 / 1e6 + rshunt));
    let div = bisect(|v| law(rf(v)) + (v - rf(v)) / 1e4 + rshunt * v - (12.0 - v) / 1e3, 0.0, 12.0);
    assert!((4.94..=5.10).contains(&div) && (tied - 2.495).abs() < 0.03, "closed forms: divider {div}, tied {tied}");
    let boards = [
        ("tied", program(3, vec![vsrc(0, 1, 5.0), res(1, 1, 2, 1e3), tl431(2, 2, 0, 2)]), 2usize, tied, law(tied)),
        ("divider", program(4, vec![vsrc(0, 1, 12.0), res(1, 1, 2, 1e3), res(2, 2, 3, 1e4), res(3, 3, 0, 1e4), tl431(4, 3, 0, 2)]), 2, div, law(rf(div))),
    ];
    for (name, board, node, want, i_want) in boards {
        for host in HOST_CADENCES {
            let mut e = Engine::load(&board).expect("the board loads");
            let mut t = 0.0;
            for _ in 0..10 {
                t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
                e.advance(t).expect("advances");
                let v = e.voltages()[node];
                assert!((v - want).abs() <= w0(want), "{name}, host {host}: cathode {v} V, the closed form {want} V");
            }
            let dev = if name == "tied" { 2 } else { 4 };
            let i = e.currents()[dev];
            assert!((i - i_want).abs() <= 1e-9 + 1e-3 * i_want, "{name}: I_ka {i:e}, the closed form {i_want:e}");
        }
        println!("tl431 {name}: cathode {want} V, I_ka {i_want:e} A");
    }
}

#[test]
fn w3c2_kind_codes_lm393_44_in_the_ic_block_and_tl431_114_outside_it() {
    // W3-C2 (orchestrator): the lm393 is an IC with a VCC pin and stays in the
    // 40-89 IC block that compile/thermal.ts scans for `vcc_range`; the tl431
    // has no supply range, so it moves out of that block to 114 (112/113 are
    // W3-T2's MOSFETs, 41-43 W3-O's op-amps). 45 is free again.
    assert_eq!((kinds::LM393, kinds::TL431), (44, 114));
    let l = kinds::shape(44).expect("lm393 has a shape");
    // W3-C4: a fourth param, `no_return` (classic's `_noSupplyReturnIds`).
    assert_eq!((l.name, l.pins, l.params), ("lm393", 8, 4));
    let t = kinds::shape(114).expect("tl431 has a shape");
    assert_eq!((t.name, t.pins, t.params), ("tl431", 3, 1));
    assert!(kinds::shape(45).is_none(), "code 45 is unassigned after the move");
}

/// W3-C3 item 2: ls47-released-segment-sag's "does the same for an LM393
/// output": OUT1 sinking into a 20 ohm pull-up from 5 V sits at
/// `5 R_out / (20 + R_out)`, above the 1.5 V `vil` of its supply (classic's
/// `thresholdsFor` without a family or `v_input`: `max(0.8, 0.3 vS)`), and
/// latches `output_sag` LOW on pin `1` (record pin 0), as classic's
/// `_drivenOutputTargets` does for a sinking unit (SE `case "lm393"`). A
/// released unit is no target (open collector): nothing.
#[test]
fn w3c3_lm393_sinking_output_latches_output_sag_and_a_released_one_none() {
    let board = |vp: f64| program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, vp), vsrc(2, 3, 2.0), res(3, 1, 4, 20.0), lm393(4, 4, 3, 2, 1)]);
    let r_out = (5.0f64 / (0.016 * 4.0)).clamp(50.0, 1000.0);
    let v_out = 5.0 * r_out / (20.0 + r_out);
    for host in HOST_CADENCES {
        for (vp, sinks) in [(1.0, true), (3.0, false)] {
            let mut e = Engine::load(&board(vp)).expect("the board loads");
            let mut t = 0.0;
            for _ in 0..5 {
                t = if host > 0.0 { t + host } else { e.next_event_time().min(5e-4).max(t + 1e-6) };
                e.advance(t).expect("the board advances");
            }
            let recs: Vec<f64> = e.records(0).expect("channel 0").to_vec();
            let sags: Vec<&[f64]> = recs.chunks_exact(7).filter(|r| r[1] == 4.0).collect();
            if !sinks {
                assert!(sags.is_empty(), "host {host}: a released output reports no sag: {sags:?}");
                continue;
            }
            assert_eq!(sags.len(), 1, "host {host}: one output_sag, on OUT1: {recs:?}");
            let r = sags[0];
            assert_eq!((r[0], r[2], r[6]), (4.0, 0.0, 0.0), "host {host}: device 4, pin 0 (\"1\"), LOW: {r:?}");
            assert!((r[4] - v_out).abs() <= w0(v_out), "host {host}: value {} V, want {v_out} V", r[4]);
            assert!((r[5] - 1.5).abs() <= 1e-12, "host {host}: limit {} V, want vil 1.5 V", r[5]);
        }
    }
}

/// W3-C3 item 3: classic's `suppliesConnected` (SE `_icPowerInfo`): an lm393
/// whose VCC (pin 8) or GND (pin 4) is unwired is unpowered whatever its
/// supply nodes read: both outputs released (the 10k pull-up reads 5 V), no
/// `output_sag`, though its inputs ask it to sink. The open pin is on a node
/// of its own, as compile gives one.
#[test]
fn w3c3_lm393_with_an_open_supply_pin_is_unpowered() {
    for open in [VCC_PIN, GND_PIN] {
        let mut chip = lm393(4, 4, 3, 2, 1);
        chip.pins[open] = PinRecord { node: 5, flags: crate::program::PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 };
        let p = program(6, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 1.0), vsrc(2, 3, 3.0), res(3, 1, 4, 1e4), chip]);
        for host in HOST_CADENCES {
            let mut e = Engine::load(&p).expect("the board loads");
            let mut t = 0.0;
            for _ in 0..10 {
                t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
                e.advance(t).expect("the board advances");
                let o = e.voltages()[4];
                assert!((o - 5.0).abs() <= w0(5.0), "open pin {open}, host {host}: OUT1 {o} V at {t:e}, want 5 V (released)");
            }
            let sags = e.records(0).expect("channel 0").chunks_exact(7).filter(|r| r[1] == 4.0).count();
            assert_eq!(sags, 0, "open pin {open}, host {host}: no output_sag");
        }
    }
}

/// W3-C4: classic's no-supply-return gating (`_noSupplyReturnIds`): both
/// supply pins wired, GND only on a 1 kohm resistor whose far leg is loose
/// (node 5), so compile sets `no_return` 1. IN1+ 1 V < IN1- 3 V would sink
/// OUT1; the chip is unpowered, so it releases and the pull-up holds OUT1 at
/// 5 V, with no output_sag. `no_return` 0 reads the supply window as before,
/// and a value other than 0 or 1 does not load.
#[test]
fn w3c4_lm393_with_no_supply_return_is_unpowered() {
    let board = |flag: f64| {
        let mut chip = lm393(5, 4, 3, 2, 1);
        chip.pins[GND_PIN] = pin(5);
        chip.params[crate::devices::comparator::param::NO_RETURN] = flag;
        program(7, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 1.0), vsrc(2, 3, 3.0), res(3, 1, 4, 1e4), res(4, 5, 6, 1e3), chip])
    };
    for host in HOST_CADENCES {
        let mut e = Engine::load(&board(1.0)).expect("the board loads");
        let mut t = 0.0;
        for _ in 0..10 {
            t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
            e.advance(t).expect("the board advances");
            let o = e.voltages()[4];
            assert!((o - 5.0).abs() <= w0(5.0), "host {host}: OUT1 {o} V at {t:e}, want 5 V (released)");
        }
        let sags = e.records(0).expect("channel 0").chunks_exact(7).filter(|r| r[1] == 5.0).count();
        assert_eq!(sags, 0, "host {host}: no output_sag");
    }
    assert!(crate::devices::comparator::check(0, &[2.0, 36.0, 0.016, 0.5], &[]).is_err(), "no_return 0.5 is rejected");
    assert!(crate::devices::comparator::Lm393::from_device(&board(1.0).devices[5]).lo.is_infinite());
    assert!(crate::devices::comparator::Lm393::from_device(&board(0.0).devices[5]).lo.is_finite());
}

const VCC_PIN: usize = crate::devices::comparator::VCC;
const GND_PIN: usize = crate::devices::comparator::GND;

/// W3-C5 item 1 (lm393-power-chatter.test.ts, the 1 kohm board): 9 V through
/// 1 kohm charges 10 nF on the rail an lm393 sits on, IN1- and OUT1 on the
/// rail, IN1+ on ground, unit 2's pins open (as compile gives them). At the
/// power-on level 0.9 vcc_min = 1.8 V (-10 us ln 0.8 = 2.231 us by hand)
/// unit 1 sinks the rail through 50 ohm (36 mA against the 7.2 mA the
/// resistor feeds), which takes the rail back under that level; unpowered it
/// releases. The kernel stamped `R_out` only on an iterate inside its window,
/// so no Newton converged past the flip at any step: the core stopped at the
/// floor there (an advance in one call reported the start of the step that
/// located the flip, 1.27 us). The window is the regime's (`regime_of`,
/// switching 2 and 3): the core runs on, the rail held at that level.
/// FLOORFLIP2: the alternation there is the CHATTER run, held on the power
/// edge (the hold fits switching 2, `Lm393::hold_boundary`).
#[test]
fn w3c5_lm393_on_a_rail_that_powers_up_runs_on_at_its_power_on_level() {
    let mut chip = lm393(3, 2, 2, 0, 2);
    for (k, n) in [(4usize, 3usize), (5, 4), (6, 5)] {
        chip.pins[k] = PinRecord { node: n, flags: crate::program::PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 };
    }
    let p = program(6, vec![
        vsrc(0, 1, 9.0),
        res(1, 1, 2, 1e3),
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1e-8, 0.0, 0.0], blob: vec![] },
        chip,
    ]);
    let on = -10e-6 * 0.8f64.ln();
    for host in [20e-6, 1e-5, 1e-6, 1e-7] {
        REGIME_LOG.with(|l| l.borrow_mut().clear());
        REGIME_HOLD_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&p).expect("the board loads");
        let mut t = 0.0f64;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        while t < 20e-6 - 1e-15 {
            t = (t + host).min(20e-6);
            e.advance(t).unwrap_or_else(|err| panic!("host {host}: the advance to {t:e} s failed at {:e} s: {err:?}", e.time()));
            let v = e.voltages()[2];
            if t >= 1.5 * on {
                (lo, hi) = (lo.min(v), hi.max(v));
            }
            // A host instant may fall between a power-on crossing and its
            // location: within 10 mV of the level.
            assert!(v <= 1.81, "host {host}: the rail {v} V at {t:e} s passes the power-on level");
            if t >= 5e-6 {
                assert!(v >= 1.7, "host {host}: the rail {v} V at {t:e} s falls from the power-on level");
            }
        }
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        println!("w3c5 host {host}: the rail after the power-up {lo:.6}-{hi:.6} V, {} flips", flips.len());
        assert!(flips.len() >= 2, "host {host}: it sinks and releases at the power-on level: {flips:?}");
        let holds = REGIME_HOLD_LOG.with(|l| l.borrow().clone());
        assert!(holds.iter().any(|h| h.1 == 3 && h.2.duty > 0.0 && h.2.duty < 1.0 && h.2.regime & h.2.to == 0), "host {host}: the alternation is held: {holds:?}");
        assert_eq!((flips[0].1, flips[0].2), (3, 1), "host {host}: unit 1 sinks first");
        assert!((flips[0].0 - on).abs() <= 1e-3 * on, "host {host}: first sinks at {:e} s, want {on:e} s", flips[0].0);
    }
}

/// W3-C5 item 3: classic's `rail_ic_power_chatter` for the lm393 on the 1
/// kohm board above: the chip alternates at its power-on level, which
/// classic stops at and names (lm393-power-chatter.test.ts). The core runs
/// on there (the regime's chatter, as a chip's power hold slides) and
/// latches one record from the power-up the alternation began at: device 3,
/// code 3, pin -1, since that power-up, the floor 1.8 V, no limit (no bench
/// supply), aux 0. Fed through 100 ohm (72 mA at 1.8 V against the 36 mA
/// sink) the chip powers up and stays up: no record.
#[test]
fn w3c5_lm393_alternating_at_its_power_on_level_latches_rail_ic_power_chatter_once() {
    let board = |r: f64| {
        let mut chip = lm393(3, 2, 2, 0, 2);
        for (k, n) in [(4usize, 3usize), (5, 4), (6, 5)] {
            chip.pins[k] = PinRecord { node: n, flags: crate::program::PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 };
        }
        program(6, vec![
            vsrc(0, 1, 9.0),
            res(1, 1, 2, r),
            Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1e-8, 0.0, 0.0], blob: vec![] },
            chip,
        ])
    };
    let on = -10e-6 * 0.8f64.ln();
    for host in [20e-6, 1e-6, 1e-7] {
        for (r, chatters) in [(1e3, true), (100.0, false)] {
            let mut e = Engine::load(&board(r)).expect("the board loads");
            let mut t = 0.0f64;
            while t < 20e-6 - 1e-15 {
                t = (t + host).min(20e-6);
                e.advance(t).expect("the board advances");
            }
            let recs: Vec<f64> = e.records(1).expect("channel 1").to_vec();
            if !chatters {
                assert!(recs.is_empty(), "host {host}, {r} ohm: powered for good, no warning: {recs:?}");
                continue;
            }
            assert_eq!(recs.len(), 7, "host {host}: one record: {recs:?}");
            assert_eq!((recs[0], recs[1], recs[2], recs[6]), (3.0, 3.0, -1.0, 0.0), "host {host}: {recs:?}");
            assert!((recs[3] - on).abs() <= 1e-3 * on, "host {host}: since {:e} s, want the power-up at {on:e} s", recs[3]);
            assert_eq!(recs[4], 0.9 * 2.0, "host {host}: the floor");
            assert!(recs[5].is_nan(), "host {host}: no limit: {}", recs[5]);
        }
    }
}
