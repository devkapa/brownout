//! W3-T1: `bjt_npn` and `bjt_pnp` through the whole solver, driven through a
//! real `Engine` (w3-classic-semantics.md section 3).
//!
//! Every expected number is computed in this file from the spec's equations
//! (section 3.2) written out again, not from `devices::bjt`: the DC points by
//! a damped Newton on the nodes' KCL with a finite-difference Jacobian, the
//! transient by RK4 at 1/20000 of the run. Each non-ground node carries the
//! solver's 1e-12 S shunt; the BJT stamps no GMIN.

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

const G_SHUNT: f64 = 1e-12;
const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

/// The record `[is, betaF, betaR, nF, nR, earlyVoltage]`, pins C, B, E.
fn bjt(kind: u32, ci: usize, c: usize, b: usize, e: usize, m: Model) -> Device {
    Device { kind, component_index: ci, pins: vec![pin(c), pin(b), pin(e)], params: vec![m.is, m.bf, m.br, 1.0, 1.0, m.va, 0.0], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[derive(Clone, Copy)]
struct Model {
    is: f64,
    bf: f64,
    br: f64,
    va: f64,
}

/// The catalog `bjt-npn` (Is 1e-14, VA 75).
const CATALOG_NPN: Model = Model { is: 1e-14, bf: 100.0, br: 1.0, va: 75.0 };
/// The catalog `bjt-pnp` (Is 1e-14, VA 100).
const CATALOG_PNP: Model = Model { is: 1e-14, bf: 100.0, br: 1.0, va: 100.0 };

fn w0v(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

fn w0i(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

/// Section 3.2 at 25 C, nF = nR = 1: `(ic, ib)` into the collector and the
/// base, NPN polarity `pol = 1`, PNP `-1`.
fn em(m: Model, pol: f64, vc: f64, vb: f64, ve: f64) -> (f64, f64) {
    let vt = 8.617333262145e-5 * 298.15;
    let x = |v: f64| (v.min(40.0 * vt) / vt).exp() - 1.0;
    let (i_f, i_r) = (m.is * x(pol * (vb - ve)), m.is * x(pol * (vb - vc)));
    let early = if m.va > 0.0 { (1.0 + pol * (vc - ve) / m.va).max(0.0) } else { 1.0 };
    (pol * (i_f * early - i_r * (1.0 + 1.0 / m.br)), pol * (i_f / m.bf + i_r / m.br))
}

/// Damped Newton on `f(x) = 0`, finite-difference Jacobian, from `x`.
fn newton<const N: usize>(mut x: [f64; N], f: impl Fn(&[f64; N]) -> [f64; N]) -> [f64; N] {
    for _ in 0..400 {
        let r = f(&x);
        let mut j = [[0.0; N]; N];
        for c in 0..N {
            let mut xp = x;
            let h = 1e-7 * (1.0 + x[c].abs());
            xp[c] += h;
            let rp = f(&xp);
            for row in 0..N {
                j[row][c] = (rp[row] - r[row]) / h;
            }
        }
        // Gaussian elimination with partial pivoting.
        let mut a = j;
        let mut b = r.map(|v| -v);
        for k in 0..N {
            let p = (k..N).max_by(|&i, &l| a[i][k].abs().total_cmp(&a[l][k].abs())).unwrap();
            a.swap(k, p);
            b.swap(k, p);
            for i in k + 1..N {
                let m = a[i][k] / a[k][k];
                for c in k..N {
                    a[i][c] -= m * a[k][c];
                }
                b[i] -= m * b[k];
            }
        }
        let mut dx = [0.0; N];
        for k in (0..N).rev() {
            let s: f64 = (k + 1..N).map(|c| a[k][c] * dx[c]).sum();
            dx[k] = (b[k] - s) / a[k][k];
        }
        let step = dx.iter().fold(0.0f64, |m, d| m.max(d.abs()));
        let damp = if step > 0.05 { 0.05 / step } else { 1.0 };
        for k in 0..N {
            x[k] += damp * dx[k];
        }
        if step < 1e-13 {
            break;
        }
    }
    x
}

/// Physics-reference "NPN DC point" (physics-reference-benchmarks.test.ts):
/// base forced to 0.7 V, collector to 5 V, `Is` 1e-16 (the literal default),
/// no Early; the collector current is forward-active Ebers-Moll within 1 %.
#[test]
fn t1_npn_dc_point_forced_bias_is_forward_active_ebers_moll() {
    let m = Model { is: 1e-16, bf: 100.0, br: 1.0, va: 0.0 };
    let p = program(3, vec![source(0, 1, 0, 5.0), source(1, 2, 0, 0.7), bjt(kinds::BJT_NPN, 2, 1, 2, 0, m)]);
    let e = Engine::load(&p).expect("the program loads");
    let vt = 8.617333262145e-5 * 298.15;
    let want = 1e-16 * ((0.7f64 / vt).exp() - 1.0) - 1e-16 * (((0.7 - 5.0) / vt).exp() - 1.0) * 2.0;
    let got = e.currents()[2];
    assert!(((got - want) / want).abs() <= 0.01, "Ic {got:e} vs Ebers-Moll {want:e}");
    assert!((got - want).abs() <= w0i(want), "and within W0: {got:e} vs {want:e}");
}

/// The common-emitter stage (divider bias, emitter degeneration), NPN and
/// its PNP mirror on a negative supply: every node and the collector current
/// within W0 of the independent Newton.
#[test]
fn t1_common_emitter_dc_point_npn_and_pnp_mirror() {
    let (vcc, r1, r2, rc, re) = (12.0, 47e3, 10e3, 4.7e3, 1e3);
    for (kind, m, pol) in [(kinds::BJT_NPN, CATALOG_NPN, 1.0), (kinds::BJT_PNP, CATALOG_PNP, -1.0)] {
        let s = pol * vcc;
        // Nodes: 1 supply, 2 base, 3 collector, 4 emitter.
        let p = program(5, vec![source(0, 1, 0, s), resistor(1, 1, 2, r1), resistor(2, 2, 0, r2), resistor(3, 1, 3, rc), resistor(4, 4, 0, re), bjt(kind, 5, 3, 2, 4, m)]);
        let e = Engine::load(&p).expect("the program loads");
        let x = newton([pol * 2.0, pol * 8.0, pol * 1.4], |x| {
            let (vb, vc, ve) = (x[0], x[1], x[2]);
            let (ic, ib) = em(m, pol, vc, vb, ve);
            [(s - vb) / r1 - vb / r2 - ib - G_SHUNT * vb, (s - vc) / rc - ic - G_SHUNT * vc, ic + ib - ve / re - G_SHUNT * ve]
        });
        let v = e.voltages();
        for (name, node, want) in [("base", 2, x[0]), ("collector", 3, x[1]), ("emitter", 4, x[2])] {
            assert!((v[node] - want).abs() <= w0v(want), "kind {kind}: {name} {} V vs {want} V", v[node]);
        }
        let (ic, _) = em(m, pol, x[1], x[0], x[2]);
        assert!((e.currents()[5] - ic).abs() <= w0i(ic), "kind {kind}: Ic {} vs {ic}", e.currents()[5]);
        println!("kind {kind}: base {} collector {} emitter {} Ic {}", v[2], v[3], v[4], e.currents()[5]);
    }
}

/// Saturation (Q-W3-13): a forced beta near 10 at 150 mA puts Vce(sat)
/// near the transport equations' 66.6 mV, with the base past vCrit
/// (pnjlim engages from a cold start).
#[test]
fn t1_hard_saturated_switch_matches_the_transport_equations() {
    let m = Model { is: 1e-14, bf: 100.0, br: 1.0, va: 0.0 };
    // About 14 mA into the base through 1 kohm, about 150 mA through 100 ohm.
    let p = program(5, vec![source(0, 1, 0, 15.0), resistor(1, 1, 3, 100.0), source(2, 2, 0, 15.0), resistor(3, 2, 4, 1e3), bjt(kinds::BJT_NPN, 4, 3, 4, 0, m)]);
    let e = Engine::load(&p).expect("the program loads");
    let x = newton([0.1, 0.78], |x| {
        let (vc, vb) = (x[0], x[1]);
        let (ic, ib) = em(m, 1.0, vc, vb, 0.0);
        [(15.0 - vc) / 100.0 - ic - G_SHUNT * vc, (15.0 - vb) / 1e3 - ib - G_SHUNT * vb]
    });
    let v = e.voltages();
    assert!((v[3] - x[0]).abs() <= w0v(x[0]) && (v[4] - x[1]).abs() <= w0v(x[1]), "collector {} ({}), base {} ({})", v[3], x[0], v[4], x[1]);
    assert!(v[3] < 0.1, "saturated: Vce {}", v[3]);
}

/// A transistor sinking an RC collector: the collector's 1 uF charging from
/// 0 V toward the active point, at six host cadences, within W0 of RK4.
#[test]
fn t1_collector_rc_transient_six_cadences() {
    let (vcc, rb, rc, cap) = (5.0, 220e3, 1e3, 1e-6);
    for (kind, m, pol) in [(kinds::BJT_NPN, CATALOG_NPN, 1.0), (kinds::BJT_PNP, CATALOG_PNP, -1.0)] {
        let s = pol * vcc;
        let base = |vc: f64| newton([pol * 0.65], |x| [(s - x[0]) / rb - em(m, pol, vc, x[0], 0.0).1 - G_SHUNT * x[0]])[0];
        let dv = |vc: f64| {
            let vb = base(vc);
            ((s - vc) / rc - em(m, pol, vc, vb, 0.0).0 - G_SHUNT * vc) / cap
        };
        let t_end = 5e-3;
        let n = 20_000;
        let h = t_end / n as f64;
        let mut truth = vec![(0.0, 0.0)];
        let mut vc = 0.0;
        for k in 0..n {
            let (k1, k2) = (dv(vc), dv(vc + 0.5 * h * dv(vc)));
            let k3 = dv(vc + 0.5 * h * k2);
            let k4 = dv(vc + h * k3);
            vc += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            truth.push(((k + 1) as f64 * h, vc));
        }
        let at = |t: f64| {
            let i = ((t / h).floor() as usize).min(n - 1);
            let (t0, v0) = truth[i];
            let (t1, v1) = truth[i + 1];
            v0 + (v1 - v0) * (t - t0) / (t1 - t0)
        };
        // Nodes: 1 supply, 2 base, 3 collector.
        let p = program(4, vec![source(0, 1, 0, s), resistor(1, 1, 2, rb), resistor(2, 1, 3, rc), Device { kind: kinds::CAPACITOR, component_index: 3, pins: vec![pin(3), pin(0)], params: vec![cap, 0.0, 0.0], blob: vec![] }, bjt(kind, 4, 3, 2, 0, m)]);
        for host in HOST_CADENCES {
            let mut e = Engine::load(&p).expect("the program loads");
            let mut t = e.time();
            let mut worst: f64 = 0.0;
            while t < t_end {
                t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
                e.advance(t).expect("the board advances");
                let want = at(t);
                let off = (e.voltages()[3] - want).abs() / w0v(want);
                worst = worst.max(off);
                assert!(off <= 1.0, "kind {kind} host {host}: at {t:e} collector {} V, RK4 {want} V ({off:.2} W0)", e.voltages()[3]);
            }
            println!("kind {kind} host {host}: worst {worst:.3} W0, end {} V", e.voltages()[3]);
        }
    }
}

/// A PNP whose emitter sits on a 5 V rail over a base that starts at 0 V:
/// the cold start's 5 V junction is past the hard clamp, where the law's
/// Jacobian is constant (`start` puts it at vCrit). The static stage and the
/// same stage with a collector capacitor both load, and the static one sits
/// on the independent Newton's point.
#[test]
fn t1_pnp_emitter_on_a_rail_loads_from_a_cold_base() {
    let m = CATALOG_PNP;
    // Nodes: 1 rail, 2 bias, 3 base, 4 collector.
    let devices = vec![source(0, 1, 0, 5.0), source(1, 2, 0, 3.0), resistor(2, 2, 3, 100e3), resistor(3, 4, 0, 1e3), bjt(kinds::BJT_PNP, 4, 4, 3, 1, m)];
    let e = Engine::load(&program(5, devices.clone())).expect("the static stage loads");
    let x = newton([4.3, 1.0], |x| {
        let (vb, vc) = (x[0], x[1]);
        let (ic, ib) = em(m, -1.0, vc, vb, 5.0);
        [(3.0 - vb) / 100e3 - ib - G_SHUNT * vb, -ic - vc / 1e3 - G_SHUNT * vc]
    });
    let v = e.voltages();
    assert!((v[3] - x[0]).abs() <= w0v(x[0]) && (v[4] - x[1]).abs() <= w0v(x[1]), "base {} ({}), collector {} ({})", v[3], x[0], v[4], x[1]);
    let mut with_cap = devices;
    with_cap.push(Device { kind: kinds::CAPACITOR, component_index: 5, pins: vec![pin(4), pin(0)], params: vec![1e-6, 0.0, 0.0], blob: vec![] });
    let mut e = Engine::load(&program(5, with_cap)).expect("the stage with a collector capacitor loads");
    e.advance(1e-3).expect("and advances");
}

/// W3-T2c: `transistor_overcurrent` (classic SC:690-731) on the core. The low-side
/// NPN switch of engine-warnings.test.ts (5 V, rc 3.3 ohm, rb 100 ohm, the catalog
/// NPN) carries about 1.45 A against `i_c_max` 0.6 A: the warning latches on channel
/// 1 after 1e-4 s of dwell (`since` 1e-4, the integral crossing at the dwell from the
/// load), with `value` the collector current and `limit` the rating, and the solved
/// trajectory is the same float as without a rating. At rc 9 ohm (about 0.54 A) and
/// with no rating it stays silent.
#[test]
fn t2c_transistor_overcurrent_latches_after_the_dwell_and_changes_nothing() {
    let rated = |rc: f64, limit: f64| {
        let mut q = bjt(kinds::BJT_NPN, 3, 2, 3, 0, CATALOG_NPN);
        q.params[kinds::bjt_param::I_C_MAX] = limit;
        program(4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, rc), resistor(2, 1, 3, 100.0), q])
    };
    let run = |p: &Program, t: f64| {
        let mut e = Engine::load(p).expect("the program loads");
        let mut k = 1;
        while (k as f64) * 1e-5 <= t + 1e-12 {
            e.advance(k as f64 * 1e-5).expect("advances");
            k += 1;
        }
        let w = e.records(1).expect("channel 1").to_vec();
        (e.voltages().to_vec(), e.currents().to_vec(), w)
    };
    let (v_on, i_on, w_on) = run(&rated(3.3, 0.6), 2e-3);
    let (v_off, i_off, w_off) = run(&rated(3.3, 0.0), 2e-3);
    let ic = i_on[3];
    assert!(ic > 1.3 && ic < 1.6, "Ic {ic}");
    assert_eq!(w_off, Vec::<f64>::new(), "no rating, no warning");
    assert_eq!(w_on.len(), 7, "one record: {w_on:?}");
    let [device, code, pin, since, value, limit, aux] = w_on[..] else { unreachable!() };
    assert_eq!((device, code, pin, aux), (3.0, 1.0, -1.0, 0.0));
    assert!((since - 1e-4).abs() <= 1e-5, "since {since}");
    assert!((value - ic).abs() <= w0i(ic), "value {value} vs Ic {ic}");
    assert_eq!(limit, 0.6);
    assert_eq!(v_on, v_off, "the warning changes no voltage");
    assert_eq!(i_on, i_off, "nor any current");
    let (_, i_90, w_90) = run(&rated(9.0, 0.6), 5e-3);
    assert!(i_90[3] > 0.5 && i_90[3] < 0.6, "Ic {}", i_90[3]);
    assert_eq!(w_90, Vec::<f64>::new(), "silent at ~90 %");
}

/// W3-T2d: a converged solve satisfies KCL. Fixture 128's saturated high-side
/// PNP (emitter on the 12 V rail, base pulled to 7 V through 10 kohm, 1 kohm
/// collector load) and the NPN switch lifted 12 V (emitter on a 12 V source,
/// base driven from 17 V, 1 kohm collector load from 24 V), plus that NPN at
/// ground as the control: at the core's own published voltages the device law
/// leaves a KCL residual within W0 current at every unknown node, the scale the
/// largest branch current at that node. Static, and stepped (a 1 nF collector
/// capacitor, settled after 1000 time constants). The residual must not grow
/// with node potential: a voltage-only Newton stop at 1e-3 |v| lets a 12 V
/// junction partition stop a whole millivolt short.
#[test]
fn t2d_kcl_residual_within_w0_at_every_converged_point_at_high_node_potential() {
    // (label, kind, model, polarity, lift, emitter V, base drive V, collector supply V or None for ground return)
    let cases: [(&str, u32, Model, f64, f64); 3] = [("pnp at the 12 V rail", kinds::BJT_PNP, CATALOG_PNP, -1.0, 12.0), ("npn lifted 12 V", kinds::BJT_NPN, CATALOG_NPN, 1.0, 12.0), ("npn at ground", kinds::BJT_NPN, CATALOG_NPN, 1.0, 0.0)];
    let mut worst = 0.0f64;
    for (label, kind, m, pol, lift) in cases {
        for stepped in [false, true] {
            // Nodes: 1 emitter, 2 base drive, 3 base, 4 collector, 5 collector supply.
            // PNP: emitter 12 V, drive 7 V, collector load to ground (supply node 5 at 0 V).
            // NPN: emitter `lift`, drive lift + 5 V, collector load to lift + 12 V.
            let (ve, vd, vs) = if pol < 0.0 { (12.0, 7.0, 0.0) } else { (lift, lift + 5.0, lift + 12.0) };
            let mut devices = vec![source(0, 1, 0, ve), source(1, 2, 0, vd), source(2, 5, 0, vs), resistor(3, 2, 3, 10e3), resistor(4, if pol < 0.0 { 0 } else { 5 }, 4, 1e3), bjt(kind, 5, 4, 3, 1, m)];
            if stepped {
                devices.push(Device { kind: kinds::CAPACITOR, component_index: 6, pins: vec![pin(4), pin(0)], params: vec![1e-9, 0.0, 0.0], blob: vec![] });
            }
            if pol < 0.0 {
                // Fixture 128's second stage on the same rail: q2's divider-biased common emitter
                // (nodes 6 base, 7 collector, 8 emitter).
                devices.extend([resistor(7, 0, 6, 47e3), resistor(8, 6, 1, 10e3), resistor(9, 7, 0, 4.7e3), resistor(10, 1, 8, 1e3), bjt(kind, 11, 7, 6, 8, m)]);
            }
            let mut e = Engine::load(&program(9, devices)).expect("the program loads");
            if stepped {
                e.advance(1e-3).expect("advances");
            }
            let v = e.voltages();
            let (ic, ib) = em(m, pol, v[4], v[3], v[1]);
            let (i_rb, i_rc) = ((v[2] - v[3]) / 10e3, (v[5] - v[4]) / 1e3);
            // KCL into each unknown node (the solver's 1e-12 S shunt included).
            let base = i_rb - ib - G_SHUNT * v[3];
            let collector = i_rc - ic - G_SHUNT * v[4];
            let mut fail = Vec::new();
            for (name, r, scale) in [("base", base, i_rb.abs().max(ib.abs())), ("collector", collector, i_rc.abs().max(ic.abs()))] {
                worst = worst.max(r.abs() / w0i(scale));
                if r.abs() > w0i(scale) {
                    fail.push(format!("{name} residual {r:e} A > W0 {:e} A ({:.2} W0)", w0i(scale), r.abs() / w0i(scale)));
                }
            }
            println!("t2d {label} stepped={stepped}: Vb {} Vc {} Ic {ic:e} base residual {base:e} collector residual {collector:e}", v[3], v[4]);
            assert!(fail.is_empty(), "{label} (stepped {stepped}): {}", fail.join("; "));
        }
    }
    // Fixture 128 itself, in its compiled node order (1 drive, 2 q1 base, 3 rail, 4 q1 collector, 5 q2 base,
    // 6 q2 collector, 7 q2 emitter), the drive a DC 7 V source or the fixture's pulse (low from 2.5 ms), with
    // its resistor rating records.
    for pulsed in [false, true] {
        let m = CATALOG_PNP;
        let drive = if pulsed {
            Device { kind: kinds::PULSE_SOURCE, component_index: 1, pins: vec![pin(1), pin(0)], params: vec![12.0, 7.0, 0.0025, 1e-6, 1e-6, 0.005, 0.01], blob: vec![0.0] }
        } else {
            source(1, 1, 0, 7.0)
        };
        let mut devices = vec![source(0, 3, 0, 12.0), drive, resistor(2, 1, 2, 10e3), resistor(3, 4, 0, 1e3), bjt(kinds::BJT_PNP, 4, 4, 2, 3, m), resistor(5, 0, 5, 47e3), resistor(6, 5, 3, 10e3), resistor(7, 6, 0, 4.7e3), resistor(8, 7, 3, 1e3), bjt(kinds::BJT_PNP, 9, 6, 5, 7, m)];
        for (dev, r) in [(2, 10e3), (3, 1e3), (5, 47e3), (6, 10e3), (7, 4.7e3), (8, 1e3)] {
            devices.push(Device { kind: kinds::RATING, component_index: 10, pins: vec![], params: vec![dev as f64, 0.25, r], blob: vec![] });
        }
        let mut e = Engine::load(&Program { digital_slot_count: 1, ..program(8, devices) }).expect("fixture 128 loads");
        let samples: &[f64] = if pulsed { &[1e-5, 7.5e-3, 15e-3] } else { &[0.0] };
        for &t in samples {
            if t > 0.0 {
                e.advance(t).expect("advances");
            }
            let v = e.voltages();
            let (ic, ib) = em(m, -1.0, v[4], v[2], v[3]);
            let (i_rb, i_rc) = ((v[1] - v[2]) / 10e3, -v[4] / 1e3);
            let base = i_rb - ib - G_SHUNT * v[2];
            let collector = i_rc - ic - G_SHUNT * v[4];
            println!("t2d fixture 128 pulsed={pulsed} t={t}: Vdrive {} Vb {} Vc {} Ic {ic:e} core Iq1 {:e} base residual {base:e} collector residual {collector:e}", v[1], v[2], v[4], e.currents()[4]);
            for (name, r, scale) in [("base", base, i_rb.abs().max(ib.abs())), ("collector", collector, i_rc.abs().max(ic.abs()))] {
                worst = worst.max(r.abs() / w0i(scale));
                assert!(r.abs() <= w0i(scale), "fixture 128 (pulsed {pulsed}, t {t}): {name} residual {r:e} A > W0 {:e} A ({:.2} W0)", w0i(scale), r.abs() / w0i(scale));
            }
        }
    }
    println!("t2d worst residual {worst:.4} W0");
}
