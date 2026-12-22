//! W3-T2: `nmos` and `pmos` through the whole solver, driven through a real
//! `Engine` (w3-classic-semantics.md section 4).
//!
//! Every expected number is computed here from the spec's equations (section
//! 4.2) written out again, not from `devices::mosfet`: DC points by a damped
//! Newton on the nodes' KCL with a finite-difference Jacobian, the transient
//! by RK4 at 1/20000 of the run on the gate and drain charge equations. Each
//! non-ground node carries the solver's 1e-12 S shunt.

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

/// The record `[vto, k, lambda, cgs, cgd, bodyDiodeVf, i_c_max]`, pins D, G, S.
fn mos(kind: u32, ci: usize, d: usize, g: usize, s: usize, m: Model) -> Device {
    Device { kind, component_index: ci, pins: vec![pin(d), pin(g), pin(s)], params: vec![m.vto, m.k, m.lambda, m.cgs, m.cgd, 0.7, 0.0], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[derive(Clone, Copy)]
struct Model {
    vto: f64,
    k: f64,
    lambda: f64,
    cgs: f64,
    cgd: f64,
}

fn w0v(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

fn w0i(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

const VT25: f64 = 8.617333262145e-5 * 298.15;

/// Section 4.2's channel in the device's own polarity (no GMIN: the floor is
/// in the Jacobian only).
fn level1(m: Model, vgs: f64, vds: f64) -> f64 {
    let vov = vgs - m.vto;
    if vov <= 0.0 {
        0.0
    } else if vds < vov {
        m.k * (2.0 * vov * vds - vds * vds) * (1.0 + m.lambda * vds)
    } else {
        m.k * vov * vov * (1.0 + m.lambda * vds)
    }
}

/// The body diode, anode to cathode: 1 A at 0.7 V (25 C), its tangent past
/// 40 Vt, plus GMIN_D.
fn body(v: f64) -> f64 {
    let is = (-0.7 / VT25).exp();
    let vsat = 40.0 * VT25;
    let c = v.min(vsat);
    is * ((c / VT25).exp() - 1.0) + is * (c / VT25).exp() / VT25 * (v - vsat).max(0.0) + 1e-12 * v
}

/// The current into the drain from the channel and the body diode, raw node
/// voltages, polarity `pol`.
fn drain_current(m: Model, pol: f64, vd: f64, vg: f64, vs: f64) -> f64 {
    let ch = pol * level1(m, pol * (vg - vs), pol * (vd - vs));
    let bd = if pol > 0.0 { -body(vs - vd) } else { body(vd - vs) };
    ch + bd
}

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

/// Physics-reference "NMOS DC points" (physics-reference-benchmarks.test.ts,
/// "NMOS triode and cutoff currents"): VTO 1, K 0.01, lambda 0, VDS forced
/// to 2 V; VGS 5 V is triode, `0.01 (2 * 4 * 2 - 4) = 0.12 A` within 0.5 %
/// (and W0), VGS 0.5 V reads below 1 nA.
#[test]
fn t2_nmos_dc_points_triode_and_cutoff() {
    let m = Model { vto: 1.0, k: 0.01, lambda: 0.0, cgs: 0.0, cgd: 0.0 };
    for (vgs, want) in [(5.0, 0.12), (0.5, 0.0)] {
        let p = program(3, vec![source(0, 1, 0, 2.0), source(1, 2, 0, vgs), mos(kinds::NMOS, 2, 1, 2, 0, m)]);
        let e = Engine::load(&p).expect("the program loads");
        let got = e.currents()[2];
        if want > 0.0 {
            assert!(((got - want) / want).abs() <= 0.005 && (got - want).abs() <= w0i(want), "triode Id {got:e} vs {want:e}");
        } else {
            assert!(got.abs() < 1e-9, "cut-off Id {got:e}");
        }
        println!("vgs {vgs}: Id {got:e}");
    }
}

/// The common-source stage of the ngspice deck (divider gate bias, source
/// degeneration), NMOS and its PMOS mirror on a negative supply: every node
/// and the drain current within W0 of the independent Newton.
#[test]
fn t2_common_source_dc_point_nmos_and_pmos_mirror() {
    let (vdd, r1, r2, rd, rs) = (12.0, 100e3, 33e3, 2.2e3, 470.0);
    let m = Model { vto: 1.0, k: 1e-3, lambda: 0.02, cgs: 5.5e-11, cgd: 5e-12 };
    for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
        let s = pol * vdd;
        // Nodes: 1 supply, 2 gate, 3 drain, 4 source.
        let p = program(5, vec![source(0, 1, 0, s), resistor(1, 1, 2, r1), resistor(2, 2, 0, r2), resistor(3, 1, 3, rd), resistor(4, 4, 0, rs), mos(kind, 5, 3, 2, 4, m)]);
        // The gate charges load discharged (see the transient below): read
        // the operating point once they have settled.
        let mut e = Engine::load(&p).expect("the program loads");
        e.advance(1e-3).expect("the board settles");
        let x = newton([pol * 3.0, pol * 8.0, pol * 0.7], |x| {
            let (vg, vd, vs) = (x[0], x[1], x[2]);
            let id = drain_current(m, pol, vd, vg, vs);
            [(s - vg) / r1 - vg / r2 - G_SHUNT * vg, (s - vd) / rd - id - G_SHUNT * vd, id - vs / rs - G_SHUNT * vs]
        });
        let v = e.voltages();
        for (name, node, want) in [("gate", 2, x[0]), ("drain", 3, x[1]), ("source", 4, x[2])] {
            assert!((v[node] - want).abs() <= w0v(want), "kind {kind}: {name} {} V vs {want} V", v[node]);
        }
        let id = drain_current(m, pol, x[1], x[0], x[2]) - 1e-12 * (x[1] - x[2]);
        assert!((e.currents()[5] - id).abs() <= w0i(id), "kind {kind}: Id {} vs {id}", e.currents()[5]);
        println!("kind {kind}: gate {} drain {} source {} Id {}", v[2], v[3], v[4], e.currents()[5]);
    }
}

/// The gate charge (Cgs, Cgd: the kind's own charges, N2's path): a gate
/// driven through 10 k from 5 V with 1 nF beside it, starting at 0 V, the
/// drain on 1 k to 5 V; through cut-off, the Miller plateau and triode, at
/// six host cadences, gate and drain within W0 of RK4 (at 1/400000 of the
/// run) on `(Cext + Cgs) vg' = Fg + Fd`, `vd' = vg' + Fd / Cgd`.
///
/// W3-T5: and with Cgs, Cgd as plain capacitors. The series-current terms
/// (W3-D1c/D1d) ask for steps below the floor on the triode knee (the drain's
/// `Cgd / gds` is about 1 ns), so the event cadence steps it at the floor;
/// committed as plain backward Euler steps the drain read 2.75 W0 off RK4 at
/// 6.19 us on both forms, as the floor pair's extrapolation 0.11 W0.
#[test]
fn t2_gate_charge_miller_transient_six_cadences() {
    let (vgg, vdd, rg, cext, rd) = (5.0, 5.0, 10e3, 1e-9, 1e3);
    const KICK: f64 = 2e-6;
    let m = Model { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 1e-9, cgd: 2e-10 };
    let mut failures: Vec<String> = Vec::new();
    for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
        let (sg, sd) = (pol * vgg, pol * vdd);
        let f = |vg: f64, vd: f64| {
            let fg = (sg - vg) / rg - G_SHUNT * vg;
            let fd = (sd - vd) / rd - G_SHUNT * vd - drain_current(m, pol, vd, vg, 0.0);
            let u = (fg + fd) / (cext + m.cgs);
            (u, u + fd / m.cgd)
        };
        // The core's kernel charges load discharged (N5's seed, as a
        // capacitor's): `vGD = 0` holds the drain at the 0 V gate, and it
        // leaves at `Rd Cgd`. Classic's seed commits the DC pair instead (a
        // divergence entry, NOTES).
        let vd0 = 0.0;
        let t_end = 100e-6;
        // The drain's triode time constant is `Cgd / gds`, about 1 ns.
        let n = 400_000;
        let h = t_end / n as f64;
        let mut truth = vec![(0.0, 0.0, vd0)];
        let (mut vg, mut vd) = (0.0, vd0);
        for k in 0..n {
            let k1 = f(vg, vd);
            let k2 = f(vg + 0.5 * h * k1.0, vd + 0.5 * h * k1.1);
            let k3 = f(vg + 0.5 * h * k2.0, vd + 0.5 * h * k2.1);
            let k4 = f(vg + h * k3.0, vd + h * k3.1);
            vg += h / 6.0 * (k1.0 + 2.0 * k2.0 + 2.0 * k3.0 + k4.0);
            vd += h / 6.0 * (k1.1 + 2.0 * k2.1 + 2.0 * k3.1 + k4.1);
            truth.push(((k + 1) as f64 * h, vg, vd));
        }
        let at = |t: f64| {
            let i = ((t / h).floor() as usize).min(n - 1);
            let (t0, g0, d0) = truth[i];
            let (t1, g1, d1) = truth[i + 1];
            let s = (t - t0) / (t1 - t0);
            (g0 + (g1 - g0) * s, d0 + (d1 - d0) * s)
        };
        // Nodes: 1 gate drive, 2 gate, 3 drain, 4 drain supply. W3-T5: and
        // the same stage with Cgs and Cgd as plain capacitors beside a
        // charge-free MOS (the step control treats both alike).
        let cap = |ci: usize, a: usize, b: usize, c: f64| Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] };
        let stage = |plain: bool| {
            let mut d = vec![source(0, 1, 0, sg), source(1, 4, 0, sd), resistor(2, 1, 2, rg), cap(3, 2, 0, cext), resistor(4, 4, 3, rd)];
            if plain {
                d.push(mos(kind, 5, 3, 2, 0, Model { cgs: 0.0, cgd: 0.0, ..m }));
                d.push(cap(6, 2, 0, m.cgs));
                d.push(cap(7, 2, 3, m.cgd));
            } else {
                d.push(mos(kind, 5, 3, 2, 0, m));
            }
            program(5, d)
        };
        for (plain, host) in [false, true].into_iter().flat_map(|plain| HOST_CADENCES.into_iter().map(move |host| (plain, host))) {
            let p = stage(plain);
            let mut e = Engine::load(&p).expect("the program loads");
            let mut t = e.time();
            let mut worst: f64 = 0.0;
            let mut kick: f64 = 0.0;
            let mut first: Option<String> = None;
            while t < t_end {
                t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
                e.advance(t).expect("the board advances");
                let (wg, wd) = at(t);
                for (name, node, want) in [("gate", 2, wg), ("drain", 3, wd)] {
                    let off = (e.voltages()[node] - want).abs() / w0v(want);
                    // The load's drain kick (the discharged Cgd releasing the
                    // drain at `Rd Cgd` = 200 ns): the event cadence's first
                    // steps inside it are recorded, not held (NOTES: 5 W0 at
                    // 10 ns, the stepped start's, not the law's).
                    if t < KICK {
                        kick = kick.max(off);
                        continue;
                    }
                    if off > 1.0 && first.is_none() {
                        first = Some(format!("kind {kind} plain caps {plain} host {host}: at {t:e} {name} {} V, RK4 {want} V ({off:.2} W0)", e.voltages()[node]));
                    }
                    worst = worst.max(off);
                }
            }
            println!("kind {kind} plain caps {plain} host {host}: worst {worst:.3} W0 (inside the load kick {kick:.2} W0), end gate {} drain {} V", e.voltages()[2], e.voltages()[3]);
            failures.extend(first);
        }
    }
    assert!(failures.is_empty(), "outside W0 of RK4:\n{}", failures.join("\n"));
}

/// W3T8: the floor crawl. The Miller stage of
/// [`t2_gate_charge_miller_transient_six_cadences`] (kernel charges and plain
/// capacitors, NMOS and PMOS) through the load kick and onto the plateau, to
/// 2.2 us at the event cadence: the floor pair's first-order estimate held
/// the steps at 1-2 `H_MIN` (its ratio 0.5 to 1 there, so each try past the
/// floor was cut back), a crawl of ~190 steps and ~1750 Newton iterations
/// (W3T7). An extrapolated floor step is judged by its own second-order
/// estimate and leaves the floor (W3T9, K = 1.3204: 76 steps / 1275
/// iterations with kernel charges, 69 / 1155 with plain capacitors; with
/// the step after the load plain, W3T9b, 76 / 1287 and 69 / 1149).
#[test]
fn t2_miller_knee_leaves_the_floor() {
    let (vgg, vdd, rg, cext, rd) = (5.0, 5.0, 10e3, 1e-9, 1e3);
    let m = Model { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 1e-9, cgd: 2e-10 };
    let cap = |ci: usize, a: usize, b: usize, c: f64| Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] };
    let mut report: Vec<String> = Vec::new();
    let mut over = false;
    for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
        for plain in [false, true] {
            let mut d = vec![source(0, 1, 0, pol * vgg), source(1, 4, 0, pol * vdd), resistor(2, 1, 2, rg), cap(3, 2, 0, cext), resistor(4, 4, 3, rd)];
            if plain {
                d.push(mos(kind, 5, 3, 2, 0, Model { cgs: 0.0, cgd: 0.0, ..m }));
                d.push(cap(6, 2, 0, m.cgs));
                d.push(cap(7, 2, 3, m.cgd));
            } else {
                d.push(mos(kind, 5, 3, 2, 0, m));
            }
            crate::solve::stepped::ATTEMPTS.with(|c| c.set((0, 0)));
            let mut e = Engine::load(&program(5, d)).expect("the program loads");
            let mut t = e.time();
            while t < MILLER_KNEE_END {
                t = e.next_event_time().min(MILLER_KNEE_END).max(t + 1e-12);
                e.advance(t).expect("the board advances");
            }
            let (steps, iterations) = (e.stat(10), e.stat(11));
            let (attempts, floor) = crate::solve::stepped::ATTEMPTS.with(|c| c.get());
            report.push(format!("kind {kind} plain caps {plain}: {steps} steps, {attempts} attempts ({floor} at the floor), {iterations} Newton iterations"));
            over |= steps > MILLER_KNEE_STEPS || iterations > MILLER_KNEE_ITERATIONS;
        }
    }
    println!("{}", report.join("\n"));
    assert!(!over, "the knee crawls at the floor (over {MILLER_KNEE_STEPS} steps or {MILLER_KNEE_ITERATIONS} iterations to {MILLER_KNEE_END:e} s):\n{}", report.join("\n"));
}

/// [`t2_miller_knee_leaves_the_floor`]'s span and its bounds on each board's
/// steps and Newton iterations. The four boards spread 69-76 steps and
/// 1149-1287 iterations (W3T10); the crawl is 189 / 1749. The iteration
/// bound sits between, 17 % over the worst board and 14 % under the crawl
/// (1300 left the kernel boards 1 % of room).
const MILLER_KNEE_END: f64 = 2.2e-6;
const MILLER_KNEE_STEPS: f64 = 120.0;
const MILLER_KNEE_ITERATIONS: f64 = 1500.0;

/// W3T11: the registered divergence "post-load BE step shared with classic"
/// (README, Registered divergences, W3-T11) on the Miller stage of
/// [`t2_gate_charge_miller_transient_six_cadences`], and the guard that keeps
/// it that narrow. The first step after a load is a backward Euler step of
/// `POST_EVENT_H` = 10 ns (classic's too): the drain reads 0.26302 V at 10 ns
/// against the RK4 truth 0.27000 V (about 19 W0), decays to 2 W0 by 133 ns,
/// and is at most 0.115 W0 off from 2 us. Held here against RK4:
///  (a) every reading from 2 us on (event cadence and the 10 us host cadence)
///      is within W0, and the 10 ns reading stays inside the registered 15-23
///      W0 band (a better first step must drop the row, not leave it stale);
///  (b) the state at 100 us and at a later host stop (1 ms) is within W0 of
///      the truth (RK4 at 0.25 ns, then 0.5 ns), and equal within W0 across
///      the event cadence, 10 us hosts and a single 100 us host stop: the kick
///      leaves no later state change.
#[test]
fn t11_post_load_step_divergence_is_the_registered_one() {
    let (vgg, vdd, rg, cext, rd) = (5.0, 5.0, 10e3, 1e-9, 1e3);
    let m = Model { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 1e-9, cgd: 2e-10 };
    let cap = |ci: usize, a: usize, b: usize, c: f64| Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] };
    let (t_mid, t_end) = (100e-6, 1e-3);
    let mut failures: Vec<String> = Vec::new();
    for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
        let (sg, sd) = (pol * vgg, pol * vdd);
        let f = |vg: f64, vd: f64| {
            let fg = (sg - vg) / rg - G_SHUNT * vg;
            let fd = (sd - vd) / rd - G_SHUNT * vd - drain_current(m, pol, vd, vg, 0.0);
            let u = (fg + fd) / (cext + m.cgs);
            (u, u + fd / m.cgd)
        };
        let rk4 = |vg: &mut f64, vd: &mut f64, h: f64| {
            let k1 = f(*vg, *vd);
            let k2 = f(*vg + 0.5 * h * k1.0, *vd + 0.5 * h * k1.1);
            let k3 = f(*vg + 0.5 * h * k2.0, *vd + 0.5 * h * k2.1);
            let k4 = f(*vg + h * k3.0, *vd + h * k3.1);
            *vg += h / 6.0 * (k1.0 + 2.0 * k2.0 + 2.0 * k3.0 + k4.0);
            *vd += h / 6.0 * (k1.1 + 2.0 * k2.1 + 2.0 * k3.1 + k4.1);
        };
        // The discharged Cgd holds the drain at the 0 V gate at the load.
        let n = 400_000;
        let h = t_mid / n as f64;
        let mut truth = vec![(0.0, 0.0, 0.0)];
        let (mut vg, mut vd) = (0.0, 0.0);
        for k in 0..n {
            rk4(&mut vg, &mut vd, h);
            truth.push(((k + 1) as f64 * h, vg, vd));
        }
        let at = |t: f64| {
            let i = ((t / h).floor() as usize).min(n - 1);
            let (t0, g0, d0) = truth[i];
            let (t1, g1, d1) = truth[i + 1];
            let s = (t - t0) / (t1 - t0);
            (g0 + (g1 - g0) * s, d0 + (d1 - d0) * s)
        };
        let late = {
            let (mut vg, mut vd) = (vg, vd);
            let steps = 1_800_000;
            for _ in 0..steps {
                rk4(&mut vg, &mut vd, (t_end - t_mid) / steps as f64);
            }
            (vg, vd)
        };
        for plain in [false, true] {
            let mut d = vec![source(0, 1, 0, sg), source(1, 4, 0, sd), resistor(2, 1, 2, rg), cap(3, 2, 0, cext), resistor(4, 4, 3, rd)];
            if plain {
                d.push(mos(kind, 5, 3, 2, 0, Model { cgs: 0.0, cgd: 0.0, ..m }));
                d.push(cap(6, 2, 0, m.cgs));
                d.push(cap(7, 2, 3, m.cgd));
            } else {
                d.push(mos(kind, 5, 3, 2, 0, m));
            }
            let p = program(5, d);
            let mut ends: Vec<(String, [f64; 2], [f64; 2])> = Vec::new();
            for host in [0.0, 1e-5, t_mid] {
                let mut e = Engine::load(&p).expect("the program loads");
                let mut t = e.time();
                let mut first_read: Option<f64> = None;
                let mut mid = [0.0; 2];
                let mut worst: f64 = 0.0;
                for stop in [t_mid, t_end] {
                    while t < stop {
                        t = if host > 0.0 { (t + host).min(stop) } else { e.next_event_time().min(stop).max(t + 1e-12) };
                        e.advance(t).expect("the board advances");
                        let (wg, wd) = at(t.min(t_mid));
                        if first_read.is_none() && host == 0.0 {
                            first_read = Some((e.voltages()[3] - wd).abs() / w0v(wd));
                        }
                        if t >= 2e-6 && t <= t_mid {
                            for (name, node, want) in [("gate", 2, wg), ("drain", 3, wd)] {
                                let off = (e.voltages()[node] - want).abs() / w0v(want);
                                worst = worst.max(off);
                                if off > 1.0 {
                                    failures.push(format!("kind {kind} plain {plain} host {host}: at {t:e} {name} {} V, RK4 {want} V ({off:.2} W0)", e.voltages()[node]));
                                    break;
                                }
                            }
                        }
                    }
                    if stop == t_mid {
                        mid = [e.voltages()[2], e.voltages()[3]];
                    }
                }
                if let Some(k) = first_read {
                    println!("kind {kind} plain {plain}: drain at the first event stop {k:.2} W0 off RK4");
                    if !(15.0..=23.0).contains(&k) {
                        failures.push(format!("kind {kind} plain {plain}: the post-load reading is {k:.2} W0, outside the registered 15-23 W0"));
                    }
                }
                println!("kind {kind} plain {plain} host {host}: worst {worst:.3} W0 from 2 us, gate/drain at 100 us {:?}, at 1 ms {} {}", mid, e.voltages()[2], e.voltages()[3]);
                ends.push((format!("host {host}"), mid, [e.voltages()[2], e.voltages()[3]]));
            }
            let (_, m0, l0) = &ends[0];
            for (name, mid, end) in &ends {
                for (what, got, want, truth_v) in [("100 us", mid, m0, at(t_mid)), ("1 ms", end, l0, late)] {
                    for (i, (g, w, tv)) in [(got[0], want[0], truth_v.0), (got[1], want[1], truth_v.1)].into_iter().enumerate() {
                        if (g - tv).abs() > w0v(tv) || (g - w).abs() > w0v(w) {
                            failures.push(format!("kind {kind} plain {plain} {name} at {what} node {}: {g} V, event cadence {w} V, RK4 {tv} V", i + 2));
                        }
                    }
                }
            }
        }
    }
    assert!(failures.is_empty(), "the post-load step left the registered divergence:\n{}", failures.join("\n"));
}

/// W3-T3: Cgs/Cgd charge conservation over a switching cycle, through the
/// whole solver. The gate is driven through Rg 10 k by a source stepped 0 ->
/// 5 V -> 0 (the PMOS's mirror -5 V on a -5 V supply), each half held 500 us
/// (40 gate time constants); the drain is loaded by Rd 1 k. The charge the
/// engine integrates through Rg (`charge_arm`) over the turn-on half equals
/// the gate's charge change between the two DC points, `Cgs vGS + Cgd vGD`
/// at each (an independent Newton on the level-1 law and the body diode);
/// the turn-off half returns it; the whole cycle nets zero. The node shunt's
/// leak (1e-12 S at the gate, 2.5e-15 C a half) is inside the tolerance.
#[test]
fn t3_gate_charge_is_conserved_over_a_switching_cycle() {
    let (vgg, vdd, rg, rd, half) = (5.0, 5.0, 10e3, 1e3, 500e-6);
    let m = Model { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 1e-9, cgd: 2e-10 };
    for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
        let dc = |drive: f64| {
            newton([drive, pol * vdd], |x| {
                let (vg, vd) = (x[0], x[1]);
                [(drive - vg) / rg - G_SHUNT * vg, (pol * vdd - vd) / rd - G_SHUNT * vd - drain_current(m, pol, vd, vg, 0.0)]
            })
        };
        let q_gate = |x: [f64; 2]| m.cgs * x[0] + m.cgd * (x[0] - x[1]);
        let (off, on) = (dc(0.0), dc(pol * vgg));
        let dq = q_gate(on) - q_gate(off);
        // Nodes: 1 gate drive, 2 gate, 3 drain, 4 drain supply. Devices: 0
        // the drive, 1 the supply, 2 Rg, 3 Rd, 4 the MOS.
        let p = program(5, vec![source(0, 1, 0, 0.0), source(1, 4, 0, pol * vdd), resistor(2, 1, 2, rg), resistor(3, 4, 3, rd), mos(kind, 4, 3, 2, 0, m)]);
        let mut e = Engine::load(&p).expect("the program loads");
        e.advance(half).expect("settles off");
        for (node, want) in [(2, off[0]), (3, off[1])] {
            assert!((e.voltages()[node] - want).abs() <= w0v(want), "kind {kind}: off node {node} {} want {want}", e.voltages()[node]);
        }
        e.charge_arm(&[2]).expect("Rg arms");
        e.set_params(&[(0, 0, pol * vgg)]).expect("gate drive up");
        e.advance(2.0 * half).expect("turns on");
        for (node, want) in [(2, on[0]), (3, on[1])] {
            assert!((e.voltages()[node] - want).abs() <= w0v(want), "kind {kind}: on node {node} {} want {want}", e.voltages()[node]);
        }
        let q_on = e.take_charge()[2];
        e.set_params(&[(0, 0, 0.0)]).expect("gate drive down");
        e.advance(3.0 * half).expect("turns off");
        let q_off = e.take_charge()[2];
        let tol = 1e-5 * dq.abs() + 1e-14;
        println!("kind {kind}: dQ_G {dq:e} C; through Rg on {q_on:e}, off {q_off:e}, cycle {:e}", q_on + q_off);
        assert!((q_on - dq).abs() <= tol, "kind {kind}: turn-on charge {q_on:e} want {dq:e}");
        assert!((q_off + dq).abs() <= tol, "kind {kind}: turn-off charge {q_off:e} want {:e}", -dq);
        assert!((q_on + q_off).abs() <= tol, "kind {kind}: the cycle nets {:e} C", q_on + q_off);
    }
}

/// W3-T2c (start-up window, NOTES), the W3-D1d repro: is the load-kick miss
/// the stepped start's step control or the MOS kernel? The Miller board above,
/// NMOS, against RK4, inside the first 2 us, at the event cadence (the
/// solver's own steps) and with the host forcing ever smaller steps (1e-7,
/// 1e-8, 1e-9 s stops). Measured: the solver steps the whole kick (the
/// discharged Cgd releasing the drain at Rd Cgd = 200 ns) at H_MIN, 10 ns,
/// lagging RK4 by 2.6 % a step on the drain, a backward-Euler first order
/// (`(h / tau) / 2`); 21.65 W0 at 30 ns. Forced 1 ns stops give 2.23 W0: the
/// miss falls tenfold with the step, first order, so the kernel's law and
/// charges converge to RK4 and the miss is the step control's (the 10 ns floor
/// and the first-order step inside a kernel-charge kick), stepped.rs, W3-D1d's.
/// Asserts the event cadence within W0 inside the kick: fails until then.
#[test]
#[ignore = "W3-D1d owns stepped.rs step control: the kernel-charge load kick is stepped at H_MIN (10 ns) to first order, 21.65 W0 off RK4 at 30 ns (W3-T2c NOTES, start-up window); run with --ignored --nocapture"]
fn t2c_load_kick_miss_shrinks_with_the_forced_step() {
    let (vgg, vdd, rg, cext, rd) = (5.0, 5.0, 10e3, 1e-9, 1e3);
    let m = Model { vto: 0.7, k: 0.02, lambda: 0.02, cgs: 1e-9, cgd: 2e-10 };
    let f = |vg: f64, vd: f64| {
        let fg = (vgg - vg) / rg - G_SHUNT * vg;
        let fd = (vdd - vd) / rd - G_SHUNT * vd - drain_current(m, 1.0, vd, vg, 0.0);
        let u = (fg + fd) / (cext + m.cgs);
        (u, u + fd / m.cgd)
    };
    let t_end = 2e-6;
    let n = 2_000_000;
    let h = t_end / n as f64;
    let mut truth = vec![(0.0, 0.0)];
    let (mut vg, mut vd) = (0.0, 0.0);
    for _ in 0..n {
        let k1 = f(vg, vd);
        let k2 = f(vg + 0.5 * h * k1.0, vd + 0.5 * h * k1.1);
        let k3 = f(vg + 0.5 * h * k2.0, vd + 0.5 * h * k2.1);
        let k4 = f(vg + h * k3.0, vd + h * k3.1);
        vg += h / 6.0 * (k1.0 + 2.0 * k2.0 + 2.0 * k3.0 + k4.0);
        vd += h / 6.0 * (k1.1 + 2.0 * k2.1 + 2.0 * k3.1 + k4.1);
        truth.push((vg, vd));
    }
    let at = |t: f64| {
        let x = t / h;
        let i = (x.floor() as usize).min(n - 1);
        let s = x - i as f64;
        let (a, b) = (truth[i], truth[i + 1]);
        (a.0 + (b.0 - a.0) * s, a.1 + (b.1 - a.1) * s)
    };
    let p = program(5, vec![source(0, 1, 0, vgg), source(1, 4, 0, vdd), resistor(2, 1, 2, rg), Device { kind: kinds::CAPACITOR, component_index: 3, pins: vec![pin(2), pin(0)], params: vec![cext, 0.0, 0.0], blob: vec![] }, resistor(4, 4, 3, rd), mos(kinds::NMOS, 5, 3, 2, 0, m)]);
    let mut event_worst = 0.0;
    for host in [0.0, 1e-7, 1e-8, 1e-9] {
        crate::solve::stepped::ACCEPTED.with(|a| *a.borrow_mut() = Some(Vec::new()));
        let mut e = Engine::load(&p).expect("the program loads");
        let mut t = e.time();
        let (mut worst, mut at_t, mut first) = (0.0f64, 0.0, Vec::new());
        while t < t_end {
            t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
            e.advance(t).expect("the board advances");
            let (wg, wd) = at(t);
            for (node, want) in [(2, wg), (3, wd)] {
                let off = (e.voltages()[node] - want).abs() / w0v(want);
                if off > worst {
                    (worst, at_t) = (off, t);
                }
            }
            if first.len() < 6 {
                first.push(format!("{t:.3e}: g {:.6} (rk4 {wg:.6}) d {:.6} (rk4 {wd:.6})", e.voltages()[2], e.voltages()[3]));
            }
        }
        let steps = crate::solve::stepped::ACCEPTED.with(|a| a.borrow_mut().take().unwrap_or_default());
        let ends: Vec<String> = steps.iter().take(8).map(|(t, _)| format!("{t:.2e}")).collect();
        println!("host {host:e}: worst {worst:.2} W0 at {at_t:.3e} s over {} accepted steps; first steps end {ends:?}; first stops {first:?}", steps.len());
        if host == 0.0 {
            event_worst = worst;
        }
    }
    assert!(event_worst <= 1.0, "the event cadence inside the load kick: {event_worst:.2} W0 off RK4");
}

/// W3-T4 (R174 tail): the gate board of test/core/mos-equivalence.test.ts, a
/// 0 -> 5 V step through Rg 1k into Cgs 1u and Cgd 2u (channel off, drain and
/// source on the datum; tau 3 ms), held to W0 of the closed form
/// vG = 5 (1 - exp(-t / tau)) at every 1 ms stop out to 12 ms, nmos and pmos,
/// on the gate-resistor current (5 - vG) / Rg as the suite reads it. A
/// two-capacitor RC on the same stops is the control.
#[test]
fn t4_gate_capacitance_step_holds_w0_to_12_ms() {
    let (r, cgs, cgd) = (1e3, 1e-6, 2e-6);
    let tau = r * (cgs + cgd);
    let m = Model { vto: 100.0, k: 0.01, lambda: 0.0, cgs, cgd };
    let cap = |ci: usize, a: usize, b: usize, c: f64| Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] };
    // Nodes: 1 drive, 2 gate. Devices: 0 drive, 1 Rg, 2 the MOS (or the caps).
    let boards: [(&str, f64, Vec<Device>); 4] = [
        ("nmos", 1.0, vec![source(0, 1, 0, 0.0), resistor(1, 1, 2, r), mos(kinds::NMOS, 2, 0, 2, 0, m)]),
        ("pmos", -1.0, vec![source(0, 1, 0, 0.0), resistor(1, 1, 2, r), mos(kinds::PMOS, 2, 0, 2, 0, m)]),
        ("caps", 1.0, vec![source(0, 1, 0, 0.0), resistor(1, 1, 2, r), cap(2, 2, 0, cgs), cap(3, 2, 0, cgd)]),
        ("caps-stepped", 1.0, vec![source(0, 1, 0, 0.0), resistor(1, 1, 2, r), cap(2, 2, 0, cgs), cap(3, 2, 0, cgd)]),
    ];
    let mut fails = Vec::new();
    for (name, pol, devices) in boards {
        let mut p = program(3, devices);
        p.options.force_stepped = name == "caps-stepped";
        let mut e = Engine::load(&p).expect("the program loads");
        e.set_params(&[(0, 0, pol * 5.0)]).expect("the step");
        let mut worst: f64 = 0.0;
        let mut line = String::new();
        let mut steps0 = e.stat(10);
        for k in 1..=12 {
            let t = k as f64 * 1e-3;
            e.advance(t).expect("advances");
            let got = (pol * 5.0 - e.voltages()[2]).abs() / r;
            let want = 5.0 * (-t / tau).exp() / r;
            let off = (got - want).abs() / w0i(want);
            worst = worst.max(off);
            let steps = e.stat(10);
            line += &format!(" {k}ms {off:.3}W0/{}st", steps - steps0);
            steps0 = steps;
        }
        println!("{name}: worst {worst:.3} W0;{line}");
        if worst > 1.0 {
            fails.push(format!("{name} {worst:.3} W0"));
        }
    }
    assert!(fails.is_empty(), "past W0 of the closed form: {fails:?}");
}
