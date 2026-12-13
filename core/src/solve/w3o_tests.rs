//! W3-O: the op-amp kernel (`devices::opamp`) against classic's own stamp
//! (goldens from `scripts/gen-w3o-golden.ts`) and, on Rust boards, against
//! closed forms: the inverting and non-inverting amplifiers, the follower
//! (each the exact solution of the linear equations with classic's finite
//! gain and output resistance), the rail clips and current limits of the
//! wave4 cases, and an integrator's ramp.
use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::opamp::{OpAmp, GND};
use crate::devices::w3o_golden::OPAMP_ROWS;
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];
const LM358: [f64; 7] = [3.0, 32.0, 1e5, 50.0, 0.04, 0.02, 0.0007];
const MCP6002: [f64; 7] = [1.8, 6.0, 1e5, 50.0, 0.023, 0.023, 0.0002];

fn lm386_params(gain: f64) -> [f64; 7] {
    [4.0, 12.0, gain, 2.0, 0.25, 0.25, 0.004]
}

fn params_of(kind: u32, gain: f64) -> Vec<f64> {
    match kind {
        kinds::LM358 => LM358.to_vec(),
        kinds::MCP6002 => MCP6002.to_vec(),
        _ => lm386_params(gain).to_vec(),
    }
}

#[test]
fn w3o_opamp_kernel_matches_classics_operating_point_stamp() {
    let mut powered_rows = 0;
    for &(kind, gain, v, cur, x) in OPAMP_ROWS {
        let k = OpAmp::from_params(kind, &params_of(kind, gain));
        // The held regime the framework settles on at these voltages: its
        // `regime_of` until it stops moving (classic's active sets, AR:183-256).
        let mut r = 0;
        for _ in 0..4 {
            r = k.regime_of(&v, &(), r);
        }
        assert_eq!(k.regime_of(&v, &(), r), r, "kind {kind} v {v:?}: the regime settles");
        let mut e = Eval::ZERO;
        k.eval(&v, &(), r, Want::STAMP, &mut e);
        let (lo, hi) = match kind {
            kinds::LM358 => (2.7, 35.2),
            kinds::MCP6002 => (1.8 * 0.9, 6.6),
            _ => (3.6, 13.2),
        };
        let vcc = if kind == kinds::LM386 { 5 } else { 7 };
        let powered = v[vcc] - v[GND] >= lo && v[vcc] - v[GND] <= hi;
        powered_rows += usize::from(powered);
        for t in 0..8 {
            // Unpowered, classic's branch returns to the datum; the kernel
            // returns it through the GND pin (NOTES.md, Q-W3-O1).
            let want = if !powered && t == GND { cur[t] - x[0] - x[1] } else { cur[t] };
            // The generator sums A V+ and A V- apart (classic's row), so its
            // x carries their rounding: eps A |v| / R_out.
            let vmax = v.iter().fold(0.0f64, |a, b| a.max(b.abs()));
            let tol = 1e-12 * want.abs().max(e.i[t].abs()) + 1e-15 + 4.0 * f64::EPSILON * k.a * vmax * k.g;
            assert!((e.i[t] - want).abs() <= tol, "kind {kind} gain {gain} v {v:?}: pin {} current {:e}, classic {:e}", t + 1, e.i[t], want);
        }
        let ei = k.element_current(&v, &e);
        let vmax = v.iter().fold(0.0f64, |a, b| a.max(b.abs()));
        assert!((ei - x[0]).abs() <= 1e-12 * x[0].abs() + 1e-15 + 4.0 * f64::EPSILON * k.a * vmax * k.g, "kind {kind} v {v:?}: element current {ei:e}, classic {:e}", x[0]);
        // The Jacobian is the law's derivative where the law is linear: a
        // central difference away from every kink agrees.
        for t in 0..8 {
            let hstep = 1e-7;
            let (mut vp, mut vm) = (v, v);
            vp[t] += hstep;
            vm[t] -= hstep;
            let (mut ep, mut em) = (Eval::ZERO, Eval::ZERO);
            k.eval(&vp, &(), r, Want::CURRENT, &mut ep);
            k.eval(&vm, &(), r, Want::CURRENT, &mut em);
            for r in 0..8 {
                let fd = (ep.i[r] - em.i[r]) / (2.0 * hstep);
                let (gp, gm) = ((ep.i[r] - e.i[r]) / hstep, (e.i[r] - em.i[r]) / hstep);
                if (gp - gm).abs() > 1e-6 * gp.abs().max(gm.abs()).max(1e-3) {
                    continue; // a kink within the difference step
                }
                assert!((fd - e.g[r][t]).abs() <= 1e-5 * fd.abs().max(1e-3), "kind {kind} v {v:?}: g[{r}][{t}] {:e}, difference {fd:e}", e.g[r][t]);
            }
        }
    }
    assert!(powered_rows > 900, "the goldens exercise the powered law ({powered_rows} rows)");
}

fn vsrc(component_index: usize, node: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index, pins: vec![pin(node), pin(0)], params: vec![v], blob: vec![] }
}

fn res(component_index: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn cap(component_index: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

/// A dual's unit 1 (unit 2 a follower of ground on its own output node).
fn dual(kind: u32, component_index: usize, out: usize, in_m: usize, in_p: usize, vcc: usize, out2: usize) -> Device {
    Device { kind, component_index, pins: vec![pin(out), pin(in_m), pin(in_p), pin(0), pin(0), pin(out2), pin(out2), pin(vcc)], params: params_of(kind, 0.0), blob: vec![] }
}

fn lm386(component_index: usize, gain: f64, out: usize, in_m: usize, in_p: usize, vs: usize) -> Device {
    Device { kind: kinds::LM386, component_index, pins: vec![pin(0), pin(in_m), pin(in_p), pin(0), pin(out), pin(vs), pin(0), pin(0)], params: lm386_params(gain).to_vec(), blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// Runs `p` 20 host frames at every cadence, checking node `n` against
/// `want` within W0 at each sample.
fn settles(p: &Program, n: usize, want: f64, what: &str) -> Engine {
    let mut last = None;
    for host in HOST_CADENCES {
        let mut e = Engine::load(p).unwrap_or_else(|err| panic!("{what}: the board loads: {err:?}"));
        let mut t = 0.0;
        for _ in 0..20 {
            t = if host > 0.0 { t + host } else { e.next_event_time().min(0.02).max(t + 1e-6) };
            e.advance(t).expect("the board advances");
            let o = e.voltages()[n];
            assert!((o - want).abs() <= w0(want), "{what}, host {host}: node {n} {o} V at {t:e}, want {want} V");
        }
        last = Some(e);
    }
    last.unwrap()
}

/// The linear law's exact solution: the op-amp unit with `x = (Vo - A vd -
/// off)/R`, `vd = Vp - Vm`, in a resistor network, two unknowns (Vm, Vo)
/// by Cramer's rule. Inverting: `Vin -R1- Vm -Rf- Vo`, Vp fixed;
/// non-inverting: `0 -R1- Vm -Rf- Vo`, Vp = Vin.
fn amp_closed_form(a: f64, r: f64, off: f64, vp: f64, vin_m: f64, r1: f64, rf: f64, rl: f64) -> f64 {
    // KCL at Vm: (Vm - vin_m)/r1 + (Vm - Vo)/rf = 0
    // KCL at Vo: (Vo - Vm)/rf + Vo/rl + (Vo - a (vp - Vm) - off)/r = 0
    let (g1, gf, gl, go) = (1.0 / r1, 1.0 / rf, if rl.is_finite() { 1.0 / rl } else { 0.0 }, 1.0 / r);
    let (a11, a12, b1) = (g1 + gf, -gf, vin_m * g1);
    let (a21, a22, b2) = (-gf + go * a, gf + gl + go, go * (a * vp + off));
    let det = a11 * a22 - a12 * a21;
    (a11 * b2 - a21 * b1) / det
}

#[test]
fn w3o_inverting_non_inverting_and_follower_match_their_closed_forms() {
    for kind in [kinds::LM358, kinds::MCP6002] {
        // Inverting x-2 around a 2.5 V reference on a 12 V (lm358) / 5 V
        // supply: Vin 1.5 V, R1 10k, Rf 20k, 10k load.
        let vs = if kind == kinds::LM358 { 12.0 } else { 5.0 };
        let want = amp_closed_form(1e5, 50.0, 0.0, 2.5, 1.5, 1e4, 2e4, 1e4);
        assert!((want - 4.5).abs() < 1e-3, "the closed form is the x-2 stage ({want})");
        let p = program(7, vec![vsrc(0, 1, vs), vsrc(1, 2, 1.5), vsrc(2, 3, 2.5), res(3, 2, 4, 1e4), res(4, 4, 5, 2e4), res(5, 5, 0, 1e4), dual(kind, 6, 5, 4, 3, 1, 6)]);
        settles(&p, 5, want, "inverting");
        // Non-inverting x2 (Rf = Rg = 10k): wave4's 1.0 V for 0.5 V in.
        let want = amp_closed_form(1e5, 50.0, 0.0, 0.5, 0.0, 1e4, 1e4, f64::INFINITY);
        let p = program(6, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 0.5), res(2, 3, 0, 1e4), res(3, 3, 4, 1e4), dual(kind, 4, 4, 3, 2, 1, 5)]);
        settles(&p, 4, want, "non-inverting");
        assert!((want - 1.0).abs() < 1e-3);
        // Follower of 2.0 V: Vo = A R_l... with no load, Vo = A Vin / (1 + A).
        let want = 1e5 * 2.0 / (1.0 + 1e5);
        let p = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 2.0), dual(kind, 2, 3, 3, 2, 1, 4)]);
        settles(&p, 3, want, "follower");
    }
    // lm386 at gain 20: +IN 50 mV above GND, -IN on GND, 6 V... wave4 runs
    // 5 V: Vo = 20 (0.05) + 2.5 = 3.5 V into no load.
    let p = program(4, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 0.05), lm386(2, 20.0, 3, 0, 2, 1)]);
    settles(&p, 3, 3.5, "lm386 x20");
}

#[test]
fn w3o_rails_and_current_limits_match_classics_clamps() {
    // wave4: x2 of 3 V wants 6 V; the lm358 clips at VCC - 1.5, the mcp6002
    // at VCC - 0.02, with no load (x = 0 at the rail target).
    for (kind, want) in [(kinds::LM358, 3.5), (kinds::MCP6002, 4.98)] {
        let p = program(6, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 3.0), res(2, 3, 0, 1e4), res(3, 3, 4, 1e4), dual(kind, 4, 4, 3, 2, 1, 5)]);
        // At the rail target the 20k divider loads R_out: Vo = t / (1 + 50/20k).
        settles(&p, 4, want / (1.0 + 50.0 / 2e4), "rail clip");
    }
    // lm386 x20 overdriven: VS - 0.5 = 4.5 V.
    let p = program(4, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 0.2), lm386(2, 20.0, 3, 0, 2, 1)]);
    settles(&p, 3, 4.5, "lm386 rail");
    // A 10 ohm load on a 2 V follower: the 40 mA source limit holds 0.4 V.
    let p = program(5, vec![vsrc(0, 1, 12.0), vsrc(1, 2, 2.0), res(2, 3, 0, 10.0), dual(kinds::LM358, 3, 3, 3, 2, 1, 4)]);
    let e = settles(&p, 3, 0.4, "source limit");
    // The VCC source carries the 40 mA output plus 0.7 mA quiescent.
    let i = e.currents()[0];
    assert!((i.abs() - 0.0407).abs() <= 1e-9 + 1e-3 * 0.0407, "VCC current {i:e}, want 40.7 mA");
    // Pulled to 12 V through 100 ohm, a 0 V follower sinks its 20 mA limit:
    // 12 - 0.02 * 100 = 10 V.
    let p = program(6, vec![vsrc(0, 1, 12.0), vsrc(1, 2, 0.0), vsrc(2, 5, 12.0), res(3, 5, 3, 100.0), dual(kinds::LM358, 4, 3, 3, 2, 1, 4)]);
    settles(&p, 3, 10.0, "sink limit");
}

#[test]
fn w3o_unpowered_output_is_r_out_to_gnd() {
    // The supply 1 V, under the lm358's 2.7 V window: the output is 50 ohm
    // to GND, a 10k pull-up to 5 V reads 5 * 50 / 10050.
    let p = program(5, vec![vsrc(0, 1, 1.0), vsrc(1, 2, 5.0), res(2, 2, 3, 1e4), dual(kinds::LM358, 3, 3, 0, 0, 1, 4)]);
    settles(&p, 3, 5.0 * 50.0 / 10050.0, "unpowered");
}

#[test]
fn w3o_integrator_ramps_at_its_closed_form() {
    // Inverting integrator: 1 V on 100k into 1 uF from a 6 V mid reference on
    // a 12 V supply: Vo(t) = 6 - t / (R C) = 6 - 10 t, from 6 V (uncharged).
    // Classic's dominant pole lags it (NOTES.md): the reference is the closed
    // form (R174).
    let p = program(6, vec![vsrc(0, 1, 12.0), vsrc(1, 2, 7.0), vsrc(2, 3, 6.0), res(3, 2, 4, 1e5), cap(4, 4, 5, 1e-6), dual(kinds::LM358, 5, 5, 4, 3, 1, 0)]);
    let mut e = Engine::load(&p).expect("the integrator loads");
    let mut t = 0.0;
    for _ in 0..30 {
        t += 1e-2;
        e.advance(t).expect("the integrator advances");
        let want = 6.0 - 10.0 * t;
        let o = e.voltages()[5];
        assert!((o - want).abs() <= w0(want), "integrator at {t}: {o} V, want {want} V");
    }
}

