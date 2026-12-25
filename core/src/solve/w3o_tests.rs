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
// Classic's GBW and slew (AR:83-84, 91-92, 101-102).
const LM358: [f64; 9] = [3.0, 32.0, 1e5, 50.0, 0.04, 0.02, 0.0007, 1e6, 3e5];
const MCP6002: [f64; 9] = [1.8, 6.0, 1e5, 50.0, 0.023, 0.023, 0.0002, 1e6, 6e5];

fn lm386_params(gain: f64) -> [f64; 9] {
    [4.0, 12.0, gain, 2.0, 0.25, 0.25, 0.004, 6e6, 3e5]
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
    for &(kind, gain, v8, cur, x) in OPAMP_ROWS {
        let k = OpAmp::from_params(kind, &params_of(kind, gain));
        // W3-O2: the pole nodes at the operating point, classic's `u` there
        // (the bounded target; unpowered, the GND pin's voltage).
        let mut v = [0.0; 10];
        v[..8].copy_from_slice(&v8);
        let (vcc_pin, units): (usize, &[(usize, usize)]) = if kind == kinds::LM386 { (5, &[(2, 1)]) } else { (7, &[(2, 1), (4, 5)]) };
        let (hh, hl) = match kind {
            kinds::LM358 => (1.5, 0.02),
            kinds::MCP6002 => (0.02, 0.02),
            _ => (0.5, 0.5),
        };
        for (u, &(pp, mm)) in units.iter().enumerate() {
            let off = if kind == kinds::LM386 { 0.5 * (v[vcc_pin] + v[GND]) } else { 0.0 };
            v[8 + u] = (k.a * (v[pp] - v[mm]) + off).min(v[vcc_pin] - hh).max(v[GND] + hl);
        }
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


/// Advances a fresh engine on `p` at host cadence `host` (0: event-driven,
/// at most 2 ms a frame) to `until`, calling `check(engine, t)` after every
/// frame.
fn run_at(p: &Program, host: f64, until: f64, mut check: impl FnMut(&Engine, f64)) {
    let mut e = Engine::load(p).unwrap_or_else(|err| panic!("the board loads: {err:?}"));
    let mut t = 0.0;
    while t < until {
        t = if host > 0.0 { t + host } else { e.next_event_time().min(t + 2e-3).max(t + 1e-6) };
        e.advance(t).expect("the board advances");
        check(&e, t);
    }
}

#[test]
fn w3o_kernel_internal_node_rc_matches_its_closed_form() {
    // W3-O2 item 1: a kernel with an internal unknown (the test pole: `g (v_in
    // - v_p)` from `in` into `p`, `C v_p` to `ref`), driven by 1 V from an
    // uncharged start: v_p = 1 - exp(-t g / C), the pin-0 current g exp(-t g/C).
    // The internal node is solved and integrated like a node and never
    // published: the engine's voltages are the program's nodes alone.
    use crate::devices::kernel::TEST_POLE_KIND;
    let (g, c) = (1e-3, 2e-5);
    let tau = c / g;
    let pole = Device { kind: TEST_POLE_KIND, component_index: 1, pins: vec![pin(1), pin(0)], params: vec![g, c], blob: vec![] };
    let p = program(2, vec![vsrc(0, 1, 1.0), pole]);
    for host in HOST_CADENCES {
        run_at(&p, host, 5.0 * tau, |e, t| {
            assert_eq!(e.voltages().len(), 2, "the internal node is no net");
            let vp = e.all_voltages()[2];
            let want = 1.0 - (-t / tau).exp();
            assert!((vp - want).abs() <= w0(want), "host {host}: v_p {vp} V at {t:e}, want {want} V");
            let i = e.currents()[1];
            let want_i = g * (-t / tau).exp();
            assert!((i - want_i).abs() <= 1e-9 + 1e-3 * want_i.abs(), "host {host}: i {i} A at {t:e}, want {want_i} A");
        });
    }
}

/// A 0-delay ideal square on `pos` (to ground): `hi` on [0, half), `lo` on
/// [half, 2 half), ... (`signal_gen`, `r_source` 0).
fn square_src(component_index: usize, pos: usize, hi: f64, lo: f64, half: f64) -> Device {
    use crate::kinds::signal_gen_param as sg;
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SQUARE as f64;
    params[sg::AMPLITUDE] = 0.5 * (hi - lo);
    params[sg::OFFSET] = 0.5 * (hi + lo);
    params[sg::FREQUENCY] = 0.5 / half;
    params[sg::DUTY] = 0.5;
    params[sg::TR] = 1e-6;
    params[sg::TF] = 1e-6;
    params[sg::PW] = 5e-4;
    params[sg::SEED] = 1.0;
    params[sg::ENABLED] = 1.0;
    Device { kind: kinds::SIGNAL_GEN, component_index, pins: vec![pin(pos), pin(0)], params, blob: vec![0.0] }
}

/// The macro-model's closed form for a unit whose inverting input reads
/// `beta p` (`p` the pole node), driven by the square `(hi, lo, half)`:
/// `dp/dt = w_p (A v_in - (1 + A beta) p)`, the rate clamped to `+-SR`, `p`
/// held inside `[vlow, vhigh]` while pushed past it; from the operating
/// point at `hi`. Piecewise exact: slew lines, exponentials, rails.
struct PoleSlew {
    a: f64,
    beta: f64,
    wp: f64,
    sr: f64,
    vlow: f64,
    vhigh: f64,
    hi: f64,
    lo: f64,
    half: f64,
}

impl PoleSlew {
    fn evolve(&self, mut p: f64, vin: f64, mut dt: f64) -> f64 {
        let pinf = self.a * vin / (1.0 + self.a * self.beta);
        let k = self.wp * (1.0 + self.a * self.beta);
        let mut slewed = false;
        while dt > 0.0 {
            let rate = k * (pinf - p);
            if (p >= self.vhigh && rate > 0.0) || (p <= self.vlow && rate < 0.0) {
                return p;
            }
            // Once a slew has ended on the pole, the pole holds (`rate`
            // there is `SR` to rounding).
            if rate.abs() > self.sr && !slewed {
                let s = rate.signum();
                let to_pole = ((pinf - p).abs() - self.sr / k) / self.sr;
                let to_rail = if s > 0.0 { (self.vhigh - p) / self.sr } else { (p - self.vlow) / self.sr };
                let span = to_pole.min(to_rail);
                if dt <= span {
                    return p + s * self.sr * dt;
                }
                p += s * self.sr * span;
                if to_rail <= to_pole {
                    p = if s > 0.0 { self.vhigh } else { self.vlow };
                } else {
                    slewed = true;
                }
                dt -= span;
                continue;
            }
            let rail = if pinf > self.vhigh { Some(self.vhigh) } else if pinf < self.vlow { Some(self.vlow) } else { None };
            if let Some(r) = rail {
                let span = ((p - pinf) / (r - pinf)).ln() / k;
                if dt >= span {
                    return r;
                }
            }
            return pinf + (p - pinf) * (-k * dt).exp();
        }
        p
    }

    fn at(&self, t: f64) -> f64 {
        let mut p = (self.a * self.hi / (1.0 + self.a * self.beta)).clamp(self.vlow, self.vhigh);
        let mut ts = 0.0;
        let mut k = 0;
        loop {
            let vin = if k % 2 == 0 { self.hi } else { self.lo };
            if t <= ts + self.half {
                return self.evolve(p, vin, t - ts);
            }
            p = self.evolve(p, vin, self.half);
            ts += self.half;
            k += 1;
        }
    }
}

/// Runs `p` at every cadence (and 1 us frames) to `until`, checking node
/// `out` against `gamma * law.at(t)` within W0 at every frame.
fn tracks(p: &Program, out: usize, gamma: f64, law: &PoleSlew, until: f64, what: &str) {
    for host in [1e-6].into_iter().chain(HOST_CADENCES) {
        run_at(p, host, until, |e, t| {
            let want = gamma * law.at(t);
            let o = e.voltages()[out];
            assert!((o - want).abs() <= w0(want), "{what}, host {host}: out {o} V at {t:e}, want {want} V");
        });
    }
}

const TWO_PI: f64 = 2.0 * std::f64::consts::PI;
/// A half-period that puts no edge on a frame boundary.
const HALF: f64 = 0.50617e-3;

#[test]
fn w3o_pole_step_response_is_the_single_pole() {
    // W3-O2 item 2: lm358 (GBW 1 MHz, AR:83) non-inverting x100 (1k, 99k):
    // a 10 mV square step moves the output 1 V with tau = 1 / (w_p (1 + A
    // beta)), 15.9 us, under the slew limit (1 V / 15.9 us = 0.063 V/us <
    // 0.3). Every sample within W0 of the single pole.
    let (r1, rf, rout) = (1e3, 99e3, 50.0);
    let beta = r1 / (r1 + rf + rout);
    let gamma = (r1 + rf) / (r1 + rf + rout);
    let p = program(6, vec![vsrc(0, 1, 12.0), square_src(1, 2, 0.02, 0.01, HALF), res(2, 5, 0, r1), res(3, 3, 5, rf), dual(kinds::LM358, 4, 3, 5, 2, 1, 4)]);
    let law = PoleSlew { a: 1e5, beta, wp: TWO_PI * 1e6 / 1e5, sr: 3e5, vlow: 0.02, vhigh: 10.5, hi: 0.02, lo: 0.01, half: HALF };
    tracks(&p, 3, gamma, &law, 4.0 * HALF, "x100 step");
}

#[test]
fn w3o_large_step_slews_then_settles_on_the_pole() {
    // W3-O2 item 2: an lm358 follower (SR 0.3 V/us, AR:84), 1 V -> 4 V and
    // back on 12 V: a 10 us ramp at the slew rate, then the pole's tail
    // (from 48 mV out, SR tau). The same on an mcp6002 (0.6 V/us, AR:92).
    for (kind, sr, vhigh) in [(kinds::LM358, 3e5, 10.5), (kinds::MCP6002, 6e5, 5.98)] {
        let vcc = if kind == kinds::LM358 { 12.0 } else { 6.0 };
        let p = program(5, vec![vsrc(0, 1, vcc), square_src(1, 2, 4.0, 1.0, HALF), dual(kind, 2, 3, 3, 2, 1, 4)]);
        let law = PoleSlew { a: 1e5, beta: 1.0, wp: TWO_PI * 1e6 / 1e5, sr, vlow: 0.02, vhigh, hi: 4.0, lo: 1.0, half: HALF };
        tracks(&p, 3, 1.0, &law, 4.0 * HALF, &format!("kind {kind} slew"));
    }
}

#[test]
fn w3o_rail_clamp_then_recovers_without_windup() {
    // W3-O2 item 2: an lm358 follower on 5 V (high rail 3.5 V, AR:774-779)
    // driven 1 V -> 4.5 V: it slews into the rail and holds there; on the
    // fall it leaves the rail at once (no windup: classic's state is the
    // bounded target, AR:895-985) and slews down to 1 V. And the lm386
    // (x20 about mid-supply, GBW 6 MHz, AR:101): its 4.5 V rail on 9 V.
    let p = program(5, vec![vsrc(0, 1, 5.0), square_src(1, 2, 4.5, 1.0, HALF), dual(kinds::LM358, 2, 3, 3, 2, 1, 4)]);
    let law = PoleSlew { a: 1e5, beta: 1.0, wp: TWO_PI * 1e6 / 1e5, sr: 3e5, vlow: 0.02, vhigh: 3.5, hi: 4.5, lo: 1.0, half: HALF };
    tracks(&p, 3, 1.0, &law, 4.0 * HALF, "lm358 clamp");
    // Rewind: a snapshot mid-ramp continues bit for bit (the pole node is
    // state the snapshot carries).
    let mut e = Engine::load(&p).expect("loads");
    let mut t = 0.0;
    for _ in 0..53 {
        t += 1e-5;
        e.advance(t).expect("advances");
    }
    let snap = e.snapshot();
    let mut first = Vec::new();
    for k in 1..=4 {
        e.advance(t + k as f64 * 1e-6).expect("advances");
        first.push(e.voltages()[3]);
    }
    e.restore(&snap);
    for (k, &v) in (1..=4).zip(&first) {
        e.advance(t + k as f64 * 1e-6).expect("advances");
        assert_eq!(e.voltages()[3].to_bits(), v.to_bits(), "the rewound run repeats at +{k} us");
    }
}

#[test]
fn w3o_follower_of_ground_rests_on_the_low_rail() {
    // W3-O3: a unit with IN+ on GND and IN- on its own output (every `dual`'s
    // unit 2, and the suites' unwired unit 2) reads classic's low rail, GND +
    // 0.02 V (AR:774-779: target = clamp(A (0 - V_out)), the fixed point is
    // vLow). The all-zero start is the unconstrained pole's own fixed point
    // (T = p = 0, below the rail) and must not be held as the pole regime.
    for kind in [kinds::LM358, kinds::MCP6002] {
        let p = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 2.0), dual(kind, 2, 3, 3, 2, 1, 4)]);
        settles(&p, 4, 0.02, "unit 2 follower of ground");
    }
}

#[test]
fn w3o_limit_released_after_a_reload_without_the_limiting_load() {
    // W3-O4 item 1 (suite "recovers ... where a limiting load is removed"):
    // a 2 V lm358 follower on 5 V (source limit 10 mA, sink 8 mA, R_out 50)
    // into 1 ohm sits in its source limit; reloaded without the load, the
    // carried regime (family 13) must not keep the output in the limit: the
    // linear law, 2 V within W0, and VCC carries the quiescent 0.7 mA only.
    let mut params = LM358.to_vec();
    params[4] = 0.01;
    params[5] = 0.008;
    let amp = |ci: usize| Device { kind: kinds::LM358, component_index: ci, pins: vec![pin(3), pin(3), pin(2), pin(0), pin(0), pin(4), pin(4), pin(1)], params: params.clone(), blob: vec![] };
    let loaded = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 2.0), amp(2), res(3, 3, 0, 1.0)]);
    let mut e = Engine::load(&loaded).expect("the loaded follower loads");
    let mut t = 0.0;
    for _ in 0..8 {
        t += 1e-4;
        e.advance(t).expect("advances");
    }
    let o = e.voltages()[3];
    assert!((o - 0.01).abs() <= w0(0.01), "source limit before the reload: {o} V, want 0.01 V");
    let carry = e.carry_take().expect("a carry").to_vec();
    let mut warm = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 2.0), amp(2)]);
    for r in crate::carry::records(&carry).expect("a whole block") {
        if r.device < 3 {
            crate::carry::push(&mut warm.carry, r.device, r.family, r.values);
        }
    }
    let mut w = Engine::load(&warm).expect("the reloaded follower loads");
    let t0 = w.time();
    for k in 1..=10 {
        let t = t0 + k as f64 * 1e-5;
        w.advance(t).expect("advances");
        let o = w.voltages()[3];
        let i = w.currents()[0].abs();
        if k >= 3 {
            assert!((o - 2.0).abs() <= w0(2.0), "after the reload at +{k}0 us: {o} V, want 2 V (linear, the limit released)");
            assert!((i - 7e-4).abs() <= 1e-9 + 1e-3 * 7e-4, "after the reload at +{k}0 us: VCC {i:e} A, want the 0.7 mA quiescent");
        }
    }
}

#[test]
fn w3o_the_load_publishes_the_clamped_operating_point() {
    // W3-O4 item 3 (ngspice's lm358-rail-clamp at t = 0): an lm358 follower
    // of 4.5 V on 5 V reads its 3.5 V rail at the load, before any step
    // (classic's load stores the bounded target, AR:785-790, 895-985), and
    // unit 2 (a follower of ground) its 0.02 V low rail; VCC carries the
    // 0.7 mA quiescent only.
    let p = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 4.5), dual(kinds::LM358, 2, 3, 3, 2, 1, 4)]);
    let e = Engine::load(&p).expect("the follower loads");
    let (o, o2, i) = (e.voltages()[3], e.voltages()[4], e.currents()[0].abs());
    assert!((o - 3.5).abs() <= w0(3.5), "at the load: OUT1 {o} V, want the 3.5 V rail");
    assert!((o2 - 0.02).abs() <= w0(0.02), "at the load: OUT2 {o2} V, want the 0.02 V low rail");
    assert!((i - 7e-4).abs() <= 1e-9 + 1e-3 * 7e-4, "at the load: VCC {i:e} A, want the 0.7 mA quiescent");
}

/// ITEM1B (release blocker 30): the DC operating point after an edit, and
/// the running transient after the same edit, at each case's closed form.
/// Coordinator principle: a point after an edit keeps old state only where
/// the real circuit has memory. An amplifier with one stable output has
/// none (its pole node is the compensation capacitor's voltage, which the
/// DC point solves, as at the load), so the point is the closed form
/// whatever the output was before the edit.
fn edit_then_op(p: &Program, edits: &[(u32, f64, f64)], out: usize, what: &str) {
    let mut live = Engine::load(p).unwrap_or_else(|e| panic!("{what}: loads: {e:?}"));
    let mut running = Engine::load(p).expect("the transient twin loads");
    let mut t = 0.05;
    live.advance(t).expect("advance");
    running.advance(t).expect("advance");
    for &(component, v, want) in edits {
        t += 0.01;
        live.advance(t).expect("advance before the edit");
        live.set_params(&[(component, 0, v)]).expect("set_params");
        let op = crate::full::dcop::dc_operating_point(&mut live, p, None);
        assert!(op.converged, "{what}: the point after the edit to {v} V converges");
        let o = live.voltages()[out];
        assert!((o - want).abs() <= w0(want), "{what}: DC point after the edit to {v} V: out {o} V, want {want} V");
        running.set_params(&[(component, 0, v)]).expect("set_params");
        running.advance(t).expect("the running twin advances");
        let o = running.voltages()[out];
        assert!((o - want).abs() <= w0(want), "{what}: running 10 ms after the edit to {v} V: out {o} V, want {want} V");
    }
}

#[test]
fn item1b_dc_point_after_an_edit_is_the_amplifiers_one_output() {
    // lm358 x2 non-inverting: 1 VCC 5 V, 2 IN+ (component 1), 3 OUT, 4 IN-; 10k/10k.
    let p = program(6, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 0.5), res(2, 3, 4, 1e4), res(3, 4, 0, 1e4), dual(kinds::LM358, 4, 3, 4, 2, 1, 5)]);
    let linear = amp_closed_form(1e5, 50.0, 0.0, 0.5, 0.0, 1e4, 1e4, f64::INFINITY);
    let rail = 3.5 * 2e4 / (2e4 + 50.0);
    edit_then_op(&p, &[(1, 3.0, rail), (1, 0.5, linear)], 3, "lm358 x2");
    // mcp6002 follower at 3.3 V: 1 VCC, 2 IN+, 3 OUT = IN-; 1 V -> 3.3 V (the 3.28 V rail) -> 1 V.
    let p = program(5, vec![vsrc(0, 1, 3.3), vsrc(1, 2, 1.0), dual(kinds::MCP6002, 2, 3, 3, 2, 1, 4)]);
    let follow = 1e5 / (1.0 + 1e5);
    edit_then_op(&p, &[(1, 3.3, 3.28), (1, 1.0, follow)], 3, "mcp6002 follower");
    // lm386 gain 20 at 9 V into 10k: out = 20 vin + 4.5 V, clamped at 9 - 0.5 V, through R_out 2 ohm.
    let p = program(4, vec![vsrc(0, 1, 9.0), vsrc(1, 2, 0.05), res(2, 3, 0, 1e4), lm386(3, 20.0, 3, 0, 2, 1)]);
    let k = 1e4 / (1e4 + 2.0);
    edit_then_op(&p, &[(1, 0.3, 8.5 * k), (1, 0.05, 5.5 * k)], 3, "lm386");
}

/// ITEM1B: an op-amp with positive feedback (an inverting Schmitt trigger)
/// does have memory: inside its hysteresis band the point keeps the output
/// the circuit held, and past a threshold it takes the other one.
/// lm358 at 5 V, IN- = vin, IN+ = (2.5 V + out) / 2 through 10k/10k: out
/// high 2.5 + 1.0 k, low 2.5 - 2.48 k (k = 20k / 20.05k, R_out 50 ohm),
/// thresholds (2.5 + out) / 2 = 2.999 V and 1.263 V.
#[test]
fn item1b_dc_point_after_an_edit_keeps_a_schmitt_triggers_valid_state() {
    let k = 2e4 / (2e4 + 50.0);
    let (high, low) = (2.5 + 1.0 * k, 2.5 - 2.48 * k);
    // 1 VCC, 2 vin (component 1), 3 vref, 4 IN+, 5 OUT, 6 OUT2.
    let p = program(7, vec![vsrc(0, 1, 5.0), vsrc(1, 2, 0.5), vsrc(2, 3, 2.5), res(3, 3, 4, 1e4), res(4, 4, 5, 1e4), dual(kinds::LM358, 5, 5, 2, 4, 1, 6)]);
    edit_then_op(&p, &[(1, 2.0, high), (1, 4.0, low), (1, 2.0, low), (1, 0.5, high)], 5, "lm358 Schmitt");
    // Just past each threshold (10 mV, inside the slew clamp's band, so the
    // edit's instant leaves the rail for the pole, not a slew).
    edit_then_op(&p, &[(1, 2.0, high), (1, 3.01, low), (1, 2.0, low), (1, 1.25, high)], 5, "lm358 Schmitt near its thresholds");
}
