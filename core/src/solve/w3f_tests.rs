//! W3-F: njfet, pjfet, opto_npn, scr, triac and analog_switch on the core.
//!
//! 1. Laws: each kernel's eval against classic's closed forms (the
//!    Shichman-Hodges channel, the LED-driven Ebers-Moll NPN, the thyristor
//!    and switch branches) and its Jacobian against a central difference.
//! 2. Regimes: the scr's and the triac's latch (fire on gate current, hold
//!    with the gate removed, drop out under `ih`, both triac quadrants), the
//!    analog switch's VIH/VIL band, through the solver on boards.
//! 3. Boards: the self-biased n-JFET against its quadratic (the ngspice `.op`
//!    deck in ship-logs/w3f/NOTES.md), the p-JFET mirror, the opto's CTR.

use crate::devices::analog_switch::AnalogSwitch;
use crate::devices::jfet::Jfet;
use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::opto::Opto;
use crate::devices::thyristor::{Scr, Triac};
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn i_w0(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

fn dev(kind: u32, component_index: usize, nodes: &[usize], params: &[f64]) -> Device {
    Device { kind, component_index, pins: nodes.iter().map(|&n| pin(n)).collect(), params: params.to_vec(), blob: vec![] }
}

fn vsrc(component_index: usize, node: usize, v: f64) -> Device {
    dev(kinds::VOLTAGE_SOURCE, component_index, &[node, 0], &[v])
}

fn res(component_index: usize, a: usize, b: usize, r: f64) -> Device {
    dev(kinds::RESISTOR, component_index, &[a, b], &[r])
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn eval<K: DeviceKernel<State = ()>>(k: &K, v: &[f64], regime: u8) -> Eval {
    let mut e = Eval::ZERO;
    k.eval(v, &(), regime, Want { jacobian: true, charge: false }, &mut e);
    e
}

/// Every Jacobian entry against a central difference of the currents.
fn companion_matches<K: DeviceKernel<State = ()>>(k: &K, v: &[f64], regime: u8, what: &str) {
    let e = eval(k, v, regime);
    for col in 0..K::T {
        let h = 1e-7;
        let (mut up, mut dn) = (v.to_vec(), v.to_vec());
        up[col] += h;
        dn[col] -= h;
        let (eu, ed) = (eval(k, &up, regime), eval(k, &dn, regime));
        for row in 0..K::T {
            let fd = (eu.i[row] - ed.i[row]) / (2.0 * h);
            let g = e.g[row][col];
            assert!((fd - g).abs() <= 1e-5 * g.abs().max(fd.abs()) + 1e-9, "{what}: g[{row}][{col}] {g:e}, difference {fd:e}");
        }
    }
}

/// Runs `e` to `t_end` in steps of `h`.
fn run(e: &mut Engine, t: &mut f64, h: f64, n: usize) {
    for _ in 0..n {
        *t += h;
        e.advance(*t).expect("the board advances");
    }
}

// ---- JFET ----

const JFET: [f64; 4] = [-2.0, 0.01, 0.0, 1e-14];

#[test]
fn w3f_jfet_law_is_classics_shichman_hodges_channel_and_its_companion() {
    let p = [-2.0, 0.01, 0.02, 1e-14];
    let n = Jfet::from_params(kinds::NJFET, &p, 25.0);
    let beta = 0.01 / 4.0;
    // Saturation at vGS = 0: idss (1 + lambda vDS).
    let e = eval(&n, &[5.0, 0.0, 0.0], 0);
    assert!((e.i[0] - 0.01 * 1.1).abs() <= 1e-10, "saturation {:e}", e.i[0]);
    // Triode: beta (2 vov vds - vds^2) (1 + lambda vds).
    let e = eval(&n, &[0.5, 0.0, 0.0], 0);
    assert!((e.i[0] - beta * 1.75 * 1.01).abs() <= 1e-10, "triode {:e}", e.i[0]);
    // Pinched off: the channel carries nothing, only the reverse junctions.
    let e = eval(&n, &[5.0, -3.0, 0.0], 0);
    assert!(e.i[0].abs() <= 1e-10, "cutoff {:e}", e.i[0]);
    // The p-channel mirrors the n-channel.
    let pj = Jfet::from_params(kinds::PJFET, &p, 25.0);
    let e = eval(&pj, &[-5.0, 0.0, 0.0], 0);
    assert!((e.i[0] + 0.01 * 1.1).abs() <= 1e-10, "p saturation {:e}", e.i[0]);
    for (k, v, what) in [(&n, [5.0, -0.7, 0.0], "n sat"), (&n, [0.4, -0.5, 0.0], "n triode"), (&n, [1.0, 0.6, 0.0], "n gate forward"), (&pj, [-5.0, 0.7, 0.0], "p sat"), (&pj, [-0.4, 0.5, 0.0], "p triode")] {
        companion_matches(k, &v, 0, what);
    }
    // The published current: the channel less the gate-drain junction.
    let v = [0.3, 0.65, 0.0];
    let e = eval(&n, &v, 0);
    let reported = n.element_current(&v, &e);
    let gd = n.gate.current(0.65 - 0.3);
    assert!((reported - (crate::devices::jfet::linearization(0.3, 0.65, 0.0, 1.0, -2.0, beta, 0.02).0 - gd)).abs() <= 1e-15);
}

/// The self-biased n-JFET: 12 V through RD 1k to the drain (2), gate on
/// ground, RS 500 from the source (3) to ground. With lambda 0 the drain
/// current solves `Id = beta (vto + Id RS)^2`: `625 Id^2 - 6 Id + 0.01 = 0`.
#[test]
fn w3f_self_biased_jfet_holds_its_quadratic_operating_point() {
    let id = (6.0 - (36.0f64 - 25.0).sqrt()) / 1250.0;
    for (kind, vdd) in [(kinds::NJFET, 12.0), (kinds::PJFET, -12.0)] {
        let board = program(4, vec![vsrc(0, 1, vdd), res(1, 1, 2, 1000.0), dev(kind, 2, &[2, 0, 3], &JFET), res(3, 3, 0, 500.0)]);
        let mut e = Engine::load(&board).expect("the board loads");
        let mut t = 0.0;
        run(&mut e, &mut t, 1e-4, 3);
        let s = vdd.signum();
        let (vs, vd) = (e.voltages()[3], e.voltages()[2]);
        assert!((vs - s * id * 500.0).abs() <= w0(id * 500.0), "kind {kind}: source {vs} V, want {}", s * id * 500.0);
        assert!((vd - s * (12.0 - id * 1000.0)).abs() <= w0(12.0), "kind {kind}: drain {vd} V");
        let i = e.currents()[2];
        assert!((i - s * id).abs() <= i_w0(id), "kind {kind}: element current {i:e}, want {:e}", s * id);
    }
}

/// ngspice-47's `.op` of the crossval deck (spice-ngspice-crossval case 6;
/// deck and output in ship-logs/w3f): vdd 15 V, RD 2.2k, RS 1k, RG 1M,
/// `njf(vto=-2 beta=1e-3 lambda=0)` at 25 C, so idss = 4 mA. ngspice reads
/// v(d) 12.79998, v(g) 1.381496e-5, v(s) 1.000009 V.
#[test]
fn w3f_self_biased_jfet_matches_ngspice_op_within_w0() {
    let board = program(5, vec![vsrc(0, 1, 15.0), res(1, 1, 2, 2200.0), dev(kinds::NJFET, 2, &[2, 3, 4], &[-2.0, 4e-3, 0.0, 1e-14]), res(3, 4, 0, 1000.0), res(4, 3, 0, 1e6)]);
    let mut e = Engine::load(&board).expect("the board loads");
    let mut t = 0.0;
    run(&mut e, &mut t, 1e-4, 3);
    for (node, ng, what) in [(2, 12.79998, "v(d)"), (3, 1.381496e-5, "v(g)"), (4, 1.000009, "v(s)")] {
        let v = e.voltages()[node];
        assert!((v - ng).abs() <= w0(ng), "{what}: core {v} V, ngspice {ng} V");
    }
}

// ---- opto_npn ----

const OPTO: [f64; 5] = [1.0, 100.0, 1.2, 0.02, 1e-16];

#[test]
fn w3f_opto_law_couples_the_led_current_into_the_base_and_its_companion() {
    let o = Opto::from_params(&OPTO, 25.0);
    // LED at 1.15 V, transistor forward active with the base at 0.6 V.
    let v = [1.15, 0.0, 5.0, 0.0, 0.6];
    let e = eval(&o, &v, 0);
    let iled = o.led_current(&v);
    assert!(iled > 1e-3, "the LED conducts: {iled:e}");
    let ([ib, ic, _], _) = crate::devices::bjt::linearization(0.6, 5.0, 0.0, 1.0, o.is, 100.0, 1.0, 1.0, 1.0, o.vt, 0.0);
    let ip = 0.01 * iled;
    assert!((e.i[2] - (ic + ip)).abs() <= 1e-15 + 1e-12 * ic.abs(), "collector {:e}", e.i[2]);
    assert!((e.i[4] - (ib - ip)).abs() <= 1e-15 + 1e-12 * ib.abs(), "base {:e}", e.i[4]);
    assert_eq!(o.element_current(&v, &e), iled);
    // KCL on each side: the LED's pair, the transistor's three.
    assert!((e.i[0] + e.i[1]).abs() <= 1e-18);
    assert!((e.i[2] + e.i[3] + e.i[4]).abs() <= 1e-15);
    companion_matches(&o, &v, 0, "opto lit");
    companion_matches(&o, &[0.5, 0.0, 5.0, 0.0, 0.3], 0, "opto dark");
}

/// 5 V through 1k into the LED (2); 5 V through RC 1k to the collector (3),
/// emitter on ground, base the internal node 4. Forward active: the base
/// takes the photocurrent `ctr / betaF I_led`, so the collector terminal
/// carries `ctr I_led (1 + 1 / betaF)`.
#[test]
fn w3f_opto_transfers_ctr_times_the_led_current_and_is_dark_unlit() {
    for vin in [5.0, 0.0] {
        let board = program(5, vec![vsrc(0, 1, 5.0), vsrc(1, 5, vin), res(2, 5, 2, 1000.0), dev(kinds::OPTO_NPN, 3, &[2, 0, 3, 0, 4], &OPTO), res(4, 1, 3, 1000.0)]);
        let board = Program { node_count: 6, ..board };
        let mut e = Engine::load(&board).expect("the board loads");
        let mut t = 0.0;
        run(&mut e, &mut t, 1e-4, 3);
        let iled = (vin - e.voltages()[2]) / 1000.0;
        let icol = (5.0 - e.voltages()[3]) / 1000.0;
        let want = iled * 1.01;
        assert!((icol - want).abs() <= i_w0(want), "vin {vin}: collector {icol:e}, want {want:e}");
        assert!((e.currents()[3] - iled).abs() <= i_w0(iled), "vin {vin}: element current {:e}, LED {iled:e}", e.currents()[3]);
        if vin == 0.0 {
            assert!((e.voltages()[3] - 5.0).abs() <= w0(5.0), "dark: collector {} V", e.voltages()[3]);
        } else {
            assert!(iled > 3e-3, "lit: LED {iled:e}");
        }
    }
}

// ---- scr and triac ----

const THY: [f64; 5] = [0.7, 5e-3, 5e-3, 1.2, 0.1];

#[test]
fn w3f_thyristor_branches_are_classics_and_the_gate_is_anchored_on_the_trigger_pair() {
    let s = Scr::from_params(&THY, 25.0);
    assert!((s.t.gate.current(0.7) - 5e-3).abs() <= 1e-12, "the gate passes igt at vgt");
    let v = [12.0, 0.0, 0.0];
    let off = eval(&s, &v, 0);
    assert!((off.i[0] - 12.0e-9).abs() <= 1e-15, "blocking leak {:e}", off.i[0]);
    let on = eval(&s, &v, 1);
    assert!((on.i[0] - (12.0 - 1.2) / 0.1).abs() <= 1e-12, "conducting {:e}", on.i[0]);
    companion_matches(&s, &[2.0, 0.0, 0.72], 1, "scr on");
    companion_matches(&s, &[2.0, 0.0, 0.72], 0, "scr off");
    let tr = Triac::from_params(&THY, 25.0);
    let v = [0.0, 12.0, 0.0];
    assert!((eval(&tr, &v, 2).i[0] - (-12.0 + 1.2) / 0.1).abs() <= 1e-12, "triac reverse quadrant");
    assert!((eval(&tr, &[12.0, 0.0, 12.0], 1).i[0] - (12.0 - 1.2) / 0.1).abs() <= 1e-12, "triac forward quadrant");
    companion_matches(&tr, &[1.5, 0.0, -0.72], 2, "triac on");
    // The latch, read at a solved point: fire, hold, drop out, keep blocking.
    assert_eq!(s.regime_of(&[12.0, 0.0, 0.72], &(), 0), 1, "fires");
    assert_eq!(s.regime_of(&[1.3, 0.0, 0.0], &(), 1), 1, "holds at 10 mA with the gate removed");
    assert_eq!(s.regime_of(&[1.2004, 0.0, 0.0], &(), 1), 0, "drops out at 4 mA");
    assert_eq!(s.regime_of(&[12.0, 0.0, 0.6], &(), 0), 0, "a gate under vgt does not fire");
    assert_eq!(s.regime_of(&[1.0, 0.0, 0.72], &(), 0), 0, "no fire under vtm");
    assert_eq!(tr.regime_of(&[-12.0, 0.0, -0.72], &(), 0), 2, "triac fires negative");
    assert_eq!(tr.regime_of(&[12.0, 0.0, 0.72], &(), 0), 1, "triac fires positive");
    assert_eq!(tr.regime_of(&[0.0, 0.0, 0.72], &(), 0), 0, "an unbiased pair does not fire");
}

/// 12 V (node 1) through RL 100 to the anode (2), cathode on ground, gate
/// (3) through 1k from the gate source (4).
fn scr_board(kind: u32) -> Program {
    program(5, vec![vsrc(0, 1, 12.0), res(1, 1, 2, 100.0), dev(kind, 2, &[2, 0, 3], &THY), res(3, 4, 3, 1000.0), vsrc(4, 4, 0.0)])
}

#[test]
fn w3f_scr_blocks_fires_latches_drops_out_and_reblocks() {
    let on = |vs: f64| (vs - 1.2) / 100.1;
    let mut e = Engine::load(&scr_board(kinds::SCR)).expect("the board loads");
    let mut t = 0.0;
    let mut phase = |e: &mut Engine, vs: f64, vg: f64, want: f64, what: &str| {
        e.set_params(&[(0, 0, vs), (4, 0, vg)]).expect("live sources");
        run(e, &mut t, 1e-4, 5);
        let i = e.currents()[2];
        assert!((i - want).abs() <= i_w0(want), "{what}: principal {i:e}, want {want:e}");
        assert!(((vs - e.voltages()[2]) / 100.0 - i).abs() <= i_w0(i), "{what}: series KCL");
    };
    phase(&mut e, 12.0, 0.0, 12.0 * 1e-9 * 1.0, "blocks");
    phase(&mut e, 12.0, 3.18, 12.0e-9, "half the rated gate current does not fire");
    phase(&mut e, 12.0, 10.0, on(12.0), "fires");
    phase(&mut e, 12.0, 0.0, on(12.0), "latched with the gate removed");
    phase(&mut e, 1.6, 0.0, 1.6e-9, "drops out under ih");
    phase(&mut e, 12.0, 0.0, 12.0e-9, "re-blocks");
}

#[test]
fn w3f_triac_latches_in_both_quadrants() {
    // mt1 on ground, mt2 at the load (2): i(mt1 -> mt2) is minus the load's.
    let board = program(5, vec![vsrc(0, 1, 24.0), res(1, 1, 2, 100.0), dev(kinds::TRIAC, 2, &[0, 2, 3], &THY), res(3, 4, 3, 1000.0), vsrc(4, 4, 0.0)]);
    let mut e = Engine::load(&board).expect("the board loads");
    let mut t = 0.0;
    let mut phase = |e: &mut Engine, vs: f64, vg: f64, want_load: f64, what: &str| {
        e.set_params(&[(0, 0, vs), (4, 0, vg)]).expect("live sources");
        run(e, &mut t, 1e-4, 5);
        let load = (vs - e.voltages()[2]) / 100.0;
        assert!((load - want_load).abs() <= i_w0(want_load), "{what}: load {load:e}, want {want_load:e}");
        assert!((e.currents()[2] + load).abs() <= i_w0(load), "{what}: element current {:e}", e.currents()[2]);
    };
    let on = |vs: f64| (vs - vs.signum() * 1.2) / 100.1;
    phase(&mut e, 0.0, 10.0, 0.0, "a driven gate cannot latch an unbiased pair");
    phase(&mut e, 24.0, 0.0, 24.0e-9, "blocks");
    phase(&mut e, 24.0, 10.0, on(24.0), "fires positive");
    phase(&mut e, 24.0, 0.0, on(24.0), "holds with the gate removed");
    phase(&mut e, 0.5, 0.0, 0.5e-9, "drops out");
    phase(&mut e, -24.0, 0.0, -24.0e-9, "blocks negative");
    phase(&mut e, -24.0, -10.0, on(-24.0), "fires negative");
    phase(&mut e, -24.0, 0.0, on(-24.0), "holds negative");
    phase(&mut e, 24.0, 10.0, on(24.0), "with a held gate it conducts the other polarity");
}

// ---- analog_switch ----

#[test]
fn w3f_analog_switch_follows_vih_vil_with_a_kept_band() {
    let s = AnalogSwitch::from_params(&[10.0, 1e9]);
    companion_matches(&s, &[1.0, 0.2, 3.0], 1, "switch on");
    assert_eq!(s.regime_of(&[0.0, 0.0, 2.0], &(), 0), 1);
    assert_eq!(s.regime_of(&[0.0, 0.0, 1.5], &(), 1), 1);
    assert_eq!(s.regime_of(&[0.0, 0.0, 1.5], &(), 0), 0);
    assert_eq!(s.regime_of(&[0.0, 0.0, 0.8], &(), 1), 0);
    // 5 V, R1 1k to a (2), the switch to b (3), R2 1k to ground; ctrl (4).
    let board = program(5, vec![vsrc(0, 1, 5.0), res(1, 1, 2, 1000.0), dev(kinds::ANALOG_SWITCH, 2, &[2, 3, 4], &[10.0, 1e9]), res(3, 3, 0, 1000.0), vsrc(4, 4, 0.0)]);
    let mut e = Engine::load(&board).expect("the board loads");
    let mut t = 0.0;
    let mut phase = |e: &mut Engine, vc: f64, r: f64, what: &str| {
        e.set_params(&[(4, 0, vc)]).expect("live ctrl");
        run(e, &mut t, 1e-4, 5);
        let want = 5.0 * 1000.0 / (2000.0 + r);
        assert!((e.voltages()[3] - want).abs() <= w0(want), "{what}: b {} V, want {want} V", e.voltages()[3]);
        let i = e.currents()[2];
        assert!((i - 5.0 / (2000.0 + r)).abs() <= i_w0(i), "{what}: channel current {i:e}");
    };
    phase(&mut e, 0.0, 1e9, "ctrl low isolates");
    phase(&mut e, 1.5, 1e9, "inside the band keeps off");
    phase(&mut e, 5.0, 10.0, "ctrl high passes through ron");
    phase(&mut e, 1.5, 10.0, "inside the band keeps on");
    phase(&mut e, 0.0, 1e9, "ctrl low isolates again");
}

#[test]
fn w3f_kind_codes_sit_outside_the_ic_block_in_the_transistor_neighbourhood() {
    for (code, name) in [(kinds::NJFET, "njfet"), (kinds::PJFET, "pjfet"), (kinds::OPTO_NPN, "opto_npn"), (kinds::SCR, "scr"), (kinds::TRIAC, "triac"), (kinds::ANALOG_SWITCH, "analog_switch")] {
        assert!((120..=125).contains(&code), "{name}: {code}");
        assert!(crate::devices::kernel::is_kernel_kind(code), "{name} is a kernel kind");
    }
}
