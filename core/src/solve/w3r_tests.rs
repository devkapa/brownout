//! W3-R: the linear regulators (`linear_reg`, `lm317`) on the core, against
//! closed forms of classic's law (w3-classic-semantics section 13) at six
//! cadences, every sample within W0:
//!
//! 1. 7805 (5 V, 2 V dropout, 1 A, Iq 6.5 mA) from 9 V into 100 ohm: REG.
//! 2. The same from 6 V: DROPOUT, `Vin - vdropout`.
//! 3. The same into 2 ohm: CC at the limit.
//! 4. The same from 1 V: OFF (headroom under the dropout), no pass current.
//! 5. LM317 240/720 from 9 V with its 100 kohm adjust pull-down and 50 uA.
//! 6. Live input steps 10 -> 6 -> 10 V and a load step 100 -> 2 -> 100 ohm:
//!    each regime from the first sample after the step.

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::static_part::NODE_RSHUNT_G;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn w0_i(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];

fn vsrc(component_index: usize, node: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index, pins: vec![pin(node), pin(0)], params: vec![v], blob: vec![] }
}

fn res(component_index: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

/// `[in, ref, out, datum]`, params `[vreg, vdropout, iLimit, iq, r_pull]`.
/// The regulator's record: `[in, ref, out, datum, X]`, `X` its branch
/// unknown's internal node (W3R3; compile allocates one per part).
fn reg(kind: u32, component_index: usize, i: usize, r: usize, o: usize, x: usize, params: [f64; 5]) -> Device {
    Device { kind, component_index, pins: vec![pin(i), pin(r), pin(o), pin(0), pin(x)], params: params.to_vec(), blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

const R7805: [f64; 5] = [5.0, 2.0, 1.0, 6.5e-3, 0.0];
const RLM317: [f64; 5] = [1.25, 2.0, 1.5, 50e-6, 1e5];

/// vs on node 1, the 7805 [1, 0, 2] (X on node 3), the load node 2 -> 0 (device 2).
fn board_7805(vin: f64, rl: f64) -> Program {
    program(4, vec![vsrc(0, 1, vin), reg(kinds::LINEAR_REG, 1, 1, 0, 2, 3, R7805), res(2, 2, 0, rl)])
}

/// Runs `board` at every cadence, checking node `node` against `want` and
/// the regulator's elementI (device 1) against `i_want` on every sample.
fn at_six_cadences(name: &str, board: &Program, node: usize, want: f64, i_want: f64) {
    for host in HOST_CADENCES {
        let mut e = Engine::load(board).unwrap_or_else(|err| panic!("{name}: the board loads: {err:?}"));
        let mut t = 0.0;
        for _ in 0..10 {
            t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
            e.advance(t).expect("advances");
            let v = e.voltages()[node];
            assert!((v - want).abs() <= w0(want), "{name}, host {host}: node {node} {v} V at {t:e}, the closed form {want} V");
            let i = e.currents()[1];
            assert!((i - i_want).abs() <= w0_i(i_want), "{name}, host {host}: elementI {i:e} at {t:e}, the closed form {i_want:e}");
        }
    }
}

#[test]
fn w3r_7805_reg_dropout_cc_and_off_follow_their_closed_forms_at_six_cadences() {
    let g = NODE_RSHUNT_G;
    // REG: V_out = 5 V; classic's x[k] = -(V_out/R + shunt).
    let v = 5.0;
    at_six_cadences("REG 9 V / 100 ohm", &board_7805(9.0, 100.0), 2, v, -(v / 100.0 + g * v));
    // DROPOUT: V_out = V_in - 2.
    let v = 4.0;
    at_six_cadences("DROPOUT 6 V / 100 ohm", &board_7805(6.0, 100.0), 2, v, -(v / 100.0 + g * v));
    // CC: x[k] = -1 A, V_out = 1 A over 2 ohm and the shunt.
    let v = 1.0 / (0.5 + g);
    at_six_cadences("CC 9 V / 2 ohm", &board_7805(9.0, 2.0), 2, v, -1.0);
    // OFF: H = 1 V <= 2 V; nothing passes, the output sits at 0 V.
    at_six_cadences("OFF 1 V / 100 ohm", &board_7805(1.0, 100.0), 2, 0.0, 0.0);
}

#[test]
fn w3r_7805_quiescent_current_is_drawn_from_the_input_unless_off() {
    // The source's current is the regulator's input: the load plus Iq.
    for (vin, want) in [(9.0, 0.05 + 6.5e-3), (1.0, 0.0)] {
        let mut e = Engine::load(&board_7805(vin, 100.0)).expect("loads");
        e.advance(1e-3).expect("advances");
        let i_src = e.currents()[0].abs();
        assert!((i_src - want).abs() <= w0_i(want) + 1e-9, "vin {vin}: source current {i_src:e}, want {want:e}");
    }
}

#[test]
fn w3r_lm317_divider_setpoint_follows_its_closed_form_at_six_cadences() {
    // vs 9 V node 1; LM317 [in 1, adj 3, out 2]; R1 240 out -> adj; R2 720 adj -> 0.
    // KCL at adj: (V_out - V_adj)/240 + Iq = V_adj (1/720 + 1/1e5 + shunt), V_out - V_adj = 1.25.
    let g = NODE_RSHUNT_G;
    let va = (1.25 / 240.0 + 50e-6) / (1.0 / 720.0 + 1.0 / 1e5 + g);
    let vo = va + 1.25;
    let i = -(1.25 / 240.0 + g * vo);
    let board = program(5, vec![vsrc(0, 1, 9.0), reg(kinds::LM317, 1, 1, 3, 2, 4, RLM317), res(2, 2, 3, 240.0), res(3, 3, 0, 720.0)]);
    at_six_cadences("LM317 240/720 at 9 V", &board, 2, vo, i);
    println!("lm317: V_out {vo} V, V_adj {va} V");
}

#[test]
fn w3r_7805_live_input_and_load_steps_take_each_regime_on_the_first_sample() {
    // board_7805's 100 ohm plus a switch (device 3, open) to 2 ohm (device 4).
    let mut b = board_7805(10.0, 100.0);
    b.node_count = 5;
    b.devices.push(Device { kind: kinds::SWITCH, component_index: 3, pins: vec![pin(2), pin(4)], params: vec![0.0], blob: vec![] });
    b.devices.push(res(4, 4, 0, 2.0));
    let mut e = Engine::load(&b).expect("loads");
    let mut t = 0.0;
    // `want` the output (None: not checked), `i_want` the regulator's elementI (None: not checked).
    let mut step = |e: &mut Engine, triple: (u32, u32, f64), want: Option<f64>, i_want: Option<f64>, what: &str| {
        e.set_params(&[triple]).expect("live param");
        t += 1e-4;
        e.advance(t).expect("advances");
        let o = e.voltages()[2];
        let i = e.currents()[1];
        assert!(want.is_none_or(|w| (o - w).abs() <= w0(w)), "{what}: V_out {o} V on the first sample, want {want:?} V");
        assert!(i_want.is_none_or(|w| (i - w).abs() <= w0_i(w)), "{what}: elementI {i:e} on the first sample, want {i_want:?}");
    };
    step(&mut e, (0, 0, 10.0), Some(5.0), None, "10 V REG");
    step(&mut e, (0, 0, 6.0), Some(4.0), None, "6 V DROPOUT");
    step(&mut e, (0, 0, 10.0), Some(5.0), None, "10 V REG again");
    step(&mut e, (3, 0, 1.0), None, Some(-1.0), "2 ohm switched in: CC");
    step(&mut e, (3, 0, 0.0), Some(5.0), None, "2 ohm switched out: REG again");
    step(&mut e, (0, 0, 1.0), Some(0.0), Some(0.0), "1 V OFF");
    step(&mut e, (0, 0, 9.0), Some(5.0), None, "9 V REG from OFF");
}

#[test]
fn w3r_kind_codes_linear_reg_115_and_lm317_116_outside_the_ic_block() {
    assert_eq!((kinds::LINEAR_REG, kinds::LM317), (115, 116));
    for code in [kinds::LINEAR_REG, kinds::LM317] {
        assert!(crate::devices::kernel::is_regime_kind(code), "{code} is a regime kernel");
        assert_eq!(crate::devices::kernel::regime_count(code), 4);
    }
}

/// W3R2 item 1 (the lm317 skeleton's "expected pass, got fail"): classic's
/// per-solve headroom active set (sim-engine `_regulatorHeadroomRegime`,
/// w3-classic-semantics 1.4) lets a regulator's capability only fall inside
/// one solve, REG -> DROPOUT -> OFF. An LM317 (240/720, 100 ohm load)
/// regulating from 12 V whose input steps to 5 V sees headroom
/// `V_in - V_adj = 5 - 3.72 = 1.28 V <= vdropout` under REG and goes OFF;
/// under OFF the output collapses and the headroom (5 V) would ask for REG
/// again, which the active set refuses. Classic's every sample from there
/// is 0 V (its commit says REG, and the next solve repeats the same path).
#[test]
fn w3r_lm317_input_step_under_its_headroom_stays_off_as_classic_per_solve_headroom_set() {
    // vs node 1; LM317 [in 1, adj 3, out 2]; R1 240 out -> adj; R2 720 adj -> 0; RL 100 out -> 0.
    // The skeleton's part: no catalog uid, so no quiescent current (compile's regulatorQuiescentCurrent).
    let board = program(5, vec![vsrc(0, 1, 12.0), reg(kinds::LM317, 1, 1, 3, 2, 4, [1.25, 2.0, 1.5, 0.0, 1e5]), res(2, 2, 3, 240.0), res(3, 3, 0, 720.0), res(4, 2, 0, 100.0)]);
    for host in [1e-3, 1e-4] {
        let mut e = Engine::load(&board).expect("loads");
        e.advance(0.01).expect("advances");
        assert!((e.voltages()[2] - 5.0).abs() < 0.05, "12 V: REG, V_out {}", e.voltages()[2]);
        e.set_params(&[(0, 0, 5.0)]).expect("live param");
        let mut t = 0.01;
        for k in 0..10 {
            t += host;
            e.advance(t).expect("advances");
            let (o, a) = (e.voltages()[2], e.voltages()[3]);
            assert!(o.abs() <= w0(0.0) && a.abs() <= w0(0.0), "host {host}: sample {k} after 12 -> 5 V: V_out {o} V, V_adj {a} V, want 0 (OFF, classic)");
        }
        e.set_params(&[(0, 0, 15.0)]).expect("live param");
        t += host;
        e.advance(t).expect("advances");
        assert!((e.voltages()[2] - 5.0).abs() < 0.05, "host {host}: 15 V: REG again, V_out {}", e.voltages()[2]);
    }
}

/// W3R2 item 2 (regulator-cc-exit "enters CC on the first 10 ns step"):
/// a 7805 settled in REG into 100 ohm || 100 uF whose load steps 0.2 %
/// over its 1 A limit (a switch adds the parallel resistor) enters CC on
/// the first 10 ns step, as classic's entry clamp does inside that step's
/// solve, and delivers exactly the limit on every step after (no REG frame
/// over the limit, no located crossing).
#[test]
fn w3r_7805_with_100uf_enters_cc_on_the_first_10ns_step_and_holds_the_limit() {
    let over = 5.0 / 1.002;
    let rx = 1.0 / (1.0 / over - 1.0 / 100.0);
    let mut b = board_7805(12.0, 100.0);
    b.node_count = 5;
    b.devices[1].params[param_iq()] = 0.0;
    b.devices.push(Device { kind: kinds::SWITCH, component_index: 3, pins: vec![pin(2), pin(4)], params: vec![0.0], blob: vec![] });
    b.devices.push(res(4, 4, 0, rx));
    b.devices.push(Device { kind: kinds::CAPACITOR, component_index: 5, pins: vec![pin(2), pin(0)], params: vec![1e-4, 0.0, 0.0], blob: vec![] });
    let mut e = Engine::load(&b).expect("loads");
    let mut t = 0.0;
    for _ in 0..200 {
        t += 1e-4;
        e.advance(t).expect("advances");
    }
    let settled = e.voltages()[2];
    assert!((settled - 5.0).abs() < 1e-6, "settled REG at 5 V, got {settled}");
    e.set_params(&[(3, 0, 1.0)]).expect("live param");
    // The rail's fall on each 10 ns step under CC is (I_load - limit) h / C,
    // the same on every early step (tau = R C = 0.5 ms): the first step's
    // fall equals the next ones' when CC holds over the whole first step, as
    // classic's entry clamp makes it (the switch's own on-resistance sets
    // I_load, so the test compares the steps with each other).
    let mut bad = Vec::new();
    let mut falls = Vec::new();
    let mut prev = settled;
    for k in 1..=2000 {
        t += 1e-8;
        e.advance(t).expect("advances");
        let i = e.currents()[1];
        let v = e.voltages()[2];
        if k <= 3 {
            falls.push(v - prev);
        }
        prev = v;
        if (i.abs() - 1.0).abs() > 1e-9 && bad.len() < 6 {
            bad.push((k, i, v));
        }
    }
    assert!(bad.is_empty(), "steps off the 1 A limit (step, elementI, V_out): {bad:?}");
    assert!(falls[2] < 0.0 && (falls[0] / falls[2] - 1.0).abs() < 1e-3, "the rail's fall on steps 1, 2, 3: {falls:?} (CC over the whole first step: equal)");
}

fn param_iq() -> usize {
    crate::devices::regulator::param::IQ
}

/// W3R3 item 1: regulator-cc-exit's "a millionth over its limit" boards. The
/// REG candidate passes 1 + delta A, past the entry clamp's
/// 1 + 1e-12 + 1e-6 A by 1e-11 A (delta 1.00001e-6) or 1e-10 A (1.0001e-6):
/// classic enters CC and holds exactly 1 A. A REG/DROPOUT law with a DC error
/// over 1e-11 A (the 1e9 S servo's I / (G R) = 2e-10 A) never enters CC.
#[test]
fn w3r_7805_a_millionth_over_its_limit_enters_cc_exactly() {
    for delta in [1.00001e-6, 1.0001e-6] {
        let mut b = board_7805(12.0, 5.0 / (1.0 + delta));
        b.devices[1].params[param_iq()] = 0.0;
        let mut e = Engine::load(&b).expect("loads");
        let mut t = 0.0;
        for k in 0..200 {
            t += 1e-4;
            e.advance(t).expect("advances");
            let i = e.currents()[1];
            assert!((i + 1.0).abs() <= 1e-12, "delta {delta:e}, step {k}: elementI {i:e}, CC holds exactly -1 A");
        }
    }
}

/// W3R5 item 3: a code 91 record on device `device` (`[device, rThetaJA,
/// tauS, hasShutdown, tripC, restartC]`).
fn thermal(device: usize, r_theta: f64, tau_s: f64, trip_c: f64, restart_c: f64) -> Device {
    Device { kind: kinds::THERMAL, component_index: device, pins: vec![], params: vec![device as f64, r_theta, tau_s, 1.0, trip_c, restart_c], blob: vec![] }
}

/// W3R5 item 3: a 7805 from 12 V into 10 ohm with a thermal identity (50
/// C/W, tau 0.1 s, trip 150 C, restart 135 C, ambient 25 C). Fine reference
/// (the one-pole network's closed form, classic's TP:526-538 hysteresis):
/// classic's drive (SE:8213) `(12 - 5) 0.5 + 12 Iq` W, 0 in shutdown; `T`
/// rises toward `25 + 50 P`, trips at 150 C, and the part is forced OFF
/// (amps-regulators.ts `thermalShutdown ? 3`: the output at 0 V, x = 0, no
/// Iq), cools to 135 C, restarts in REG and heats again. Fails on the base
/// (no regulator takes a thermal record); with the record and drive but no
/// forced regime, the output holds 5 V through the trip.
#[test]
fn w3r5_a_7805_heats_by_classics_drive_trips_off_at_its_shutdown_and_restarts() {
    let (rt, tau, trip, restart) = (50.0, 0.1, 150.0, 135.0);
    let mut p = board_7805(12.0, 10.0);
    p.devices.push(thermal(1, rt, tau, trip, restart));
    let mut e = Engine::load(&p).expect("loads");
    let pw = 7.0 * 0.5 + 12.0 * R7805[3];
    let t_inf = 25.0 + rt * pw;
    let t_trip = -tau * ((t_inf - trip) / (t_inf - 25.0)).ln();
    let t_restart = t_trip + tau * ((trip - 25.0) / (restart - 25.0)).ln();
    let t_trip2 = t_restart + tau * ((t_inf - restart) / (t_inf - trip)).ln();
    let th = |e: &mut Engine, t: f64| e.debug_solver_concrete_mut().slow.thermal(1).map(|th| (th.power_at(t), th.temperature_at(t), th.shutdown)).expect("a thermal entry");
    for (t, on) in [(0.05, true), (t_trip - 1e-3, true), (t_trip + 1e-3, false), (t_restart - 1e-3, false), (t_restart + 1e-3, true), (t_trip2 - 1e-3, true), (t_trip2 + 1e-3, false)] {
        e.advance(t).expect("advances");
        let (power, temp, down) = th(&mut e, t);
        let (v, i) = (e.voltages()[2], e.currents()[1]);
        let want_t = if t < t_trip {
            t_inf + (25.0 - t_inf) * (-t / tau).exp()
        } else if t < t_restart {
            25.0 + (trip - 25.0) * (-(t - t_trip) / tau).exp()
        } else if t < t_trip2 {
            t_inf + (restart - t_inf) * (-(t - t_restart) / tau).exp()
        } else {
            25.0 + (trip - 25.0) * (-(t - t_trip2) / tau).exp()
        };
        let got = (power, temp, down, v, i);
        assert!((temp - want_t).abs() <= 1e-6 * want_t, "T at {t}: {got:?}, want {want_t} (trip {t_trip}, restart {t_restart}, trip2 {t_trip2})");
        if on {
            assert!(!down && (power - pw).abs() <= 1e-6 * pw && (v - 5.0).abs() <= w0(5.0) && (i + 0.5).abs() <= w0_i(0.5), "running at {t}: {got:?}, want {pw} W, 5 V, -0.5 A");
        } else {
            assert!(down && power == 0.0 && v.abs() <= w0(0.0) && i.abs() <= w0_i(0.0), "shut down at {t}: {got:?}, want 0 W, 0 V, 0 A");
        }
    }
}

/// W3R5 item 3: the LM317's drive is classic's `max(0, Vin - Vout) |x| +
/// max(0, Vin - Vadj) Iq` (SE:8213), not `sum v i` over its terminals, which
/// adds its 100 kohm adjust pull-down's `Vadj^2 / 100 k` and moves the Iq
/// term to `(Vin - Vadj) Iq` only by the reference pin's voltage. 12 V in,
/// 240 / 720 divider (5 V), 50 ohm load: no shutdown is reached (P ~ 0.7 W).
#[test]
fn w3r5_an_lm317_heats_by_classics_drive_not_its_terminal_v_i() {
    let mut p = program(5, vec![vsrc(0, 1, 12.0), reg(kinds::LM317, 1, 1, 3, 2, 4, RLM317), res(2, 2, 3, 240.0), res(3, 3, 0, 720.0), res(4, 2, 0, 50.0)]);
    p.devices.push(thermal(1, 50.0, 0.1, 150.0, 135.0));
    let mut e = Engine::load(&p).expect("loads");
    e.advance(1e-3).expect("advances");
    let v: Vec<f64> = e.voltages().to_vec();
    let x = e.currents()[1];
    let want = (v[1] - v[2]).max(0.0) * x.abs() + (v[1] - v[3]).max(0.0) * RLM317[3];
    let got = e.debug_solver_concrete_mut().slow.thermal(1).expect("a thermal entry").power_at(1e-3);
    assert!((got - want).abs() <= 1e-9 * want, "drive {got:e} W, classic's {want:e} W (out {}, adj {}, x {x})", v[2], v[3]);
}

/// W3R6 item 2: the 7805 of `w3r5_a_7805_heats_...` in thermal shutdown is
/// carried across a reload (its W2c `FAMILY_SLOW` record's shutdown flag,
/// `apply_stamp` forcing OFF before the seed) and a snapshot restore (the
/// engine's clone), so it stays OFF at 0 V and restarts at the closed form's
/// restart instant. Fails without `apply_stamp`'s forced regime (the reload
/// seeds REG at 5 V).
#[test]
fn w3r6_a_7805_in_thermal_shutdown_stays_off_across_a_reload_and_a_restore() {
    let (rt, tau, trip, restart) = (50.0, 0.1, 150.0, 135.0);
    let mut p = board_7805(12.0, 10.0);
    p.devices.push(thermal(1, rt, tau, trip, restart));
    let pw = 7.0 * 0.5 + 12.0 * R7805[3];
    let t_inf = 25.0 + rt * pw;
    let t_trip = -tau * ((t_inf - trip) / (t_inf - 25.0)).ln();
    let t_restart = t_trip + tau * ((trip - 25.0) / (restart - 25.0)).ln();
    let (t_a, t_b) = (t_trip + 2e-3, t_restart + 1e-3);
    let state = |e: &mut Engine, t: f64| {
        let down = e.debug_solver_concrete_mut().slow.thermal(1).expect("a thermal entry").shutdown;
        (down, e.voltages()[2], e.currents()[1], t)
    };
    let check = |what: &str, (down, v, i, t): (bool, f64, f64, f64), want_down: bool| {
        if want_down {
            assert!(down && v.abs() <= w0(0.0) && i.abs() <= w0_i(0.0), "{what}: shut down at {t}: {:?}", (down, v, i));
        } else {
            assert!(!down && (v - 5.0).abs() <= w0(5.0) && (i + 0.5).abs() <= w0_i(0.5), "{what}: running at {t}: {:?}", (down, v, i));
        }
    };
    let mut a = Engine::load(&p).expect("loads");
    a.advance(t_a).expect("advances");
    check("live", state(&mut a, t_a), true);
    // README `bo_engine_device_state`: `[reg, T, P, shutdown]` with a code 91 record.
    let row = a.device_state(1).expect("a regulator row").to_vec();
    assert!(row.len() == 4 && row[0] == 3.0 && row[2] == 0.0 && row[3] == 1.0 && row[1] < trip, "row {row:?}");
    let snap = a.snapshot();
    let mut q = p.clone();
    q.options.start_time = a.time();
    q.carry = a.carry_take().expect("carries").to_vec();
    let mut r = Engine::load(&q).expect("reloads");
    check("reloaded", state(&mut r, t_a), true);
    r.advance(t_restart - 1e-3).expect("advances");
    check("reloaded", state(&mut r, t_restart - 1e-3), true);
    r.advance(t_b).expect("advances");
    check("reloaded", state(&mut r, t_b), false);
    a.advance(t_b).expect("advances");
    check("live", state(&mut a, t_b), false);
    a.restore(&snap);
    check("restored", state(&mut a, t_a), true);
    a.advance(t_restart - 1e-3).expect("advances");
    check("restored", state(&mut a, t_restart - 1e-3), true);
    a.advance(t_b).expect("advances");
    check("restored", state(&mut a, t_b), false);
}
