//! FLOATSRC2 (blocker 57): ideal sources with no terminal reachable from the
//! datum, carried by their branch unknown (`devices::floating_source`,
//! `partition::expand_floating_sources`), through a real `Engine`.
//!
//! References: every expected number is a closed form worked from the
//! circuit (a series loop, a divider, an RC charge, the waveform's own
//! definition), never classic alone. Voltages are held to W0 (100 uV +
//! 1e-3 relative), currents to 1 nA + 1e-3 relative. Each test was shown
//! failing on the base (wip/v1 ca85ac7b): ship-logs/floatsrc2/NOTES.md.

use crate::engine::Engine;
use crate::error::ERR_UNSUPPORTED_TOPOLOGY;
use crate::kinds::{self, signal_gen_param as sg};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob }
}

fn vsrc(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    dev(kinds::VOLTAGE_SOURCE, ci, &[pos, neg], vec![v], vec![])
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    dev(kinds::RESISTOR, ci, &[a, b], vec![r], vec![])
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    dev(kinds::CAPACITOR, ci, &[a, b], vec![c, 0.0, 0.0], vec![])
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { node_count, options: Options::default(), digital_slot_count: 1, channel_slot_count: 0, devices, carry: Vec::new() }
}

#[track_caller]
fn w0_v(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() <= 100e-6 + 1e-3 * want.abs(), "{what}: got {got:e}, want {want:e}");
}

#[track_caller]
fn w0_i(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 + 1e-3 * want.abs(), "{what}: got {got:e}, want {want:e}");
}

/// The loop every static test uses: `V1` (device 0, `va` volts) fixes node
/// 1; `R1` (1 kohm) from 1 to `p` (node 2); the floating source (device 2)
/// from `neg = p` to `pos = q` (node 3); `R2` (1 kohm) from `q` to the
/// datum. Closed form: `I = (va + E) / 2000` round the loop, `V(p) = va -
/// 1000 I`, `V(q) = 1000 I`, and the source's `elementI = -I` (the current
/// into `pos` from the circuit, negative while delivering).
fn loop_program(va: f64, source: Device) -> Program {
    program(4, vec![vsrc(0, 1, 0, va), resistor(1, 1, 2, 1000.0), source, resistor(3, 3, 0, 1000.0)])
}

#[track_caller]
fn check_loop(e: &Engine, what: &str, va: f64, emf: f64) {
    let i = (va + emf) / 2000.0;
    w0_v(&format!("{what}: V(p)"), e.voltages()[2], va - 1000.0 * i);
    w0_v(&format!("{what}: V(q)"), e.voltages()[3], 1000.0 * i);
    w0_i(&format!("{what}: elementI"), e.currents()[2], -i);
}

#[test]
fn f1_f5_a_floating_voltage_source_between_two_resistive_nets_holds_its_value_and_reads_its_branch_current() {
    // Base: -3 "floating". Closed form: I = 8/2000 = 4 mA, V(p) = 1, V(q) = 4,
    // elementI = -4 mA (delivering).
    let e = Engine::load(&loop_program(5.0, vsrc(2, 3, 2, 3.0))).unwrap();
    check_loop(&e, "F1", 5.0, 3.0);
    assert_eq!(e.voltages().len(), 4, "no internal node is published");
    assert_eq!(e.currents().len(), 4, "no internal device is published");
    // F5: the sign follows the loop: absorbing when the anchored source wins.
    let e = Engine::load(&loop_program(-9.0, vsrc(2, 3, 2, 3.0))).unwrap();
    check_loop(&e, "F5 absorbing", -9.0, 3.0);
    assert!(e.currents()[2] > 0.0, "absorbing reads positive");
}

#[test]
fn f1_a_floating_bench_psu_without_a_limit_is_carried_as_a_constant_source() {
    let psu = dev(kinds::BENCH_PSU, 2, &[3, 2], vec![3.0, 0.0], vec![]);
    let e = Engine::load(&loop_program(5.0, psu)).unwrap();
    check_loop(&e, "PSU", 5.0, 3.0);
}

#[test]
fn f2_two_floating_sources_in_series_add() {
    // p -(2 V)- m -(1 V)- q: the loop of F1 with E = 3 V, and V(m) = V(p) + 2.
    let p = program(5, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 4, 2, 2.0), resistor(3, 3, 0, 1000.0), vsrc(4, 3, 4, 1.0)]);
    let e = Engine::load(&p).unwrap();
    check_loop(&e, "F2", 5.0, 3.0);
    w0_v("F2: V(m)", e.voltages()[4], 1.0 + 2.0);
    w0_i("F2: elementI of the second", e.currents()[4], -4e-3);
}

#[test]
fn f3_floating_sources_in_a_cycle_or_on_one_node_decline_as_a_loop() {
    // Two in parallel: their branch currents are not determined.
    let parallel = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 3, 2, 3.0), resistor(3, 3, 0, 1000.0), vsrc(4, 3, 2, 3.0)]);
    let shorted = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 2, 2, 3.0), resistor(3, 2, 0, 1000.0)]);
    for (what, p) in [("parallel", parallel), ("pos == neg", shorted)] {
        let err = Engine::load(&p).err().unwrap_or_else(|| panic!("{what}: loads"));
        assert_eq!(err.code, ERR_UNSUPPORTED_TOPOLOGY, "{what}");
        assert!(err.message.contains("a loop of ideal sources"), "{what}: {}", err.message);
    }
}

#[test]
fn f7_a_floating_source_charging_one_capacitor_steps_on_the_rc_law() {
    // V1 5 V at node 1, 1 kohm to p, the source (3 V) p -> q, 1 uF from q to
    // the datum, empty at load: V(q) = 8 (1 - exp(-t/RC)), RC = 1 ms,
    // V(p) = V(q) - 3, elementI = -(8 - V(q)) / 1000.
    let p = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 3, 2, 3.0), capacitor(3, 3, 0, 1e-6)]);
    let mut e = Engine::load(&p).unwrap();
    let tau = 1e-3;
    for k in [0.1, 1.0, 3.0, 5.0] {
        e.advance(k * tau).unwrap();
        let vq = 8.0 * (1.0 - (-k).exp());
        w0_v(&format!("V(q) at {k} tau"), e.voltages()[3], vq);
        w0_v(&format!("V(p) at {k} tau"), e.voltages()[2], vq - 3.0);
        // The partition steps on its LTE alone (the branch row leaves no
        // rate bound, NOTES open item 1), so the current, a small difference
        // late in the charge, is held to W0 of the loop's scale (8 mA), and
        // to R1's own current from the published voltages (KCL, the node
        // shunts 1e-12 S x 10 V aside) tightly.
        let i = -(8.0 - vq) / 1000.0;
        assert!((e.currents()[2] - i).abs() <= 1e-9 + 1e-3 * 8e-3, "elementI at {k} tau: got {:e}, want {i:e}", e.currents()[2]);
        let i_r1 = (5.0 - e.voltages()[2]) / 1000.0;
        assert!((e.currents()[2] + i_r1).abs() <= 1e-10 + 1e-9 * i_r1.abs(), "KCL at {k} tau: elementI {:e}, R1 {i_r1:e}, V(q) {:e}", e.currents()[2], e.voltages()[3]);
    }
}

// ---- floating waveform sources: E(t) is the driven value ----

fn generator(shape: u32, amplitude: f64, offset: f64, frequency: f64) -> Device {
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = shape as f64;
    params[sg::AMPLITUDE] = amplitude;
    params[sg::OFFSET] = offset;
    params[sg::FREQUENCY] = frequency;
    params[sg::DUTY] = 0.5;
    params[sg::TR] = 1e-6;
    params[sg::TF] = 1e-6;
    params[sg::PW] = 5e-4;
    params[sg::SEED] = 1.0;
    params[sg::ENABLED] = 1.0;
    dev(kinds::SIGNAL_GEN, 2, &[3, 2], params, vec![0.0])
}

/// The waveform's own definition at `t` (phase 0, delay 0), written from the
/// shapes' specification (spec 8.12.2; a clock high for `duty` of each
/// period from its start, a pulse `[v1, v2, td, tr, tf, pw, per]` in the
/// SPICE form), not from the engine's schedule.
fn closed_form(name: &str, t: f64) -> f64 {
    let frac = |f: f64| (t * f).rem_euclid(1.0);
    match name {
        "clock" => if frac(37.0) < 0.3 { 5.0 } else { 0.0 },
        "pulse" => {
            let tm = t.rem_euclid(20e-3);
            if tm < 2e-3 {
                4.0 * tm / 2e-3
            } else if tm < 7e-3 {
                4.0
            } else if tm < 10e-3 {
                4.0 - 4.0 * (tm - 7e-3) / 3e-3
            } else {
                0.0
            }
        }
        "sine" => 0.5 + 1.5 * (2.0 * std::f64::consts::PI * 37.0 * t).sin(),
        "square" => 0.5 + 1.5 * if frac(37.0) < 0.5 { 1.0 } else { -1.0 },
        "triangle" => {
            let x = frac(37.0);
            0.5 + 1.5 * if x < 0.5 { -1.0 + 4.0 * x } else { 3.0 - 4.0 * x }
        }
        "sawtooth" => 0.5 + 1.5 * (-1.0 + 2.0 * frac(37.0)),
        _ => unreachable!(),
    }
}

fn waveform_source(name: &str) -> Device {
    match name {
        "clock" => dev(kinds::CLOCK, 2, &[3, 2], vec![37.0, 0.3, 5.0, 0.0, 0.0], vec![0.0]),
        "pulse" => dev(kinds::PULSE_SOURCE, 2, &[3, 2], vec![0.0, 4.0, 0.0, 2e-3, 3e-3, 5e-3, 20e-3], vec![0.0]),
        "sine" => generator(sg::SHAPE_SINE, 1.5, 0.5, 37.0),
        "square" => generator(sg::SHAPE_SQUARE, 1.5, 0.5, 37.0),
        "triangle" => generator(sg::SHAPE_TRIANGLE, 1.5, 0.5, 37.0),
        "sawtooth" => generator(sg::SHAPE_RAMP, 1.5, 0.5, 37.0),
        _ => unreachable!(),
    }
}

#[test]
fn f4_every_floating_waveform_source_drives_its_value_at_three_frame_sizes() {
    // The F1 loop with V1 = 2 V and the waveform between p and q. At each
    // frame end away from an edge (where the definition jumps), V(p), V(q)
    // and elementI follow E(t) by the loop's closed form.
    const T_END: f64 = 0.1;
    for name in ["clock", "pulse", "sine", "square", "triangle", "sawtooth"] {
        for (frame_name, frame) in [("1 ms", 1e-3), ("1/60 s", 1.0 / 60.0), ("whole", T_END)] {
            let mut e = Engine::load(&loop_program(2.0, waveform_source(name))).unwrap_or_else(|err| panic!("{name}: {}", err.message));
            check_loop(&e, &format!("{name} at load"), 2.0, closed_form(name, 0.0));
            let mut checked = 0;
            let mut now = 0.0f64;
            while now < T_END {
                now = (now + frame).min(T_END);
                e.advance(now).unwrap_or_else(|err| panic!("{name} {frame_name} at {now}: {}", err.message));
                if (closed_form(name, now + 1e-7) - closed_form(name, now - 1e-7)).abs() > 0.01 {
                    continue;
                }
                check_loop(&e, &format!("{name}, {frame_name} frames, t = {now}"), 2.0, closed_form(name, now));
                checked += 1;
            }
            assert!(checked >= 1, "{name} {frame_name}: no frame end away from an edge");
        }
    }
}

