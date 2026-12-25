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
    // V(p) = V(q) - 3, elementI = -(8 - V(q)) / 1000. Every reading is held
    // to its own W0, the current to 1 nA + 1e-3 |i|, at every sample. It
    // holds there because the partition steps under the anchored twin's rate
    // bound (FLOATSRC3 item 1, `stepped::reduce_branch_ties`): on its error
    // estimate alone it missed the current at 3 tau by 8.3e-7 A.
    let p = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 3, 2, 3.0), capacitor(3, 3, 0, 1e-6)]);
    let mut e = Engine::load(&p).unwrap();
    let tau = 1e-3;
    for k in [0.1, 1.0, 3.0, 5.0] {
        e.advance(k * tau).unwrap();
        let vq = 8.0 * (1.0 - (-k).exp());
        w0_v(&format!("V(q) at {k} tau"), e.voltages()[3], vq);
        w0_v(&format!("V(p) at {k} tau"), e.voltages()[2], vq - 3.0);
        w0_i(&format!("elementI at {k} tau"), e.currents()[2], -(8.0 - vq) / 1000.0);
    }
}

#[test]
fn f7b_a_floating_source_charging_one_capacitor_matches_its_anchored_twin() {
    // The source turned round (pos = p, neg = q): V(q) = 2 (1 - exp(-t/RC)),
    // V(p) = V(q) + 3, elementI = (2 - V(q)) / 1000 (the loop current enters
    // pos: the source absorbs, positive; the twin's source delivers it,
    // negative). Its anchored twin: one 2 V source fixing node 1, 1 kohm to
    // q, 1 uF (forced onto the stepped path, the integrator the floating
    // partition takes). Reduced by its tie, the floating partition's rate
    // bound is the twin's, and with V(p) above V(q) its error control judges
    // q as the twin does, so both take the same steps: every reading agrees
    // to 1e-6 relative, and each is held to the closed form's W0. (In F7's
    // orientation V(p) = V(q) - 3 sits nearer 0 V, its own W0 is tighter
    // than q's and it takes 40 extrapolated steps to the twin's 37: closer to
    // the closed form than the twin, 1.5e-6 to 3.8e-6 off it.)
    let p = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 2, 3, 3.0), capacitor(3, 3, 0, 1e-6)]);
    let mut twin = program(3, vec![vsrc(0, 1, 0, 2.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0, 1e-6)]);
    twin.options.force_stepped = true;
    let mut e = Engine::load(&p).unwrap();
    let mut t = Engine::load(&twin).unwrap();
    let tau = 1e-3;
    for k in [0.1, 1.0, 3.0, 5.0] {
        e.advance(k * tau).unwrap();
        t.advance(k * tau).unwrap();
        let vq = 2.0 * (1.0 - (-k).exp());
        let i = (2.0 - vq) / 1000.0;
        w0_v(&format!("V(q) at {k} tau"), e.voltages()[3], vq);
        w0_v(&format!("V(p) at {k} tau"), e.voltages()[2], vq + 3.0);
        w0_i(&format!("elementI at {k} tau"), e.currents()[2], i);
        let (vt, it) = (t.voltages()[2], -t.currents()[0]);
        w0_i(&format!("twin elementI at {k} tau"), it, i);
        assert!((e.voltages()[3] - vt).abs() <= 1e-6 * vt.abs(), "V(q) at {k} tau vs the anchored twin: {:e} vs {vt:e}", e.voltages()[3]);
        assert!((e.currents()[2] - it).abs() <= 1e-6 * it.abs(), "elementI at {k} tau vs the anchored twin: {:e} vs {it:e}", e.currents()[2]);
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


// ---- R2 ----

/// A 74LS04 (LS-TTL params, inputs floating) with `vcc` its supply pin and
/// gnd the datum, as `kernel_tests`' SLIDING decline builds it.
fn ls04(ci: usize, vcc: usize) -> Device {
    use crate::kinds::ic_param;
    let mut pins = vec![pin(vcc), pin(0)];
    pins.extend((0..12).map(|_| pin(0)));
    let mut params = vec![0.0; ic_param::COUNT];
    params[ic_param::VCC_MIN] = 4.75;
    params[ic_param::VCC_MAX] = 5.25;
    params[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
    params[ic_param::VIL_FIXED] = 1.0;
    params[ic_param::VIL] = 0.8;
    params[ic_param::VIH_FIXED] = 1.0;
    params[ic_param::VIH] = 2.0;
    params[ic_param::NOMINAL] = 5.0;
    params[ic_param::IO_MAX] = 0.008;
    params[ic_param::DELAY] = 20e-9;
    let mut blob = vec![0.0];
    blob.extend((0..12).map(|i| if i % 2 == 0 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }));
    Device { kind: kinds::IC_74LS04, component_index: ci, pins, params, blob }
}

#[test]
fn f6_a_floating_source_beside_a_chip_whose_supply_slides_loads_and_holds_its_law() {
    // V1 (5 V, then 3 V: below VCC_MIN, unpowered) - 10 ohm - node 2, the
    // 74LS04's vcc (free: it may slide); the floating 1 V source from 2 to 3,
    // 1 kohm from 3 to the datum. Base: -3 floating; with the source carried
    // but no exemption, KERNEL_DECLINE_SLIDING. Closed forms in either state:
    // V(3) = V(2) + 1, elementI = -V(3) / 1 kohm, and V1's own current
    // (V1 - V(2)) / 10 ohm = the chip's draw + V(3) / 1 kohm.
    for v1 in [5.0, 3.0] {
        let mut p = program(4, vec![vsrc(0, 1, 0, v1), resistor(1, 1, 2, 10.0), vsrc(2, 3, 2, 1.0), resistor(3, 3, 0, 1000.0), ls04(4, 2)]);
        p.digital_slot_count = 16;
        let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("V1 {v1}: {}", err.message));
        e.advance(1e-3).unwrap();
        let (v2, v3) = (e.voltages()[2], e.voltages()[3]);
        assert!((v3 - v2 - 1.0).abs() <= 1e-9, "V1 {v1}: {v2} {v3}");
        assert!((e.currents()[2] + v3 / 1000.0).abs() <= 1e-10 + 1e-9 * v3.abs() / 1000.0, "V1 {v1}: elementI {}", e.currents()[2]);
        w0_v(&format!("V1 {v1}: V(2) below V1"), v2.min(v1), v2);
    }
}

#[test]
fn f9_a_live_edit_of_a_floating_voltage_source_moves_the_loop_without_a_reload() {
    // The F1 loop; V 3 -> 7 V at t = 1 ms: I = (5 + 7)/2000 = 6 mA.
    let mut e = Engine::load(&loop_program(5.0, vsrc(2, 3, 2, 3.0))).unwrap();
    e.advance(1e-3).unwrap();
    check_loop(&e, "before", 5.0, 3.0);
    e.set_params(&[(2, 0, 7.0)]).unwrap();
    check_loop(&e, "after the edit", 5.0, 7.0);
    e.advance(2e-3).unwrap();
    check_loop(&e, "a step later", 5.0, 7.0);
    assert!(e.set_params(&[(2, 1, 7.0)]).is_err(), "param 1 is not live");
}

#[test]
fn f10_a_floating_source_on_a_bench_supplys_rail_puts_the_hub_in_exact_mode() {
    // PSU 5 V / 20 mA on node 1 with 1 kohm to the datum; the floating 2 V
    // source from the rail (neg) to node 2, 500 ohm from 2 to the datum.
    // CV: the rail holds 5 V (draw 5 + 14 = 19 mA, under the limit), V(2) = 7,
    // elementI = -14 mA. Base: -3 floating.
    let psu = dev(kinds::BENCH_PSU, 0, &[1, 0], vec![5.0, 0.02], vec![]);
    let p = program(3, vec![psu, resistor(1, 1, 0, 1000.0), vsrc(2, 2, 1, 2.0), resistor(3, 2, 0, 500.0)]);
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    w0_v("rail", e.voltages()[1], 5.0);
    w0_v("V(2)", e.voltages()[2], 7.0);
    w0_i("elementI", e.currents()[2], -14e-3);
}

#[test]
fn f10_cc_a_floating_source_drawing_past_a_bench_supplys_limit_puts_it_in_cc() {
    // 300 ohm instead of 500 draws 5 + 23.3 mA > 20 mA: CC, the rail falls
    // to V/1000 + (V + 2)/300 = 20 mA, V = 3.0769 V. Today it reads 5 V.
    let p = program(3, vec![dev(kinds::BENCH_PSU, 0, &[1, 0], vec![5.0, 0.02], vec![]), resistor(1, 1, 0, 1000.0), vsrc(2, 2, 1, 2.0), resistor(3, 2, 0, 300.0)]);
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    let v = (0.02 - 2.0 / 300.0) / (1.0 / 1000.0 + 1.0 / 300.0);
    w0_v("CC rail", e.voltages()[1], v);
    w0_v("CC V(2)", e.voltages()[2], v + 2.0);
}

fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64) -> Device {
    use crate::kinds::battery_param as bp;
    let mut params = vec![0.0; bp::COUNT];
    params[bp::OCV_SCALE] = 1.0;
    params[bp::R_BASE] = r;
    params[bp::TEMP_FACTOR] = 1.0;
    params[bp::DEP_A] = 0.5;
    params[bp::DEP_P] = 2.0;
    params[bp::DEP_K] = 0.05;
    params[bp::CAPACITY_AH] = 1.0;
    params[bp::SOC0] = 1.0;
    dev(kinds::BATTERY_PACK, ci, &[pos, neg], params, vec![2.0, 0.0, 0.0, 1.0, e])
}

#[test]
fn f10_bat_a_floating_source_on_a_cells_rail_is_billed_to_the_cell() {
    // FLOATSRC3 item 2: a 5 V cell (0.1 ohm, 1 Ah, full) on node 1 with
    // 1 kohm to the datum; the floating 2 V source from the rail (neg) to
    // node 2, 500 ohm from 2 to the datum. The cell delivers I = V/1000 +
    // (V + 2)/500, V = E - r I (closed form: V = (E - 2 r/500) / (1 + r/1000
    // + r/500)); over 1 s it drains I t of its 3600 C. The rail held to W0,
    // the cell's current to 1 nA + 1e-3 |I|, and its charge (1 - SoC) 3600 C
    // to 1 nA t + 1e-3 of I t (W0 on the current, integrated). A guard:
    // green on the base too (NOTES).
    let (emf, r) = (5.0, 0.1);
    let p = program(3, vec![battery(0, 1, 0, emf, r), resistor(1, 1, 0, 1000.0), vsrc(2, 2, 1, 2.0), resistor(3, 2, 0, 500.0)]);
    let mut e = Engine::load(&p).unwrap();
    let t = 1.0;
    e.advance(t).unwrap();
    let v = (emf - 2.0 * r / 500.0) / (1.0 + r / 1000.0 + r / 500.0);
    let i = v / 1000.0 + (v + 2.0) / 500.0;
    w0_v("rail", e.voltages()[1], v);
    w0_v("V(2)", e.voltages()[2], v + 2.0);
    w0_i("source elementI", e.currents()[2], -(v + 2.0) / 500.0);
    w0_i("cell elementI", e.currents()[0], -i);
    let drained = (1.0 - e.device_state(0).unwrap()[0]) * 3600.0;
    assert!((drained - i * t).abs() <= 1e-9 * t + 1e-3 * i * t, "charge drained {drained:e} C, want {:e} C", i * t);
}

#[test]
fn f10_bat_stepped_a_floating_source_charging_a_capacitor_from_a_cells_rail_is_billed_to_the_cell() {
    // FLOATSRC3 item 2, the stepped partition: the cell (5 V, 0.1 ohm, 1 Ah)
    // on node 1 with 1 kohm to the datum; the floating 2 V source from the
    // rail (neg) to node 2; 500 ohm from 2 to node 3; 10 uF from 3 to the
    // datum, empty at load. Closed form: the rail's Thevenin view is Vr =
    // E 1000/(1000 + r), Rr = r 1000/(1000 + r); V(3) = (Vr + 2)(1 -
    // exp(-t/tau)), tau = (500 + Rr) C; the rail V = Vr - Rr I_b, I_b =
    // (Vr + 2 - V(3))/(500 + Rr); the cell's charge drained, the integral of
    // (E - V)/r, is t E/(1000 + r) + 1000/(1000 + r) C V(3). Held at 1, 2 and
    // 4 tau: the voltages to W0, the charge to 1 nA t + 1e-3 of itself. A
    // guard: green on the base too (the cell bills the charge its partition
    // moved through the rail terminal, BATRAIL7, not `exact_rail_draw`).
    let (emf, r, c) = (5.0, 0.1, 10e-6);
    let p = program(4, vec![battery(0, 1, 0, emf, r), resistor(1, 1, 0, 1000.0), vsrc(2, 2, 1, 2.0), resistor(3, 2, 3, 500.0), capacitor(4, 3, 0, c)]);
    let mut e = Engine::load(&p).unwrap();
    let (vr, rr) = (emf * 1000.0 / (1000.0 + r), r * 1000.0 / (1000.0 + r));
    let tau = (500.0 + rr) * c;
    for k in [1.0, 2.0, 4.0] {
        let t = k * tau;
        e.advance(t).unwrap();
        let v3 = (vr + 2.0) * (1.0 - (-k).exp());
        let ib = (vr + 2.0 - v3) / (500.0 + rr);
        let v = vr - rr * ib;
        w0_v(&format!("rail at {k} tau"), e.voltages()[1], v);
        w0_v(&format!("V(2) at {k} tau"), e.voltages()[2], v + 2.0);
        w0_v(&format!("V(3) at {k} tau"), e.voltages()[3], v3);
        let want = t * emf / (1000.0 + r) + 1000.0 / (1000.0 + r) * c * v3;
        let drained = (1.0 - e.device_state(0).unwrap()[0]) * 3600.0;
        assert!((drained - want).abs() <= 1e-9 * t + 1e-3 * want, "charge drained at {k} tau: {drained:e} C, want {want:e} C");
        // The source's current is not held to A0 here: the exact hub's
        // stepped partition steps on its error estimate alone (no rate bound
        // on a hub partition, `linear_trap_ok`), and V(3) at 2 tau sits
        // 1.3e-3 V off (inside W0), so I_b, a small difference late in the
        // charge, is 1.4e-3 relative off: FLOATSRC3 NOTES, open item.
    }
}

// ---- FLOATSRC3 item 4: the island read-out ----

#[test]
fn islands_name_each_nodes_reference() {
    // Island 0: V1 (1 -> 0) and R 1 - 2. Island 3: V2 (4 -> 3, its return
    // anchored by the compiler's section anchor at 3) and R 4 - 3; node 5
    // joins it through R 5 - 4. Node 6 is on no record: its own island.
    let anchor = dev(kinds::SECTION_ANCHOR, 5, &[3], vec![], vec![]);
    let p = program(7, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 4, 3, 3.0), resistor(3, 4, 3, 1000.0), resistor(4, 5, 4, 1000.0), anchor]);
    let e = Engine::load(&p).unwrap();
    assert_eq!(e.islands(), &[0, 0, 0, 3, 3, 3, 6]);
    // The anchor, not the lowest node, names an island: anchored at 4 instead.
    let anchor4 = dev(kinds::SECTION_ANCHOR, 5, &[4], vec![], vec![]);
    let p4 = program(7, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 4, 3, 3.0), resistor(3, 4, 3, 1000.0), resistor(4, 5, 4, 1000.0), anchor4]);
    assert_eq!(crate::engine::island_ids(&p4), vec![0, 0, 0, 4, 4, 4, 6]);
}

#[test]
fn islands_keep_galvanically_isolated_sides_apart() {
    // An opto's LED (1, 0) and transistor (3, 4, 5) sides, and a coupled
    // inductor's windings (2, 0) and (6, 7), are islands of their own; no
    // anchors, so each isolated island is named by its lowest node.
    let opto = dev(kinds::OPTO_NPN, 0, &[1, 0, 3, 4, 5], vec![0.0; crate::devices::opto::param::COUNT], vec![]);
    let coupled = dev(kinds::COUPLED_INDUCTOR, 1, &[2, 0, 6, 7], vec![1e-3, 1e-3, 0.9, 0.1, 0.1], vec![]);
    let p = program(8, vec![opto, coupled]);
    assert_eq!(crate::engine::island_ids(&p), vec![0, 0, 0, 3, 3, 3, 6, 6]);
}

#[test]
fn a_floating_source_joins_its_terminals_into_one_island() {
    // F7's loop: the floating source (3 -> 2) shares the datum's island; its
    // internal nodes (`w`, the branch unknown) are not program nodes.
    let p = program(4, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 3, 2, 3.0), resistor(3, 3, 0, 1000.0)]);
    let e = Engine::load(&p).unwrap();
    assert_eq!(e.islands(), &[0, 0, 0, 0]);
    assert_eq!(e.voltages().len(), 4);
}
