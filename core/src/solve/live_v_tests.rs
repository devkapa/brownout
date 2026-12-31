//! W2c piece 5: a voltage source's `V` set live (ruling R57 D12 (a); core/
//! README.md, "Live V"). `bo_engine_set_params` on a `voltage_source`'s
//! param 0 is a source edge on its fixed node at the engine's time: every
//! node the source fixes, and every source stacked on it, takes its new
//! value; what reads them re-solves as at any discontinuity. Each case is
//! held to classic's answer to the same edit, a carrying reload (W2c's seed):
//! digital identical, analog within W0.

use super::slow_tests::ic;
use crate::carry;
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, a: usize, b: usize, params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: vec![pin(a), pin(b)], params, blob: vec![] }
}

fn program(node_count: usize, digital: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: digital, channel_slot_count: 0, devices }
}

fn w0_volts(got: f64, want: f64) -> bool {
    (got - want).abs() <= 1e-4 + 1e-3 * got.abs().max(want.abs())
}

fn w0_amps(got: f64, want: f64) -> bool {
    (got - want).abs() <= 1e-9 + 1e-3 * got.abs().max(want.abs())
}

/// `p` run to `t_set`, source `src` set to `v` there, and run on through
/// `after`; against the same run reloaded at `t_set` onto `p` with `v`,
/// carrying. Digital slots bit for bit, voltages and currents within W0.
fn live_against_reload(name: &str, p: &Program, src: usize, v: f64, t_set: f64, after: &[f64]) {
    live_param_against_reload(name, p, src, 0, v, t_set, after);
}

/// [`live_against_reload`] for any live param.
fn live_param_against_reload(name: &str, p: &Program, device: usize, param: usize, v: f64, t_set: f64, after: &[f64]) {
    let mut live = Engine::load(p).unwrap();
    live.advance(t_set).unwrap();
    let carry = live.carry_take().unwrap().to_vec();
    live.set_params(&[(device as u32, param as u32, v)]).unwrap_or_else(|e| panic!("{name}: set: {} {}", e.code, e.message));
    let mut q = p.clone();
    q.devices[device].params[param] = v;
    q.options.start_time = t_set;
    q.carry = carry;
    let mut reload = Engine::load(&q).unwrap();
    for (k, &t) in std::iter::once(&t_set).chain(after).enumerate() {
        if k > 0 {
            live.advance(t).unwrap();
            reload.advance(t).unwrap();
        }
        assert_eq!(live.digital_slots().iter().map(|x| x.to_bits()).collect::<Vec<_>>(), reload.digital_slots().iter().map(|x| x.to_bits()).collect::<Vec<_>>(), "{name} at {t}: the slots");
        for (n, (&g, &w)) in live.voltages().iter().zip(reload.voltages()).enumerate() {
            assert!(w0_volts(g, w), "{name} at {t}: node {n} {g} against the reload's {w}");
        }
        for (d, (&g, &w)) in live.currents().iter().zip(reload.currents()).enumerate() {
            assert!(w0_amps(g, w), "{name} at {t}: device {d} {g} A against the reload's {w} A");
        }
        // The fault records too: which devices latched what, on which pin
        // (their times are each run's own).
        let latched = |e: &mut Engine| e.records(0).unwrap().chunks(7).map(|r| (r[0], r[1], r[2], r[6])).collect::<Vec<_>>();
        assert_eq!(latched(&mut live), latched(&mut reload), "{name} at {t}: the fault records");
    }
}

#[test]
fn a_live_voltage_runs_on_as_a_carrying_reload_onto_the_new_voltage() {
    // 5 V through 1k into 1 uF (closed form; stepped when forced), set to
    // 2 V at 2 ms, mid-charge.
    let rc = program(3, 0, vec![dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]), dev(kinds::RESISTOR, 1, 1, 2, vec![1000.0]), dev(kinds::CAPACITOR, 2, 2, 0, vec![1e-6, 0.0, 0.0])]);
    live_against_reload("rc", &rc, 0, 2.0, 2e-3, &[2e-3 + 1e-6, 2.5e-3, 4e-3, 10e-3]);
    let mut stepped = rc.clone();
    stepped.options.force_stepped = true;
    live_against_reload("rc stepped", &stepped, 0, 2.0, 2e-3, &[2e-3 + 1e-6, 2.5e-3, 4e-3, 10e-3]);
    // A source stacked on the edited one: 1 V on top of V, into the same RC.
    let stacked = program(4, 0, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        dev(kinds::VOLTAGE_SOURCE, 1, 2, 1, vec![1.0]),
        dev(kinds::RESISTOR, 2, 2, 3, vec![1000.0]),
        dev(kinds::CAPACITOR, 3, 3, 0, vec![1e-6, 0.0, 0.0]),
    ]);
    live_against_reload("stacked", &stacked, 0, 3.0, 2e-3, &[2e-3 + 1e-6, 4e-3, 10e-3]);
    // A capacitor straight across the source (rule 2a), with esr: re-aimed.
    let pair = program(2, 0, vec![dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]), dev(kinds::CAPACITOR, 1, 1, 0, vec![1e-6, 10.0, 0.0]), dev(kinds::RESISTOR, 2, 1, 0, vec![100.0])]);
    live_against_reload("fixed pair", &pair, 0, 3.0, 1e-3, &[1e-3 + 1e-6, 1.01e-3, 2e-3]);
}

#[test]
fn a_live_voltage_reaches_an_ic_that_reads_it() {
    // A 10k/10k divider from the edited source into a 74LS04 (5 V of its
    // own), its output into 10k: 5 V reads 2.5 V (HIGH, output LOW); set to
    // 1 V it reads 0.5 V (LOW), so the output goes HIGH after its delay.
    let p = program(6, 6, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        dev(kinds::RESISTOR, 1, 1, 2, vec![1e4]),
        dev(kinds::RESISTOR, 2, 2, 0, vec![1e4]),
        dev(kinds::VOLTAGE_SOURCE, 3, 3, 0, vec![5.0]),
        ic(kinds::IC_74LS04, 4, 3, 0, [2, 4, 0, 5, 0, 5, 0, 5, 0, 5, 0, 5], 1e-8, 0),
        dev(kinds::RESISTOR, 5, 4, 0, vec![1e4]),
    ]);
    live_against_reload("74LS04", &p, 0, 1.0, 1e-3, &[1e-3 + 5e-9, 1e-3 + 2e-8, 2e-3]);
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    assert!(e.voltages()[4] < 0.5, "LOW before");
    e.set_params(&[(0, 0, 1.0)]).unwrap();
    e.advance(1e-3 + 2e-8).unwrap();
    assert!(e.voltages()[4] > 2.0, "HIGH after the delay: {}", e.voltages()[4]);
}

#[test]
fn a_live_voltage_that_makes_a_cold_resistor_stressable_turns_it_hot() {
    // 10 ohm across the source, rated 3 W: at 5 V at most 2.5 W, so cold. Set
    // to 7 V it dissipates 4.9 W, stress rate 4.9 / 3 - 1, and latches that
    // long after the set: 1 / 0.6333 = 1.5789 s.
    let p = program(2, 0, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        dev(kinds::RESISTOR, 1, 1, 0, vec![10.0]),
        Device { kind: kinds::RATING, component_index: 1, pins: vec![], params: vec![1.0, 3.0, 10.0], blob: vec![] },
    ]);
    let mut e = Engine::load(&p).unwrap();
    e.advance(1.0).unwrap();
    assert!(e.records(0).unwrap().is_empty());
    e.set_params(&[(0, 0, 7.0)]).unwrap();
    e.advance(4.0).unwrap();
    let r = e.records(0).unwrap().to_vec();
    assert_eq!(r.len(), 7, "latched");
    let hand = 1.0 + 1.0 / (4.9 / 3.0 - 1.0);
    assert!((r[3] - hand).abs() <= 1e-9 * hand, "at {} against {hand}", r[3]);
}

#[test]
fn a_live_voltage_is_validated_and_rolls_back_with_its_instant() {
    let p = program(3, 0, vec![dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]), dev(kinds::RESISTOR, 1, 1, 2, vec![1000.0]), dev(kinds::CAPACITOR, 2, 2, 0, vec![1e-6, 0.0, 0.0])]);
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    assert_eq!(e.set_params(&[(0, 0, f64::NAN)]).unwrap_err().code, -8, "a non-finite V");
    assert_eq!(e.set_params(&[(0, 1, 3.0)]).unwrap_err().code, -8, "no param 1");
    assert_eq!(e.set_params(&[(1, 0, 3.0)]).unwrap_err().code, -8, "a resistor is still no live param");
    e.set_params(&[(0, 0, 3.0)]).unwrap();
    assert_eq!(e.voltages()[1], 3.0, "the node takes the new value at once");
    let _ = carry::VERSION;
}

#[test]
fn a_live_voltage_whose_instant_fails_rolls_back_whole() {
    // The source powers a 74LS04 whose 1Y feeds its own 1A with no delay:
    // unpowered at 0 V, a livelock once powered. The set's instant fails and
    // rolls back: the source, the node it fixes, the static solver's folded
    // base (a 1k divider from the source), a source stacked on it and
    // everything else as before, so
    // the run goes on as a twin's that never tried.
    let p = program(7, 6, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![0.0]),
        ic(kinds::IC_74LS04, 1, 1, 0, [2, 2, 0, 5, 0, 5, 0, 5, 0, 5, 0, 5], 0.0, 0),
        dev(kinds::RESISTOR, 2, 5, 0, vec![1e4]),
        dev(kinds::RESISTOR, 3, 1, 3, vec![1e3]),
        dev(kinds::RESISTOR, 4, 3, 0, vec![1e3]),
        dev(kinds::VOLTAGE_SOURCE, 5, 4, 1, vec![1.0]),
        dev(kinds::SWITCH, 6, 3, 6, vec![0.0]),
        dev(kinds::RESISTOR, 7, 6, 0, vec![1e3]),
    ]);
    let mut e = Engine::load(&p).unwrap();
    let mut twin = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    twin.advance(1e-3).unwrap();
    let before: Vec<u64> = e.voltages().iter().chain(e.currents()).map(|v| v.to_bits()).collect();
    let err = e.set_params(&[(0, 0, 5.0)]).unwrap_err();
    assert!(err.code == -7 || err.code == -4, "the instant fails: {} {}", err.code, err.message);
    assert_eq!(e.voltages().iter().chain(e.currents()).map(|v| v.to_bits()).collect::<Vec<u64>>(), before, "as before the set");
    // A switch in the divider re-solves its partition from its base.
    e.set_params(&[(6, 0, 1.0)]).unwrap();
    twin.set_params(&[(6, 0, 1.0)]).unwrap();
    for t in [1.5e-3, 3e-3] {
        e.advance(t).unwrap();
        twin.advance(t).unwrap();
        assert_eq!(e.voltages().iter().map(|v| v.to_bits()).collect::<Vec<_>>(), twin.voltages().iter().map(|v| v.to_bits()).collect::<Vec<_>>(), "at {t}");
    }
    // And a set that succeeds afterwards still moves the stacked node.
    e.set_params(&[(0, 0, 0.5)]).unwrap();
    assert!((e.voltages()[3] - 0.5 / 3.0).abs() < 1e-6 && (e.voltages()[4] - 1.5).abs() < 1e-12, "{:?}", e.voltages());
}

#[test]
fn each_switch_kind_set_live_runs_on_as_a_carrying_reload() {
    // The other live params, held to the same answer (the W2c plan's test
    // 4): each switch kind closing 1k from 5 V into 1 uF mid-charge of a
    // second 10k path, and a 74LS04 reading the capacitor, in default mode
    // and stepped.
    let board = |sw: Device| {
        program(6, 6, vec![
            dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
            dev(kinds::RESISTOR, 1, 1, 2, vec![1e4]),
            dev(kinds::CAPACITOR, 2, 2, 0, vec![1e-6, 0.0, 0.0]),
            sw,
            dev(kinds::RESISTOR, 4, 3, 2, vec![1e3]),
            ic(kinds::IC_74LS04, 5, 1, 0, [2, 4, 0, 5, 0, 5, 0, 5, 0, 5, 0, 5], 1e-8, 0),
        ])
    };
    let cases: Vec<(&str, Device, usize, f64)> = vec![
        ("switch", dev(kinds::SWITCH, 3, 1, 3, vec![0.0]), 0, 1.0),
        ("push_button", dev(kinds::PUSH_BUTTON, 3, 1, 3, vec![0.0]), 0, 1.0),
        ("spdt_switch", Device { kind: kinds::SPDT_SWITCH, component_index: 3, pins: vec![pin(1), pin(0), pin(3)], params: vec![0.0], blob: vec![] }, 0, 1.0),
        ("dip_switch", Device { kind: kinds::DIP_SWITCH, component_index: 3, pins: vec![pin(1), pin(3), pin(0), pin(0)], params: vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], blob: vec![] }, 1, 1.0),
    ];
    for (name, sw, param, v) in cases {
        let p = board(sw);
        live_param_against_reload(name, &p, 3, param, v, 3e-3, &[3e-3 + 2e-8, 3e-3 + 1e-6, 4e-3, 8e-3]);
        let mut stepped = p.clone();
        stepped.options.force_stepped = true;
        live_param_against_reload(&format!("{name} stepped"), &stepped, 3, param, v, 3e-3, &[3e-3 + 2e-8, 3e-3 + 1e-6, 4e-3, 8e-3]);
    }
}

#[test]
fn a_live_voltage_that_takes_an_ic_supply_out_of_its_window_latches_no_sag() {
    // W2cV (corpus 02, vcc_5v to 4.0 or 6.0): a 74LS04 on the edited 5 V,
    // its inputs grounded, so every output HIGH into 10k. Out of its window
    // (4.75 .. 5.25 V) it is unpowered and drives nothing, so a reload onto
    // 4 V or 6 V latches no output_sag; a set must not either.
    let p = program(4, 6, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        ic(kinds::IC_74LS04, 1, 1, 0, [0, 2, 0, 3, 0, 3, 0, 3, 0, 3, 0, 3], 1e-8, 0),
        dev(kinds::RESISTOR, 2, 2, 0, vec![1e4]),
        dev(kinds::RESISTOR, 3, 3, 0, vec![1e4]),
    ]);
    for v in [4.0, 6.0, 4.9] {
        live_against_reload(&format!("74LS04 at {v} V"), &p, 0, v, 1e-3, &[1e-3 + 2e-8, 1.5e-3, 3e-3]);
    }
}

#[test]
fn a_live_voltage_redecides_the_power_of_an_ic_whose_free_supply_it_moves() {
    // W2cV (corpus 39): 5 V through 1k to a 74LS04's VCC (a free node), its
    // 1Y on a fixed 4.5 V. Powered, it draws through the 1k (4.56 V). Set to
    // 7 V the supply has two consistent states: powered and drawing (4.83 V)
    // or off and drawing nothing (7 V). A reload decides it from the start,
    // off (7 V, as classic); a set decides it as the reload does.
    let p = program(5, 6, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        dev(kinds::RESISTOR, 1, 1, 2, vec![1000.0]),
        dev(kinds::VOLTAGE_SOURCE, 2, 3, 0, vec![4.5]),
        ic(kinds::IC_74LS04, 3, 2, 0, [0, 3, 0, 4, 0, 4, 0, 4, 0, 4, 0, 4], 1e-8, 0),
        dev(kinds::RESISTOR, 4, 4, 0, vec![1e4]),
    ]);
    for v in [7.0, 9.5, 5.5, 3.0, 0.0] {
        live_against_reload(&format!("free vcc at {v} V"), &p, 0, v, 1e-3, &[1e-3 + 1e-6, 1.1e-3, 2e-3]);
    }
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    e.set_params(&[(0, 0, 7.0)]).unwrap();
    e.advance(2e-3).unwrap();
    assert!((e.voltages()[2] - 7.0).abs() < 1e-6, "off at 7 V: {}", e.voltages()[2]);
    // The same supply in a stepped partition (1k and 1 uF hang off VCC): its
    // seed decides it as the reload's does, powered (4.73 V just after the
    // set, against 5.75 V off).
    let mut q = p.clone();
    q.node_count = 6;
    q.devices.push(dev(kinds::RESISTOR, 5, 2, 5, vec![1000.0]));
    q.devices.push(dev(kinds::CAPACITOR, 6, 5, 0, vec![1e-6, 0.0, 0.0]));
    for v in [7.0, 5.5, 0.0] {
        live_against_reload(&format!("stepped free vcc at {v} V"), &q, 0, v, 10e-3, &[10e-3 + 1e-6, 10.1e-3, 12e-3]);
    }
}

/// A `signal_gen` with no resistance of its own: `shape`, 1 V about 0 at 1
/// kHz unless the test changes it.
fn generator(ci: usize, pos: usize, neg: usize, shape: u32) -> Device {
    use crate::kinds::signal_gen_param as sg;
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = shape as f64;
    params[sg::AMPLITUDE] = 1.0;
    params[sg::FREQUENCY] = 1000.0;
    params[sg::DUTY] = 0.5;
    params[sg::TR] = 3e-4;
    params[sg::TF] = 3e-4;
    params[sg::PW] = 1e-4;
    params[sg::SEED] = 1.0;
    params[sg::ENABLED] = 1.0;
    Device { kind: kinds::SIGNAL_GEN, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![0.0] }
}

const MOVING_SHAPES: [(&str, u32); 4] = [
    ("sine", kinds::signal_gen_param::SHAPE_SINE),
    ("triangle", kinds::signal_gen_param::SHAPE_TRIANGLE),
    ("ramp", kinds::signal_gen_param::SHAPE_RAMP),
    ("pulse", kinds::signal_gen_param::SHAPE_PULSE),
];

#[test]
fn a_live_voltage_in_series_with_a_running_generator_reaches_what_it_feeds() {
    // 1 V and a 1 V, 1 kHz generator in series (either of them on ground),
    // set to 3 V at 0.1 ms, on the generator's way up: into a divider, an RC,
    // two RCs in a row and a diode. Every reader moved to the generator's
    // next corner only (the divider's 0.47 V stayed where 1.47 V was due).
    for (name, shape) in MOVING_SHAPES {
        for source_on_top in [true, false] {
            let (source, gen) = if source_on_top { ((2, 1), (1, 0)) } else { ((1, 0), (2, 1)) };
            let p = program(7, 0, vec![
                dev(kinds::VOLTAGE_SOURCE, 0, source.0, source.1, vec![1.0]),
                generator(1, gen.0, gen.1, shape),
                dev(kinds::RESISTOR, 2, 2, 3, vec![1e3]),
                dev(kinds::RESISTOR, 3, 3, 0, vec![1e3]),
                dev(kinds::RESISTOR, 4, 2, 4, vec![1e3]),
                dev(kinds::CAPACITOR, 5, 4, 0, vec![1e-7, 0.0, 0.0]),
                dev(kinds::RESISTOR, 6, 2, 5, vec![1e3]),
                dev(kinds::CAPACITOR, 7, 5, 0, vec![1e-7, 0.0, 0.0]),
                dev(kinds::RESISTOR, 8, 5, 6, vec![1e3]),
                dev(kinds::CAPACITOR, 9, 6, 0, vec![1e-7, 0.0, 0.0]),
            ]);
            let after = [1.01e-4, 1.5e-4, 2.4e-4, 2.6e-4, 5.1e-4, 1.2e-3];
            live_against_reload(&format!("{name}, source on top {source_on_top}"), &p, 0, 3.0, 1e-4, &after);
            let mut e = Engine::load(&p).unwrap();
            e.advance(1e-4).unwrap();
            e.set_params(&[(0, 0, 3.0)]).unwrap();
            e.advance(1.01e-4).unwrap();
            let (top, half) = (e.voltages()[2], e.voltages()[3]);
            assert!((half - 0.5 * top).abs() < 1e-6 && top > 1.5, "{name}, source on top {source_on_top}: the divider reads {half} under {top}");
        }
    }
}

#[test]
fn a_live_voltage_moves_the_crossings_of_a_running_generator() {
    // A 74HC14's input straight on the stack: where it crosses a threshold
    // is worked out ahead, along the generator's line, for the voltage the
    // source had. Set at 0.1 ms, it crosses where the new line does. The
    // third case edits the chip's own supply, which its thresholds follow.
    for (name, shape) in MOVING_SHAPES {
        for (what, edited, v) in [("up", 0, 2.6), ("down", 0, 1.2), ("the supply", 2, 3.4)] {
            let mut chip = ic(kinds::IC_74HC14, 3, 3, 0, [2, 4, 0, 5, 0, 5, 0, 5, 0, 5, 0, 5], 1e-8, 0);
            {
                use crate::kinds::ic_param as q;
                let c = &mut chip.params;
                c[q::VCC_MIN] = 2.0;
                c[q::VCC_MAX] = 6.0;
                c[q::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
                c[q::VIL_FIXED] = 0.0;
                c[q::VIL] = 0.36;
                c[q::VIH_FIXED] = 0.0;
                c[q::VIH] = 0.54;
            }
            let p = program(6, 6, vec![
                dev(kinds::VOLTAGE_SOURCE, 0, 2, 1, vec![2.0]),
                generator(1, 1, 0, shape),
                dev(kinds::VOLTAGE_SOURCE, 2, 3, 0, vec![4.5]),
                chip,
                dev(kinds::RESISTOR, 4, 4, 0, vec![1e4]),
            ]);
            // One long frame a run: a frame's end reads the input too, and
            // would find a crossing the watch had missed.
            for end in (1..40).map(|k| 1e-4 + 2.5e-5 * k as f64) {
                live_against_reload(&format!("{name} {what} to {end:e}"), &p, edited, v, 1e-4, &[end]);
            }
        }
    }
}

#[test]
fn a_live_voltage_set_between_two_steps_moves_nothing_before_it() {
    // `advance_for` yields between two instants, so the edit comes in the
    // middle of a stepped partition's step: 5 V through 1k into 1 uF, stepped,
    // beside a 50 kHz clock whose edges are the instants. Set to 0 V there,
    // the capacitor has charged up to that moment and falls from it.
    let mut p = program(5, 1, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, 1, 0, vec![5.0]),
        dev(kinds::RESISTOR, 1, 1, 2, vec![1000.0]),
        dev(kinds::CAPACITOR, 2, 2, 0, vec![1e-6, 0.0, 0.0]),
        Device { kind: kinds::CLOCK, component_index: 3, pins: vec![pin(3), pin(0)], params: vec![5e4, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] },
        dev(kinds::RESISTOR, 4, 3, 0, vec![1000.0]),
        dev(kinds::SWITCH, 5, 1, 4, vec![0.0]),
        dev(kinds::RESISTOR, 6, 4, 2, vec![1000.0]),
    ]);
    // The source, or the switch between it and the 1k, in both ways the
    // partition can be solved.
    for (what, forced, edit) in [("stepped source", true, (0, 0.0)), ("source", false, (0, 0.0)), ("stepped switch", true, (5, 1.0)), ("switch", false, (5, 1.0))] {
        p.options.force_stepped = forced;
        for ticks in 40..60 {
            let mut e = Engine::load(&p).unwrap();
            let mut n = 0.0;
            let mut clock = || {
                n += 1.0;
                n
            };
            let done = e.advance_for(5e-3, Some(crate::kernel::Budget { clock: &mut clock, budget_ms: ticks as f64, check_every: 1 })).unwrap();
            assert!(!done, "yields");
            let t = e.time();
            let at = 5.0 * (1.0 - (-t / 1e-3).exp());
            e.set_params(&[(edit.0, 0, edit.1)]).unwrap();
            e.advance(t).unwrap();
            assert!((e.voltages()[2] - at).abs() <= 2e-3 * at, "{what} at {t:e}: {} V against {at}", e.voltages()[2]);
            // To 0 V through 1k, or to 5 V through 1k with 1k beside it.
            let (to, tau) = if edit.0 == 0 { (0.0, 1e-3) } else { (5.0, 0.5e-3) };
            e.advance(t + 1e-3).unwrap();
            let want = to + (at - to) * (-1e-3 / tau as f64).exp();
            assert!((e.voltages()[2] - want).abs() <= 2e-3 * want, "{what} at {t:e}, 1 ms on: {} V against {want}", e.voltages()[2]);
        }
    }
}
