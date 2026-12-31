//! A chip whose supply or pin 1 a source ramps: its thresholds move, past an
//! input that stands still or moves too. It switches where the two meet,
//! whatever holds the input and however the host cuts the run.

use super::slow_tests::ic;
use crate::engine::Engine;
use crate::kinds::{self, ic_param};
use crate::program::{Device, Options, PinRecord, Program};

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    let pins = pins.iter().map(|&node| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }).collect();
    Device { kind, component_index: ci, pins, params, blob }
}

/// A pulse from `v1` to `v2`, ramping over `tr` from `td`, once.
fn ramp(ci: usize, pos: usize, neg: usize, v1: f64, v2: f64, td: f64, tr: f64, slot: usize) -> Device {
    dev(kinds::PULSE_GEN, ci, &[pos, neg], vec![v1, v2, td, tr, tr, 1.0, 2.0], vec![slot as f64])
}

fn sine(ci: usize, pos: usize, neg: usize, offset: f64, amplitude: f64, frequency: f64) -> Device {
    use kinds::signal_gen_param as sg;
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    params[sg::OFFSET] = offset;
    params[sg::AMPLITUDE] = amplitude;
    params[sg::FREQUENCY] = frequency;
    params[sg::ENABLED] = 1.0;
    dev(kinds::SIGNAL_GEN, ci, &[pos, neg], params, vec![0.0])
}

/// A 555 on supply node 1, pin 1 on node 2, TRIG on 3, OUT on 4 into 10k,
/// THR on ground, let go by RESET (node 5) at 3 us.
fn board(mut extra: Vec<Device>) -> Program {
    let mut p = vec![0.0; ic_param::COUNT];
    p[ic_param::VCC_MIN] = 4.5;
    p[ic_param::VCC_MAX] = 16.0;
    p[ic_param::NOMINAL] = 5.0;
    let mut devices = vec![
        dev(kinds::NE555, 0, &[1, 2, 3, 4, 5, 6, 0, 7], p, vec![0.0; 7]),
        dev(kinds::RESISTOR, 1, &[4, 0], vec![1e4], vec![]),
        ramp(2, 5, 0, 0.0, 4.0, 3e-6, 1e-9, 8),
    ];
    devices.append(&mut extra);
    Program { carry: Vec::new(), node_count: 10, options: Options::default(), digital_slot_count: 12, channel_slot_count: 0, devices }
}

/// When the 555's latch first sets, the host stopping `frames` times in 20 us
/// and setting `edit` at 10.5 us, if any.
fn first_set(p: &Program, frames: usize, edit: Option<(u32, u32, f64)>) -> Option<f64> {
    let mut e = Engine::load(p).unwrap();
    e.trace_enable(true);
    let mut stops: Vec<f64> = (1..=frames).map(|k| 2e-5 * k as f64 / frames as f64).collect();
    if edit.is_some() {
        stops.push(1.05e-5);
        stops.sort_by(f64::total_cmp);
    }
    for t in stops {
        e.advance(t).unwrap();
        if let Some(edit) = edit.filter(|_| t == 1.05e-5) {
            e.set_params(&[edit]).unwrap();
        }
    }
    let at = e.trace().chunks(3).find(|c| c[1] == 0.0 && c[2] == 1.0 && c[0] > 0.0).map(|c| c[0]);
    at
}

fn sets_at(what: &str, p: &Program, edit: Option<(u32, u32, f64)>, want: f64) {
    for frames in [1, 7, 90] {
        let got = first_set(p, frames, edit);
        assert!(got.is_some_and(|t| (t - want).abs() < 1e-9), "{what}, {frames} frames: set at {got:?}, not {want:e}");
    }
}

/// The supply ramps 5 V to 9 V over 5 us from 10 us, so TRIG at 2 V is a third
/// of it at 11.25 us, not at the ramp's middle (12.5 us) or a frame's end.
#[test]
fn a_supply_ramp_sets_a_555_where_its_third_passes_a_still_trig() {
    let supply = || vec![ramp(3, 1, 0, 5.0, 9.0, 1e-5, 5e-6, 9), dev(kinds::VOLTAGE_SOURCE, 4, &[2, 0], vec![0.0], vec![])];
    let source = |ci: usize, node: usize, v: f64| dev(kinds::VOLTAGE_SOURCE, ci, &[node, 0], vec![v], vec![]);
    let r = |ci: usize, a: usize, b: usize, ohms: f64| dev(kinds::RESISTOR, ci, &[a, b], vec![ohms], vec![]);
    let with = |rest: Vec<Device>| board(supply().into_iter().chain(rest).collect());
    sets_at("a source", &with(vec![source(5, 3, 2.0)]), None, 1.125e-5);
    sets_at("a divider", &with(vec![source(5, 8, 4.0), r(6, 8, 3, 1e4), r(7, 3, 0, 1e4)]), None, 1.125e-5);
    sets_at("a capacitor", &with(vec![source(5, 8, 2.0), r(6, 8, 3, 1e3), dev(kinds::CAPACITOR, 7, &[3, 0], vec![1e-10, 0.0, 0.0], vec![])]), None, 1.125e-5);
    // A divider on the supply itself: 2 V behind 10k, 1M to pin 8.
    let (x, k) = (1e4 / 1.01e6, 1.0 / 3.0);
    let v8 = 2.0 * (1.0 - x) / (k - x);
    sets_at("a divider on the supply", &with(vec![source(5, 8, 2.0), r(6, 8, 3, 1e4), r(7, 3, 1, 1e6)]), None, 1e-5 + (v8 - 5.0) / 4.0 * 5e-6);
    // A divider a switch moves while the supply climbs: 3 V, then 2.5 V from
    // 10.5 us, met at 7.5 V.
    let switched = with(vec![source(5, 8, 6.0), r(6, 8, 3, 1e4), r(7, 3, 0, 1e4), dev(kinds::SWITCH, 8, &[3, 9], vec![0.0], vec![]), r(9, 9, 0, 2.5e4)]);
    sets_at("a switched divider", &switched, Some((8, 0, 1.0)), 1e-5 + 2.5 / 4.0 * 5e-6);
}

/// The first instant after `from` at which `g` is under 0.
fn first_under(g: impl Fn(f64) -> f64, from: f64) -> f64 {
    let mut b = from;
    while g(b) >= 0.0 {
        b += 1e-9;
    }
    let mut a = b - 1e-9;
    for _ in 0..60 {
        let m = 0.5 * (a + b);
        if g(m) < 0.0 { b = m } else { a = m }
    }
    b
}

/// Pin 1 ramps under a TRIG on a generator, and the supply over it.
#[test]
fn a_555_whose_pin_1_and_supply_move_sets_where_a_moving_trig_meets_its_third() {
    let line = |v1: f64, v2: f64, td: f64, tr: f64, t: f64| v1 + (v2 - v1) * ((t - td) / tr).clamp(0.0, 1.0);
    for (v8, v1, td1, tr1, amplitude, frequency) in [(9.0, 0.4, 8e-6, 3e-6, 0.4, 2e5), (5.0, 0.45, 6.2e-6, 1.6e-8, 0.4, 1.1e5), (7.0, -0.3, 9e-6, 1e-7, 0.45, 7e5)] {
        let trig = |t: f64| 2.2 + amplitude * (2.0 * std::f64::consts::PI * frequency * t).sin();
        let gap = |t: f64| {
            let g = line(0.0, v1, td1, tr1, t);
            trig(t) - g - (line(5.0, v8, 1e-5, 5e-6, t) - g) / 3.0
        };
        let p = board(vec![ramp(3, 1, 0, 5.0, v8, 1e-5, 5e-6, 9), ramp(4, 2, 0, 0.0, v1, td1, tr1, 10), sine(5, 3, 0, 2.2, amplitude, frequency)]);
        sets_at(&format!("{v8} V, pin 1 to {v1} V"), &p, None, first_under(gap, 3.0005e-6));
    }
}

/// A Schmitt inverter whose input stands at 2 V reads it low, and its output
/// goes high, once 0.36 of its supply has passed it: 2 / 0.36 = 5.556 V, on a
/// 3 V to 6 V ramp over 3 us from 10 us. Its delay is 10 ns.
#[test]
fn a_supply_ramp_switches_a_gate_where_its_threshold_passes_a_still_input() {
    let mut gate = ic(kinds::IC_74HC14, 0, 1, 0, [2, 3, 0, 4, 0, 5, 0, 6, 0, 7, 0, 8], 1e-8, 0);
    let c = &mut gate.params;
    c[ic_param::VCC_MIN] = 2.0;
    c[ic_param::VCC_MAX] = 7.0;
    c[ic_param::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
    c[ic_param::VIL_FIXED] = 0.0;
    c[ic_param::VIH_FIXED] = 0.0;
    // Its Schmitt pair at the 5 V it is specified at.
    c[ic_param::SCHMITT] = 1.0;
    c[ic_param::VT_PLUS] = 2.7;
    c[ic_param::VT_MINUS] = 1.8;
    let p = Program {
        carry: Vec::new(),
        node_count: 9,
        options: Options::default(),
        digital_slot_count: 12,
        channel_slot_count: 0,
        devices: vec![gate, ramp(1, 1, 0, 3.0, 6.0, 1e-5, 3e-6, 11), dev(kinds::VOLTAGE_SOURCE, 2, &[2, 0], vec![2.0], vec![]), dev(kinds::RESISTOR, 3, &[3, 0], vec![1e4], vec![])],
    };
    let want = 1e-5 + (2.0 / 0.36 - 3.0) / 3.0 * 3e-6 + 1e-8;
    for frames in [1, 7, 90] {
        let mut e = Engine::load(&p).unwrap();
        e.trace_enable(true);
        for k in 1..=frames {
            e.advance(2e-5 * k as f64 / frames as f64).unwrap();
        }
        let at = e.trace().chunks(3).find(|c| c[1] == 0.0 && c[2] == 1.0 && c[0] > 0.0).map(|c| c[0]);
        assert!(at.is_some_and(|t| (t - want).abs() < 1e-9), "{frames} frames: high at {at:?}, not {want:e}");
    }
}

/// Pins 8 and 1 behind a resistor and capacitor each, `v` the source node 8
/// has, OUT into 200 ohm, and `rest`.
fn decoupled(v: Device, rest: Vec<Device>) -> Program {
    let r = |ci: usize, a: usize, b: usize, ohms: f64| dev(kinds::RESISTOR, ci, &[a, b], vec![ohms], vec![]);
    let c = |ci: usize, a: usize, farads: f64| dev(kinds::CAPACITOR, ci, &[a, 0], vec![farads, 0.0, 0.0], vec![]);
    board([v, r(4, 8, 1, 100.0), c(5, 1, 2.2e-8), r(6, 2, 0, 10.0), c(7, 2, 1e-9), r(8, 4, 0, 200.0)].into_iter().chain(rest).collect())
}

/// RESET, on a source, passes its threshold while pin 1 still settles. Its
/// crossing was worked out from pin 1 as it stood some ns before; read again
/// at the same instant, pin 1 a few nV higher, RESET was still on it, and the
/// run stopped with a livelock.
#[test]
fn a_reset_on_a_source_lets_a_555_go_while_its_pin_1_moves() {
    // The supply climbs through its window at 2.4 us, and still charges.
    for td in [1e-6, 1.7e-6, 2e-6] {
        let p = decoupled(ramp(3, 8, 0, 3.0, 9.0, td, 1e-8, 9), vec![dev(kinds::VOLTAGE_SOURCE, 9, &[3, 0], vec![0.0], vec![])]);
        sets_at(&format!("supply from {td:e}"), &p, None, 3.0001e-6);
    }
}

/// TRIG on a source is met by a third of a supply that moves behind its
/// resistor and capacitor: at that instant, not at the end of the supply's
/// step nor where it last stood.
#[test]
fn a_555_behind_a_supply_filter_sets_where_its_third_meets_a_trig_on_a_source() {
    let trigs = [("still", dev(kinds::VOLTAGE_SOURCE, 9, &[3, 0], vec![2.4], vec![])), ("sine", sine(9, 3, 0, 2.6, 0.5, 2.3e5)), ("ramp", ramp(9, 3, 0, 3.4, 1.0, 9e-6, 7e-6, 10))];
    for (what, trig) in trigs {
        let p = decoupled(ramp(3, 8, 0, 6.0, 9.0, 1e-5, 1e-6, 9), vec![trig]);
        let at = first_set(&p, 1, None).expect("it sets");
        sets_at(what, &p, None, at);
        let mut e = Engine::load(&p).unwrap();
        e.advance(at - 1e-12).unwrap();
        let v = e.voltages();
        let gap = v[3] - v[2] - (v[1] - v[2]) / 3.0;
        assert!(at > 1.0e-5 && gap.abs() < 2e-3, "{what}: set at {at:e} with TRIG {gap} V from its reference");
    }
}

/// TRIG on a 3 MHz triangle through its reference, let go by RESET at `td`: a
/// set's delay is the same however closely the host stops. Asked at each stop
/// what lay ahead, the chip dropped an answer within 1 ns of its last, and went
/// on along that one's lines, which had cut off a peak since: up to 16 ns late.
#[test]
fn a_set_under_a_fast_trig_takes_the_same_time_at_any_host_stop() {
    use kinds::signal_gen_param as sg;
    for phase in [4, 19, 22, 23] {
        let td = 4e-6 + (f64::from(phase) + 0.3) / 24.0 / 3e6;
        let mut trig = sine(3, 3, 0, 1.75, 0.5, 3e6);
        trig.params[sg::WAVEFORM] = sg::SHAPE_TRIANGLE as f64;
        let source = |ci: usize, node: usize, v: f64| dev(kinds::VOLTAGE_SOURCE, ci, &[node, 0], vec![v], vec![]);
        let mut p = board(vec![trig, source(4, 1, 5.0), source(5, 2, 0.0)]);
        p.devices[2] = ramp(2, 5, 0, 0.0, 4.0, td, 1e-9, 8);
        let high = |stop: f64| {
            let mut e = Engine::load(&p).unwrap();
            let mut last = 0.0;
            for k in 1.. {
                let t = stop * f64::from(k);
                e.advance(t).unwrap();
                if e.voltages()[4] > 2.5 && t > td {
                    return (last, t);
                }
                last = t;
            }
            unreachable!()
        };
        // The instant itself, to 0.1 ns, by where the run's last stop falls.
        let exact = |stop: f64| {
            let (mut a, mut b) = high(stop);
            while b - a > 1e-10 {
                let m = 0.5 * (a + b);
                let mut e = Engine::load(&p).unwrap();
                let mut k = 1;
                while stop * f64::from(k) < m {
                    e.advance(stop * f64::from(k)).unwrap();
                    k += 1;
                }
                e.advance(m).unwrap();
                if e.voltages()[4] > 2.5 { b = m } else { a = m }
            }
            b
        };
        let want = exact(1e-6);
        for stop in [2e-8, 5e-9] {
            let got = exact(stop);
            assert!((got - want).abs() < 4e-9, "phase {phase}, stops {stop:e} apart: HIGH at {got:e}, not {want:e}");
        }
    }
}

/// TRIG stands behind a divider its own source ramped before: what moves then
/// is pin 1, which the divider's node does not read, and it sets the 555.
#[test]
fn a_pin_1_ramp_sets_a_555_after_its_trigs_own_ramp_has_ended() {
    let r = |ci: usize, a: usize, b: usize, ohms: f64| dev(kinds::RESISTOR, ci, &[a, b], vec![ohms], vec![]);
    let p = board(vec![
        dev(kinds::VOLTAGE_SOURCE, 3, &[1, 0], vec![7.5], vec![]),
        ramp(4, 2, 0, 0.0, 0.4, 1.2e-5, 2e-6, 9),
        ramp(5, 8, 0, 6.0, 5.2, 5e-6, 1e-6, 10),
        r(6, 8, 3, 1e4),
        r(7, 3, 0, 1e4),
    ]);
    sets_at("pin 1", &p, None, 1.2e-5 + (2.6 - 2.5) / (2.0 / 3.0) / 0.4 * 2e-6);
}

/// The supply, behind its filter, and TRIG are sines in step, TRIG always over
/// its reference. A ramp on RESET, or on nothing the chip compares with TRIG,
/// has the chip read them at its corners and its middle: both at that instant,
/// not the supply where its last step left it.
#[test]
fn a_555_reads_a_filtered_supply_and_trig_at_one_instant() {
    for k in 0..24 {
        let mid = 1.15e-5 + f64::from(k) * 3.3e-7;
        let c = dev(kinds::CAPACITOR, 5, &[1, 0], vec![1e-9, 0.0, 0.0], vec![]);
        let mut p = board(vec![
            sine(3, 8, 0, 7.5, 1.5, 1e5),
            dev(kinds::RESISTOR, 4, &[8, 1], vec![10.0], vec![]),
            c,
            sine(6, 3, 0, 2.51, 0.5, 1e5),
            dev(kinds::VOLTAGE_SOURCE, 7, &[2, 0], vec![0.0], vec![]),
        ]);
        p.devices[2] = ramp(2, 5, 0, 0.0, 4.0, mid - 1e-6, 2e-6, 8);
        for frames in [1, 7] {
            assert_eq!(first_set(&p, frames, None), None, "RESET's middle at {mid:e}, {frames} frames");
        }
    }
}

/// TRIG ramps down faster than its reference, and stops about 0.01 V under it:
/// the 555 sets just before that corner, which a step over it hid.
#[test]
fn a_trig_that_passes_its_moving_third_just_before_its_corner_sets_the_555() {
    let corner = 1.6e-5;
    for (held, rate, over) in [(0.0, 0.08e6, 0.0), (0.0, 0.07e6, 0.015), (0.0, 0.06e6, 0.027), (1e-11, 0.08e6, 0.0), (1e-11, 0.07e6, 0.015)] {
        // A third of the supply there, and what pin 1's 10 ohm adds.
        let end = 3.0 - 0.05e6 * (corner - 1e-5) + over;
        let mut rest = vec![
            ramp(3, 1, 0, 9.0, 6.0, 1e-5, 2e-5, 9),
            ramp(4, 8, 0, end + rate * (corner - 1e-5), end, 1e-5, corner - 1e-5, 10),
            dev(kinds::RESISTOR, 5, &[8, 3], vec![100.0], vec![]),
            dev(kinds::RESISTOR, 6, &[3, 0], vec![1e7], vec![]),
            dev(kinds::RESISTOR, 7, &[2, 0], vec![10.0], vec![]),
            dev(kinds::CAPACITOR, 8, &[2, 0], vec![1e-9, 0.0, 0.0], vec![]),
        ];
        if held > 0.0 {
            rest.push(dev(kinds::CAPACITOR, 9, &[3, 0], vec![held, 0.0, 0.0], vec![]));
        }
        let p = board(rest);
        let at = first_set(&p, 400, None).expect("it sets");
        assert!(at < corner && at > corner - 2e-6, "set at {at:e}");
        for frames in 1..=16 {
            let got = first_set(&p, frames, None);
            assert!(got.is_some_and(|t| (t - at).abs() < 1e-9), "{rate:e} V/s, {held:e} F, {frames} frames: set at {got:?}, not {at:e}");
        }
    }
}

/// THR and TRIG each behind a capacitor of their own. TRIG sets the 555 as
/// its supply falls behind a filter, TRIG's reference with it. THR passes its own
/// reference some ns after: the chip reads TRIG there too, falling faster, not
/// where TRIG set it, and TRIG holds it set.
#[test]
fn a_555_stays_set_where_thr_passes_its_reference_just_after_trig_has() {
    let r = |ci: usize, a: usize, b: usize, ohms: f64| dev(kinds::RESISTOR, ci, &[a, b], vec![ohms], vec![]);
    let c = |ci: usize, a: usize, farads: f64| dev(kinds::CAPACITOR, ci, &[a, 0], vec![farads, 0.0, 0.0], vec![]);
    let run = |td: f64| {
        let mut p = board(vec![
            ramp(3, 11, 0, 9.0, 6.0, 9e-6, 6e-6, 11),
            r(4, 11, 1, 230.0),
            c(5, 1, 1e-9),
            dev(kinds::VOLTAGE_SOURCE, 12, &[2, 0], vec![0.0], vec![]),
            ramp(6, 8, 0, 3.0, 1.0, 1e-5, 4e-6, 9),
            r(7, 8, 3, 1.3e3),
            c(8, 3, 3.5e-11),
            ramp(9, 9, 0, 3.0, 6.0, td, 1e-6, 10),
            r(10, 9, 6, 1e3),
            c(11, 6, 4.3e-11),
        ]);
        // THR on node 6, CTL open.
        let pins = &mut p.devices[0].pins;
        (pins[5].node, pins[6].node) = (10, 6);
        p.node_count = 12;
        let mut e = Engine::load(&p).unwrap();
        e.trace_enable(true);
        e.advance(1.4e-5).unwrap();
        let latch: Vec<(f64, f64)> = e.trace().chunks(3).filter(|c| c[1] == 0.0 && c[0] > 1e-5).map(|c| (c[0], c[2])).collect();
        latch
    };
    // A third of the supply is TRIG there, which lags its source by 45.5 ns.
    let set = run(1.0)[0].0;
    let third = 3.0 - 0.5e6 * (set - 4.55e-8 - 1e-5);
    let met = set - (2.0 * third - 3.0) / 3e6 - 4.3e-8;
    let mut bad = Vec::new();
    for k in -10..20 {
        let latch = run(met + 1e-9 * f64::from(k));
        if latch.len() != 1 || latch[0].1 != 1.0 || (latch[0].0 - set).abs() > 1e-9 {
            bad.push((k, latch));
        }
    }
    assert!(bad.is_empty(), "set at {set:e}: {bad:?}");
}
