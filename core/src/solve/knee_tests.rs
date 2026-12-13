//! W3-D1b: the diode skeleton's turn-on knee (a pulse rising -5 to 5 V in
//! 100 us through the junction into 1 k parallel to an ideal 1 uF) against an
//! independent truth: the trapezoid rule with Newton at 5 ns on the law
//! written out from w3-classic-semantics.md 2.1, never the engine's.
//!
//! W3-D1's 106 W0 at 57 us came from a truth that left out the catalog
//! capacitor's 1 ohm ESR and 10 Mohm leakage (the skeleton compiles
//! `[1e-6, 1, 1e7]`): with them the core's d1.k is within 0.124 W0 at all
//! 2170 probe samples (ship-logs/w3d1/skel-diode-truth-esr.log). This board
//! has no ESR, so the truth is the ideal capacitor's. The node voltage holds
//! W0 for the diode and the red LED alike; the junction current does not at
//! the end of the rise (printed, not asserted: the open finding, NOTES W3-D1b).

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn board(kind: u32, vf: f64, n: f64, i_rated: f64) -> Program {
    let devices = vec![
        Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![-5.0, 5.0, 0.0, 1e-4, 1e-4, 2e-3, 4e-3], blob: vec![0.0] },
        Device { kind, component_index: 1, pins: vec![pin(1), pin(2)], params: vec![vf, n, i_rated, 0.0, 0.0, 0.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1000.0], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 3, pins: vec![pin(2), pin(0)], params: vec![1e-6, 0.0, 0.0], blob: vec![] },
        Device { kind: kinds::SWITCH, component_index: 4, pins: vec![pin(2), pin(3)], params: vec![0.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 5, pins: vec![pin(3), pin(0)], params: vec![282.05], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 4, options: Options::default(), digital_slot_count: 1, channel_slot_count: 0, devices }
}

struct Law {
    is: f64,
    vtn: f64,
    vsat: f64,
}

fn law(vf: f64, n: f64, i_rated: f64) -> Law {
    let vt = 8.617333262145e-5 * 298.15;
    let vtn = n * vt;
    Law { is: i_rated * (-vf / vtn).exp(), vtn, vsat: (40.0 * vtn).max(vf + 5.0 * vtn).min(80.0 * vtn) }
}

fn vs(t: f64) -> f64 {
    let (per, tr, pw, tf) = (4e-3, 1e-4, 2e-3, 1e-4);
    let tc = t % per;
    if tc < tr {
        -5.0 + 10.0 * tc / tr
    } else if tc < tr + pw {
        5.0
    } else if tc < tr + pw + tf {
        5.0 - 10.0 * (tc - tr - pw) / tf
    } else {
        -5.0
    }
}

/// Trapezoid with Newton at step `h`, landing on each of `times`.
fn truth(l: &Law, h: f64, times: &[f64]) -> Vec<(f64, f64)> {
    let id = |v: f64| {
        let c = v.min(l.vsat);
        let e = (c / l.vtn).exp();
        l.is * (e - 1.0) + l.is * e / l.vtn * (v - l.vsat).max(0.0) + 1e-12 * v
    };
    let did = |v: f64| l.is * (v.min(l.vsat) / l.vtn).exp() / l.vtn + 1e-12;
    let c = 1e-6;
    let f = |t: f64, v: f64| (id(vs(t) - v) - v / 1000.0 - 1e-12 * v) / c;
    let mut out = Vec::new();
    let (mut t, mut v, mut k) = (0.0f64, 0.0f64, 0usize);
    while k < times.len() {
        let tn = (t + h).min(times[k]);
        let (mut x, fo) = (v, f(t, v));
        for _ in 0..60 {
            let g = x - v - (tn - t) / 2.0 * (fo + f(tn, x));
            let dg = 1.0 + (tn - t) / 2.0 * (did(vs(tn) - x) + 1.0 / 1000.0 + 1e-12) / c;
            let dx = g / dg;
            x -= dx;
            if dx.abs() < 1e-14 {
                break;
            }
        }
        t = tn;
        v = x;
        if (t - times[k]).abs() < 1e-15 {
            out.push((v, id(vs(t) - v)));
            k += 1;
        }
    }
    out
}

#[test]
fn w3d1b_the_knee_holds_the_node_voltage_to_w0_of_the_truth_for_a_diode_and_an_led() {
    let times: Vec<f64> = (0..100).map(|k| ((1e-6 + k as f64 * 2e-6) * 1e9).round() / 1e9).collect();
    for (name, kind, vf, n, ir) in [("diode", kinds::DIODE, 0.7, 1.0, 1.0), ("led", kinds::LED, 1.8, 2.0, 0.02)] {
        let l = law(vf, n, ir);
        let tr = truth(&l, 5e-9, &times);
        let tr2 = truth(&l, 1e-8, &times);
        println!("{name} truth self-check current W0 {:?}", tr.iter().zip(&tr2).map(|(a, b)| (a.1 - b.1).abs() / (1e-9 + 1e-3 * a.1.abs())).fold(0.0f64, f64::max));
        let mut e = Engine::load(&board(kind, vf, n, ir)).expect("loads");
        let mut worst = (0.0f64, 0.0f64);
        let mut worst_i = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
        for (t, &(want, want_i)) in times.iter().zip(&tr) {
            e.advance(*t).expect("advances");
            let got = e.voltages()[2];
            let w0 = (got - want).abs() / (1e-4 + 1e-3 * want.abs());
            if w0 > worst.0 {
                worst = (w0, *t);
            }
            let got_i = e.currents()[1];
            let wi = (got_i - want_i).abs() / (1e-9 + 1e-3 * want_i.abs());
            if wi > worst_i.0 {
                worst_i = (wi, *t, got_i, want_i);
            }
        }
        println!("{name} current worst W0 {worst_i:?}");
        println!("{name} worst {worst:?}");
        assert!(worst.0 < 1.0, "{name}: d1.k {:.3} W0 off the truth at {:e} s", worst.0, worst.1);
    }
}
