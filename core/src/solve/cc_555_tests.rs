//! A 555 whose ground is a node of its own (a few ohms of ground lead),
//! powered from a bench supply held in current limit.
//!
//! The supply charges the rail's capacitor into the 555's power window. The
//! chip's own draw then lifts its ground pin by a few millivolts, which takes
//! its span back under the window: on, it starves itself, and off, it does
//! not. The power hold (W1c point 1a) keeps it off until the rail has risen
//! past that drop, on a supply in current limit as on any other.

use crate::engine::Engine;
use crate::kinds::{self, ic_param};
use crate::program::{Device, Options, PinRecord, Program};

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    let pins = pins.iter().map(|&node| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }).collect();
    Device { kind, component_index: ci, pins, params, blob }
}

/// The board: 5 V limited to `i` with `cs` across it, a 555 with `rg` from
/// pin 1 to ground, RESET on 4 V, TRIG and THR through 10k to VCC, 10k on
/// OUT, and `c_ctl` on CTL. Nodes: 1 the rail, 2 pin 1, 3 OUT, 4 RESET,
/// 5 CTL, 6 TRIG and THR, 7 DIS. The two resistors after the 555 are its
/// ladder, as the compiler stamps it.
fn board(i: f64, cs: f64, rg: f64, c_ctl: f64) -> Program {
    let mut p = vec![0.0; ic_param::COUNT];
    p[ic_param::VCC_MIN] = 4.5;
    p[ic_param::VCC_MAX] = 16.0;
    p[ic_param::NOMINAL] = 5.0;
    let devices = vec![
        dev(kinds::BENCH_PSU, 0, &[1, 0], vec![5.0, i], vec![]),
        dev(kinds::CAPACITOR, 1, &[1, 0], vec![cs, 0.0, 0.0], vec![]),
        dev(kinds::NE555, 2, &[1, 2, 6, 3, 4, 5, 6, 7], p, vec![0.0; 7]),
        dev(kinds::RESISTOR, 3, &[1, 5], vec![5e3], vec![]),
        dev(kinds::RESISTOR, 4, &[5, 2], vec![1e4], vec![]),
        dev(kinds::RESISTOR, 5, &[2, 0], vec![rg], vec![]),
        dev(kinds::VOLTAGE_SOURCE, 6, &[4, 0], vec![4.0], vec![]),
        dev(kinds::RESISTOR, 7, &[1, 6], vec![1e4], vec![]),
        dev(kinds::RESISTOR, 8, &[3, 0], vec![1e4], vec![]),
        dev(kinds::CAPACITOR, 9, &[5, 0], vec![c_ctl, 0.0, 0.0], vec![]),
    ];
    Program { carry: Vec::new(), node_count: 8, options: Options::default(), digital_slot_count: 8, channel_slot_count: 0, devices }
}

/// The rail, pin 1 and CTL of [`board`] at each of `ts`, by RK4 at 0.2 ns on
/// its own equations: `i` into the rail's capacitor, the ladder, and, once
/// its span would stay at 4.05 V with the chip on (the power hold), OUT held
/// low (THR on the supply), its stage `out_fraction` of 20 ohm to pin 8 and
/// the rest to pin 1. It stays on from there: the rail only rises.
fn truth(i: f64, cs: f64, rg: f64, c_ctl: f64, ts: &[f64]) -> Vec<[f64; 3]> {
    // `[dV/dt, dCTL/dt, pin 1]` at the rail `v` and CTL `c`.
    let rates = |v: f64, c: f64, on: bool| {
        let mut g = 0.0;
        for _ in 0..60 {
            let (up, down) = if on {
                let f = crate::digital::ne555::out_fraction(false, v - g);
                (f / 20.0, (1.0 - f) / 20.0)
            } else {
                (0.0, 0.0)
            };
            let out = (up * v + down * g) / (up + down + 1e-4);
            let next = (rg * (down * (out - g) + (c - g) / 1e4) + g * 9.0) / 10.0;
            if on { g = next } else { g = c * rg / (rg + 1e4) }
        }
        let up = if on { crate::digital::ne555::out_fraction(false, v - g) / 20.0 } else { 0.0 };
        let down = if on { 0.05 - up } else { 0.0 };
        let out = if on { (up * v + down * g) / (up + down + 1e-4) } else { 0.0 };
        let dv = if v >= 5.0 { 0.0 } else { (i - (v - c) / 5e3 - up * (v - out)) / cs };
        [dv, ((v - c) / 5e3 - (c - g) / 1e4) / c_ctl, g]
    };
    let (h, mut v, mut c, mut on, mut t) = (2e-10, 0.0f64, 0.0f64, false, 0.0);
    let mut out = Vec::new();
    for &end in ts {
        while t < end - 0.5 * h {
            let k1 = rates(v, c, on);
            let k2 = rates(v + 0.5 * h * k1[0], c + 0.5 * h * k1[1], on);
            let k3 = rates(v + 0.5 * h * k2[0], c + 0.5 * h * k2[1], on);
            let k4 = rates(v + h * k3[0], c + h * k3[1], on);
            v = (v + h / 6.0 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])).min(5.0);
            c += h / 6.0 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]);
            t += h;
            on |= v - rates(v, c, true)[2] >= 4.05;
        }
        out.push([v, rates(v, c, on)[2], c]);
    }
    out
}

/// Ground leads of 1 to 100 ohm, each with a limit its board's draw at the
/// window leaves room under.
const BOARDS: [(f64, f64, f64); 4] = [(0.0139, 1.84e-8, 13.5), (0.0139, 1.84e-8, 5.0), (0.015, 1.84e-8, 1.0), (0.0139, 5e-8, 100.0)];

#[test]
fn a_555_with_a_ground_lead_powers_on_from_a_supply_in_current_limit() {
    for (i, cs, rg) in BOARDS {
        // Before the chip can power on (`on` at the soonest), over the next
        // hundreds of ns, and with the supply up; in frames of 20 and 100 ns
        // and in one frame a reading.
        let on = 4.05 * cs / i;
        let ts: Vec<f64> = [0.5, 0.95, 1.06, 1.1, 1.15, 1.6, 2.5].iter().map(|k| (k * on * 1e8).round() / 1e8).collect();
        let want = truth(i, cs, rg, 1e-8, &ts);
        for frame in [2e-8, 1e-7, 1.0] {
            let mut e = Engine::load(&board(i, cs, rg, 1e-8)).unwrap();
            let (mut t, mut n) = (0.0, 0);
            for (&end, w) in ts.iter().zip(&want) {
                while t < end {
                    t = if end - t > 1.5 * frame { t + frame } else { end };
                    e.advance(t).unwrap_or_else(|x| panic!("rg {rg}, frame {frame:e}, at {t:e}: {x:?}"));
                    n += 1;
                }
                let v = e.voltages();
                // CTL's capacitor is up to 0.8 mV ahead from the first steps
                // off a rail at 0 V on; that is not what is tested here.
                for (what, node, w, spare) in [("rail", 1, w[0], 0.0), ("pin 1", 2, w[1], 0.0), ("CTL", 5, w[2], 1e-3)] {
                    assert!((v[node] - w).abs() <= 2.0 * (1e-4 + 1e-3 * w.abs()) + spare, "rg {rg}, frame {frame:e}, {what} at {t:e}: {} V against {w}", v[node]);
                }
            }
            // The board bends little between here and there: a few solves a
            // frame, not one for every few microvolts the rail climbs.
            let events = e.stat(4) as usize;
            assert!(events < 1500 + 5 * n, "rg {rg}, frame {frame:e}: {events} events over {n} frames");
        }
    }
}
