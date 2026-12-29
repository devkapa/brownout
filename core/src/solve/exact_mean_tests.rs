//! EXACT-R4 (ruling 53 R4, EXACT1 DESIGN round 4): an exact step's charge is
//! its closed form's integral over the step, not a quadrature of its points.
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::stepped::census::PATH_EXACT;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] }
}


/// `[t0, t1, charges...]` summed over every frame's take, frames `f` apart to `t`.
fn charged(p: &Program, armed: &[u32], t: f64, f: f64) -> (Engine, Vec<f64>) {
    let mut e = Engine::load(p).unwrap();
    e.charge_arm(armed).unwrap();
    let mut sum: Vec<f64> = Vec::new();
    let n = (t / f - 1e-9).ceil() as usize;
    for k in 1..=n {
        e.advance(if k == n { t } else { k as f64 * f }).unwrap();
        let q = e.take_charge().to_vec();
        if sum.is_empty() {
            sum = q;
        } else {
            sum[1] = q[1];
            sum.iter_mut().zip(&q).skip(2).for_each(|(s, v)| *s += v);
        }
    }
    (e, sum)
}

/// A floating capacitor island: 5 V, R to node 2, C1 from node 2 to node 3,
/// C2 from node 3 to ground; node 3 holds only the capacitors (and the
/// engine's 1e-12 S node shunt), so the step's A has a rate of
/// -1e-12 / (C1 + C2): singular to the step's digits.
fn island(r: f64, c1: f64, c2: f64) -> Program {
    let devices = vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]), dev(kinds::RESISTOR, 1, &[1, 2], vec![r]), dev(kinds::CAPACITOR, 2, &[2, 3], vec![c1, 0.0, 0.0]), dev(kinds::CAPACITOR, 3, &[3, 0], vec![c2, 0.0, 0.0])];
    Program { carry: Vec::new(), node_count: 4, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// Two windings in parallel (no resistance) from node 2 to ground, fed by
/// 5 V through R: the loop the two windings close has no resistance, so the
/// step's A has an exact zero rate (rank one).
fn parallel_windings(r: f64, l1: f64, l2: f64) -> Program {
    let devices = vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]), dev(kinds::RESISTOR, 1, &[1, 2], vec![r]), dev(kinds::INDUCTOR, 2, &[2, 0], vec![l1, 0.0, 0.0]), dev(kinds::INDUCTOR, 3, &[2, 0], vec![l2, 0.0, 0.0])];
    Program { carry: Vec::new(), node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}


/// The bound the reference rule holds a charge to: W0's current (1 nA +
/// 1e-3 |i|) over the span, as CAPF2's tests hold theirs.
fn w0_charge(q: f64, t: f64) -> f64 {
    1e-9 * t + 1e-3 * q.abs()
}

const FRAMES: [f64; 3] = [1e-3, 1e-4, 1.0 / 60.0];

#[test]
fn a_resistanceless_winding_loops_charge_is_its_closed_form_integral() {
    // EXACT-R4 item 2 (fail-first). Two 0.1 H windings in parallel behind
    // 100 ohm from 5 V: their loop has no resistance, so the exact step's A
    // is rank one, -[1/L1 1/L1; 1/L2 1/L2] / (1/R + 1e-12), an exact zero
    // rate beside -R (L1 + L2) / (L1 L2). CAPF2's mean solved A mean(s) =
    // (s1 - s0) / h - mean(b), which has no solution there: the charge fell
    // back on the step's mid point and end, 318 W0 at 1 ms. The reference
    // is the integral of the closed-form current (5 / R)(1 - e^(-t/tau)),
    // tau = (L1 || L2) / R = 0.5 ms.
    let (r, l1, l2) = (100.0, 0.1, 0.1);
    let tau = l1 * l2 / (l1 + l2) / r;
    let p = parallel_windings(r, l1, l2);
    let mut worst: f64 = 0.0;
    for f in FRAMES {
        for t in [1e-3, 2.5e-3, 10e-3, 0.05] {
            let (e, q) = charged(&p, &[1], t, f);
            assert!(e.stat(30 + u32::from(PATH_EXACT)) > 0.0, "frame {f} t {t}: the exact step runs");
            let want = 5.0 / r * (t - tau * (1.0 - (-t / tau).exp()));
            let off = (q[2] - want).abs() / w0_charge(want, t);
            eprintln!("windings frame {f} t {t}: resistor {:e}, want {want:e}, {off:.3e} W0", q[2]);
            worst = worst.max(off);
        }
    }
    assert!(worst <= 1.0, "the resistor's charge is {worst:.3} W0 off its closed form");
}

#[test]
fn a_floating_capacitor_islands_charge_is_its_closed_form_integral() {
    // EXACT-R4 item 2's near-zero rate: node 3 holds only C1, C2 and the
    // 1e-12 S node shunt, a rate of -5e-7 /s (|l h| <= 1e-8 at any step
    // here), which the mean now integrates in its phi form. Green on base
    // too (2e-14 C at worst): CAPF2's solve kept its digits here. The
    // reference: C1 C2 / (C1 + C2) x 5 V x (1 - e^(-t/tau)), tau = R C1 C2 /
    // (C1 + C2) = 0.5 ms (the shunt moves it by under 1e-14 C).
    let (r, c1, c2) = (1000.0, 1e-6, 1e-6);
    let ceq = c1 * c2 / (c1 + c2);
    let tau = r * ceq;
    let p = island(r, c1, c2);
    for f in FRAMES {
        for t in [1e-3, 2.5e-3, 10e-3, 0.05] {
            let (e, q) = charged(&p, &[1, 2, 3], t, f);
            assert!(e.stat(30 + u32::from(PATH_EXACT)) > 0.0, "frame {f} t {t}: the exact step runs");
            let want = ceq * 5.0 * (1.0 - (-t / tau).exp());
            for (k, what) in [(2, "resistor"), (3, "C1"), (4, "C2")] {
                assert!((q[k] - want).abs() <= w0_charge(want, t), "frame {f} t {t}: {what} {:e}, want {want:e}", q[k]);
            }
        }
    }
}

