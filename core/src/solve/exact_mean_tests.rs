//! EXACT-R4 (ruling 53 R4, EXACT1 DESIGN round 4): an exact step's charge is
//! its closed form's integral over the step, not a quadrature of its points.
use crate::engine::Engine;
use crate::kinds::{self, ic_param};
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::stepped::census::PATH_EXACT;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] }
}

/// A 74HC14 on `vcc` (catalog figures: V_T+ 2.7, V_T- 1.6 at 5 V, io_max
/// 20 mA so R_out = 5 / (4 x 0.02) = 62.5 ohm at 5 V, 12 ns): 1A on `a1`,
/// 1Y on `y1`, the other five inputs on ground and their outputs each on its
/// own node from `spare`.
fn hc14(ci: usize, vcc: usize, a1: usize, y1: usize, spare: usize) -> Device {
    let mut p = vec![0.0; ic_param::COUNT];
    p[ic_param::VCC_MIN] = 2.0;
    p[ic_param::VCC_MAX] = 6.0;
    p[ic_param::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
    p[ic_param::SCHMITT] = 1.0;
    p[ic_param::VT_PLUS] = 2.7;
    p[ic_param::VT_MINUS] = 1.6;
    p[ic_param::NOMINAL] = 5.0;
    p[ic_param::IO_MAX] = 0.02;
    p[ic_param::DELAY] = 12e-9;
    let mut pins = vec![vcc, 0, a1, y1];
    for k in 0..5 {
        pins.extend([0, spare + k]);
    }
    let mut d = dev(kinds::IC_74HC14, ci, &pins, p);
    d.blob = vec![0.0];
    d.blob.extend((0..12).map(|i| if i % 2 == 0 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }));
    d
}

/// The pin RC: a 5 V rail (node 1), a 74HC14 with 1A on ground so 1Y
/// (node 2) drives high, R from 1Y to node 3, C from node 3 to ground.
/// Forced stepped, so its one capacitor takes the exact step (EXACT-R2's
/// IC pin as a fixed Thevenin piece) rather than the closed-form solver.
fn pin_rc(r: f64, c: f64) -> Program {
    let mut options = Options::default();
    options.force_stepped = true;
    let devices = vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]), hc14(1, 1, 0, 2, 4), dev(kinds::RESISTOR, 2, &[2, 3], vec![r]), dev(kinds::CAPACITOR, 3, &[3, 0], vec![c, 0.0, 0.0])];
    Program { carry: Vec::new(), node_count: 9, options, digital_slot_count: 64, channel_slot_count: 0, devices }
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


/// A cell (E linear in SoC from 0 V empty to `e` full, `r`, `cap_ah`, full)
/// on node 1, R from node 1 to node 2, C from node 2 to ground; exact mode
/// (the rail is a node of the cell's partition, stamped as its Norton).
fn cell_rc(e: f64, r_int: f64, cap_ah: f64, r: f64, c: f64) -> Program {
    use crate::kinds::battery_param as bp;
    let mut params = vec![0.0; bp::COUNT];
    params[bp::OCV_SCALE] = 1.0;
    params[bp::R_BASE] = r_int;
    params[bp::TEMP_FACTOR] = 1.0;
    params[bp::DEP_A] = 0.5;
    params[bp::DEP_P] = 2.0;
    params[bp::DEP_K] = 0.05;
    params[bp::CAPACITY_AH] = cap_ah;
    params[bp::SOC0] = 1.0;
    let cell = Device { kind: kinds::BATTERY_PACK, component_index: 0, pins: vec![pin(1), pin(0)], params, blob: vec![2.0, 0.0, 0.0, 1.0, e] };
    let mut options = Options::default();
    options.no_rail_shortcut = true;
    let devices = vec![cell, dev(kinds::RESISTOR, 1, &[1, 2], vec![r]), dev(kinds::CAPACITOR, 2, &[2, 0], vec![c, 0.0, 0.0])];
    Program { carry: Vec::new(), node_count: 3, options, digital_slot_count: 0, channel_slot_count: 0, devices }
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

#[test]
fn an_exact_pin_rcs_charge_is_c_v0_one_minus_e_to_the_minus_t_over_tau() {
    // EXACT-R4 item 1. The pin RC (a 74HC14 output, 62.5 ohm Thevenin at
    // 5 V, through 1 k into 1 uF) on the exact step at 1 ms frames: the
    // charge through R and into C is C V0 (1 - e^(-T/tau)), tau = (1000 +
    // 62.5) x 1 uF. Not fail-first: green on base (at most 1.1e-14 C, 2.2e-6
    // W0, at 1 ms frames; every frame size passes), CAPF2 already weighing every exact step whose A is regular at its
    // exact mean; it guards that the phi switch leaves this case alone.
    let (r, c) = (1000.0, 1e-6);
    let tau = (r + 62.5) * c;
    let p = pin_rc(r, c);
    for f in FRAMES {
        for t in [0.5e-3, 1e-3, 2.5e-3, 10e-3] {
            let (e, q) = charged(&p, &[2, 3], t, f);
            assert!(e.stat(30 + u32::from(PATH_EXACT)) > 0.0, "frame {f} t {t}: the exact step runs");
            let want = c * 5.0 * (1.0 - (-t / tau).exp());
            for (k, what) in [(2, "resistor"), (3, "capacitor")] {
                assert!((q[k] - want).abs() <= w0_charge(want, t), "frame {f} t {t}: {what} {:e}, want {want:e}", q[k]);
            }
        }
    }
}

#[test]
fn an_exact_mode_cells_discharge_into_an_rc_is_its_closed_form_integral() {
    // EXACT-R4 item 3's fail-first candidate, measured, not fail-first: an
    // exact-mode cell (5 V full, 2 ohm, 1 Ah) into 1 k and 1 uF. The rail's
    // partition declines the exact step (census DECLINE_EXACT_RAIL) and
    // bills SoC by its integrator's quadrature (Rails point 9); the cell's
    // discharged charge against C E (1 - e^(-t/tau)), tau = (r + R) C, E and
    // r the model's at full (a 5 uC draw moves E by 7 nV), is 0.012 W0 at
    // worst (1/60 s frames, t 2.5 ms; 0.0098 W0 at 1 ms frames) on base: the
    // integrator's bill is not red here. Kept as the guard the exact-mode admission (not in this round)
    // must hold.
    let (e0, r_int, cap_ah, r, c) = (5.0, 2.0, 1.0, 1000.0, 1e-6);
    let p = cell_rc(e0, r_int, cap_ah, r, c);
    let m = crate::devices::battery::BatteryModel::from_record(&p.devices[0].params, &p.devices[0].blob);
    let (e_s, r_s) = (m.emf(1.0), m.resistance(1.0));
    let tau = (r_s + r) * c;
    let mut worst: f64 = 0.0;
    for f in FRAMES {
        for t in [1e-3, 2.5e-3, 10e-3, 0.05] {
            let (mut eng, _) = charged(&p, &[0, 1, 2], t, f);
            let discharged = eng.device_state(0).unwrap()[4];
            let want = c * e_s * (1.0 - (-t / tau).exp());
            let off = (discharged - want).abs() / w0_charge(want, t);
            eprintln!("cell frame {f} t {t}: discharged {discharged:e}, want {want:e}, {off:.3e} W0");
            worst = worst.max(off);
        }
    }
    assert!(worst <= 1.0, "the cell's discharged charge is {worst:.3} W0 off its closed form");
}

/// A lossless series LC from 5 V: L from node 1 to node 2, C from node 2 to
/// ground, no resistance in the loop. The step's A is a pair `+-i w` (its
/// real part only the 1e-12 S node shunt's), regular: the exact mean is
/// CAPF2's solve, not the phi form, which takes real rates only.
fn series_lc(l: f64, c: f64) -> Program {
    let devices = vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]), dev(kinds::INDUCTOR, 1, &[1, 2], vec![l, 0.0, 0.0]), dev(kinds::CAPACITOR, 2, &[2, 0], vec![c, 0.0, 0.0])];
    Program { carry: Vec::new(), node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn a_lossless_lc_tanks_charge_is_its_closed_form_integral() {
    // EXACT-R4 review: a pair whose real part is all but zero (|re h| under
    // the phi switch) is still regular. The loop's charge from rest is
    // C E (1 - cos w t), w = 1 / sqrt(L C).
    let (l, c): (f64, f64) = (1e-3, 1e-6);
    let w = 1.0 / (l * c).sqrt();
    let p = series_lc(l, c);
    let mut worst: f64 = 0.0;
    for f in FRAMES {
        for t in [1e-3, 2.5e-3, 10e-3] {
            let (e, q) = charged(&p, &[2], t, f);
            assert!(e.stat(30 + u32::from(PATH_EXACT)) > 0.0, "frame {f} t {t}: the exact step runs");
            let want = c * 5.0 * (1.0 - (w * t).cos());
            let off = (q[2] - want).abs() / w0_charge(want, t);
            eprintln!("lc frame {f} t {t}: capacitor {:e}, want {want:e}, {off:.3e} W0", q[2]);
            worst = worst.max(off);
        }
    }
    assert!(worst <= 1.0, "the capacitor's charge is {worst:.3} W0 off its closed form");
}
