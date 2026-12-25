//! BANDQ1 (release blocker 51, ruling (b)): a cell rail read on its straight
//! line between solves.

use super::w1h_ic_tests::board;
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, PinRecord, Program};
use crate::rails::RAIL_ACT_EPS;

fn pack(soc0: f64, capacity_ah: f64) -> Device {
    Device {
        kind: kinds::BATTERY_PACK,
        component_index: 0,
        pins: vec![PinRecord { node: 1, flags: 0, open_hash: 0, dead_hash: 0 }, PinRecord { node: 0, flags: 0, open_hash: 0, dead_hash: 0 }],
        params: vec![1.0, 0.9, 1.0, 0.0, 2.0, 0.05, capacity_ah, soc0, 0.0],
        blob: vec![2.0, 0.0, 4.4, 1.0, 5.4],
    }
}

fn on_a_pack(soc0: f64, capacity_ah: f64) -> Program {
    let mut p = board();
    p.devices[0] = pack(soc0, capacity_ah);
    p.devices[1].blob = vec![45.0];
    p.devices[2].blob = vec![46.0];
    p.digital_slot_count = 47;
    p
}

fn w0(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

/// Item 3: at one instant the rail node, a static hub node (an IC output on
/// its 10 k load), that load's current, the cell's own current, the scope's
/// samples and the charge integrals all read one rail. The reference is the
/// cell's own terminal law at that instant, `u = E(soc) - R(soc) I`, with
/// `E`, `R` and the SoC from `device_state` (projected to the instant) and
/// `I` the cell's published current: a staircase held 10 uV from a solve
/// misses it by up to 10 uV.
#[test]
fn every_reporter_reads_the_cell_rail_on_its_line_at_one_instant() {
    let p = on_a_pack(0.8, 10e-6);
    let (dt, r_load) = (1e-6, 1e4);
    for t in [0.044131, 0.062707, 0.095119] {
        let mut e = Engine::load(&p).unwrap();
        e.advance(t - dt).unwrap();
        let v0 = e.voltages().to_vec();
        // An IC output high on its load, away from an edge over the span.
        let out = (4..=46usize).find(|&n| v0[n] > 4.0).expect("an output high");
        let load = 9 + (out - 4);
        e.acquire(&[1, out as u32], t - dt, dt, 0).unwrap();
        e.charge_arm(&[0, load as u32]).unwrap();
        e.advance(t).unwrap();
        let v = e.voltages().to_vec();
        let i = e.currents().to_vec();
        assert!((v[out] - v0[out]).abs() < 1e-3, "t {t}: node {out} has no edge in the span");
        let st = e.device_state(0).unwrap().to_vec();
        let law = st[1] - st[2] * i[0].abs();
        assert!((v[1] - law).abs() <= 1e-9, "t {t}: the rail reads {} V, the cell's terminal law {law} V ({:e} V off)", v[1], v[1] - law);
        assert!((i[load] - v[out] / r_load).abs() <= 1e-15, "t {t}: the load's current {} against its node {}", i[load], v[out]);
        let b = e.acquire_take().to_vec();
        let n = b[0] as usize;
        let times = &b[crate::observe::TAKE_HEADER + 2..crate::observe::TAKE_HEADER + 2 + n];
        let vals = &b[crate::observe::TAKE_HEADER + 2 + n..];
        let k = times.iter().position(|&x| x == t).expect("a sample at t");
        assert!((vals[k] - v[1]).abs() <= 1e-12, "t {t}: the scope reads the rail {} against {}", vals[k], v[1]);
        assert!((vals[n + k] - v[out]).abs() <= 1e-12, "t {t}: the scope reads node {out} {} against {}", vals[n + k], v[out]);
        let k0 = times.iter().position(|&x| x == t - dt).expect("a sample at t - dt");
        assert!((vals[k0] - v0[1]).abs() <= 1e-12 && (vals[n + k0] - v0[out]).abs() <= 1e-12, "t {t}: the scope at t - dt against the meters there");
        let q = e.take_charge().to_vec();
        let trap = 0.5 * (v0[out] + v[out]) / r_load * dt;
        assert!((q[3] - trap).abs() <= 1e-9 * trap.abs(), "t {t}: the load's charge {} against its readings' trapezoid {trap}", q[3]);
    }
}

/// A cell near full whose resistance bends, `R = 1 (1 + (1 - soc)^2 / (soc + 0.05))` ohm, on a flat 5 V OCV, into
/// 100 ohm: at the load the rail's slope is near zero and its curvature is not.
fn bending_cell() -> Program {
    let cell = Device {
        kind: kinds::BATTERY_PACK,
        component_index: 0,
        pins: vec![PinRecord { node: 1, flags: 0, open_hash: 0, dead_hash: 0 }, PinRecord { node: 0, flags: 0, open_hash: 0, dead_hash: 0 }],
        params: vec![1.0, 1.0, 1.0, 1.0, 2.0, 0.05, 1e-5, 0.9999, 0.0],
        blob: vec![2.0, 0.0, 5.0, 1.0, 5.0],
    };
    let load = Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![PinRecord { node: 1, flags: 0, open_hash: 0, dead_hash: 0 }, PinRecord { node: 0, flags: 0, open_hash: 0, dead_hash: 0 }], params: vec![100.0], blob: vec![] };
    Program { carry: Vec::new(), node_count: 2, options: Default::default(), digital_slot_count: 0, channel_slot_count: 0, devices: vec![cell, load] }
}

/// Item 2: the line is the rail's tangent at each solve, and the 10 uV band
/// watches only that line. On `bending_cell` the line starts flat while the
/// rail curves away, `u'' = U_ss s'^2 + U_s s''`, past W0 within 0.25 s, long
/// before the band's line has moved 10 uV (0.77 s). The bound
/// (`rails::line_bound_until`) solves again first. Reference: the cell's
/// closed form `u = 5 R_L / (R_L + R(soc))` with `dsoc/dt = -u / (R_L Q)`,
/// integrated by RK4 at 1 us (independent of the engine).
#[test]
fn a_line_that_would_part_from_a_bending_cell_rail_solves_again() {
    let p = bending_cell();
    let (rl, q) = (100.0, 1e-5 * 3600.0);
    let r = |s: f64| 1.0 * (1.0 + (1.0 - s) * (1.0 - s) / (s + 0.05));
    let u_of = |s: f64| 5.0 * rl / (rl + r(s));
    let f = |s: f64| -u_of(s) / (rl * q);
    let mut e = Engine::load(&p).unwrap();
    let (mut s, mut t, h) = (0.9999f64, 0.0f64, 1e-6);
    let mut worst = 0.0f64;
    for k in 1..=300usize {
        let t_end = k as f64 * 1e-3;
        e.advance(t_end).unwrap();
        while t < t_end - 0.5 * h {
            let (k1, k2) = (f(s), f(s + 0.5 * h * f(s)));
            let k3 = f(s + 0.5 * h * k2);
            let k4 = f(s + h * k3);
            s += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            t += h;
        }
        let u = u_of(s);
        worst = worst.max((e.voltages()[1] - u).abs() / w0(u));
    }
    let u_end = u_of(s);
    assert!(u_of(0.9999) - u_end > 2.0 * w0(u_end), "the rail must fall past W0: {} to {u_end}", u_of(0.9999));
    assert!(worst <= crate::rails::CELL_READING_SLACK * 1.01, "the rail read {worst:.3} of W0 off its closed form");
}

/// Item 1's solve counts (readings only): stat 14 (rail moves) and 18 (rail
/// events) on the six-chip battery boards and `bending_cell`, printed for the
/// before and after table (BANDQ1 NOTES).
#[test]
fn the_rail_solves_counted_on_the_battery_boards() {
    for (name, p, end) in [("six chips, inside the window", on_a_pack(0.8, 10e-6), 0.12), ("six chips, draining through 4.5 V", on_a_pack(0.2, 3e-6), 0.12), ("bending cell", bending_cell(), 0.3)] {
        for eps in [-1.0, RAIL_ACT_EPS] {
            let mut e = Engine::load(&p).unwrap();
            e.debug_set_rail_act_eps(eps);
            for k in 1..=(end / 1e-4f64).round() as usize {
                e.advance(k as f64 * 1e-4).unwrap();
            }
            println!("SOLVES {name} eps {eps:e}: moves {} rail events {} acts {}", e.stat(14), e.stat(18), e.stat(29));
        }
    }
}
