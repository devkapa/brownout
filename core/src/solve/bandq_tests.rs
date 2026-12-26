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

/// BANDQ2 item 3 (ruling (b) item 6): where the line regime meets the coupled path or a stepped partition. A battery
/// hub's regime is fixed by its topology for one load (a switch does not split a partition, and only a PSU's CC exit
/// parks a stepped hub partition), so the regimes meet at an edit: the host's carrying reload at the engine's time,
/// as a user's wire edit makes it. `on_rail` hangs a 10 kohm into 1 uF off the rail (a closed-form hub partition, the
/// rail on its coupled path; with `force_stepped`, a stepped hub partition), else off ground (the hub has only its
/// static 100 ohm load, the rail on its line). The OCV runs 4 V empty to 5 V full and the cell holds 100 uAh, so the
/// rail falls about 0.14 V/s.
fn regimes_meet(on_rail: bool, force_stepped: bool) -> Program {
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let cell = Device { kind: kinds::BATTERY_PACK, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![1.0, 1.0, 1.0, 0.0, 2.0, 0.05, 1e-4, 1.0, 0.0], blob: vec![2.0, 0.0, 4.0, 1.0, 5.0] };
    let two = |kind: u32, ci: usize, a: usize, b: usize, params: Vec<f64>| Device { kind, component_index: ci, pins: vec![pin(a), pin(b)], params, blob: vec![] };
    let mut p = Program {
        carry: Vec::new(),
        node_count: 3,
        options: Default::default(),
        digital_slot_count: 0,
        channel_slot_count: 0,
        devices: vec![cell, two(kinds::RESISTOR, 1, 1, 0, vec![100.0]), two(kinds::RESISTOR, 2, usize::from(on_rail), 2, vec![1e4]), two(kinds::CAPACITOR, 3, 2, 0, vec![1e-6, 0.0, 0.0])],
    };
    p.options.force_stepped = force_stepped;
    p
}

/// The reference for [`regimes_meet`], engine-independent: the states are the SoC and the capacitor's voltage; the
/// rail is algebraic in them, `(E(s) - u)/R = u/R_L + on (u - vc)/R_c`, `E(s) = 4 + s`, `ds/dt = -(E - u)/(R Q)`,
/// `vc' = (on u - vc)/(R_c C)`, by RK4 at 0.1 us.
struct MeetRef {
    s: f64,
    vc: f64,
    t: f64,
    on: bool,
}

impl MeetRef {
    const R: f64 = 1.0;
    const RL: f64 = 100.0;
    const RC: f64 = 1e4;
    const C: f64 = 1e-6;
    const Q: f64 = 1e-4 * 3600.0;
    fn rail(&self, s: f64, vc: f64) -> f64 {
        let e = 4.0 + s;
        if self.on {
            (e / Self::R + vc / Self::RC) / (1.0 / Self::R + 1.0 / Self::RL + 1.0 / Self::RC)
        } else {
            e / (1.0 + Self::R / Self::RL)
        }
    }
    fn f(&self, s: f64, vc: f64) -> (f64, f64) {
        let u = self.rail(s, vc);
        (-(4.0 + s - u) / (Self::R * Self::Q), ((if self.on { u } else { 0.0 }) - vc) / (Self::RC * Self::C))
    }
    fn run_to(&mut self, t_end: f64) {
        while self.t < t_end - 1e-12 {
            let h = 1e-7f64.min(t_end - self.t);
            let (s, v) = (self.s, self.vc);
            let k1 = self.f(s, v);
            let k2 = self.f(s + 0.5 * h * k1.0, v + 0.5 * h * k1.1);
            let k3 = self.f(s + 0.5 * h * k2.0, v + 0.5 * h * k2.1);
            let k4 = self.f(s + h * k3.0, v + h * k3.1);
            self.s += h / 6.0 * (k1.0 + 2.0 * k2.0 + 2.0 * k3.0 + k4.0);
            self.vc += h / 6.0 * (k1.1 + 2.0 * k2.1 + 2.0 * k3.1 + k4.1);
            self.t += h;
        }
    }
    fn u(&self) -> f64 {
        self.rail(self.s, self.vc)
    }
}

/// BANDQ2 item 3: off the rail 0-10 ms (line), on it 10-25 ms (coupled path, or stepped), off it 25-40 ms (line
/// again), each change a carrying reload at the engine's time. At readings off any solve grid (every 0.37 ms) the rail
/// is within W0 of [`MeetRef`]; at each change the reading's jump (after minus before, both at that instant) is the
/// reference's own within W0 (the reference steps -0.49 mV as the branch starts to draw, back as it stops). The
/// regimes are checked to be the ones named, so the test does cross them. Returns (worst reading, worst jump
/// mismatch), in W0.
fn rail_where_the_regimes_meet(force_stepped: bool) -> (f64, f64) {
    let mut e = Engine::load(&regimes_meet(false, force_stepped)).unwrap();
    let mut r = MeetRef { s: 1.0, vc: 0.0, t: 0.0, on: false };
    let (mut worst, mut worst_jump) = (0.0f64, 0.0f64);
    let mut t = 0.0f64;
    for (t_change, on) in [(10e-3, true), (25e-3, false), (40e-3, false)] {
        while t + 0.37e-3 < t_change {
            t += 0.37e-3;
            e.advance(t).unwrap();
            r.run_to(t);
            let (u, got) = (r.u(), e.voltages()[1]);
            worst = worst.max((got - u).abs() / w0(u));
            let line = e.debug_solver().rail_on_line();
            assert!(line != r.on, "stepped {force_stepped}: at {t} the RC is {} the rail and the rail reads {} its line", if r.on { "on" } else { "off" }, if line { "on" } else { "off" });
        }
        if t_change >= 40e-3 {
            break;
        }
        t = t_change;
        e.advance(t).unwrap();
        r.run_to(t);
        let (before, ref_before) = (e.voltages()[1], r.u());
        worst = worst.max((before - ref_before).abs() / w0(ref_before));
        let mut q = regimes_meet(on, force_stepped);
        q.options.start_time = t;
        q.carry = e.carry_take().unwrap().to_vec();
        e = Engine::load(&q).unwrap();
        r.on = on;
        let (after, ref_after) = (e.voltages()[1], r.u());
        worst = worst.max((after - ref_after).abs() / w0(ref_after));
        let mismatch = ((after - before) - (ref_after - ref_before)).abs();
        worst_jump = worst_jump.max(mismatch / w0(ref_after));
        println!(
            "MEET stepped {force_stepped} RC {} the rail at {t}: rail {before:.9} -> {after:.9} (jump {:.3e} V), reference {ref_before:.9} -> {ref_after:.9} (jump {:.3e} V), mismatch {mismatch:.3e} V, vc {} ref {}",
            if on { "onto" } else { "off" },
            after - before,
            ref_after - ref_before,
            e.voltages()[2],
            r.vc
        );
    }
    println!("MEET stepped {force_stepped}: worst reading {worst:.3e} W0, worst jump mismatch {worst_jump:.3e} W0");
    (worst, worst_jump)
}

#[test]
fn the_rail_is_continuous_where_its_line_meets_the_coupled_path() {
    let (worst, jump) = rail_where_the_regimes_meet(false);
    assert!(jump <= 1.0, "the rail jumped {jump:.4} W0 beyond the reference's own step where the regimes meet");
    assert!(worst <= 1.0, "a reading {worst:.4} W0 off the reference");
}

#[test]
fn the_rail_is_continuous_where_its_line_meets_a_stepped_partition() {
    let (worst, jump) = rail_where_the_regimes_meet(true);
    assert!(jump <= 1.0, "the rail jumped {jump:.4} W0 beyond the reference's own step where the regimes meet");
    assert!(worst <= 1.0, "a reading {worst:.4} W0 off the reference");
}

/// FLOATSRC6 (A): a cell `cell` (device 0 or 2 by `first`) on `rail` into
/// `r_load`, beside an unrelated second cell on its own load, or alone.
fn cells(first: Option<bool>) -> Program {
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let cell = |ci: usize, rail: usize, cap: f64| Device {
        kind: kinds::BATTERY_PACK,
        component_index: ci,
        pins: vec![pin(rail), pin(0)],
        params: vec![1.0, 0.9, 1.0, 0.0, 2.0, 0.05, cap, 0.8, 0.0],
        blob: vec![2.0, 0.0, 4.4, 1.0, 5.4],
    };
    let load = |ci: usize, rail: usize, r: f64| Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(rail), pin(0)], params: vec![r], blob: vec![] };
    let ours = [cell(0, 1, 10e-6), load(1, 1, 100.0)];
    let other = [cell(2, 2, 20e-6), load(3, 2, 470.0)];
    let (devices, node_count) = match first {
        None => (ours.to_vec(), 2),
        Some(true) => ([other.clone(), ours.clone()].concat(), 3),
        Some(false) => ([ours.clone(), other.clone()].concat(), 3),
    };
    Program { carry: Vec::new(), node_count, options: Default::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// FLOATSRC6 (A), ruling 57's anchor stability: an unrelated island (a
/// second cell, so the program loads as two hub sections) listed before or
/// after leaves the first cell's readings bit-identical, and they are the
/// continuous rail ruling (b) publishes: the cell's terminal law at the
/// reading instant, `u = E(soc) - R(soc) I` from `device_state` and its own
/// published current (the reference `every_reporter_reads_...` uses). The
/// sections read the working arrays (the rail as last solved) before the
/// fix: 0.35 uV off on the app's 5 V pack (test/core/floating-source.test.ts).
#[test]
fn an_unrelated_cell_island_leaves_a_cells_readings_on_its_line_bit_identical() {
    for t in [0.0123, 0.044131, 0.095119] {
        let mut alone = Engine::load(&cells(None)).unwrap();
        alone.advance(t).unwrap();
        let (v, i) = (alone.voltages()[1], alone.currents()[..2].to_vec());
        for first in [true, false] {
            let mut e = Engine::load(&cells(Some(first))).unwrap();
            e.advance(t).unwrap();
            let k = if first { 2 } else { 0 };
            let (vg, ig) = (e.voltages()[1], [e.currents()[k], e.currents()[k + 1]]);
            let st = e.device_state(k as u32).unwrap().to_vec();
            let law = st[1] - st[2] * ig[0].abs();
            assert!((vg - law).abs() <= 1e-9, "t {t} first {first}: the rail reads {vg} V, the cell's law {law} V ({:e} V off)", vg - law);
            assert!(vg.to_bits() == v.to_bits(), "t {t} first {first}: the rail {vg} V vs {v} V alone");
            assert!(ig[0].to_bits() == i[0].to_bits() && ig[1].to_bits() == i[1].to_bits(), "t {t} first {first}: currents {ig:?} vs {i:?} alone");
        }
    }
}
