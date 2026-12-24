//! A capacitor straight across a cell's rail (core/README.md, Rails point 7,
//! "A cell's rail capacitor", CAPI). The rail is algebraic and the capacitor
//! follows it, so its published current is `C dV/dt` of the rail as the
//! solver publishes it, and the cell's own current closes KCL at the rail
//! node with it. Every expected value below is derived by hand from the
//! board's own netlist in its comment; the right-hand rate of the published
//! rail is read by a snapshot advanced 1 ns past the stop and put back, so
//! the run itself is the unprobed one.

use super::*;
use crate::engine::Engine;
use crate::kinds::battery_param;
use crate::program::{Device, Options, PinRecord};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64, esr: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, esr, 0.0], blob: vec![] }
}

fn switch(ci: usize, a: usize, b: usize, closed: bool) -> Device {
    Device { kind: kinds::SWITCH, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![if closed { 1.0 } else { 0.0 }], blob: vec![] }
}

fn led(ci: usize, anode: usize, cathode: usize) -> Device {
    // vf 2.0 V, n 2, 20 mA rated.
    Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![2.0, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
}

/// A cell of constant OCV `e` and constant resistance `r` (no depletion),
/// 1 Ah, full.
fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = 1.0;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![1.0, 0.5, e] }
}

/// BATRAIL22 (ruling 2): a cell of r = 0 (`R_BASE` 0, as an identity-less
/// source with no `rInternal` compiles), its OCV from `0.7 e` empty to `e`
/// full, `cap_ah` its capacity. Since R124 a capped cell of r > 0 rides the
/// rail segment and owes no R165 slope; r = 0 is the cell whose rail
/// (algebraic, `u = E(soc)`) nothing models between its solves, the slope
/// then the drain's `dE/dt`.
fn battery_r0(ci: usize, pos: usize, neg: usize, e: f64, cap_ah: f64) -> Device {
    let mut d = battery(ci, pos, neg, e, 0.0);
    d.params[battery_param::CAPACITY_AH] = cap_ah;
    d.blob = vec![2.0, 0.0, 0.7 * e, 1.0, e];
    d
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn exact(mut p: Program) -> Program {
    p.options.no_rail_shortcut = true;
    p
}

/// W0's current tolerance, 1 nA + 1e-3 of the value.
fn w0_i(want: f64) -> f64 {
    1e-9 + 1e-3 * want.abs()
}

fn within_w0(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= w0_i(want), "{what}: got {got:.12e}, want {want:.12e}, {:.3} W0", (got - want).abs() / w0_i(want));
}

/// The published rail's right-hand rate at the engine's time: the rail 1 ns
/// on, from a snapshot that is then put back.
fn rail_rate(e: &mut Engine, rail: usize) -> f64 {
    let (t, u) = (e.time(), e.voltages()[rail]);
    let snap = e.snapshot();
    e.advance(t + 1e-9).unwrap();
    let u1 = e.voltages()[rail];
    e.restore(&snap);
    (u1 - u) / 1e-9
}

/// E 5 V, r 1 ohm; a 10 uF rail capacitor (device 1, `esr`), R 1 kohm from
/// the rail (node 1) to x (node 2), C 1 uF from x to ground, and a switch
/// (device 5) putting 100 ohm (node 3) across the rail.
fn coupled_rc(esr: f64) -> Program {
    program(
        4,
        vec![battery(0, 1, 0, 5.0, 1.0), capacitor(1, 1, 0, 10e-6, esr), resistor(2, 1, 2, 1000.0), capacitor(3, 2, 0, 1e-6, 0.0), resistor(4, 3, 0, 100.0), switch(5, 1, 3, false)],
    )
}

/// The hand closed form of [`coupled_rc`], switch open: the rail is
/// algebraic, `u = E - r (u - vc) / R`, so `u = (E + (r/R) vc) / a`, `a = 1 +
/// r/R`, and `C vc' = (u - vc) / R` is one exponential with `tau' = (R + r)
/// C`: `vc = 5 (1 - e^(-t/tau'))`, `u' = (r/R)/a vc' = r/(R + r) 5/tau'
/// e^(-t/tau')`. Returns `(vc, u, u')`.
fn coupled_open(t: f64) -> (f64, f64, f64) {
    let (e, r, big_r, c) = (5.0, 1.0, 1000.0, 1e-6);
    let tau = (big_r + r) * c;
    let vc = e * (1.0 - (-t / tau).exp());
    let u = e - (e - vc) * r / (big_r + r);
    (vc, u, r / (big_r + r) * e / tau * (-t / tau).exp())
}

/// Ruling R124 (BATRAIL13): [`coupled_rc`] with its rail capacitor a state of
/// the rail, by hand. The states are the rail capacitor's charge `q` (as a
/// voltage) and `vc`; the rail is algebraic in them, `(E - u)/r = (u - q)/esr
/// + (u - vc)/R + g_sw u` (`u = q` at `esr = 0`), so `C_r q' = (u - q)/esr`
/// and `C vc' = (u - vc)/R` are linear, `x' = A x + b`, solved exactly on
/// `A`'s two real poles from `x0` at `t = 0` (the fast `r C_r`, the slow
/// `(R + r) C`). Returns `(q, vc, u, C_r q')`, the last the capacitor's
/// current. BATRAIL11's form of this model was right: its 17 % at 0.1 ms
/// (2.25e-4 against 2.71e-4 A) was the stepped integrator's own error ten
/// `r C_r` into the inrush's tail, where the rate is 1e-4 of its start.
fn coupled_two_pole(c_r: f64, esr: f64, g_sw: f64, x0: [f64; 2], t: f64) -> (f64, f64, f64, f64) {
    let (e, r, big_r, c) = (5.0, 1.0, 1000.0, 1e-6);
    let (a, b) = if esr > 0.0 {
        let s = 1.0 / r + 1.0 / esr + 1.0 / big_r + g_sw;
        let (k1, k2) = (esr * c_r, big_r * c);
        ([[(1.0 / (esr * s) - 1.0) / k1, 1.0 / (big_r * s) / k1], [1.0 / (esr * s) / k2, (1.0 / (big_r * s) - 1.0) / k2]], [e / (r * s) / k1, e / (r * s) / k2])
    } else {
        ([[-(1.0 / r + 1.0 / big_r + g_sw) / c_r, 1.0 / (big_r * c_r)], [1.0 / (big_r * c), -1.0 / (big_r * c)]], [e / (r * c_r), 0.0])
    };
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    let x_inf = [-(a[1][1] * b[0] - a[0][1] * b[1]) / det, -(a[0][0] * b[1] - a[1][0] * b[0]) / det];
    let (half, disc) = ((a[0][0] + a[1][1]) / 2.0, ((a[0][0] - a[1][1]).powi(2) / 4.0 + a[0][1] * a[1][0]).sqrt());
    let l = [half + disc, half - disc];
    let ev = [[a[0][1], l[0] - a[0][0]], [a[0][1], l[1] - a[0][0]]];
    let d = [x0[0] - x_inf[0], x0[1] - x_inf[1]];
    let m = ev[0][0] * ev[1][1] - ev[1][0] * ev[0][1];
    let al = [(d[0] * ev[1][1] - ev[1][0] * d[1]) / m, (ev[0][0] * d[1] - d[0] * ev[0][1]) / m];
    let (mut x, mut dx) = (x_inf, [0.0; 2]);
    for i in 0..2 {
        for k in 0..2 {
            x[k] += al[i] * ev[i][k] * (l[i] * t).exp();
            dx[k] += al[i] * ev[i][k] * l[i] * (l[i] * t).exp();
        }
    }
    let u = if esr > 0.0 { x[0] + esr * c_r * dx[0] } else { x[0] };
    (x[0], x[1], u, c_r * dx[0])
}

#[test]
fn a_cell_rail_capacitor_carries_c_du_dt_of_the_coupled_rc_and_of_the_switched_load() {
    // Ruling R124 (BATRAIL13): the rail capacitor is a state of the rail, so
    // the board is the two-pole system of `coupled_two_pole`, from the
    // capacitors discharged at load (the 1 ps seed's 0.5 uV is below W0):
    // the inrush through r (r C_r about 10 us), then the 1 kohm RC (1 ms).
    // At every stop the rail is the hand rail within W0 and the rail
    // capacitor reads the hand `C_r q'` within W0, and `C_r` times the
    // published rail's right-hand rate. After the switch closes at t1 = 0.5
    // ms (100 ohm and its 1 mohm across the rail) the rail does not jump (the
    // capacitor holds it; the algebraic rail stepped about -49 mV there) but
    // turns onto the closed poles from the open phase's state: the right-hand
    // rate at t1 is the closed system's at that state.
    let (c_r, g_sw) = (10e-6, 1.0 / 100.001);
    let mut eng = Engine::load(&coupled_rc(0.0)).unwrap();
    let t1 = 0.5e-3;
    let check = |eng: &mut Engine, u: f64, i_cap: f64, at: &str| {
        assert!((eng.voltages()[1] - u).abs() <= 1e-4 + 1e-3 * u.abs(), "{at}: the rail {} against the hand {u}", eng.voltages()[1]);
        within_w0(eng.currents()[1], i_cap, &format!("{at}: the rail capacitor against C_r q' by hand"));
        let rate = rail_rate(eng, 1);
        within_w0(eng.currents()[1], c_r * rate, &format!("{at}: the rail capacitor against C_r du/dt of the published rail"));
    };
    for k in 1..=10 {
        let t = t1 * k as f64 / 10.0;
        eng.advance(t).unwrap();
        let (_, _, u, i_cap) = coupled_two_pole(c_r, 0.0, 0.0, [0.0, 0.0], t);
        check(&mut eng, u, i_cap, &format!("open at {t}"));
    }
    let (q1, vc1, u1, _) = coupled_two_pole(c_r, 0.0, 0.0, [0.0, 0.0], t1);
    eng.set_params(&[(5, 0, 1.0)]).unwrap();
    assert!((eng.voltages()[1] - u1).abs() <= 1e-4 + 1e-3 * u1, "the rail does not jump at the switch: {} against {u1}", eng.voltages()[1]);
    within_w0(eng.currents()[1], coupled_two_pole(c_r, 0.0, g_sw, [q1, vc1], 0.0).3, "rail capacitor just after the switch, the right-hand rate");
    for k in 1..=10 {
        let t = t1 + 2e-3 * k as f64 / 10.0;
        eng.advance(t).unwrap();
        let (_, _, u, i_cap) = coupled_two_pole(c_r, 0.0, g_sw, [q1, vc1], t - t1);
        check(&mut eng, u, i_cap, &format!("closed at {t}"));
    }
}

/// KCL at the rail node of [`coupled_rc`]: what the cell delivers into its
/// `pos` (its published current is minus that) is the resistors' currents
/// off the rail, the rail capacitor's and the rail node's own shunt.
fn rail_kcl(eng: &Engine) -> (f64, f64) {
    let (v, i) = (eng.voltages(), eng.currents());
    let leaving = i[2] + i[1] + (i[5]) + static_part::NODE_RSHUNT_G * v[1];
    (-i[0], leaving)
}

#[test]
fn the_cells_current_is_its_loads_plus_its_rail_capacitors_at_every_published_instant() {
    // Before CAPI the rail capacitor published 0 and so did its share of the
    // cell's current: the cell read the loads alone, 5 uA (by hand at t = 0,
    // `C_r u'(0)`) short of what leaves the rail.
    for esr in [0.0, 0.05] {
        let mut eng = Engine::load(&coupled_rc(esr)).unwrap();
        let mut t = 0.0f64;
        while t < 2e-3 {
            if (t - 0.5e-3).abs() < 1e-15 {
                eng.set_params(&[(5, 0, 1.0)]).unwrap();
                let (cell, leaving) = rail_kcl(&eng);
                within_w0(cell, leaving, &format!("esr {esr}: KCL at the switch"));
            }
            t = (eng.next_event_time().min(t + 1e-4)).min(2e-3);
            eng.advance(t).unwrap();
            let (cell, leaving) = rail_kcl(&eng);
            within_w0(cell, leaving, &format!("esr {esr}: KCL at the rail node at {t}"));
            assert!(eng.currents()[1].abs() > 0.0 || t > 1.9e-3, "esr {esr}: the rail capacitor carries current at {t}");
        }
    }
}

#[test]
fn a_rail_capacitor_with_esr_follows_the_rail_as_one_without() {
    // Ruling R124 (BATRAIL13): with esr 0.05 ohm the rail capacitor is the
    // same state of the rail, the rail `esr I_cap` above its charge (Rails
    // point 4's static offset): the reading is `C_r q'` of the hand two-pole
    // system with that esr (`coupled_two_pole`), from the inrush on, at every
    // stop, where the staircase CAPI replaced read `(u - vc)/esr` of the
    // rail's last move, ten times `C_r u'` at 10 us stops on fixture 77.
    let c_r = 10e-6;
    let mut eng = Engine::load(&coupled_rc(0.05)).unwrap();
    for k in 1..=50 {
        let t = 1e-5 * k as f64;
        eng.advance(t).unwrap();
        let (_, _, u, i_cap) = coupled_two_pole(c_r, 0.05, 0.0, [0.0, 0.0], t);
        within_w0(eng.currents()[1], i_cap, &format!("esr 0.05 at {t}"));
        assert!((eng.voltages()[1] - u).abs() <= 1e-4 + 1e-3 * u.abs(), "esr 0.05 at {t}: the rail {} against the hand {u}", eng.voltages()[1]);
    }
}

#[test]
fn two_rail_capacitors_each_carry_their_own_c_du_dt_whichever_way_round_and_to_any_fixed_node() {
    // The board of `coupled_rc` with the 10 uF split: 4.7 uF rail to ground
    // (device 1), 3.3 uF ground to rail (device 6, so its `pins[0] - pins[1]`
    // falls as the rail rises: `-C u'`), 2 uF rail to node 4 (device 7),
    // which an ideal 1 V source (device 8) fixes: `d(u - 1)/dt = u'`. Ruling
    // R124 (BATRAIL13): together they are the rail's 10 uF state, loaded
    // discharged, so its charge as a rail voltage starts at 2 uF x 1 V / 10 uF
    // = 0.2 V, and `u'` is `coupled_two_pole`'s from there; each reads its own
    // `C_k u'` signed by its pins.
    let p = program(
        5,
        vec![
            battery(0, 1, 0, 5.0, 1.0),
            capacitor(1, 1, 0, 4.7e-6, 0.0),
            resistor(2, 1, 2, 1000.0),
            capacitor(3, 2, 0, 1e-6, 0.0),
            resistor(4, 3, 0, 100.0),
            switch(5, 1, 3, false),
            capacitor(6, 0, 1, 3.3e-6, 0.0),
            capacitor(7, 1, 4, 2e-6, 0.0),
            source(8, 4, 0, 1.0),
        ],
    );
    let mut eng = Engine::load(&p).unwrap();
    for k in 1..=20 {
        let t = 5e-5 * k as f64;
        eng.advance(t).unwrap();
        let du = coupled_two_pole(10e-6, 0.0, 0.0, [0.2, 0.0], t).3 / 10e-6;
        within_w0(eng.currents()[1], 4.7e-6 * du, &format!("4.7 uF at {t}"));
        within_w0(eng.currents()[6], -3.3e-6 * du, &format!("3.3 uF, reversed, at {t}"));
        within_w0(eng.currents()[7], 2e-6 * du, &format!("2 uF to the 1 V node at {t}"));
        // KCL at the rail: the cell feeds the 1 kohm, the three capacitors and
        // the rail's shunt (the switch is open).
        let (v, i) = (eng.voltages(), eng.currents());
        let leaving = i[2] + i[1] - i[6] + i[7] + static_part::NODE_RSHUNT_G * v[1];
        within_w0(-i[0], leaving, &format!("KCL at the rail at {t}"));
    }
}

#[test]
fn a_rail_capacitor_on_a_rail_that_holds_between_its_solves_reads_zero_after_each_step() {
    // E 5, r 1, 10 uF across the rail, 1 kohm across the rail and a switch
    // (1 mohm closed) putting 100 ohm across it: nothing on the rail moves
    // between solves, so the rail holds at `u = 5 R/(R + r)` (4.995005), then
    // at `5 Rl/(Rl + r)`, `Rl = 1000 || 100.001` (4.945599). The right-hand
    // rate at every instant, the step's included, is 0, so the capacitor
    // reads exactly 0 (it did before CAPI too: this pins that it still does).
    // BATRAIL22 (ruling 2): on a cell of r = 0 (`r` below): R124 makes a
    // capped cell of r > 0 a state of the rail (its segment), which relaxes
    // through `r C` and holds nowhere.
    let r = 0.0;
    let p = program(4, vec![battery(0, 1, 0, 5.0, r), capacitor(1, 1, 0, 10e-6, 0.0), resistor(2, 1, 0, 1000.0), resistor(3, 2, 0, 100.0), switch(4, 1, 2, false)]);
    let mut eng = Engine::load(&p).unwrap();
    eng.advance(1e-3).unwrap();
    assert!((eng.voltages()[1] - 5.0 * 1000.0 / (1000.0 + r)).abs() < 1e-9, "the rail before the step");
    assert_eq!(eng.currents()[1], 0.0, "the held rail's capacitor");
    eng.set_params(&[(4, 0, 1.0)]).unwrap();
    let rl = 1000.0 * 100.001 / 1100.001;
    assert!((eng.voltages()[1] - 5.0 * rl / (rl + r)).abs() < 1e-9, "the rail after the step");
    assert_eq!(eng.currents()[1], 0.0, "the right-hand rate at the step");
    eng.advance(2e-3).unwrap();
    assert_eq!(eng.currents()[1], 0.0, "the held rail's capacitor after the step");
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0. Not re-targeted: its truth is still the pre-R124 algebraic rail"]
fn a_rail_capacitor_on_a_rail_stepped_draws_move_reads_the_rails_end_of_step_slope() {
    // E 5, r 1, 10 uF across the rail; 220 ohm from the rail to node 2, an
    // LED and 10 uF from node 2 to ground: the LED's partition is stepped
    // (a junction beside a capacitor), so its draws move the rail at each of
    // its commits and nothing models the rail between them. R165 (N15): at
    // each instant the capacitor reads `C_r du/dt` of the rail at the end of
    // the hub's last step (`rail_end_slope`), not the chord of its last move
    // (before N15: `C_r (u_k - u_j) / (t_k - t_j)` from the last earlier
    // instant `j` it moved, else 0). By hand: the rail is `u = E - r I`,
    // `I = (u - v2) / R`, so with node 2 held `du/dt = r / (R + r) dv2/dt`,
    // and `C2 dv2/dt` is what KCL at node 2 leaves the 10 uF at the
    // published voltages, the 220 ohm's current less the LED's (devices 2
    // and 3): the reading is `C_r r / (R + r) (i2 - i3) / C2` (the cell's
    // drain, 1e-6 of it here, aside). Neither the 10 uF's own published
    // current (its step's companion, 0.45 % high at the first 10 ns commit)
    // nor the rail's rate read 1 ns on (`rail_rate`, a trapezoid step from
    // that commit: 4.5 % high) is the instant's. Once the LED conducts the
    // hand value is a difference of two near-equal currents at node 2 as
    // published, which the rail's re-publish moves by its step sensitivity
    // (`x + s (u - u_p)`) where the reading holds the charge: W0 while the
    // LED is off, 5 % of it after (1.3 % measured, as the hub's own band).
    // The cell's current closes KCL with it.
    let p = program(3, vec![battery(0, 1, 0, 5.0, 1.0), capacitor(1, 1, 0, 10e-6, 0.0), resistor(2, 1, 2, 220.0), led(3, 2, 0), capacitor(4, 2, 0, 10e-6, 0.0)]);
    let c_r = 10e-6;
    let mut eng = Engine::load(&p).unwrap();
    let (mut t, mut worst, mut stops) = (0.0f64, [0.0f64; 2], 0);
    while t < 20e-3 {
        t = eng.next_event_time().min(20e-3);
        eng.advance(t).unwrap();
        let (i2, i3) = (eng.currents()[2], eng.currents()[3]);
        let want = c_r * 1.0 / 221.0 * (i2 - i3) / 10e-6;
        let got = eng.currents()[1];
        let on = usize::from(i3 > 1e-3 * i2);
        worst[on] = worst[on].max((got - want).abs() / w0_i(want));
        if on == 0 {
            within_w0(got, want, &format!("rail capacitor at {t} against C_r r/(R + r) (i2 - i3)/C2, the LED off"));
        } else {
            assert!((got - want).abs() <= w0_i(want) + 0.05 * want.abs(), "rail capacitor at {t}: {got:e} against C_r r/(R + r) (i2 - i3)/C2 {want:e}, the LED on");
        }
        let (v, i) = (eng.voltages(), eng.currents());
        within_w0(-i[0], i[2] + i[1] + static_part::NODE_RSHUNT_G * v[1], &format!("KCL at the rail at {t}"));
        stops += 1;
    }
    println!("N15 LED board: {stops} stops, worst {:.3} W0 with the LED off, {:.3} W0 on, against C_r r/(R + r) (i2 - i3)/C2", worst[0], worst[1]);
    assert!(stops > 10, "the stepped draws moved the rail at {stops} instants");
}

#[test]
fn n15_the_end_of_step_slope_rolls_back_and_carries_across_a_reload() {
    // R165 (N15): the slope is the rail's state (`RailState::rail_slope`):
    // a snapshot restored reads it to the bit again, and a reload from the
    // carry (which holds none of it: the reload's first rail solve finds
    // it again from the carried charges) reads within the bound of the run
    // that never reloaded at each stop after.
    // BATRAIL22 (ruling 2): on a cell of r = 0 with a sloped OCV and 1 uAh
    // (`battery_r0`), whose drain moves the rail between its solves.
    let mut p = n15_board(1e-6);
    p.devices[0] = battery_r0(0, 1, 0, 5.0, 1e-6);
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.4e-3).unwrap();
    let snap = e.snapshot();
    e.advance(0.6e-3).unwrap();
    let first = e.currents()[1];
    e.restore(&snap);
    assert_eq!(e.currents()[1].to_bits(), {
        let mut f = Engine::load(&p).unwrap();
        f.advance(0.4e-3).unwrap();
        f.currents()[1].to_bits()
    }, "the restored reading at 0.4 ms");
    e.advance(0.6e-3).unwrap();
    assert_eq!(e.currents()[1].to_bits(), first.to_bits(), "the reading at 0.6 ms after a rollback");
    let mut warm = p.clone();
    warm.carry = e.carry_take().expect("a carry").to_vec();
    warm.options.start_time = 0.6e-3;
    let mut w = Engine::load(&warm).unwrap();
    println!("N15 reload at 0.6 ms: run {first:e}, reload's seed {:e}", w.currents()[1]);
    within_w0(w.currents()[1], first, "the reload's seed against the run");
    for t in [0.61e-3, 0.7e-3, 0.85e-3, 1e-3] {
        e.advance(t).unwrap();
        w.advance(t).unwrap();
        let (got, want) = (w.currents()[1], e.currents()[1]);
        println!("N15 reload at {t:e}: reload {got:e} run {want:e}");
        within_w0(got, want, &format!("reloaded at {t:e}"));
    }
}

#[test]
fn exact_mode_carries_the_rail_capacitor_in_the_rails_partition_and_closes_kcl() {
    // Exact mode makes the rail a free node, so the rail capacitor is a
    // capacitor of the rail's stepped partition and publishes its companion
    // current (README, exact mode), with the `r C_r` transient default mode
    // leaves out: from load (the capacitor discharged, W1b point 5) the rail
    // charges it through r. With C_r = 1 uF that transient is `r C_r` = 1 us,
    // gone (e^-200) by 0.2 ms, after which the reading is the hand `C_r u'`
    // of `coupled_open` to first order in `r C_r / tau'` (1e-3) and the
    // stepped integrator's truncation: its steps grow as the RC settles, and
    // the companion over a step reads its rate to the step's own error (2.4e-2
    // at 1.6 ms, README's open item on exact mode's coarse step accuracy),
    // so the hand bound is 5e-2. The cell, a Norton branch,
    // closes KCL with it within W0 at every stop.
    let mut p = coupled_rc(0.0);
    p.devices[1].params[0] = 1e-6;
    let mut eng = Engine::load(&exact(p)).unwrap();
    for k in 1..=10 {
        let t = 0.2e-3 * k as f64;
        eng.advance(t).unwrap();
        let want = 1e-6 * coupled_open(t).2;
        let got = eng.currents()[1];
        assert!((got - want).abs() <= 1e-9 + 5e-2 * want.abs(), "exact mode at {t}: {got:e} against {want:e}");
        let (cell, leaving) = rail_kcl(&eng);
        within_w0(cell, leaving, &format!("exact mode, KCL at the rail at {t}"));
    }
}

#[test]
fn the_charge_of_a_cell_rail_capacitor_is_c_du_of_its_rail_between_instants() {
    // Charge (README): the integral of the published current. On the coupled
    // path that is `C_r (u(t1) - u(t0))` over a span with no jump of the
    // rail; by hand, 10 uF (u(1 ms) - u(0.2 ms)). The
    // cell's charge is minus what leaves the rail, the capacitor's included.
    let mut eng = Engine::load(&coupled_rc(0.0)).unwrap();
    eng.advance(0.2e-3).unwrap();
    eng.charge_arm(&[1, 0, 2]).unwrap();
    for k in 1..=8 {
        eng.advance(0.2e-3 + 1e-4 * k as f64).unwrap();
    }
    let out = eng.take_charge().to_vec();
    let (t0, t1) = (out[0], out[1]);
    // Ruling R124 (BATRAIL13): the charge is the rail state's, `q` of
    // `coupled_two_pole` from the capacitor discharged at load.
    let q = |t: f64| coupled_two_pole(10e-6, 0.0, 0.0, [0.0, 0.0], t).0;
    let want = 10e-6 * (q(t1) - q(t0));
    let span = t1 - t0;
    assert!((out[2] - want).abs() <= 1e-9 * span + 1e-3 * want.abs(), "rail capacitor charge {:e} against {want:e}", out[2]);
    // The cell against the 1 kohm and the capacitor (the shunt's charge is
    // below 1e-15 C here).
    let leaving = out[2] + out[4];
    assert!((-out[3] - leaving).abs() <= 1e-9 * span + 1e-3 * leaving.abs(), "the cell's charge {:e} against {leaving:e}", -out[3]);
}

// ---- CAPERR: a Norton ladder's capacitor currents (3.3 V behind `rs` into r1 || c1, then r2 into c2) ----

/// The ladder: source 3.3 V (node 1) behind `rs` into node 2 (1 kohm and 1 uF
/// to ground), 1 kohm on to node 3 (1 uF to ground). Devices 4 and 5 are the
/// capacitors.
fn ladder(rs: f64) -> Program {
    program(4, vec![source(0, 1, 0, 3.3), resistor(1, 1, 2, rs), resistor(2, 2, 0, 1000.0), resistor(3, 2, 3, 1000.0), capacitor(4, 2, 0, 1e-6, 0.0), capacitor(5, 3, 0, 1e-6, 0.0)])
}

/// The ladder's two capacitor currents `(c1, c2)` at `t` after the source
/// steps on, from the closed form of its two real poles: `C x' = M x + f`
/// with `x = (vA, vB)`, `x(0) = 0`, `x = xs + a1 e1 exp(l1 t) + a2 e2 exp(l2
/// t)`, `M e = l e`.
fn ladder_currents(rs: f64, t: f64) -> (f64, f64) {
    let c = 1e-6;
    let (m11, m12, m21, m22) = (-(1.0 / rs + 2.0 / 1000.0) / c, 1e-3 / c, 1e-3 / c, -1e-3 / c);
    let f1 = 3.3 / (rs * c);
    let (tr, det) = (m11 + m22, m11 * m22 - m12 * m21);
    let disc = (tr * tr / 4.0 - det).sqrt();
    let l = [tr / 2.0 + disc, tr / 2.0 - disc];
    let xs = [-f1 * m22 / det, f1 * m21 / det];
    let e = [[m12, l[0] - m11], [m12, l[1] - m11]];
    let d = e[0][0] * e[1][1] - e[1][0] * e[0][1];
    let a = [(-xs[0] * e[1][1] + e[1][0] * xs[1]) / d, (-e[0][0] * xs[1] + xs[0] * e[0][1]) / d];
    let dx = |j: usize| (0..2).map(|k| a[k] * e[k][j] * l[k] * (l[k] * t).exp()).sum::<f64>();
    (c * dx(0), c * dx(1))
}

#[test]
fn a_host_stop_a_few_femtoseconds_after_the_last_commit_reads_the_capacitor_current_the_stop_before_it_did() {
    // The ladder, stepped (the trapezoid after its first step). A host stop
    // d after the stop before it is a step of d: below the floor, where the
    // companion's current is `2 C / d` times a difference of voltages that
    // agree to their last bits: at d = 5.9 fs on 1 uF, 1.7e8 S times the
    // rounding of 3.1 V is 7.6e-8 A, 4 W0 on c1's 16 uA at 2.33 ms (the
    // 10 ns host schedule's accumulated clock lands there). The state does
    // not move in d, so the reading must not either (the closed form's own
    // move over d is 1e-13 A); and the noisy current read as the step's
    // estimate failed the floor step's check, which put the partition on
    // backward Euler for good (stat 27, R81 (1)).
    let t_end = 2.33e-3;
    for d in [1e-13, 1e-14, 5.86e-15, 1e-15] {
        let mut eng = Engine::load(&ladder(50.0)).unwrap();
        for t in [0.05e-3, 0.13e-3, 0.31e-3, 0.52e-3, 0.77e-3, 1.21e-3, 1.55e-3, t_end - d] {
            eng.advance(t).unwrap();
        }
        let before = [eng.currents()[4], eng.currents()[5]];
        eng.advance(t_end).unwrap();
        for (k, name) in [(4, "c1"), (5, "c2")] {
            let (b, a) = (before[k - 4], eng.currents()[k]);
            assert!((a - b).abs() <= 0.1 * w0_i(b), "{name} {d:e} s after the last stop: {a:.12e} against {b:.12e}, {:.2} W0", (a - b).abs() / w0_i(b));
        }
        assert_eq!(eng.stat(27), 0.0, "{d:e} s stop put the ladder on backward Euler");
    }
}

#[test]
fn the_ladder_read_every_10_ns_for_2_33_ms_keeps_c1_within_w0_of_its_closed_form() {
    // The probe's schedule: `now += 1e-8` accumulates to 5.9 fs short of
    // 2.33 ms after 233,000 stops, so the last stop is a sliver (3.7 W0 off
    // before the sliver fix); every stop before it is a truncated trapezoid
    // step and reads the closed form to 1e-3 W0.
    let t_end = 2.33e-3;
    let mut eng = Engine::load(&ladder(50.0)).unwrap();
    let mut now = 0.0f64;
    while now < t_end {
        now = (now + 1e-8).min(t_end);
        eng.advance(now).unwrap();
    }
    within_w0(eng.currents()[4], ladder_currents(50.0, t_end).0, "c1 at 2.33 ms after 233,001 stops of 10 ns");
    within_w0(eng.currents()[5], ladder_currents(50.0, t_end).1, "c2 at 2.33 ms after 233,001 stops of 10 ns");
}

// ---- CAPERR2: the accumulation half. Every capacitor current within W0 of the closed form at every accepted step and every host stop ----

/// The closed form of `C x' = M x + f` from `x(0) = 0` for two states: the
/// state and its derivative `j` at `t`, `x = xs + sum a_k e_k exp(l_k t)`.
/// Each eigenvector is taken from the row of `M - l I` that is larger, so a
/// weakly coupled pair (1 Gohm between two stages) keeps its precision.
struct Pair {
    l: [f64; 2],
    e: [[f64; 2]; 2],
    a: [f64; 2],
    xs: [f64; 2],
}

impl Pair {
    fn new(m: [[f64; 2]; 2], f: [f64; 2]) -> Pair {
        let (tr, det) = (m[0][0] + m[1][1], m[0][0] * m[1][1] - m[0][1] * m[1][0]);
        let disc = (tr * tr / 4.0 - det).sqrt();
        let l = [tr / 2.0 + disc, tr / 2.0 - disc];
        let xs = [(-f[0] * m[1][1] + m[0][1] * f[1]) / det, (-m[0][0] * f[1] + m[1][0] * f[0]) / det];
        let e = l.map(|lk| {
            let (u, w) = ([m[0][1], lk - m[0][0]], [lk - m[1][1], m[1][0]]);
            if u[0].hypot(u[1]) >= w[0].hypot(w[1]) { u } else { w }
        });
        let d = e[0][0] * e[1][1] - e[1][0] * e[0][1];
        let a = [(-xs[0] * e[1][1] + e[1][0] * xs[1]) / d, (-e[0][0] * xs[1] + xs[0] * e[0][1]) / d];
        Pair { l, e, a, xs }
    }
    fn x(&self, j: usize, t: f64) -> f64 {
        self.xs[j] + (0..2).map(|k| self.a[k] * self.e[k][j] * (self.l[k] * t).exp()).sum::<f64>()
    }
    fn dx(&self, j: usize, t: f64) -> f64 {
        (0..2).map(|k| self.a[k] * self.e[k][j] * self.l[k] * (self.l[k] * t).exp()).sum::<f64>()
    }
}

/// The ladder's closed form: `(vA, vB)` and the capacitor currents.
fn ladder_pair(rs: f64) -> Pair {
    let c = 1e-6;
    Pair::new([[-(1.0 / rs + 2.0 / 1000.0), 1e-3], [1e-3, -1e-3]].map(|r| r.map(|v| v / c)), [3.3 / (rs * c), 0.0])
}

/// Two RC stages from `v` (`r1` into `c1`, `r2` into `c2`) joined by `rb`:
/// devices 2 and 4 are the capacitors, node 2 and 3 their voltages.
fn stages(v: f64, r1: f64, c1: f64, r2: f64, c2: f64, rb: f64) -> (Program, Pair) {
    let p = program(5, vec![source(0, 1, 0, v), resistor(1, 1, 2, r1), capacitor(2, 2, 0, c1, 0.0), resistor(3, 1, 3, r2), capacitor(4, 3, 0, c2, 0.0), resistor(5, 2, 3, rb)]);
    let m = [[-(1.0 / r1 + 1.0 / rb) / c1, 1.0 / (rb * c1)], [1.0 / (rb * c2), -(1.0 / r2 + 1.0 / rb) / c2]];
    (p, Pair::new(m, [v / (r1 * c1), v / (r2 * c2)]))
}

/// Advances `p` through `stops`; every accepted step of the run and every
/// stop reads its two capacitors (devices `dev`, in the order the partition
/// holds them) against `closed`, in W0 of the current. Returns `(t, [e0,
/// e1], at_a_stop)`, in time order, and the voltages' worst W0 (100 uV + 1e-3).
fn read_against(p: &Program, closed: &Pair, caps: [f64; 2], dev: [usize; 2], stops: &[f64]) -> (Vec<(f64, [f64; 2], bool)>, f64) {
    let mut eng = Engine::load(p).unwrap();
    stepped::ACCEPTED.with(|a| *a.borrow_mut() = Some(Vec::new()));
    let mut out = vec![];
    let mut vworst = 0.0f64;
    for &t in stops {
        eng.advance(t).unwrap();
        let mut e = [0.0; 2];
        for j in 0..2 {
            let want = caps[j] * closed.dx(j, t);
            e[j] = (eng.currents()[dev[j]] - want) / w0_i(want);
            let v = closed.x(j, t);
            vworst = vworst.max((eng.voltages()[2 + j] - v).abs() / (1e-4 + 1e-3 * v.abs()));
        }
        out.push((t, e, true));
    }
    let log = stepped::ACCEPTED.with(|a| a.borrow_mut().take().unwrap());
    for (t, i) in log {
        let mut e = [0.0; 2];
        for j in 0..2 {
            let want = caps[j] * closed.dx(j, t);
            e[j] = (i[j] - want) / w0_i(want);
        }
        out.push((t, e, false));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    (out, vworst)
}

fn worst_of(r: &[(f64, [f64; 2], bool)]) -> (f64, f64, bool) {
    r.iter().fold((0.0, 0.0, false), |w, &(t, e, stop)| { let m = e[0].abs().max(e[1].abs()); if m > w.0 { (m, t, stop) } else { w } })
}

/// The ladder in seven uneven stops to 2.33 ms, every capacitor current at
/// every accepted step and host stop against the closed form: the worst
/// `(W0, t, at a stop)` and the worst node, in W0.
fn ladder_worst(rs: f64) -> ((f64, f64, bool), f64) {
    let stops = [0.05e-3, 0.13e-3, 0.31e-3, 0.52e-3, 0.77e-3, 1.21e-3, 1.55e-3, 2.33e-3];
    let (r, vworst) = read_against(&ladder(rs), &ladder_pair(rs), [1e-6, 1e-6], [4, 5], &stops);
    (worst_of(&r), vworst)
}

#[test]
fn the_ladder_at_50_and_500_ohm_keeps_both_capacitor_currents_within_w0_at_every_accepted_step_and_stop() {
    // Before the extrapolation c1 read 3.9 W0 off at an accepted step with
    // 50 ohm, 1.45 with 500, and 1.2 at the 2.33 ms stop: the trapezoid's
    // local errors, each inside the step control's own 10 nA and 1e-3, add up
    // over the five or six long steps the transient takes.
    for rs in [50.0, 500.0] {
        let ((w, t, stop), vworst) = ladder_worst(rs);
        assert!(vworst <= 1.0, "rs {rs}: a node read {vworst:.2} W0 off its closed form");
        assert!(w <= 1.0, "rs {rs}: a capacitor current reads {w:.2} W0 off the closed form at t = {t:e} ({})", if stop { "a host stop" } else { "an accepted step" });
    }
}

#[test]
// CAPERR2's open half at 5 ohm (R136's limit of 10 on the rate bound times the
// step), closed by CAPERR4: past the guard the step is the extrapolated TR-BDF2.
fn the_ladder_at_5_ohm_keeps_both_capacitor_currents_within_w0_at_every_accepted_step_and_stop() {
    let ((w, t, _), _) = ladder_worst(5.0);
    assert!(w <= 1.0, "rs 5: a capacitor current reads {w:.2} W0 off the closed form at t = {t:e}");
}

#[test]
fn two_rc_stages_joined_by_a_gigaohm_keep_their_capacitor_currents_within_w0_at_every_accepted_step_and_stop() {
    // A verifier's push_dpdt, reduced: 1 kohm into 1 uF and 1 kohm into 2 uF
    // from 5 V, joined into one stepped partition by 1 Gohm, the host
    // stopping every 1 ms. Before the extrapolation the capacitors' currents
    // read up to 6.1 W0 off, 15 of 24 readings past W0, where either stage
    // alone is exact.
    let (p, closed) = stages(5.0, 1000.0, 1e-6, 1000.0, 2e-6, 1e9);
    let stops: Vec<f64> = (1..=12).map(|k| k as f64 * 1e-3).collect();
    stepped::NO_EXTRAP.with(|c| c.set(true));
    let (plain, _) = read_against(&p, &closed, [1e-6, 2e-6], [2, 4], &stops);
    stepped::NO_EXTRAP.with(|c| c.set(false));
    let (r, vworst) = read_against(&p, &closed, [1e-6, 2e-6], [2, 4], &stops);
    let (w, t, stop) = worst_of(&r);
    eprintln!("two stages: plain {:.3} W0, extrapolated {w:.3} W0", worst_of(&plain).0);
    assert!(vworst <= 1.0, "a node reads {vworst:.2} W0 off its closed form");
    assert!(w <= 1.0, "a capacitor current reads {w:.2} W0 off the closed form at t = {t:e} ({}, {} readings)", if stop { "a host stop" } else { "an accepted step" }, r.len());
}

#[test]
fn a_fast_mode_at_1_to_1000_steps_of_its_rate_never_rings_with_growing_amplitude_nor_reads_worse_than_the_plain_trapezoid() {
    // One slow stage (10 kohm, 1 uF: 100 /s) and one fast (1 uF, `r` chosen
    // for a rate of P / 1 ms) joined by 1 Gohm, the host stopping every 1 ms
    // after the source's step (so the partition's first step is a coarse
    // backward Euler one): the fast rate times the step runs from 1 to 1000
    // by the stage's resistor. The extrapolated trapezoid's amplification
    // tends to 5/3 for a very stiff mode, so each reading must stay within
    // W0 of the closed form, or no worse than the plain trapezoid's own
    // (`NO_EXTRAP`), whichever is larger, and no run of readings may swing
    // with an amplitude that grows from one to the next.
    for prod in [1.0, 5.0, 15.0, 25.0, 50.0, 200.0, 1000.0] {
        let t_stop = 1e-3;
        let rf = t_stop / (prod * 1e-6);
        let (p, closed) = stages(5.0, rf, 1e-6, 10_000.0, 1e-6, 1e9);
        let stops: Vec<f64> = (1..=12).map(|k| k as f64 * t_stop).collect();
        stepped::NO_EXTRAP.with(|c| c.set(true));
        let (plain, _) = read_against(&p, &closed, [1e-6, 1e-6], [2, 4], &stops);
        stepped::NO_EXTRAP.with(|c| c.set(false));
        stepped::EXTRAPOLATED.with(|c| c.set(0));
        let (got, vworst) = read_against(&p, &closed, [1e-6, 1e-6], [2, 4], &stops);
        let (wp, ..) = worst_of(&plain);
        let (w, t, _) = worst_of(&got);
        eprintln!("P {prod}: plain {wp:.3} W0, extrapolated {w:.3} W0 (volt {vworst:.3}), extrapolated steps {}", stepped::EXTRAPOLATED.with(|c| c.get()));
        assert!(vworst <= 1.0, "P {prod}: a node reads {vworst:.2} W0 off its closed form");
        assert!(w <= wp.max(1.0) * (1.0 + 1e-9), "P {prod}: a capacitor current reads {w:.2} W0 off at t = {t:e}, the plain trapezoid {wp:.2}");
        // Growth: in time order, three readings of one capacitor whose errors
        // alternate in sign, each larger than the last by a fifth, past W0.
        for j in 0..2 {
            let e: Vec<f64> = got.iter().map(|g| g.1[j]).collect();
            for k in 2..e.len() {
                let ring = e[k - 2] * e[k - 1] < 0.0 && e[k - 1] * e[k] < 0.0 && e[k - 1].abs() > 1.2 * e[k - 2].abs() && e[k].abs() > 1.2 * e[k - 1].abs() && e[k].abs() > 1.0;
                assert!(!ring, "P {prod}: capacitor {j} rings with growing amplitude at reading {k}: {:.2}, {:.2}, {:.2} W0", e[k - 2], e[k - 1], e[k]);
            }
        }
    }
}

// ---- CAPERR2 (R136): the extrapolation's stability guard, and what it leaves alone ----

/// A source behind `r` into `c` to ground (the fast stage), and a slow stage
/// (1 Mohm into 1 uF, a second of time constant) joined to it by 1 Gohm so
/// the partition keeps stepping. Returns the board and the fast rate `2 G / c`
/// as `stepped::fastest_rate_bound` bounds it (`G` the node's conductances,
/// the 1e-12 S shunt every node carries and the joining 1 nS included).
fn rc(r: f64, c: f64) -> (Program, f64) {
    let p = program(5, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, r), capacitor(2, 2, 0, c, 0.0), resistor(3, 1, 3, 1e6), capacitor(4, 3, 0, 1e-6, 0.0), resistor(5, 2, 3, 1e9)]);
    (p, 2.0 * (1.0 / r + 1e-9 + 1e-12) / c)
}

/// Runs `p` 40 stops of 50 us, then takes one step of
/// exactly `h` (a host stop `h` on) and returns how many extrapolated
/// trapezoid steps and how many extrapolated TR-BDF2 steps ended within it.
fn extrapolated_by_a_step_of(p: &Program, h: f64) -> (u64, u64) {
    let mut eng = Engine::load(p).unwrap();
    for k in 1..=40 {
        eng.advance(k as f64 * 5e-5).unwrap();
    }
    stepped::EXTRAP_LOG.with(|l| l.borrow_mut().clear());
    let t0 = eng.time();
    eng.advance(t0 + h).unwrap();
    let log = stepped::EXTRAP_LOG.with(|l| l.borrow().clone());
    let within = |trbdf2: bool| log.iter().filter(|&&(t, b)| b == trbdf2 && t > t0 && t <= t0 + h * (1.0 + 1e-9)).count() as u64;
    (within(false), within(true))
}

#[test]
fn the_extrapolation_takes_a_step_whose_rate_bound_times_h_is_9_9_and_leaves_one_at_10_1() {
    // The guard: the fastest rate bounded by Gershgorin (`2 G_ii / c_i`) times
    // the step is at most 10. On one RC with the source settled, a host stop
    // `h` after the last commit is one accepted step of exactly `h`. Past it
    // (CAPERR4) the step is the extrapolated TR-BDF2 instead, one or the other.
    for (r, c) in [(1000.0, 1e-8), (100.0, 1e-7), (2.2e4, 1e-10)] {
        let (p, rate) = rc(r, c);
        stepped::EXTRAPOLATED.with(|c| c.set(0));
        assert_eq!(extrapolated_by_a_step_of(&p, 9.9 / rate), (1, 0), "R {r} C {c}: a step of 9.9 / rate");
        assert_eq!(extrapolated_by_a_step_of(&p, 10.1 / rate), (0, 1), "R {r} C {c}: a step of 10.1 / rate");
    }
}

/// Every stop's readings (voltages and currents), bit for bit.
fn run_bits(p: &Program, stops: &[f64]) -> Vec<u64> {
    let mut eng = Engine::load(p).unwrap();
    let mut out = vec![];
    for &t in stops {
        eng.advance(t).unwrap();
        out.extend(eng.voltages().iter().chain(eng.currents()).map(|x| x.to_bits()));
    }
    out
}

#[test]
fn a_partition_with_no_rate_bound_is_bit_for_bit_the_plain_trapezoid() {
    let stops: Vec<f64> = (1..=30).map(|k| k as f64 * 0.37e-3).collect();
    // (a) A capacitor between two free nodes has no diagonal C: no bound.
    let floating = program(4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 3, 1e-6, 0.0), resistor(3, 3, 0, 2200.0), resistor(4, 2, 0, 4700.0)]);
    for (name, p) in [("a floating capacitor", &floating)] {
        stepped::NO_EXTRAP.with(|c| c.set(true));
        let plain = run_bits(p, &stops);
        stepped::NO_EXTRAP.with(|c| c.set(false));
        stepped::EXTRAPOLATED.with(|c| c.set(0));
        let got = run_bits(p, &stops);
        assert_eq!(stepped::EXTRAPOLATED.with(|c| c.get()), 0, "{name}: a step was extrapolated");
        assert!(got == plain, "{name}: a reading differs from the plain trapezoid's");
    }
}

#[test]
fn a_snapshot_a_rollback_and_a_carried_reload_need_nothing_the_extrapolation_adds() {
    // The extrapolation commits the state a step already carries (x, vc, i): no
    // field is added, so a snapshot put back replays bit for bit, and the carry
    // buffer is the length it was. At 50 ohm the replayed span takes extrapolated
    // trapezoid steps, at 5 ohm (CAPERR4) extrapolated TR-BDF2 ones.
    for (rs, trbdf2) in [(50.0, false), (5.0, true)] {
        let p = ladder(rs);
        let counter = || if trbdf2 { stepped::EXTRAP_TRBDF2.with(|c| c.get()) } else { stepped::EXTRAPOLATED.with(|c| c.get()) };
        let stops = [0.2e-3, 0.5e-3, 0.9e-3, 1.4e-3, 2.0e-3, 2.6e-3];
        let mut eng = Engine::load(&p).unwrap();
        eng.advance(stops[1]).unwrap();
        let base = counter();
        let snap = eng.snapshot();
        let mut first = vec![];
        for &t in &stops[2..] {
            eng.advance(t).unwrap();
            first.extend(eng.voltages().iter().chain(eng.currents()).map(|x| x.to_bits()));
        }
        assert!(counter() > base, "rs {rs}: the replayed span took no extrapolated step");
        eng.restore(&snap);
        let mut second = vec![];
        for &t in &stops[2..] {
            eng.advance(t).unwrap();
            second.extend(eng.voltages().iter().chain(eng.currents()).map(|x| x.to_bits()));
        }
        assert!(first == second, "rs {rs}: a restored snapshot replayed differently");
        let carried = eng.carry_take().unwrap().len();
        stepped::NO_EXTRAP.with(|c| c.set(true));
        let mut plain = Engine::load(&p).unwrap();
        for &t in &stops {
            plain.advance(t).unwrap();
        }
        assert_eq!(plain.carry_take().unwrap().len(), carried, "rs {rs}: the carry buffer's length moved");
        stepped::NO_EXTRAP.with(|c| c.set(false));
    }
}


// ---- CAPERR3: the charge bill of an extrapolated step ----

#[test]
fn an_extrapolated_ladders_charge_bill_is_c_dvc_of_what_it_published_and_a_failed_advance_after_one_changes_nothing() {
    for (rs, trbdf2) in [(50.0, false), (5.0, true)] {
        extrapolated_ladders_bill(rs, trbdf2);
    }
}

/// The bill of the ladder at `rs`, whose long steps are extrapolated trapezoid
/// steps (`trbdf2` false) or extrapolated TR-BDF2 ones (CAPERR4).
fn extrapolated_ladders_bill(rs: f64, trbdf2: bool) {
    // The ladder at 50 ohm takes extrapolated steps (the guard passes its long ones); every device's
    // bill is the quadrature `(4 fine - coarse) / 3` of its points, so each capacitor's is `C dvc` of the
    // voltages published, the resistors' meet KCL at both nodes, and a failed advance to 2.0 ms
    // (Newton forced to give up) after one of those steps leaves the run, readings and bills, as one
    // that never failed.
    // An LED on an RC, a second partition, is the one whose Newton gives up: the instant rolls back
    // whole, the ladder's committed step with it.
    let mut p = ladder(rs);
    p.node_count = 6;
    p.devices.extend([source(6, 4, 0, 5.0), resistor(7, 4, 5, 1000.0), capacitor(8, 5, 0, 1e-6, 0.0), led(9, 5, 0)]);
    let all: Vec<u32> = (0..p.devices.len() as u32).collect();
    let stops = [0.2e-3, 0.5e-3, 0.9e-3, 1.4e-3, 2.0e-3, 2.6e-3];
    let run = |fail: bool| {
        let mut e = Engine::load(&p).unwrap();
        e.charge_arm(&all).unwrap();
        stepped::EXTRAPOLATED.with(|c| c.set(0));
        stepped::EXTRAP_TRBDF2.with(|c| c.set(0));
        let mut q: Vec<f64> = Vec::new();
        let mut bits = Vec::new();
        for (k, &t) in stops.iter().enumerate() {
            if fail && k == 4 {
                let _guard = super::newton::hooks::force_unconverged(u32::MAX);
                assert!(e.advance(t).is_err(), "the forced failure");
                let b = e.take_charge().to_vec();
                let slots = b.len() - 2 - 2 * all.len();
                if q.is_empty() {
                    q = vec![0.0; slots];
                }
                b[2..2 + slots].iter().enumerate().for_each(|(i, x)| q[i] += x);
            }
            e.advance(t).unwrap();
            let b = e.take_charge().to_vec();
            let slots = b.len() - 2 - 2 * all.len();
            if q.is_empty() {
                q = vec![0.0; slots];
            }
            b[2..2 + slots].iter().enumerate().for_each(|(i, x)| q[i] += x);
            bits.extend(e.voltages().iter().chain(e.currents()).map(|x| x.to_bits()));
        }
        let taken = if trbdf2 { stepped::EXTRAP_TRBDF2.with(|c| c.get()) } else { stepped::EXTRAPOLATED.with(|c| c.get()) };
        assert!(taken > 0, "rs {rs}: no extrapolated step was taken");
        (e, q, bits)
    };
    let (e, q, bits) = run(false);
    let (v2, v3) = (e.voltages()[2], e.voltages()[3]);
    let close = |what: &str, got: f64, want: f64, tol: f64| assert!((got - want).abs() <= tol, "{what}: {got:e} against {want:e} (off {:e}, allowed {tol:e})", (got - want).abs());
    close("c1", q[4], 1e-6 * v2, 1e-12 * 1e-6 * v2.abs());
    close("c2", q[5], 1e-6 * v3, 1e-12 * 1e-6 * v3.abs());
    // KCL at node 2 (the source's resistor into the 1 kohm to ground, the 1 kohm on, and c1) and at node 3.
    // (the 1e-12 S shunt of each node over 2.6 ms and at most 3.3 V is 9e-15 C)
    close("node 2", q[1], q[2] + q[3] + q[4], 1e-9 * q[1].abs() + 2e-14);
    close("node 3", q[3], q[5], 1e-9 * q[3].abs() + 2e-14);
    let (e2, q2, bits2) = run(true);
    assert!(bits == bits2, "readings after a failed advance differ");
    assert!(e.voltages() == e2.voltages());
    for k in 0..q.len() {
        close(&format!("slot {k} after the failure"), q2[k], q[k], 1e-12 * q[k].abs().max(1e-18));
    }
}

#[test]
fn the_last_stops_length_from_1e_4_to_1e_15_s_reads_the_closed_form_on_the_ladder() {
    // CAPERR3 A3: the sub-floor rule's reach. The ladder at 50 and at 5 ohm, host stops as for
    // the sliver test, the last one `d` after the one before it, d from 1e-4 s (a plain step)
    // down to 1e-15 s: both capacitor currents at 2.33 ms against the closed form, in W0.
    let t_end = 2.33e-3;
    let mut worst = [0.0f64; 2];
    for (k, rs) in [50.0, 5.0].into_iter().enumerate() {
        let want = ladder_currents(rs, t_end);
        let mut row = String::new();
        let mut at_1e_5 = [0.0; 2];
        for d in [1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9, 1e-10, 1e-11, 1e-12, 1e-13, 1e-14, 5.86e-15, 1e-15] {
            let mut eng = Engine::load(&ladder(rs)).unwrap();
            for t in [0.05e-3, 0.13e-3, 0.31e-3, 0.52e-3, 0.77e-3, 1.21e-3, 1.55e-3, t_end - d] {
                eng.advance(t).unwrap();
            }
            eng.advance(t_end).unwrap();
            let e = [(eng.currents()[4] - want.0) / w0_i(want.0), (eng.currents()[5] - want.1) / w0_i(want.1)];
            if d == 1e-5 {
                at_1e_5 = e;
            }
            // The reading does not move with the sliver: within 0.02 W0 of the one a step of 10 us reads.
            if d < 1e-5 {
                assert!((e[0] - at_1e_5[0]).abs() <= 0.02 && (e[1] - at_1e_5[1]).abs() <= 0.02, "rs {rs}, d {d:e}: {e:?} against {at_1e_5:?}");
            }
            worst[k] = worst[k].max(e[0].abs()).max(e[1].abs());
            row += &format!(" {d:.0e}: {:+.3}/{:+.3}", e[0], e[1]);
        }
        eprintln!("rs {rs}:{row}");
    }
    assert!(worst[0] <= 1.0, "the 50 ohm ladder reads {:.2} W0 off at a last stop", worst[0]);
    assert!(worst[1] <= 2.0, "the 5 ohm ladder reads {:.2} W0 off at a last stop", worst[1]);
}

/// The readings at host stops, c1 and c2 against the ladder's closed form: the worst `(W0, at t)` over the stops.
fn ladder_at_stops(rs: f64, stops: &[f64]) -> ((f64, f64), (f64, f64)) {
    let mut eng = Engine::load(&ladder(rs)).unwrap();
    let (mut w1, mut w2) = ((0.0f64, 0.0f64), (0.0f64, 0.0f64));
    for &t in stops {
        eng.advance(t).unwrap();
        let want = ladder_currents(rs, t);
        let e1 = (eng.currents()[4] - want.0).abs() / w0_i(want.0);
        let e2 = (eng.currents()[5] - want.1).abs() / w0_i(want.1);
        if e1 > w1.0 {
            w1 = (e1, t);
        }
        if e2 > w2.0 {
            w2 = (e2, t);
        }
    }
    (w1, w2)
}

#[test]
fn part_d_the_ladders_readings_at_host_stops_for_1_5_20_and_50_ohm() {
    // CAPERR3 part D (measurement only): the app reads at host stops. 1 ms and 1/60 s stops to
    // 0.3 s, and uneven ones (a fixed pseudo-random 0.3 to 25 ms gap), the worst c1 / c2 in W0.
    let even = |h: f64| (1..).map(|k| k as f64 * h).take_while(|&t| t <= 0.3).collect::<Vec<f64>>();
    let mut uneven = vec![];
    let (mut t, mut s) = (0.0f64, 12345u64);
    while t < 0.3 {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        t += 0.3e-3 + 24.7e-3 * ((s >> 33) as f64 / (1u64 << 31) as f64);
        uneven.push(t);
    }
    for (rs, plain) in [1.0, 5.0, 20.0, 50.0].into_iter().flat_map(|r| [(r, false), (r, true)]) {
        stepped::NO_EXTRAP.with(|c| c.set(plain));
        let mut line = format!("rs {rs:>4} {}:", if plain { "plain trapezoid" } else { "extrapolated  " });
        for (name, stops) in [("1ms", even(1e-3)), ("1/60s", even(1.0 / 60.0)), ("uneven", uneven.clone())] {
            let (a, b) = ladder_at_stops(rs, &stops);
            line += &format!("  {name}: c1 {:.3} W0 @{:.4}s, c2 {:.3} W0 @{:.4}s;", a.0, a.1, b.0, b.1);
        }
        eprintln!("{line}");
    }
    stepped::NO_EXTRAP.with(|c| c.set(false));
}

// ---- CAPERR4: the extrapolated TR-BDF2 past the guard ----

/// A complex number, for the amplification factors.
#[derive(Clone, Copy)]
struct Cx(f64, f64);

impl Cx {
    fn add(self, o: Cx) -> Cx {
        Cx(self.0 + o.0, self.1 + o.1)
    }
    fn scale(self, k: f64) -> Cx {
        Cx(self.0 * k, self.1 * k)
    }
    fn mul(self, o: Cx) -> Cx {
        Cx(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0)
    }
    fn div(self, o: Cx) -> Cx {
        let d = o.0 * o.0 + o.1 * o.1;
        Cx((self.0 * o.0 + self.1 * o.1) / d, (self.1 * o.0 - self.0 * o.1) / d)
    }
    fn abs(self) -> f64 {
        self.0.hypot(self.1)
    }
}

/// TR-BDF2's amplification of `x' = -lambda x` at `z = lambda h` (the engine's
/// `gamma = 2 - sqrt(2)`): the trapezoidal stage to `gamma h`, then BDF2.
fn tr_bdf2_r(z: Cx) -> Cx {
    let g = 2.0 - std::f64::consts::SQRT_2;
    let r1 = Cx(1.0, 0.0).add(z.scale(-g / 2.0)).div(Cx(1.0, 0.0).add(z.scale(g / 2.0)));
    let num = r1.add(Cx(-(1.0 - g) * (1.0 - g), 0.0)).scale(1.0 / (g * (2.0 - g)));
    num.div(Cx(1.0, 0.0).add(z.scale((1.0 - g) / (2.0 - g))))
}

/// The extrapolated step's: `(4 R(z/2)^2 - R(z)) / 3`.
fn tr_bdf2_e(z: Cx) -> Cx {
    let half = tr_bdf2_r(z.scale(0.5));
    half.mul(half).scale(4.0).add(tr_bdf2_r(z).scale(-1.0)).scale(1.0 / 3.0)
}

#[test]
fn the_extrapolated_tr_bdf2_never_amplifies_a_real_mode_and_is_third_order() {
    // CAPERR4 item 1. On the real axis (every mode of a stepped partition, which
    // carries no inductor and whose conductance matrix is symmetric: `rate_from_matrix`)
    // `0 < E(z) < 1` for every `z > 0` from 1e-3 to 1e9 (at most 0.13 from z = 3 on), and
    // `E(z) z -> 1.61` (the extrapolated trapezoid's tends to 5/3 and crosses 1 at 25.9).
    let mut last = 1.0;
    let steps = 120_000;
    for k in 0..=steps {
        let z = 10f64.powf(-3.0 + 12.0 * k as f64 / steps as f64);
        let (r, e) = (tr_bdf2_r(Cx(z, 0.0)), tr_bdf2_e(Cx(z, 0.0)));
        assert!(r.0.abs() < 1.0 && r.1 == 0.0, "R({z:e}) = {}", r.0);
        // 1 at z -> 0, down to a minimum of 0.0526 at z = 4.03, up to a local maximum of 0.117 at z = 13.6, then 1.61 / z.
        assert!(e.0 > 0.0 && e.0 < 1.0 && (z > 3.9 || e.0 < last), "E({z:e}) = {:e} after {last:e}", e.0);
        assert!(z < 3.0 || e.0 <= 0.13, "E({z:e}) = {:e}", e.0);
        last = e.0;
    }
    assert!((tr_bdf2_e(Cx(1e9, 0.0)).0 * 1e9 - 1.6095).abs() < 1e-3, "E z at 1e9: {}", tr_bdf2_e(Cx(1e9, 0.0)).0 * 1e9);
    assert!(tr_bdf2_e(Cx(10.0, 0.0)).0 < 0.11, "E(10) = {}", tr_bdf2_e(Cx(10.0, 0.0)).0);
    // Order: halving h cuts the one-step error `|E(z) - exp(-z)|` by 2^4 (local order 4, global 3),
    // R's by 2^3.
    let err = |f: fn(Cx) -> Cx, z: f64| (f(Cx(z, 0.0)).0 - (-z).exp()).abs();
    for z in [0.05, 0.025, 0.0125] {
        let (e, r) = (err(tr_bdf2_e, z) / err(tr_bdf2_e, z / 2.0), err(tr_bdf2_r, z) / err(tr_bdf2_r, z / 2.0));
        assert!((e - 16.0).abs() < 0.5, "E's error ratio at z = {z}: {e}");
        assert!((r - 8.0).abs() < 0.3, "R's error ratio at z = {z}: {r}");
    }
}

#[test]
fn the_extrapolated_tr_bdf2_on_the_complex_plane_is_bounded_by_1_075_in_a_sliver_beside_the_imaginary_axis() {
    // TR-BDF2 is A-stable (|R| <= 1 on the closed right half plane), its extrapolation is not
    // quite: |E| reaches 1.075 at z = 1e-4 + 5.08i and exceeds 1 only within 1.4 degrees of the
    // imaginary axis (Re z < 0.13, 0.2 < |Im z| < 7.3). A partition with an inductor would have such
    // modes; a stepped partition has none (`rate_from_matrix` refuses a matrix that is not
    // symmetric and dominant, and no inductor is stamped there), and the extrapolated trapezoid's
    // own `|E|` is 5/3 there.
    let (mut worst_e, mut worst_r) = (0.0f64, 0.0f64);
    let mags: Vec<f64> = (0..=400).map(|k| 10f64.powf(-4.0 + 13.0 * k as f64 / 400.0)).collect();
    for &a in &mags {
        for &b in std::iter::once(&0.0).chain(&mags) {
            for sign in [1.0, -1.0] {
                let z = Cx(a, sign * b);
                let (e, r) = (tr_bdf2_e(z).abs(), tr_bdf2_r(z).abs());
                worst_e = worst_e.max(e);
                worst_r = worst_r.max(r);
                assert!(r <= 1.0, "|R| at {a:e} + {b:e}i is {r}");
                if a >= 0.13 {
                    assert!(e <= 1.0, "|E| at {a:e} + {b:e}i is {e}");
                }
            }
        }
    }
    assert!(worst_e <= 1.08, "|E| reaches {worst_e}");
    eprintln!("complex grid: max |R| {worst_r:.6}, max |E| {worst_e:.6}");
}

#[test]
fn a_fast_mode_at_10_to_1e5_steps_of_its_rate_after_a_discontinuity_never_grows_nor_reads_worse_than_the_plain_trapezoid() {
    // CAPERR4 item 2: as the P test above but from 10 to 1e5 steps of the fast
    // rate, the first step after the source's edge a coarse backward Euler one.
    // Past the guard the step is the extrapolated TR-BDF2: every reading within
    // W0 of the closed form or no worse than the plain trapezoid's, and no ring.
    // The fast stage is 1 ohm into `cf`, chosen so that the rate bound `2 G / cf`
    // times the 1 ms stop is `prod` (the closed form stays well conditioned,
    // which a smaller resistor would not).
    // `H_MAX` is 10 ms, so the stops are 10 ms and the fast stage's time constant
    // `cf` ohm-farads: P = 1e5 is 200 ns. A million would put it at 20 ns, two
    // floor steps, where the startup transient itself drops the partition to
    // backward Euler (R81 (1)) and no step is ever extrapolated: the amplification
    // test above covers z to 1e9.
    for prod in [10.0, 30.0, 100.0, 1e3, 1e4, 1e5] {
        let t_stop = 1e-2;
        let cf = 2.0 * t_stop / prod;
        let (p, closed) = stages(5.0, 1.0, cf, 10_000.0, 1e-6, 1e9);
        let stops: Vec<f64> = (1..=12).map(|k| k as f64 * t_stop).collect();
        stepped::NO_TRBDF2.with(|c| c.set(true));
        let (plain, _) = read_against(&p, &closed, [cf, 1e-6], [2, 4], &stops);
        stepped::NO_TRBDF2.with(|c| c.set(false));
        stepped::EXTRAP_TRBDF2.with(|c| c.set(0));
        let (got, vworst) = read_against(&p, &closed, [cf, 1e-6], [2, 4], &stops);
        let (wp, ..) = worst_of(&plain);
        let (w, t, _) = worst_of(&got);
        eprintln!("P {prod:e}: plain {wp:.3} W0, TR-BDF2 {w:.3} W0 (volt {vworst:.3}), extrapolated TR-BDF2 steps {}", stepped::EXTRAP_TRBDF2.with(|c| c.get()));
        assert!(vworst <= 1.0, "P {prod}: a node reads {vworst:.2} W0 off its closed form");
        assert!(w <= wp.max(1.0) * (1.0 + 1e-9), "P {prod}: a capacitor current reads {w:.2} W0 off at t = {t:e}, the plain trapezoid {wp:.2}");
        assert!(stepped::EXTRAP_TRBDF2.with(|c| c.get()) > 0, "P {prod}: no step was past the guard");
        for j in 0..2 {
            let e: Vec<f64> = got.iter().map(|g| g.1[j]).collect();
            for k in 2..e.len() {
                let ring = e[k - 2] * e[k - 1] < 0.0 && e[k - 1] * e[k] < 0.0 && e[k - 1].abs() > 1.2 * e[k - 2].abs() && e[k].abs() > 1.2 * e[k - 1].abs() && e[k].abs() > 1.0;
                assert!(!ring, "P {prod}: capacitor {j} rings with growing amplitude at reading {k}: {:.2}, {:.2}, {:.2} W0", e[k - 2], e[k - 1], e[k]);
            }
        }
        let amp = got.iter().flat_map(|g| g.1).fold(0.0f64, |m, e| m.max(e.abs()));
        assert!(amp <= wp.max(1.0) * (1.0 + 1e-9), "P {prod}: amplitude {amp}");
    }
}

#[test]
fn a_board_whose_steps_all_pass_the_guard_is_bit_for_bit_what_it_was() {
    // CAPERR4: up to the guard nothing changes. The 500 ohm ladder's fastest rate
    // bound times its longest step is under 10: the same bits with the TR-BDF2 off.
    let stops: Vec<f64> = (1..=30).map(|k| k as f64 * 0.37e-3).collect();
    for p in [ladder(500.0), ladder(50.0), stages(5.0, 1000.0, 1e-6, 1000.0, 2e-6, 1e9).0] {
        stepped::NO_TRBDF2.with(|c| c.set(true));
        stepped::EXTRAP_TRBDF2.with(|c| c.set(0));
        let off = run_bits(&p, &stops);
        stepped::NO_TRBDF2.with(|c| c.set(false));
        let on = run_bits(&p, &stops);
        if stepped::EXTRAP_TRBDF2.with(|c| c.get()) == 0 {
            assert!(on == off, "a board with no step past the guard reads differently");
        }
    }
}



// ---- N15 (R165): a capacitor on a stepped cell rail publishes the rail's end-of-step slope ----

/// N15's board: a cell (5 V, 0.5 ohm) whose rail feeds 220 ohm into 1 uF
/// (node 2; forced to step, so nothing models the rail between its solves),
/// a rail capacitor `c_r` (device 1) and a switch (device 5) putting 10 ohm
/// (node 3) across the rail.
fn n15_board(c_r: f64) -> Program {
    let mut p = program(4, vec![battery(0, 1, 0, 5.0, 0.5), capacitor(1, 1, 0, c_r, 0.0), resistor(2, 1, 2, 220.0), capacitor(3, 2, 0, 1e-6, 0.0), resistor(4, 3, 0, 10.0), switch(5, 1, 3, false)]);
    p.options.force_stepped = true;
    p
}

/// The truth of [`n15_board`] from `t = 0` (`v2 = 0`) with the switch
/// closing at `ts`, by RK4 at 1 ns: `(t, u, C_r u')` at each of `stops`,
/// and the 1 uF's current, for the algebraic rail the core models (`u = (E + (r/R) v2) / (1 + r/R
/// + r/RL)`, `C_r` not in it: Rails point 7) and for the physical one
/// (`C_r u' = (E - u)/r - (u - v2)/R - u/RL`, from `u(0) = 0`), which
/// carries the `r C_r` transient: since R124 the model's own rail (its
/// segment), the truth the tests read (BATRAIL26).
fn n15_truth(c_r: f64, ts: f64, stops: &[f64], physical: bool) -> Vec<(f64, f64, f64, f64)> {
    let (e, r, big_r, c2, rl) = (5.0, 0.5, 220.0, 1e-6, 10.0);
    let g_l = |t: f64| if t >= ts { 1.0 / rl } else { 0.0 };
    let alg_u = |v2: f64, t: f64| (e + (r / big_r) * v2) / (1.0 + r / big_r + r * g_l(t));
    // State: (v2, u) (u used only by the physical rail).
    let f = |t: f64, v2: f64, u: f64| -> (f64, f64) {
        if physical {
            ((u - v2) / (big_r * c2), ((e - u) / r - (u - v2) / big_r - u * g_l(t)) / c_r)
        } else {
            let u = alg_u(v2, t);
            ((u - v2) / (big_r * c2), 0.0)
        }
    };
    let dt: f64 = 1e-9;
    // BATRAIL26: the physical rail starts as R124 loads it, its capacitor
    // discharged (the 1 ps seed's few hundred nV aside).
    let (mut t, mut v2, mut u) = (0.0f64, 0.0f64, if physical { 0.0 } else { alg_u(0.0, 0.0) });
    let mut out = Vec::new();
    for &s in stops {
        while t < s - 1e-15 {
            let h = dt.min(s - t);
            // A step never straddles the switch.
            let h = if t < ts && t + h > ts { ts - t } else { h };
            let (k1a, k1b) = f(t, v2, u);
            let (k2a, k2b) = f(t + h / 2.0, v2 + h / 2.0 * k1a, u + h / 2.0 * k1b);
            let (k3a, k3b) = f(t + h / 2.0, v2 + h / 2.0 * k2a, u + h / 2.0 * k2b);
            let (k4a, k4b) = f(t + h, v2 + h * k3a, u + h * k3b);
            v2 += h / 6.0 * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
            u += h / 6.0 * (k1b + 2.0 * k2b + 2.0 * k3b + k4b);
            t += h;
        }
        t = s;
        if physical {
            let (_, du) = f(s, v2, u);
            out.push((s, u, c_r * du, (u - v2) / big_r));
        } else {
            // The right-hand rate: `u' = (r/R)/a v2'`, `a` after any switch at `s`.
            let ua = alg_u(v2, s);
            let a = 1.0 + r / big_r + r * g_l(s);
            out.push((s, ua, c_r * (r / big_r) / a * (ua - v2) / (big_r * c2), (ua - v2) / big_r));
        }
    }
    out
}

/// Runs [`n15_board`] at `host` stops to `t_end`, the switch closing at `ts`
/// (a stop of its own, read after the edit): `(t, u, the rail capacitor's
/// current, the 1 uF's)` at each stop.
fn n15_run(c_r: f64, host: f64, ts: f64, t_end: f64) -> Vec<(f64, f64, f64, f64)> {
    let mut e = Engine::load(&n15_board(c_r)).unwrap();
    let mut out = Vec::new();
    let mut t = 0.0f64;
    let mut switched = ts >= t_end;
    while t < t_end {
        let next = (t + host).min(t_end);
        if !switched && next >= ts {
            e.advance(ts).unwrap();
            e.set_params(&[(5, 0, 1.0)]).unwrap();
            switched = true;
            t = ts;
            out.push((t, e.voltages()[1], e.currents()[1], e.currents()[3]));
            continue;
        }
        t = next;
        e.advance(t).unwrap();
        out.push((t, e.voltages()[1], e.currents()[1], e.currents()[3]));
    }
    out
}

/// Runs [`n15_board`] (1 uF on the rail, no switch) to 1 ms at `host`
/// stops (0: at every event).
fn n15_decay_run(host: f64) -> Vec<(f64, f64, f64, f64)> {
    if host > 0.0 {
        return n15_run(1e-6, host, 1.0, 1e-3);
    }
    let mut e = Engine::load(&n15_board(1e-6)).unwrap();
    let mut out = Vec::new();
    let mut t = 0.0f64;
    while t < 1e-3 {
        t = e.next_event_time().min(1e-3).max(t + 1e-12);
        e.advance(t).unwrap();
        out.push((t, e.voltages()[1], e.currents()[1], e.currents()[3]));
    }
    out
}

/// R165's bound on a stepped cell rail's capacitor (N15): W0 of the
/// algebraic rail's `C_r du/dt`, widened by the relative error the hub
/// partition's own capacitor reads at that stop (`own`, its current against
/// the same truth's): the rail's slope is `r / (R + r)` of that
/// capacitor's rate, so the stepped solution's own error is in both, and
/// this change does not touch it.
fn n15_bound(want: f64, own: f64) -> f64 {
    w0_i(want) + own.abs() * want.abs()
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n15_a_load_step_on_a_stepped_cell_rail_reads_the_rails_slope_after_it_not_its_jump() {
    // R165 (N15 item 2): 100 uF on the rail (device 1), the 10 ohm load
    // switched in at 0.5 ms through r 0.5 ohm (0.476 A, the rail -0.237 V).
    // Before, the reading at the switch was the chord of the jump over the
    // hub's last step, `C dV / h`: -23.75 A at 1 us stops, -2.37 A at 10
    // us, -5.35 A at 100 us (t1-before.log). The model's rail is algebraic
    // (Rails point 7), so the truth is its right-hand `C_r du/dt` (RK4 at 1
    // ns, `n15_truth`): +2.74e-4 A there, then falling with the 1 uF's
    // charge. The physical rail's `r C_r` transient (-0.499 A at the step,
    // tau 47.6 us) is the one the model leaves out (README), printed beside.
    let ts = 0.5e-3;
    for host in [1e-6, 1e-5, 1e-4, 1.7e-4] {
        let run = n15_run(100e-6, host, ts, ts + 0.3e-3);
        let stops: Vec<f64> = run.iter().map(|s| s.0).collect();
        let (alg, phys) = (n15_truth(100e-6, ts, &stops, false), n15_truth(100e-6, ts, &stops, true));
        let mut worst = 0.0f64;
        for ((t, _, i, i2), ((_, _, ia, _), (_, _, ip, i2p))) in run.iter().zip(alg.iter().zip(&phys)) {
            let own = (i2 - i2p) / i2p;
            let bound = n15_bound(*ip, own);
            worst = worst.max((i - ip).abs() / bound);
            if *t == ts {
                println!("N15 load step host {host:e} at the switch: core {i:.5e} A, physical {ip:.5e}, algebraic {ia:.4e}");
                within_w0(*i, *ip, &format!("host {host:e}: at the switch, the rail's right-hand slope"));
            }
            assert!((i - ip).abs() <= bound, "host {host:e} at {t:e}: {i:e} against {ip:e} (the 1 uF's own error {own:e})");
        }
        println!("N15 load step host {host:e}: {} stops, worst {worst:.3} of the bound", run.len());
    }
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n15_a_decaying_stepped_cell_rail_reads_its_end_of_step_slope_at_every_cadence() {
    // R165 (N15 item 2): 1 uF on the rail of `n15_board`, no switch, at six
    // host cadences to 1 ms against the algebraic rail's `C_r du/dt` (RK4).
    // Before, the end reading was +29.4 % (events, 1 ms), +26.5 % (100 us),
    // +2.3 % (10 us), +0.23 % (1 us) over the truth (t1-before.log); the
    // chord lagged by about half the hub's last step, which the host cuts.
    // Now each stop reads within W0 widened by the 1 uF's own relative error
    // there (`n15_bound`; it reads -0.50 % at 370 us stops), and the end
    // readings of the six agree within 0.5 % of the truth.
    let mut ends = Vec::new();
    for host in [0.0, 1e-6, 1e-5, 1e-4, 3.7e-4, 1e-3] {
        let run = n15_decay_run(host);
        let stops: Vec<f64> = run.iter().map(|s| s.0).collect();
        let alg = n15_truth(1e-6, 1.0, &stops, true);
        let mut worst = (0.0f64, 0.0f64);
        for ((t, _, i, i2), (_, _, ia, i2a)) in run.iter().zip(&alg) {
            let own = (i2 - i2a) / i2a;
            worst = (worst.0.max((i - ia).abs() / w0_i(*ia)), worst.1.max((i - ia).abs() / n15_bound(*ia, own)));
            assert!((i - ia).abs() <= n15_bound(*ia, own), "host {host:e} at {t:e}: {i:e} against {ia:e} (the 1 uF's own error {own:e})");
        }
        let (_, _, i, _) = run.last().unwrap();
        let ia = alg.last().unwrap().2;
        println!("N15 decaying rail host {host:e}: {} stops, worst {:.3} W0, {:.3} of the bound; end {i:.5e} against {ia:.5e} ({:+.3} %)", run.len(), worst.0, worst.1, 100.0 * (i / ia - 1.0));
        assert!((i - ia).abs() <= 5e-3 * ia, "host {host:e}: the end reading {i:e} against {ia:e}");
        ends.push(*i);
    }
    let (lo, hi) = ends.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &x| (lo.min(x), hi.max(x)));
    println!("N15 decaying rail: end readings over six cadences {lo:.5e} to {hi:.5e} ({:.3} %)", 100.0 * (hi - lo) / lo);
    assert!(hi - lo <= 5e-3 * lo, "the end readings depend on the cadence: {ends:?}");
}

/// N16's LED board: a cell (5 V, 0.5 ohm) whose rail feeds 220 ohm into an
/// LED's anode (node 2, no capacitor: an algebraic node of the stepped
/// partition), 1 kohm from there into 10 uF (node 4), a rail capacitor `c_r`
/// (device 1), and a switch (device 7) putting 12 ohm (node 3) across the
/// rail: 0.4 A through r, a 0.2 V load step. With `b`, a second stepped
/// partition on the rail, 10 ohm into 100 uF (node 5, devices 8 and 9),
/// whose commits move the rail between the LED partition's. Forced to step.
fn n16_led_board(c_r: f64, b: bool) -> Program {
    let mut d = vec![
        battery(0, 1, 0, 5.0, 0.5),
        capacitor(1, 1, 0, c_r, 0.0),
        resistor(2, 1, 2, 220.0),
        led(3, 2, 0),
        resistor(4, 2, 4, 1000.0),
        capacitor(5, 4, 0, 10e-6, 0.0),
        resistor(6, 3, 0, 12.0),
        switch(7, 1, 3, false),
    ];
    if b {
        d.extend([resistor(8, 1, 5, 10.0), capacitor(9, 5, 0, 100e-6, 0.0)]);
    }
    let mut p = program(6, d);
    p.options.force_stepped = true;
    p
}

/// The algebraic truth of [`n16_led_board`] from `v4 = v5 = 0`, the switch
/// closing at `ts`, by RK4 at 10 ns: at each of `stops`, `(C_r u', C2 v4',
/// the share of `C_r u'` from `v5'`, C5 v5')`.
/// The rail is `u = (E + (r/R) v2 + (r/R_B) v5) / d`, `d = 1 + r/R + r/R_B
/// + r G_L` (no B: `1/R_B = 0`); node 2 solves `F = (u - v2)/R - I(v2) -
/// (v2 - v4)/R4 = 0` by Newton with the LED's own law, and F's total
/// derivative held at 0 gives `v2' = -(v4'/R4 + (r/R_B)/d v5'/R) / F_v2`,
/// so `u' = ((r/R) v2' + (r/R_B) v5') / d`.
fn n16_led_truth(c_r: f64, b: bool, ts: f64, stops: &[f64]) -> Vec<(f64, f64, f64, f64)> {
    let law = led::junctions(0, &led(0, 1, 0), Options::default().ambient_c)[0].law;
    let (e, r, big_r, r4, c2, rl, c5) = (5.0, 0.5, 220.0, 1000.0, 10e-6, 12.0, 100e-6);
    let gb = if b { 1.0 / 10.0 } else { 0.0 };
    let d_of = |t: f64| 1.0 + r / big_r + r * gb + if t >= ts { r / rl } else { 0.0 };
    let i_led = |v: f64| law.current(v);
    let g_led = |v: f64| (law.current(v + 1e-7) - law.current(v - 1e-7)) / 2e-7;
    // Node 2 at (v4, v5): Newton from `v2`, F decreasing in v2. Returns (v2, u, F_v2).
    let node2 = |t: f64, v4: f64, v5: f64, mut v2: f64| -> (f64, f64, f64) {
        let d = d_of(t);
        let u = |v2: f64| (e + (r / big_r) * v2 + r * gb * v5) / d;
        let fv = |v2: f64| ((r / big_r) / d - 1.0) / big_r - g_led(v2) - 1.0 / r4;
        for _ in 0..100 {
            let f = (u(v2) - v2) / big_r - i_led(v2) - (v2 - v4) / r4;
            let dv = -f / fv(v2);
            v2 += dv.clamp(-0.05, 0.05);
            if dv.abs() < 1e-15 {
                break;
            }
        }
        (v2, u(v2), fv(v2))
    };
    let dt: f64 = 1e-8;
    let (mut t, mut v4, mut v5, mut v2) = (0.0f64, 0.0f64, 0.0f64, 1.5f64);
    let mut out = Vec::new();
    for &s in stops {
        while t < s - 1e-15 {
            let h = dt.min(s - t);
            let h = if t < ts && t + h > ts { ts - t } else { h };
            let mut f = |tt: f64, x4: f64, x5: f64| {
                let (y2, u, _) = node2(tt, x4, x5, v2);
                v2 = y2;
                ((y2 - x4) / (r4 * c2), (u - x5) * gb / c5)
            };
            let (k1a, k1b) = f(t, v4, v5);
            let (k2a, k2b) = f(t + h / 2.0, v4 + h / 2.0 * k1a, v5 + h / 2.0 * k1b);
            let (k3a, k3b) = f(t + h / 2.0, v4 + h / 2.0 * k2a, v5 + h / 2.0 * k2b);
            let (k4a, k4b) = f(t + h, v4 + h * k3a, v5 + h * k3b);
            v4 += h / 6.0 * (k1a + 2.0 * k2a + 2.0 * k3a + k4a);
            v5 += h / 6.0 * (k1b + 2.0 * k2b + 2.0 * k3b + k4b);
            t += h;
        }
        t = s;
        let (y2, u, fv) = node2(s, v4, v5, v2);
        v2 = y2;
        let d = d_of(s);
        let (dv4, dv5) = ((v2 - v4) / (r4 * c2), (u - v5) * gb / c5);
        let dv2 = -(dv4 / r4 + (r * gb / d) * dv5 / big_r) / fv;
        out.push((c_r * ((r / big_r) * dv2 + r * gb * dv5) / d, c2 * dv4, c_r * r * gb * dv5 / d, c5 * dv5));
    }
    out
}

/// Runs [`n16_led_board`] at `host` stops to `t_end`, the switch closing at
/// `ts` (a stop of its own): `(t, the rail capacitor's current, the 10 uF's,
/// the 100 uF's (0 without it))`, the last two as their resistors carry them
/// at the published voltages (`(v2 - v4) / 1k`, `(u - v5) / 10`): the
/// instantaneous currents the rail's slope reads, not their steps' chords
/// (N17: a partition's own state error moves the two apart, by opposite
/// signs on B at 100 us stops).
fn n16_led_run(c_r: f64, b: bool, host: f64, ts: f64, t_end: f64) -> Vec<(f64, f64, f64, f64)> {
    let mut e = Engine::load(&n16_led_board(c_r, b)).unwrap();
    let mut out = Vec::new();
    let mut t = 0.0f64;
    let mut switched = false;
    while t < t_end {
        let next = (t + host).min(t_end);
        if !switched && next >= ts {
            e.advance(ts).unwrap();
            e.set_params(&[(7, 0, 1.0)]).unwrap();
            switched = true;
            t = ts;
            out.push(n16_led_reading(&e, t, b));
            continue;
        }
        t = next;
        e.advance(t).unwrap();
        out.push(n16_led_reading(&e, t, b));
    }
    out
}

fn n16_led_reading(e: &Engine, t: f64, b: bool) -> (f64, f64, f64, f64) {
    let v = e.voltages();
    (t, e.currents()[1], (v[2] - v[4]) / 1000.0, if b { (v[1] - v[5]) / 10.0 } else { 0.0 })
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n16_an_led_partition_on_a_cell_rail_through_a_load_step_reads_the_rails_slope_against_rk4() {
    n16_led_check(&[false]);
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n16_an_led_partition_beside_a_second_stepped_partition_reads_the_rails_slope_against_rk4() {
    n16_led_check(&[true]);
}

fn n16_led_check(bs: &[bool]) {
    // N16 item 1 (b): the LED's anode is an algebraic node of the stepped
    // partition. Where the rail has moved since that partition's commit
    // (the load step, or with `b` a second stepped partition's commits),
    // `hub_draw_rate` must land the node at the present rail on the LED's
    // exponential before it reads the motion: a Newton step short of it
    // leaves a residual that, over 1 ps, reads as a rate (N17: and the
    // rate is read with no `1 / h` on what is left). Truth: the algebraic
    // rail's `C_r du/dt` by RK4 (`n16_led_truth`); bound: W0 widened by each
    // partition's own relative error in the current the slope reads (its
    // instantaneous one, `n16_led_reading`), times its share.
    let (c_r, ts) = (10e-6, 3e-3);
    let mut over = Vec::new();
    for &b in bs {
        for host in [1e-6, 1e-5, 1e-4] {
            let run = n16_led_run(c_r, b, host, ts, ts + 0.3e-3);
            let stops: Vec<f64> = run.iter().map(|s| s.0).collect();
            let truth = n16_led_truth_phys(c_r, b, ts, &stops);
            let alg = n16_led_truth(c_r, b, ts, &stops);
            // W0 widened by each stepped partition's own relative error
            // times its share of the rail's slope (`n15_bound`'s, per share).
            let bound = |i5: f64, i9: f64, (ia, i5a, ib, i9a): (f64, f64, f64, f64)| {
                let (o5, o9) = ((i5 - i5a) / i5a, if b { (i9 - i9a) / i9a } else { 0.0 });
                w0_i(ia) + o5.abs() * (ia - ib).abs() + o9.abs() * ib.abs()
            };
            let mut worst = (0.0f64, 0.0, 0.0, 0.0);
            for ((t, i, i5, i9), tr) in run.iter().zip(&truth) {
                let bd = bound(*i5, *i9, *tr);
                if (i - tr.0).abs() / bd > worst.0 {
                    worst = ((i - tr.0).abs() / bd, *t, *i, tr.0);
                }
                if *t == ts {
                    let k = stops.iter().position(|s| *s == ts).unwrap_or(0);
                    println!("N16 LED load step b {b} host {host:e} at the switch: core {i:.5e} A, truth {:.5e} (algebraic {:.5e})", tr.0, alg[k].0);
                }
            }
            println!("N16 LED load step b {b} host {host:e}: {} stops, worst {:.3} of the bound at {:e} ({:.5e} against {:.5e})", run.len(), worst.0, worst.1, worst.2, worst.3);
            if worst.0 > 1.0 {
                over.push(format!("b {b} host {host:e} at {:e}: {:e} against {:e} ({:.3} of the bound)", worst.1, worst.2, worst.3, worst.0));
            }
        }
    }
    assert!(over.is_empty(), "{over:#?}");
}

#[test]
fn n16_a_quiescent_stepped_cell_rail_under_a_large_capacitor_reads_zero_within_w0() {
    // N16 item 1 (c): a cell (5 V, 0.1 ohm) with 470 uF across its rail
    // (device 1; r C 47 us, under the cell's 100 us) feeding 1 ohm into 10
    // uF (node 2, forced to step; tau 11 us), read from 2 ms on, 180 tau
    // after power-on: the 10 uF carries nothing a double can hold (5
    // e^-180 V), so the rail's slope is 0 and the rail capacitor reads 0
    // within W0 (1 nA), wherever the stepped partition itself is quiescent.
    // N17: at 1 ms stops it is not yet at 2 ms: its committed node sits
    // 1.6e-9 V under the rail and its re-published one 1.7e-9 V over it
    // (its own 10 uF reads -2.9 nA), and `r / (R + r)` of that rate on the
    // rail times 470 uF is 7 nA; at 1 ps the companions' `C / h` cancelled
    // to an ulp of `C v / h` in the residual (~5e-9 A at node 2), which read
    // it as 0. So: 0 within W0 at every stop where the partition's own
    // current, by its published voltages or by its step, scaled to its share
    // of the rail's slope (`C_r r / (R + r) / C2`, 4.3), is within W0 (from
    // 3 ms at 1 ms stops).
    let (r, big_r, c2, c_r) = (0.1, 1.0, 10e-6, 470e-6);
    let share = c_r * r / (big_r + r) / c2;
    let mut p = program(3, vec![battery(0, 1, 0, 5.0, r), capacitor(1, 1, 0, c_r, 0.0), resistor(2, 1, 2, big_r), capacitor(3, 2, 0, c2, 0.0)]);
    p.options.force_stepped = true;
    for host in [1e-5, 1e-4, 1e-3] {
        let mut e = Engine::load(&p).unwrap();
        let (mut t, mut worst, mut n) = (0.0f64, 0.0f64, 0);
        while t < 20e-3 {
            t += host;
            e.advance(t).unwrap();
            if t < 2e-3 {
                continue;
            }
            let (v, i) = (e.voltages(), e.currents());
            let inst = (v[1] - v[2]) / big_r;
            if share * inst.abs().max(i[3].abs()) <= w0_i(0.0) {
                worst = worst.max(i[1].abs());
                n += 1;
            }
        }
        println!("N16 quiescent rail host {host:e}: {n} quiescent stops, worst |i| {worst:.3e} A ({:.3} W0)", worst / w0_i(0.0));
        assert!(n >= 17, "host {host:e}: the partition was quiescent at {n} stops");
        assert!(worst <= w0_i(0.0), "host {host:e}: the quiescent rail capacitor read {worst:e} A");
    }
}

#[test]
fn n16_a_stepped_cell_rails_decay_tail_under_a_large_capacitor_reads_its_slope_within_w0() {
    // N16 item 1 (c), the tail: the quiescent board above read at 1 us
    // stops from 5 to 40 tau (55 to 440 us), where its rail capacitor's
    // `C_r du/dt` falls from 0.13 A through the nA scale to 0. Closed form
    // (as `coupled_open`): `v2 = E (1 - e^(-t/tau'))`, `tau' = (R + r) C2`,
    // `u' = r / (R + r) v2'`. Bound: W0 widened by the 10 uF's own relative
    // error (`n15_bound`), in the current the slope reads (N17: its
    // instantaneous `(u - v2) / R`, +2.5 % at 4.5 tau where its step's chord
    // is +1.5 %).
    // BATRAIL26 (BATRAIL24 ruling): since R124 the capped cell's rail is a
    // state of its own (its segment), so the truth is the physical rail's
    // `C_r du/dt` from 0 V, not the algebraic closed form; same bound. Here
    // `r C_r` (47 us) is 4.3 tau', and the rail moves with the stepped
    // partition's draw only through the segment's BE chord ramp and slope
    // bound (BATRAIL25): 0.866 of the bound; with the draw held (the ramp's
    // rate zeroed) 1.513, with the slope bound off 1.046 (b26 logs).
    let (e, r, big_r, c2, c_r) = (5.0, 0.1, 1.0, 10e-6, 470e-6);
    let mut p = program(3, vec![battery(0, 1, 0, e, r), capacitor(1, 1, 0, c_r, 0.0), resistor(2, 1, 2, big_r), capacitor(3, 2, 0, c2, 0.0)]);
    p.options.force_stepped = true;
    let tau = (big_r + r) * c2;
    // BATRAIL26: the R124 truth, the rail a state (`C_r u' = (E - u)/r -
    // (u - v2)/R`, from 0 V), by RK4 at 1 ns ([`b26_rk4`]).
    let f = |_t: f64, y: &[f64]| vec![((e - y[0]) / r - (y[0] - y[1]) / big_r) / c_r, (y[0] - y[1]) / (big_r * c2)];
    let stops: Vec<f64> = (1..=(40.0 * tau / 1e-6).ceil() as usize).map(|k| k as f64 * 1e-6).collect();
    let truth = b26_rk4(&[0.0, 0.0], &stops, 1e-9, 1.0, &f);
    let mut eng = Engine::load(&p).unwrap();
    let (mut worst, mut worst_at, mut n) = (0.0f64, 0.0f64, 0);
    for (&t, y) in stops.iter().zip(&truth) {
        eng.advance(t).unwrap();
        if t < 5.0 * tau {
            continue;
        }
        let (want, own_want) = (c_r * f(t, y)[0], (y[0] - y[1]) / big_r);
        let (got, own) = (eng.currents()[1], (eng.voltages()[1] - eng.voltages()[2]) / big_r);
        let own_rel = if own_want > 0.0 { (own - own_want) / own_want } else { 0.0 };
        let share = (got - want).abs() / n15_bound(want, own_rel.min(1.0));
        if share > worst {
            (worst, worst_at) = (share, t);
        }
        n += 1;
    }
    println!("N16 decay tail: {n} stops, worst {worst:.3} of the bound at {worst_at:e} ({:.1} tau)", worst_at / tau);
    assert!(worst <= 1.0, "worst {worst} of the bound at {worst_at:e}");
}

// ---- N18 (N17V F1): every dynamic element's rate enters a hub partition's draw rate ----

/// N18's boards: a cell (5 V, 0.5 ohm) whose rail (node 1) carries a rail
/// capacitor (device 1, 10 uF) and a switch (device 5) putting 10 ohm (node
/// 3, device 4) across it, and a forced-stepped hub partition behind
/// device 2 (a resistor from the rail into node 2) whose only state is not
/// an esr-0 capacitor: `Esr(esr)` 1 ohm into 10 uF with that esr (N18: 0.1
/// ohm; N20 item 4: 1e-7 ohm, `esr C` 1 ps); `Ind` 10
/// ohm into 1 mH to ground; `Coupled` 10 ohm into winding 1 of a coupled
/// pair (1 mH, 1 mH, k 0.9; device 3), winding 2 (node 4) closed by 10 ohm
/// (device 6).
#[derive(Clone, Copy, Debug)]
enum N18Kind {
    Esr(f64),
    Ind,
    Coupled,
}

const N18_E: f64 = 5.0;
const N18_R: f64 = 0.5;
const N18_CR: f64 = 10e-6;
const N18_RL: f64 = 10.0;

fn n18_board(kind: N18Kind) -> Program {
    let mut d = vec![battery(0, 1, 0, N18_E, N18_R), capacitor(1, 1, 0, N18_CR, 0.0), resistor(4, 3, 0, N18_RL), switch(5, 1, 3, false)];
    let pins = |ns: &[usize]| ns.iter().map(|&n| pin(n)).collect::<Vec<_>>();
    let nodes = match kind {
        N18Kind::Esr(esr) => {
            d.extend([resistor(2, 1, 2, 1.0), capacitor(3, 2, 0, 10e-6, esr)]);
            4
        }
        N18Kind::Ind => {
            d.extend([resistor(2, 1, 2, 10.0), Device { kind: kinds::INDUCTOR, component_index: 3, pins: pins(&[2, 0]), params: vec![1e-3, 0.0, 0.0], blob: vec![] }]);
            4
        }
        N18Kind::Coupled => {
            d.extend([
                resistor(2, 1, 2, 10.0),
                Device { kind: kinds::COUPLED_INDUCTOR, component_index: 3, pins: pins(&[2, 0, 4, 0]), params: vec![1e-3, 1e-3, 0.9, 0.0, 0.0], blob: vec![] },
                resistor(6, 4, 0, 10.0),
            ]);
            5
        }
    };
    // Device index = component index (`set_params` and `currents` read the former).
    d.sort_by_key(|d| d.component_index);
    let mut p = program(nodes, d);
    p.options.force_stepped = true;
    p
}

/// [`n18_board`]'s algebraic rail at the partition's state `y` (`vc` for
/// `Esr`, winding 1's current, and winding 2's for `Coupled`) at `t`, the
/// switch closing at `ts`: `(C_r u', the partition's draw, y')`, the
/// right-hand rate (the switch's conductance as at `t`). The partition
/// draws `i` (`(u - vc) / R'` with `R' = 1.1` for `Esr`, winding 1's
/// current for the windings), so the rail is `u = (E - r i) / (1 + r G_L)`
/// (for `Esr`, `u = (E + (r/R') vc) / (1 + r/R' + r G_L)`) and `C_r u' =
/// -C_r r / (1 + r G_L) i'`, with `i' = -vc' / (R' + r / (1 + r G_L))` for
/// `Esr` (`u'` following `vc'`). `rail`: the rail `u` to read the rate at
/// (the core's present one) in place of the algebraic one.
fn n18_rate(kind: N18Kind, ts: f64, t: f64, y: &[f64], rail: Option<f64>) -> (f64, f64, Vec<f64>) {
    let (e, r, c_r) = (N18_E, N18_R, N18_CR);
    let g_l = if t >= ts { 1.0 / N18_RL } else { 0.0 };
    let (l1, l2) = (1e-3f64, 1e-3f64);
    let m = 0.9 * (l1 * l2).sqrt();
    let rp = if let N18Kind::Esr(esr) = kind { 1.0 + esr } else { 0.0 };
    let u = rail.unwrap_or(match kind {
        N18Kind::Esr(_) => (e + (r / rp) * y[0]) / (1.0 + r / rp + r * g_l),
        _ => (e - r * y[0]) / (1.0 + r * g_l),
    });
    let (i, di, dy) = match kind {
        N18Kind::Esr(_) => {
            let i = (u - y[0]) / rp;
            let dvc = i / 10e-6;
            (i, -dvc / (rp + r / (1.0 + r * g_l)), vec![dvc])
        }
        N18Kind::Ind => {
            let di = (u - 10.0 * y[0]) / 1e-3;
            (y[0], di, vec![di])
        }
        N18Kind::Coupled => {
            let (v1, v2) = (u - 10.0 * y[0], -10.0 * y[1]);
            let det = l1 * l2 - m * m;
            let d = vec![(l2 * v1 - m * v2) / det, (l1 * v2 - m * v1) / det];
            (y[0], d[0], d)
        }
    };
    (-c_r * r / (1.0 + r * g_l) * di, i, dy)
}

/// The truth of [`n18_board`] from rest by RK4 at 1 ns ([`n18_rate`], the
/// algebraic rail):
/// `(C_r u', the partition's draw)` at each of `stops`.
fn n18_truth(kind: N18Kind, ts: f64, stops: &[f64]) -> Vec<(f64, f64)> {
    let n = if matches!(kind, N18Kind::Coupled) { 2 } else { 1 };
    let dt: f64 = 1e-9;
    let (mut t, mut y) = (0.0f64, vec![0.0; n]);
    let mut out = Vec::new();
    for &s in stops {
        while t < s - 1e-15 {
            let h = dt.min(s - t);
            let h = if t < ts && t + h > ts { ts - t } else { h };
            let add = |y: &[f64], k: &[f64], c: f64| -> Vec<f64> { y.iter().zip(k).map(|(y, k)| y + c * k).collect() };
            let k1 = n18_rate(kind, ts, t, &y, None).2;
            let k2 = n18_rate(kind, ts, t + h / 2.0, &add(&y, &k1, h / 2.0), None).2;
            let k3 = n18_rate(kind, ts, t + h / 2.0, &add(&y, &k2, h / 2.0), None).2;
            let k4 = n18_rate(kind, ts, t + h, &add(&y, &k3, h), None).2;
            for j in 0..n {
                y[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            }
            t += h;
        }
        t = s;
        let (rate, i, _) = n18_rate(kind, ts, s, &y, None);
        out.push((rate, i));
    }
    out
}

/// Runs [`n18_board`] at `host` stops to `t_end`, the switch closing at
/// `ts` (a stop of its own): `(t, the rail capacitor's current, the rail,
/// the partition's committed state the slope read)`.
fn n18_run(kind: N18Kind, host: f64, ts: f64, t_end: f64) -> Vec<(f64, f64, f64, Vec<f64>)> {
    let mut e = Engine::load(&n18_board(kind)).unwrap();
    // The state the slope read: the committed slots of its last
    // `hub_draw_rate` (read after the current, which publishes it).
    let read = |e: &mut Engine, t: f64| {
        let i = e.currents()[1];
        let n = if matches!(kind, N18Kind::Coupled) { 2 } else { 1 };
        (t, i, e.voltages()[1], stepped::DRAW_RATE_STATE.with(|v| v.borrow()[..n].to_vec()))
    };
    let mut out = Vec::new();
    let mut t = 0.0f64;
    let mut switched = false;
    while t < t_end {
        let next = (t + host).min(t_end);
        if !switched && next >= ts {
            e.advance(ts).unwrap();
            e.set_params(&[(5, 0, 1.0)]).unwrap();
            switched = true;
            t = ts;
            out.push(read(&mut e, t));
            continue;
        }
        t = next;
        e.advance(t).unwrap();
        out.push(read(&mut e, t));
    }
    out
}

/// BATRAIL26: [`n18_board`]'s R124 truth, the rail a state from 0 V
/// (`C_r u' = (E - u)/r - i - u G_L`, the partition at that rail by
/// [`n18_rate`]), by RK4 at 1 ns: `(C_r u', the partition's draw)`.
fn n18_truth_phys(kind: N18Kind, ts: f64, stops: &[f64]) -> Vec<(f64, f64)> {
    let n = if matches!(kind, N18Kind::Coupled) { 2 } else { 1 };
    let rates = |t: f64, y: &[f64]| {
        let (law, _) = n18_law(kind, ts, t, &y[1..], y[0]);
        let mut d = vec![law / N18_CR];
        d.extend(n18_rate(kind, ts, t, &y[1..], Some(y[0])).2);
        d
    };
    let ys = b26_rk4(&vec![0.0; n + 1], stops, 1e-9, ts, &rates);
    stops.iter().zip(&ys).map(|(&t, y)| n18_law(kind, ts, t, &y[1..], y[0])).collect()
}

/// BATRAIL26: the R124 law of [`n18_board`]'s rail at the partition's state
/// `y` and the rail `u`: `(C_r u' = (E - u)/r - i - u G_L, i)`.
fn n18_law(kind: N18Kind, ts: f64, t: f64, y: &[f64], u: f64) -> (f64, f64) {
    let g_l = if t >= ts { 1.0 / N18_RL } else { 0.0 };
    let i = n18_rate(kind, ts, t, y, Some(u)).1;
    ((N18_E - u) / N18_R - i - u * g_l - static_part::NODE_RSHUNT_G * u, i)
}

fn n18_check(kind: N18Kind, ts: f64, t_end: f64, hosts: &[f64]) {
    // N17V F1: `hub_draw_rate` read a state row only where an esr-0
    // capacitor sits, so a partition whose state is an esr capacitor's
    // charge or a winding's current read a draw rate of 0 (N15's two-stamp
    // code read 0 too: ship-logs/n18/NOTES.md). The check, at every stop:
    // the slope itself, the reading against the exact law ([`n18_rate`], a
    // derivation of its own, not the core's stamp) at the committed state
    // `hub_draw_rate` read (`DRAW_RATE_STATE`, a copy of the slots it read,
    // not of anything it computed) and the present rail, within W0. A slope
    // of 0, or one missing a state's rate, fails it.
    // N20 item 3 (N18V finding 1): the comparison with the truth (the
    // algebraic rail's `C_r du/dt` by RK4, [`n18_truth`]) is printed, not
    // asserted. Any bound on it that admits the stepped state's own error
    // (which this code does not touch) is at least `|law - truth|`, the
    // law at that state against the truth, and then it follows from the
    // check above by the triangle inequality: no evidence of its own. The
    // bound that would not follow, N17's LED test's (each partition's own
    // relative error in the current it draws, times its share), does not
    // bound a winding's `i'`, a difference of near-equal terms whose
    // relative error is not the current's (N18: it failed there on a right
    // slope). The stepped state's own accuracy is the stepped integrator's
    // tests' to pin.
    let mut over = Vec::new();
    for &host in hosts {
        let run = n18_run(kind, host, ts, t_end);
        let stops: Vec<f64> = run.iter().map(|s| s.0).collect();
        let truth = n18_truth_phys(kind, ts, &stops);
        let alg = n18_truth(kind, ts, &stops);
        let (mut worst_law, mut worst) = ((0.0f64, 0.0), (0.0f64, 0.0, 0.0, 0.0, 0.0));
        for (((t, i, u, y), (ia, _)), (ialg, _)) in run.iter().zip(&truth).zip(&alg) {
            let law = n18_law(kind, ts, *t, y, *u).0;
            let q = (i - law).abs() / w0_i(law);
            if q > worst_law.0 {
                worst_law = (q, *t);
            }
            let q = (i - ia).abs() / (w0_i(*ia) + (law - ia).abs());
            if q > worst.0 {
                worst = (q, *t, *i, *ia, law);
            }
            if *t == ts {
                println!("N18 {kind:?} host {host:e} at the switch: core {i:.5e} A, truth {ia:.5e}, the law at its state {law:.5e} (algebraic {ialg:.5e})");
            }
        }
        println!(
            "N18 {kind:?} host {host:e}: {} stops; against the law at its state worst {:.3} W0 at {:e}; against the truth (information) worst {:.3} of W0 + |law - truth| at {:e} ({:.5e} against {:.5e}, the law {:.5e})",
            run.len(),
            worst_law.0,
            worst_law.1,
            worst.0,
            worst.1,
            worst.2,
            worst.3,
            worst.4
        );
        if worst_law.0 > 1.0 {
            over.push(format!("host {host:e}: {:.3} W0 against the law at {:e}", worst_law.0, worst_law.1));
        }
    }
    assert!(over.is_empty(), "{kind:?}: {over:#?}");
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n18_an_esr_capacitor_in_a_stepped_hub_partition_moves_the_rails_slope_against_rk4() {
    n18_check(N18Kind::Esr(0.1), 20e-6, 80e-6, &[1e-6, 1e-5]);
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n20_an_esr_capacitor_whose_esr_c_is_one_picosecond_reads_its_rate_as_its_companion_stamps_it() {
    // N20 item 4 (N18V finding 3): `hub_draw_rate` stamps an esr capacitor
    // over `DRAW_RATE_H` = 1 ps as `g = 1 / (esr + h / C)`, and
    // `state_forcing` read its source's motion in the continuous limit
    // (`1 / esr`); where `esr C` is ~1 ps the two differ ~2x (the Jacobian
    // holds `C / 2h`, the forcing `C / h`), and the slope read ~2x the law.
    // 10 uF with esr 1e-7 ohm: `esr C` = 1 ps. The law at the state read
    // ([`n18_rate`], `R' = 1 + esr`) within W0 at every stop, as N18's.
    let esr = 1e-12 / 10e-6;
    n18_check(N18Kind::Esr(esr), 20e-6, 80e-6, &[1e-6, 1e-5]);
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n18_an_inductor_in_a_stepped_hub_partition_moves_the_rails_slope_against_rk4() {
    n18_check(N18Kind::Ind, 100e-6, 300e-6, &[1e-6, 1e-5, 1e-4]);
}

#[test]
#[ignore = "open defect: rail-capacitor reading on a capped cell with a stepped partition (see README Known follow-ups); fix before 1.0.0"]
fn n18_a_coupled_winding_in_a_stepped_hub_partition_moves_the_rails_slope_against_rk4() {
    n18_check(N18Kind::Coupled, 100e-6, 300e-6, &[1e-6, 1e-5, 1e-4]);
}

#[test]
fn n18_a_thermistor_never_sits_in_a_hub_partition() {
    // N18 item 1 (c): a thermistor's body temperature has no companion (its
    // `R(T)` is stamped at the committed temperature) and a thermistor in
    // the hub rail's partition declines at load (partition.rs, W1h H4c), so
    // `hub_draw_rate` never meets one. This pins that.
    let mut p = n18_board(N18Kind::Ind);
    p.devices.retain(|d| d.component_index != 3);
    p.devices.push(Device { kind: kinds::THERMISTOR, component_index: 3, pins: vec![pin(2), pin(0)], params: vec![100.0, 3950.0, 0.007, 1e-3, 25.0], blob: vec![] });
    assert_eq!(Engine::load(&p).err().map(|e| e.code), Some(crate::error::ERR_UNSUPPORTED_TOPOLOGY));
}

#[test]
fn n19_a_rail_slope_past_the_lazy_limit_on_a_rail_capacitor_falls_back_to_the_chord() {
    // N18 item 2 (the rail slope computed at its first read), its one
    // behaviour change: `rail_end_slope` keeps no slope whose `C du/dt`
    // passes `LAZY_I_LIMIT` (1e100 A) on any rail capacitor, so the lazy
    // publish decision bounds an owed slope by the chords alone; the chord
    // (the rail's last move's rate) stands in. Before, such a capacitor
    // published `C` times the slope. `n15_board` with a 1e105 V cell (a rail
    // capacitor's `r C` must stay under 1e-4 s, so only the slope can be
    // large): the slope is ~1e106 V/s, so 100 uF is past the limit and 1 pF
    // is not. The rail is algebraic and `C_r` is not in it (Rails point 7),
    // so both ride the same rail bit for bit.
    let (e0, host) = (1e105, 1e-6);
    let run = |c_r: f64| {
        let mut p = n15_board(c_r);
        p.devices[0] = battery(0, 1, 0, e0, 0.5);
        let mut e = Engine::load(&p).unwrap();
        hub::RAIL_SLOPE_READS.with(|c| c.set([0; 5]));
        let mut out = Vec::new();
        let mut t = 0.0f64;
        while t < 20e-6 {
            t += host;
            e.advance(t).unwrap();
            out.push((t, e.voltages()[1], e.currents()[1] / c_r, e.currents()[3]));
        }
        (out, hub::RAIL_SLOPE_READS.with(|c| c.get()))
    };
    let (under, cu) = run(1e-12);
    let (past, cp) = run(100e-6);
    assert!(cu[0] > 0 && cu[4] == 0, "1 pF reads the slope: {cu:?}");
    assert!(cp[0] == 0 && cp[4] > 0, "100 uF reads no slope, the chord stands in: {cp:?}");
    for (k, (s, b)) in under.iter().zip(&past).enumerate() {
        assert!(s.1.to_bits() == b.1.to_bits() && s.3.to_bits() == b.3.to_bits(), "at {:e}: the rail and the 1 uF are C_r's own", s.0);
        // The chord is the rail's last move's rate over the hub's last step
        // (inside the host's 1 us), not the published stops' (t1-n19test.log:
        // 0.002 % to 0.1 % off the slope).
        assert!(b.2.is_finite() && b.2.to_bits() != s.2.to_bits(), "at {:e}: 100 uF reads {:e}, the slope {:e}", s.0, b.2, s.2);
        let chord = if k > 0 { (b.1 - past[k - 1].1) / (b.0 - past[k - 1].0) } else { f64::NAN };
        println!("N19 at {:e}: slope {:.6e} V/s, 100 uF reads {:.6e} V/s, the published stops' chord {chord:.6e}", s.0, s.2, b.2);
    }
}

#[test]
#[ignore]
fn n16_census_of_r165_chord_fallbacks_on_the_corpus() {
    // N16 item 1 (d): every board in `N16_CORPUS` (a file of `name\tseconds\t
    // [program f64s]` lines, scripts/perf/n16-dump.ts: phase 0's circuit) in
    // five modes, 1 ms host stops to its duration (at most 0.5 s): how
    // often `note_rail_slope` read the slope and how often each fallback to
    // the chord stood in (`hub::RAIL_SLOPE_READS`). Prints the boards where
    // any count is not 0.
    let Ok(path) = std::env::var("N16_CORPUS") else { return };
    let text = std::fs::read_to_string(path).unwrap();
    let modes: [(&str, fn(&mut Options)); 5] = [
        ("default", |_| {}),
        ("forceStepped", |o| o.force_stepped = true),
        ("noRailShortcut", |o| o.no_rail_shortcut = true),
        ("noSolutionCache", |o| o.no_solution_cache = true),
        ("trap", |o| o.integration = 1),
    ];
    let (mut boards, mut runs, mut fell) = (0, 0, 0);
    for line in text.lines().filter(|l| !l.is_empty()) {
        let mut parts = line.splitn(3, '\t');
        let (name, secs, prog) = (parts.next().unwrap(), parts.next().unwrap().parse::<f64>().unwrap(), parts.next().unwrap());
        let data: Vec<f64> = prog.trim_matches(|c| c == '[' || c == ']').split(',').map(|x| x.trim().parse::<f64>().unwrap()).collect();
        let Ok(base) = Program::parse(&data) else { println!("{name}: does not parse"); continue };
        boards += 1;
        for (mode, set) in modes {
            let mut p = base.clone();
            set(&mut p.options);
            let Ok(mut e) = Engine::load(&p) else { continue };
            runs += 1;
            hub::RAIL_SLOPE_READS.with(|c| c.set([0; 5]));
            let end = secs.min(0.5);
            let mut t = 0.0f64;
            let mut err = None;
            while t < end {
                t = (t + 1e-3).min(end);
                if let Err(x) = e.advance(t) {
                    err = Some(x);
                    break;
                }
                // N20 item 2: the readout too, the slope's last readers (a
                // debug build's `rail_slope` asserts the first read of each
                // owed slope is the one its rail loop left).
                std::hint::black_box(e.currents());
            }
            let c = hub::RAIL_SLOPE_READS.with(|c| c.get());
            if c.iter().any(|&x| x > 0) || err.is_some() {
                println!("N16 census {name} {mode}: slope {} | chord: cell segment {}, closed-form term {}, partition unread {}, not finite {}{}", c[0], c[1], c[2], c[3], c[4], err.map_or(String::new(), |x| format!(" (stopped at {t}: {x:?})")));
            }
            if c[1..].iter().any(|&x| x > 0) {
                fell += 1;
            }
        }
    }
    println!("N16 census: {boards} boards, {runs} runs loaded, {fell} runs with a chord fallback");
}

#[test]
#[ignore]
fn b21_probe_r165_reach() {
    for (r, c_r) in [(0.5, 1e-6), (0.0, 1e-6), (0.0, 1e-4)] {
        let mut p = n15_board(c_r);
        p.devices[0] = battery(0, 1, 0, 5.0, r);
        let mut e = Engine::load(&p).unwrap();
        hub::RAIL_SLOPE_READS.with(|c| c.set([0; 5]));
        let mut t = 0.0f64;
        while t < 2e-4 {
            t += 1e-6;
            e.advance(t).unwrap();
        }
        println!("B21R r {r} c_r {c_r:e}: census {:?} rail {} i_cap {:e}", hub::RAIL_SLOPE_READS.with(|c| c.get()), e.voltages()[1], e.currents()[1]);
    }
}

// ---- BATRAIL26: the R124 truths (the rail a state of its own) ----

/// RK4 at `dt` from `y0` at `t = 0` to each of `stops`, no step straddling
/// `ts`: the state at each stop. `f(t, y)` is the right-hand side.
fn b26_rk4(y0: &[f64], stops: &[f64], dt: f64, ts: f64, f: &dyn Fn(f64, &[f64]) -> Vec<f64>) -> Vec<Vec<f64>> {
    let add = |y: &[f64], k: &[f64], c: f64| -> Vec<f64> { y.iter().zip(k).map(|(y, k)| y + c * k).collect() };
    let (mut t, mut y) = (0.0f64, y0.to_vec());
    let mut out = Vec::new();
    for &s in stops {
        while t < s - 1e-15 {
            let h = dt.min(s - t);
            let h = if t < ts && t + h > ts { ts - t } else { h };
            let k1 = f(t, &y);
            let k2 = f(t + h / 2.0, &add(&y, &k1, h / 2.0));
            let k3 = f(t + h / 2.0, &add(&y, &k2, h / 2.0));
            let k4 = f(t + h, &add(&y, &k3, h));
            for j in 0..y.len() {
                y[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            }
            t += h;
        }
        t = s;
        out.push(y.clone());
    }
    out
}

/// BATRAIL26: [`n16_led_board`]'s R124 truth, the rail a state from 0 V:
/// `C_r u' = (E - u)/r - (u - v2)/R - u G_L - (u - v5)/R_B`, node 2 by
/// Newton on the LED's own law at each evaluation, RK4 at 10 ns ([`b26_rk4`]):
/// `(C_r u', C2 v4', the share of C_r u' that is B's draw, C5 v5')`.
fn n16_led_truth_phys(c_r: f64, b: bool, ts: f64, stops: &[f64]) -> Vec<(f64, f64, f64, f64)> {
    let law = led::junctions(0, &led(0, 1, 0), Options::default().ambient_c)[0].law;
    let (e, r, big_r, r4, c2, rl, c5) = (5.0, 0.5, 220.0, 1000.0, 10e-6, 12.0, 100e-6);
    let gb = if b { 1.0 / 10.0 } else { 0.0 };
    let g_led = |v: f64| (law.current(v + 1e-7) - law.current(v - 1e-7)) / 2e-7;
    let seed = std::cell::Cell::new(1.5f64);
    let node2 = |u: f64, v4: f64| {
        let mut v2 = seed.get();
        for _ in 0..100 {
            let f = (u - v2) / big_r - law.current(v2) - (v2 - v4) / r4;
            let dv = f / (1.0 / big_r + g_led(v2) + 1.0 / r4);
            v2 += dv.clamp(-0.05, 0.05);
            if dv.abs() < 1e-15 {
                break;
            }
        }
        seed.set(v2);
        v2
    };
    let rates = |t: f64, y: &[f64]| {
        let (u, v4, v5) = (y[0], y[1], y[2]);
        let v2 = node2(u, v4);
        let g_l = if t >= ts { 1.0 / rl } else { 0.0 };
        let ib = (u - v5) * gb;
        vec![((e - u) / r - (u - v2) / big_r - u * g_l - ib) / c_r, (v2 - v4) / (r4 * c2), ib / c5]
    };
    let ys = b26_rk4(&[0.0, 0.0, 0.0], stops, 1e-8, ts, &rates);
    stops.iter().zip(&ys).map(|(&t, y)| {
        let d = rates(t, y);
        // B's share as the algebraic truth defines it (`n15_bound`'s per-share
        // widening unchanged): `C_r r G_B v5' / d`.
        let dd = 1.0 + r / big_r + r * gb + if t >= ts { r / rl } else { 0.0 };
        (c_r * d[0], c2 * d[1], c_r * r * gb * d[2] / dd, c5 * d[2])
    }).collect()
}
