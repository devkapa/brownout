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
/// low (THR on the supply), its stage `out_fraction` of its conductance to pin 8 and
/// the rest to pin 1. It stays on from there: the rail only rises.
fn truth(i: f64, cs: f64, rg: f64, c_ctl: f64, ts: &[f64]) -> Vec<[f64; 3]> {
    let r_out = crate::digital::ne555::output_r_ohm(false);
    // `[dV/dt, dCTL/dt, pin 1]` at the rail `v` and CTL `c`.
    let rates = |v: f64, c: f64, on: bool| {
        let mut g = 0.0;
        for _ in 0..60 {
            let (up, down) = if on {
                let f = crate::digital::ne555::out_fraction(false, v - g);
                (f / r_out, (1.0 - f) / r_out)
            } else {
                (0.0, 0.0)
            };
            let out = (up * v + down * g) / (up + down + 1e-4);
            let next = (rg * (down * (out - g) + (c - g) / 1e4) + g * 9.0) / 10.0;
            if on { g = next } else { g = c * rg / (rg + 1e4) }
        }
        let up = if on { crate::digital::ne555::out_fraction(false, v - g) / r_out } else { 0.0 };
        let down = if on { 1.0 / r_out - up } else { 0.0 };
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

/// A 555 on a bench supply limited under what it draws once powered: 10k on
/// OUT, THR on ground, RESET let go at 1 us, the rail on 1, OUT on 3, CTL on
/// 5, TRIG on 6 through `rq` and `cq` (or straight, without) from a sine of
/// `(offset, amplitude, frequency)`. CTL has `c_ctl` to ground, or is 1387 ohm
/// from a source that steps from 6 V to 7.26 V at 4.15 us.
fn starved(v: f64, i: f64, cs: f64, c_ctl: Option<f64>, sine: (f64, f64, f64), rc: Option<(f64, f64)>) -> Program {
    let pulse = |ci: usize, node: usize, v1: f64, v2: f64, td: f64, tr: f64, slot: f64| dev(kinds::PULSE_GEN, ci, &[node, 0], vec![v1, v2, td, tr, tr, 1.0, 2.0], vec![slot]);
    let mut p = vec![0.0; ic_param::COUNT];
    p[ic_param::VCC_MIN] = 4.5;
    p[ic_param::VCC_MAX] = 16.0;
    p[ic_param::NOMINAL] = 5.0;
    use kinds::signal_gen_param as sg;
    let mut g = vec![0.0; sg::COUNT];
    g[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    (g[sg::OFFSET], g[sg::AMPLITUDE], g[sg::FREQUENCY], g[sg::ENABLED]) = (sine.0, sine.1, sine.2, 1.0);
    let mut devices = vec![
        dev(kinds::BENCH_PSU, 0, &[1, 0], vec![v, i], vec![]),
        dev(kinds::CAPACITOR, 1, &[1, 0], vec![cs, 0.0, 0.0], vec![]),
        dev(kinds::NE555, 2, &[1, 0, 6, 3, 4, 5, 0, 7], p, vec![0.0, 0.0, 0.0, 0.0, kinds::PIN_CONTROL_WIRED as f64, 0.0, 0.0]),
        dev(kinds::RESISTOR, 3, &[1, 5], vec![5e3], vec![]),
        dev(kinds::RESISTOR, 4, &[5, 0], vec![1e4], vec![]),
        pulse(5, 4, 0.0, 4.0, 1e-6, 1e-9, 8.0),
        dev(kinds::RESISTOR, 6, &[3, 0], vec![1e4], vec![]),
        dev(kinds::SIGNAL_GEN, 7, &[if rc.is_some() { 2 } else { 6 }, 0], g, vec![0.0]),
    ];
    match c_ctl {
        Some(c) => devices.push(dev(kinds::CAPACITOR, 8, &[5, 0], vec![c, 0.0, 0.0], vec![])),
        None => devices.extend([pulse(8, 8, 6.0003, 7.255104762129485, 4.151306393183767e-6, 7.5e-9, 9.0), dev(kinds::RESISTOR, 9, &[8, 5], vec![1386.97], vec![])]),
    }
    if let Some((r, c)) = rc {
        devices.extend([dev(kinds::RESISTOR, 10, &[2, 6], vec![r], vec![]), dev(kinds::CAPACITOR, 11, &[6, 0], vec![c, 0.0, 0.0], vec![])]);
    }
    // A second 555 on 5 V of its own, OUT on its RESET.
    let first = devices.len();
    let mut q = devices[2].params.clone();
    q.truncate(ic_param::COUNT);
    devices.extend([
        dev(kinds::NE555, first, &[9, 0, 0, 10, 3, 11, 0, 12], q, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        dev(kinds::RESISTOR, first + 1, &[9, 11], vec![5e3], vec![]),
        dev(kinds::RESISTOR, first + 2, &[11, 0], vec![1e4], vec![]),
        dev(kinds::VOLTAGE_SOURCE, first + 3, &[9, 0], vec![5.0], vec![]),
    ]);
    Program { carry: Vec::new(), node_count: 13, options: Options::default(), digital_slot_count: 12, channel_slot_count: 0, devices }
}

/// A supply limited to 0.95 or 1.4 mA charges its capacitor to the 555's 4.05
/// V, and the chip then draws more than the limit: it slides along that edge.
/// Its set comes at one instant and its supply stays within W0 of the edge
/// however the host cuts the run. The rail used to run back and forth across
/// the edge in ever longer cycles, for 0.8 us or the whole run by the host's
/// frames, and a slide with CTL's capacitor charging beside it was given up
/// after 0.25 us, the chip then off and its supply at 5 V.
#[test]
fn a_555_on_a_supply_limited_under_its_draw_slides_at_its_power_edge() {
    let boards = [
        ("CTL from a source", starved(9.0, 0.00095, 1.8e-9, None, (4.5, 3.2923466873355207, 101636.6601000677), None)),
        ("CTL on a capacitor", starved(5.0, 0.00139, 1.004e-9, Some(8.095884637130973e-10), (2.5, 2.228164215385914, 442325.6779666084), Some((1e3, 2.445162757903562e-10)))),
    ];
    for (what, p) in &boards {
        let mut first: Option<(f64, f64)> = None;
        for frames in [1usize, 10, 300] {
            let what = format!("{what}, {frames} frames");
            let mut e = Engine::load(p).unwrap();
            e.trace_enable(true);
            for k in 1..=frames {
                let t = 6e-5 * k as f64 / frames as f64;
                e.advance(t).unwrap();
                if t > 8e-6 {
                    let v = e.voltages()[1];
                    assert!((v - 4.05).abs() <= 1e-4 + 1e-3 * 4.05 + 1e-9, "{what}: {v} V at {t:e}");
                }
            }
            let sets: Vec<f64> = e.trace().chunks(3).filter(|c| c[1] == 0.0 && c[0] > 1e-6).map(|c| c[0]).collect();
            assert_eq!(sets.len(), 1, "{what}: it sets once and stays, not {sets:?}");
            let now = (sets[0], e.voltages()[3]);
            let &mut (t, out) = first.get_or_insert(now);
            assert!((now.0 - t).abs() < 1e-9 && (now.1 - out).abs() < 2e-2, "{what}: {now:?}, not {:?}", (t, out));
        }
    }
}

/// A 555 on a supply of `v` limited to `i` under what it draws, with `cs`
/// across it and `rg` from pin 1 to ground: RESET on VCC, THR on ground, TRIG
/// through 1k and `cq` from a triangle of 0.6 V to 3.8 V at `f`, `load` on
/// OUT and `c_ctl` on CTL. The nodes are [`starved`]'s, pin 1 on 4.
struct Lead {
    v: f64,
    i: f64,
    cs: f64,
    rg: f64,
    f: f64,
    cq: f64,
    load: f64,
    c_ctl: Option<f64>,
}

impl Lead {
    fn program(&self) -> Program {
        use kinds::signal_gen_param as sg;
        let mut p = vec![0.0; ic_param::COUNT];
        p[ic_param::VCC_MIN] = 4.5;
        p[ic_param::VCC_MAX] = 16.0;
        p[ic_param::NOMINAL] = 5.0;
        let mut g = vec![0.0; sg::COUNT];
        g[sg::WAVEFORM] = sg::SHAPE_TRIANGLE as f64;
        (g[sg::OFFSET], g[sg::AMPLITUDE], g[sg::FREQUENCY], g[sg::ENABLED]) = (2.2, 1.6, self.f, 1.0);
        let wired = if self.c_ctl.is_some() { kinds::PIN_CONTROL_WIRED as f64 } else { 0.0 };
        let mut devices = vec![
            dev(kinds::BENCH_PSU, 0, &[1, 0], vec![self.v, self.i], vec![]),
            dev(kinds::CAPACITOR, 1, &[1, 0], vec![self.cs, 0.0, 0.0], vec![]),
            dev(kinds::NE555, 2, &[1, 4, 6, 3, 1, 5, 0, 7], p, vec![0.0, 0.0, 0.0, 0.0, wired, 0.0, 0.0]),
            dev(kinds::RESISTOR, 3, &[1, 5], vec![5e3], vec![]),
            dev(kinds::RESISTOR, 4, &[5, 4], vec![1e4], vec![]),
            dev(kinds::RESISTOR, 5, &[4, 0], vec![self.rg], vec![]),
            dev(kinds::RESISTOR, 6, &[3, 0], vec![self.load], vec![]),
            dev(kinds::SIGNAL_GEN, 7, &[2, 0], g, vec![0.0]),
            dev(kinds::RESISTOR, 8, &[2, 6], vec![1e3], vec![]),
            dev(kinds::CAPACITOR, 9, &[6, 0], vec![self.cq, 0.0, 0.0], vec![]),
        ];
        devices.extend(self.c_ctl.map(|c| dev(kinds::CAPACITOR, 10, &[5, 0], vec![c, 0.0, 0.0], vec![])));
        Program { carry: Vec::new(), node_count: 8, options: Options::default(), digital_slot_count: 8, channel_slot_count: 0, devices }
    }

    /// Runs to `end` in `frames` steps: OUT's rises, and the engine.
    fn run(&self, end: f64, frames: usize) -> (Vec<f64>, Engine) {
        let mut e = Engine::load(&self.program()).unwrap();
        e.trace_enable(true);
        for k in 1..=frames {
            e.advance(end * k as f64 / frames as f64).unwrap_or_else(|x| panic!("{frames} frames, by {:e}: {x:?}", end * k as f64 / frames as f64));
        }
        (e.trace().chunks(3).filter(|c| c[1] == 0.0 && c[2] == 1.0).map(|c| c[0]).collect(), e)
    }
}

/// A supply far under the draw, a ground lead and a CTL capacitor: the slide
/// was stopped and started again at each of the stepped solver's steps, over
/// 10,000 of them in 40 us, as the chip it held off was still on in the
/// owner's table and the slide's aim was shorter than the steps it had.
#[test]
fn a_slide_with_a_ground_lead_and_a_ctl_capacitor_does_not_crawl() {
    let b = Lead { v: 7.39, i: 0.01337, cs: 1.151e-9, rg: 16.1, f: 334498.0, cq: 3.17e-11, load: 260.0, c_ctl: Some(2.409e-10) };
    let mut first = None;
    for frames in [1, 300] {
        let (sets, e) = b.run(4e-5, frames);
        assert_eq!(sets.len(), *first.get_or_insert(sets.len()), "{frames} frames: {sets:?}");
        let events = e.stat(4);
        assert!(events < 4e3 + 20.0 * frames as f64, "{frames} frames: {events} events");
    }
}

/// Powering on is an instant of the board's, not of the host's: the rail
/// lifts the chip out of its hold at a level of its own, watched on a ground
/// lead as on a fixed ground.
#[test]
fn a_555_with_a_ground_lead_powers_on_at_one_instant_at_any_frame_length() {
    let boards = [
        Lead { v: 8.5, i: 0.004994, cs: 9.55e-8, rg: 0.001, f: 37082.0, cq: 6.916e-11, load: 588.3, c_ctl: None },
        // A generator with corners every 1.3 us under a slide.
        Lead { v: 7.78, i: 0.0035136, cs: 1.554e-9, rg: 11.98, f: 389745.0, cq: 3.526e-10, load: 3434.0, c_ctl: Some(4.006e-10) },
    ];
    for (n, b) in boards.iter().enumerate() {
        let mut first: Option<Vec<f64>> = None;
        for frames in [1, 7, 300] {
            let (sets, _) = b.run(1.2e-4, frames);
            assert!(!sets.is_empty(), "board {n}, {frames} frames");
            let want = first.get_or_insert_with(|| sets.clone());
            if n == 0 {
                // The rail against the ladder alone, up to 4.05 V: OUT goes
                // high with the chip's power (TRIG is under its threshold).
                let r = 15e3;
                let on = -r * b.cs * (1.0 - 4.05 / (b.i * r)).ln();
                assert!((sets[0] - on).abs() < 5e-9, "{frames} frames: {:e}, not {on:e}", sets[0]);
            }
            assert!(sets.len() == want.len() && sets.iter().zip(&*want).all(|(a, b)| (a - b).abs() < 1e-9), "board {n}, {frames} frames: {sets:?}, not {want:?}");
        }
    }
}

/// A 555 on node 1 with its ladder (CTL on 3), RESET on VCC, DIS open on 4,
/// THR and TRIG on `inputs` (0 or 1: OUT, on 2, goes high or low), and the
/// `rest` of the board.
fn chip(inputs: usize, mut rest: Vec<Device>) -> Program {
    let mut p = vec![0.0; ic_param::COUNT];
    p[ic_param::VCC_MIN] = 4.5;
    p[ic_param::VCC_MAX] = 16.0;
    p[ic_param::NOMINAL] = 5.0;
    let mut devices = vec![
        dev(kinds::NE555, 0, &[1, 0, inputs, 2, 1, 3, inputs, 4], p, vec![0.0; 7]),
        dev(kinds::RESISTOR, 1, &[1, 3], vec![5e3], vec![]),
        dev(kinds::RESISTOR, 2, &[3, 0], vec![1e4], vec![]),
    ];
    devices.append(&mut rest);
    Program { carry: Vec::new(), node_count: 5, options: Options::default(), digital_slot_count: 5, channel_slot_count: 0, devices }
}

/// The power hold at the supply current the chip has, against the datasheet's
/// line: with OUT low and nothing on it a 555 draws 0.7 mA a volt less 0.5 mA
/// (3 mA at 5 V, 10 mA at 15 V), 2.335 mA at its 4.05 V edge. A 5 V supply
/// limited to more than that settles where the line meets the limit. Limited
/// to less it has no such point in the window, and it slides at the edge, OUT
/// low on for the share of the time that draws the limit.
#[test]
fn a_555_on_a_limited_supply_settles_on_the_datasheets_line_or_slides_at_its_edge() {
    for (i, want) in [(0.0015, 4.05), (0.002, 4.05), (0.0025, 3.0 / 0.7), (0.0029, 3.4 / 0.7)] {
        let rest = vec![dev(kinds::BENCH_PSU, 3, &[1, 0], vec![5.0, i], vec![]), dev(kinds::CAPACITOR, 4, &[1, 0], vec![1e-7, 0.0, 0.0], vec![])];
        for frames in [1usize, 40] {
            let mut e = Engine::load(&chip(1, rest.clone())).unwrap();
            for k in 1..=frames {
                e.advance(5e-3 * k as f64 / frames as f64).unwrap_or_else(|x| panic!("{i} A, {frames} frames: {x:?}"));
            }
            let v = e.voltages();
            assert!((v[1] - want).abs() <= 1e-4 + 1e-3 * want, "{i} A, {frames} frames: the rail {} V, not {want}", v[1]);
            // OUT, unloaded: 4.453e-3 of the supply less 3.5 mV while the
            // chip is on, the share of the time it takes the limit less its
            // ladder's part of its 2.335 mA.
            let on = ((i - 4.05 / 15e3) / (2.335e-3 - 4.05 / 15e3)).min(1.0);
            assert!((v[2] - on * (4.453e-3 * want - 3.528e-3)).abs() < 1e-4, "{i} A, {frames} frames: OUT {} V", v[2]);
        }
    }
}

/// A 555 through 1k from 9 V, OUT high into 330 ohm. Powered, it takes its own
/// supply to 2.3 V; unpowered, that stands at 8.44 V behind the ladder. By
/// hand at the 4.05 V edge: the feed brings 4.95 mA and the ladder takes 0.27
/// mA, so 4.68 mA is left for the chip, which would take 12.5 (OUT 20 ohm,
/// 21.4 mV short of the supply). It slides, on for 37.4 % of the time. Not
/// allowed to slide it is held off, and comes back once the load is gone.
#[test]
fn a_555_its_load_starves_slides_or_is_held_off_until_the_load_goes() {
    let rest = vec![
        dev(kinds::VOLTAGE_SOURCE, 3, &[5, 0], vec![9.0], vec![]),
        dev(kinds::RESISTOR, 4, &[5, 1], vec![1e3], vec![]),
        dev(kinds::SWITCH, 5, &[2, 6], vec![1.0], vec![]),
        dev(kinds::RESISTOR, 6, &[6, 0], vec![330.0], vec![]),
        dev(kinds::RESISTOR, 7, &[4, 1], vec![1e4], vec![]),
    ];
    let mut p = chip(0, rest);
    p.node_count = 7;
    let near = |what: &str, got: f64, want: f64, by: f64| assert!((got - want).abs() <= by, "{what}: {got}, not {want}");

    // On, OUT stands at 4.05 f behind 20 ohm, f = 1 - drop / 4.05, and the chip
    // takes f / 20 (4.05 - out); the load and OUT see the share it is on for.
    let f = 1.0 - (1.2819e-2 * 4.05 - 3.0534e-2) / 4.05;
    let on = 4.05 * f * 330.0 / 350.0;
    let out = on * (4.95e-3 - 4.05 / 15e3) / (f / 20.0 * (4.05 - on));
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    near("sliding, the supply", e.voltages()[1], 4.05, 1e-6);
    near("sliding, OUT", e.voltages()[2], out, 1e-4);

    let _no_slide = super::hold::NoSlide::arm();
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-3).unwrap();
    near("held off, the supply", e.voltages()[1], 9.0 * 15.0 / 16.0, 1e-6);
    near("held off, OUT", e.voltages()[2], 0.0, 1e-6);
    assert_eq!(e.stat(25), 1.0, "by one hold");
    e.set_params(&[(5, 0, 0.0)]).unwrap();
    e.advance(2e-3).unwrap();
    // The line for OUT high: 0.7 mA a volt less 1.5 mA, so 9 V less 1k of it.
    let v = 10.5 / 1.7;
    near("the load gone, the supply", e.voltages()[1], v, 1e-3 * v);
    near("the load gone, OUT", e.voltages()[2], v - (1.2819e-2 * v - 3.0534e-2), 1e-3 * v);
}

/// 5.8 V limited to 2.6 mA, 1 nF across it, a 555 with 0.4 ohm on pin 1, OUT
/// high into 3.3k and 1 nF on CTL. As the chip powers on, CTL's capacitor
/// charging takes the draw to 2.95 mA, past the limit; 3 us on, it is within
/// it. So the chip slides while the capacitor charges, and then runs, where
/// its draw is the limit. It was held off for good with its supply at 5.8 V:
/// asked over the 20 us its rail settles in, no duty slid, and at 5.8 V the
/// draw it would take is past the limit too.
#[test]
fn a_555_starved_only_while_its_ctl_capacitor_charges_slides_and_then_runs() {
    let mut p = chip(0, vec![
        dev(kinds::BENCH_PSU, 3, &[1, 0], vec![5.8, 0.0026], vec![]),
        dev(kinds::CAPACITOR, 4, &[1, 0], vec![1e-9, 0.0, 0.0], vec![]),
        dev(kinds::RESISTOR, 5, &[2, 0], vec![3300.0], vec![]),
        dev(kinds::CAPACITOR, 6, &[3, 0], vec![1e-9, 0.0, 0.0], vec![]),
        dev(kinds::RESISTOR, 7, &[5, 0], vec![0.4], vec![]),
    ]);
    p.node_count = 6;
    p.devices[0].pins[1].node = 5;
    p.devices[2].pins[1].node = 5;
    // The line for OUT high, 0.7 mA a volt less 1.5 mA, and the load's current
    // through the stage: OUT stands at `v f` behind 20 ohm.
    let f = |v: f64| 1.0 - (1.2819e-2 * v - 3.0534e-2) / v;
    let mut v = 4.05;
    for _ in 0..50 {
        v += (0.0026 - (0.7e-3 * v - 1.5e-3 + f(v) * f(v) * v / 3320.0)) / 1e-3;
    }
    for frames in [1usize, 30, 1000] {
        let mut e = Engine::load(&p).unwrap();
        let mut low = f64::INFINITY;
        for k in 1..=frames {
            let t = 2e-4 * k as f64 / frames as f64;
            e.advance(t).unwrap_or_else(|x| panic!("{frames} frames: {x:?}"));
            if t > 1.9e-6 {
                low = low.min(e.voltages()[1]);
            }
        }
        let got = e.voltages();
        assert!((got[1] - v).abs() <= 1e-4 + 1e-3 * v, "{frames} frames: the rail {} V, not {v}", got[1]);
        let out = v * f(v) * 3300.0 / 3320.0;
        assert!((got[2] - out).abs() <= 1e-4 + 1e-3 * out, "{frames} frames: OUT {} V, not {out}", got[2]);
        assert!(low > 4.05 - 2.0 * (1e-4 + 1e-3 * 4.05), "{frames} frames: the supply down to {low} V");
    }
}
