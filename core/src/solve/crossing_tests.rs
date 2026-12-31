//! Crossings of thresholds that move with a draining cell's rail, or that a
//! node it drives crosses, against a run stopping every 1 us (CAD-3, R121's
//! fine-reference rule): every flip is kept and lands within its tau_w0
//! (the time its node takes to cross W0 of its threshold) at coarse host
//! stops. Each board is built here; every expected value is derived in its
//! test's comment.

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(n: usize) -> PinRecord {
    PinRecord { node: n, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob }
}

fn r(ci: usize, a: usize, b: usize, ohm: f64) -> Device {
    dev(kinds::RESISTOR, ci, &[a, b], vec![ohm], vec![])
}

fn c(ci: usize, a: usize, b: usize, f: f64) -> Device {
    dev(kinds::CAPACITOR, ci, &[a, b], vec![f, 0.0, 0.0], vec![])
}

/// An LED (vf 2 V, n 2, 20 mA rated).
fn led(ci: usize, a: usize, k: usize) -> Device {
    dev(kinds::LED, ci, &[a, k], vec![2.0, 2.0, 0.02, 0.0, 0.0, 0.0], vec![])
}

/// A Li-ion-like cell on node 1 (E 3.41 V empty to 4.88 V full), internal
/// resistance `rint`, capacity `cap_ah`, charged to `soc0`.
fn cell(ci: usize, rint: f64, cap_ah: f64, soc0: f64) -> Device {
    dev(kinds::BATTERY_PACK, ci, &[1, 0], vec![1.0, rint, 1.0, 0.0, 2.0, 0.05, cap_ah, soc0, 0.0], vec![2.0, 0.0, 3.4074, 1.0, 4.8837])
}

/// A 555 on the rail (node 1): trigger, output, control, threshold,
/// discharge; its flips trace on `slot`.
fn n555(ci: usize, trig: usize, out: usize, ctrl: usize, thr: usize, dis: usize, slot: usize) -> Device {
    dev(kinds::NE555, ci, &[1, 0, trig, out, 1, ctrl, thr, dis], vec![2.0, 18.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0], vec![slot as f64, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
}

/// A 74HC74 on the rail (2-6 V supply window, 20 ns delays).
fn hc74(ci: usize, logic: [usize; 12], slot: usize) -> Device {
    let mut pins = vec![pin(1), pin(0)];
    pins.extend(logic.iter().map(|&n| pin(n)));
    let mut p = vec![0.0; 13];
    p[0] = 2.0;
    p[1] = 6.0;
    p[2] = 1.0;
    p[3] = 1.0;
    p[4] = 0.8;
    p[5] = 1.0;
    p[6] = 2.0;
    p[10] = 5.0;
    p.extend(std::iter::repeat_n(20e-9, 4));
    let mut blob = vec![slot as f64];
    blob.extend(std::iter::repeat_n(0.0, 12));
    Device { kind: kinds::IC_74HC74, component_index: ci, pins, params: p, blob }
}

/// A 5 V clock on `pos` tracing on `slot`.
fn clock(ci: usize, pos: usize, freq: f64, duty: f64, slot: usize) -> Device {
    dev(kinds::CLOCK, ci, &[pos, 0], vec![freq, duty, 5.0, 0.0, 0.0], vec![slot as f64])
}

fn prog(n: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count: n, options: Options::default(), digital_slot_count: 64, channel_slot_count: 0, devices }
}

/// The 555 astable of SHIPV-E's boards: RA 2438, RB 1014, C 468 nF, timing
/// capacitor on node 3, discharge on node 2, output on node 4, control on
/// node 6 (10 nF); a 35 ohm + LED load on its output when `led_load`.
fn astable(rint: f64, cap_ah: f64, soc0: f64, rl: Option<f64>, led_load: bool) -> Vec<Device> {
    let mut d = vec![cell(0, rint, cap_ah, soc0)];
    if let Some(rl) = rl {
        d.push(r(1, 1, 0, rl));
    }
    d.extend([n555(2, 3, 4, 6, 3, 2, 8), r(3, 1, 2, 2438.0), r(4, 2, 3, 1014.0), c(5, 3, 0, 4.68e-7), c(6, 6, 0, 1e-8)]);
    if led_load {
        d.push(r(7, 4, 5, 35.0));
        d.push(led(8, 5, 0));
    }
    d
}

/// Every flip traced on `slot`, `(t, level)`, with the host stopping at
/// each of `stops`.
fn flips(p: &Program, slot: usize, stops: &[f64]) -> Vec<(f64, f64)> {
    let mut e = Engine::load(p).unwrap();
    e.trace_enable(true);
    let mut out = Vec::new();
    for &t in stops {
        e.advance(t).unwrap();
        out.extend(e.trace().chunks(3).filter(|ch| ch[1] as usize == slot).map(|ch| (ch[0], ch[2])));
        e.trace_clear();
    }
    out
}

/// Host stops every `h` to `t_end`, the last at `t_end`.
fn stops(h: f64, t_end: f64) -> Vec<f64> {
    let n = (t_end / h).ceil() as usize;
    (1..=n).map(|k| (k as f64 * h).min(t_end)).collect()
}

/// `slot`'s flips at each host cadence of `hosts` against a run stopping
/// every 1 us: the same flips, each within `tau_w0`. Returns the worst
/// share of `tau_w0` over the cadences.
fn against_1_us(name: &str, p: &Program, slot: usize, t_end: f64, hosts: &[f64], tau_w0: f64, min_flips: usize) -> f64 {
    let fine = flips(p, slot, &stops(1e-6, t_end));
    assert!(fine.len() >= min_flips, "{name}: {} flips in the 1 us run", fine.len());
    let mut worst_all = 0.0f64;
    for &h in hosts {
        let got = flips(p, slot, &stops(h, t_end));
        let first_off = got.iter().zip(&fine).position(|(g, f)| g.1 != f.1 || (g.0 - f.0).abs() > tau_w0);
        let (worst, at) = got.iter().zip(&fine).enumerate().map(|(i, (g, f))| ((g.0 - f.0).abs(), i)).fold((0.0, 0), |m, x| if x.0 > m.0 { x } else { m });
        eprintln!("{name} at host {h:e}: {} flips against {}, worst {worst:.3e} s (#{at}) = {:.4} tau_w0", got.len(), fine.len(), worst / tau_w0);
        assert_eq!(got.len(), fine.len(), "{name} at host {h:e}: {} flips against the 1 us run's {} (first off: {:?})", got.len(), fine.len(), first_off.map(|i| (fine[i], got.get(i))));
        assert!(first_off.is_none(), "{name} at host {h:e}: flip {:?} off the 1 us run's {:?} by more than tau_w0 {tau_w0:.3e} s", first_off.map(|i| got[i]), first_off.map(|i| fine[i]));
        worst_all = worst_all.max(worst / tau_w0);
    }
    worst_all
}

/// The 555's tau_w0 on the astable at a rail of `vcc`: the smaller of its
/// two crossings'. At the trigger (1/3 vcc) the capacitor discharges through
/// RB alone, `dV/dt = (vcc / 3) / (RB C)`; at the threshold (2/3 vcc) it
/// charges through RA + RB from the rail, `dV/dt = (vcc / 3) / ((RA + RB)
/// C)`; W0_V(v) = 1e-4 + 1e-3 v.
fn astable_tau_w0(vcc: f64) -> f64 {
    let cap = 4.68e-7;
    let trig = (1e-4 + 1e-3 * vcc / 3.0) / ((vcc / 3.0) / (1014.0 * cap));
    let thr = (1e-4 + 2e-3 * vcc / 3.0) / ((vcc / 3.0) / (3452.0 * cap));
    trig.min(thr)
}

#[test]
fn a_555_clocking_a_74hc74_on_a_draining_cell_flips_with_a_1_us_run() {
    // CAD-3, the `ctr` board (SHIPV-E): the astable above on a 0.5 ohm,
    // 2e-5 Ah cell at 90 % (E 4.74 V, the rail 4.72 V), 400 ohm across the
    // rail, its output clocking a 74HC74 wired as a toggle. At a 555
    // crossing the rail solved 1.5e-9 V off the cell's coupled path,
    // stepping the 2/3 threshold back 1.0e-9 V across the node landed a
    // nudge (1e-9 V) past it; the re-aim's root, 9.3e-16 s on, was no
    // crossing the schedule accepts, and the flip waited for the next solve:
    // 54 us late at 1 ms host stops (0.0323 s; 103 tau_w0) before R121, and
    // under R121 two of 548 flips lost to 0.4 s (the trigger at 0.3731 s
    // landed at the 0.374 s stop). The rail falls from 4.72 V; tau_w0 shrinks
    // as the rail rises, so it is taken at 4.72 V: the trigger's, (1e-4 +
    // 1.573e-3) / (1.573 / (1014 x 468e-9)) = 0.504 us. Fails first at 1 ms
    // hosts; with a root at the instant landed at the next accepted one,
    // every flip within 0.002 tau_w0.
    let mut d = astable(0.5, 2e-5, 0.9, Some(400.0), false);
    d.push(hc74(7, [1, 5, 4, 1, 5, 7, 1, 0, 0, 1, 0, 0], 12));
    let p = prog(8, d);
    against_1_us("ctr", &p, 8, 0.4, &[1e-3, 1.0 / 60.0, 0.1], astable_tau_w0(4.72), 500);
}

#[test]
fn a_555_on_a_fast_draining_cells_coupled_path_keeps_every_trigger_at_coarse_host_stops() {
    // CAD-3, SHIPV-E's repro: the astable with a 35 ohm + LED load on its
    // output, on a 0.5 ohm, 2e-5 Ah cell at 90 % (the rail falls 4.71 V to
    // 4.47 V in 0.3 s, 0.8 V/s), nothing else across the rail (1e9 ohm). At
    // the output's fall (0.29150 s) the LED's load left the drain line's
    // slope 0.95 to 0.14 V/s across a solve 1.9e-17 s earlier; R121's time
    // watch read that as a line changing at 4e16 V/s^2 and put its bound
    // `cad_t` at the solve itself. The crossing search ran to that bound and
    // found nothing; as a watch the bound read as reached and scheduled
    // nothing, and the rail next solved at its drift cap's passage 6.7 ms on:
    // the trigger due 0.33 ms after the fall came 6.4 ms late, and with it
    // 9 of 412 flips were lost by 0.3 s at 1/60 s and 100 ms host stops
    // (11,645 tau_w0). tau_w0 at 4.71 V is the trigger's, (1e-4 + 1.57e-3) /
    // (1.57 / (1014 x 468e-9)) = 0.504 us. Fails first at 1/60 s (403 of
    // 412 flips); with the rail solving by the instant its crossings were
    // searched to, within 0.002 tau_w0 at every cadence.
    let p = prog(7, astable(0.5, 2e-5, 0.9, Some(1e9), true));
    against_1_us("astable", &p, 8, 0.3, &[1e-3, 1.0 / 60.0, 0.1], astable_tau_w0(4.71), 400);
}

#[test]
fn a_555_on_a_cell_a_clock_charges_keeps_every_trigger_at_coarse_host_stops() {
    // CAD-3, SHIPV-E's `charge` board: the same astable and LED load on a
    // 0.5 ohm, 2e-5 Ah cell at 30 %, charged through 100 ohm by a 5 V, 7 Hz
    // clock (its rail rising and falling with each half period). R121 lost a
    // flip here and the base did not: fails first at 100 ms (411 of 412, the
    // trigger at 0.26162 s found 0.51 ms late). The clock's own flips (slot 1) are
    // exact at every cadence; the 555's are held to tau_w0 at the highest
    // rail the clock can pull the cell to, 5 V (tau_w0 shrinks as the rail
    // rises): (1e-4 + 1.667e-3) / (1.667 / (1014 x 468e-9)) = 0.503 us.
    let mut d = vec![cell(0, 0.5, 2e-5, 0.3), clock(9, 7, 7.0, 0.5, 1), r(10, 7, 1, 100.0)];
    d.extend(astable(0.5, 2e-5, 0.3, None, true).into_iter().skip(1));
    let p = prog(8, d);
    against_1_us("charge", &p, 8, 0.3, &[1e-3, 1.0 / 60.0, 0.1], astable_tau_w0(5.0), 100);
    against_1_us("charge clock", &p, 1, 0.3, &[1e-3, 1.0 / 60.0, 0.1], 1e-12, 4);
}

/// A 74LS00-shaped gate on the rail (node 1) whose first gate's inputs are
/// `input` and output `out` (the other three gates grounded), tracing on
/// `slot`: `(vil, vih)` fixed volts (`ratio` false) or fractions of the
/// supply (`ratio` true), an optional Schmitt pair `(vt+, vt-)` at the
/// nominal 5 V (scaled with the supply), powered from `vcc_min` to 5.25 V.
fn gate(ci: usize, input: usize, out: usize, slot: usize, ratio: bool, levels: (f64, f64), schmitt: Option<(f64, f64)>, vcc_min: f64) -> Device {
    let mut pins = vec![pin(1), pin(0)];
    pins.extend([input, input, out, 0, 0, 0, 0, 0, 0, 0, 0, 0].iter().map(|&n| pin(n)));
    let mut p = vec![0.0; 13];
    p[0] = vcc_min;
    p[1] = 5.25;
    p[2] = if ratio { 2.0 } else { 1.0 };
    p[3] = if ratio { 0.0 } else { 1.0 };
    p[4] = levels.0;
    p[5] = if ratio { 0.0 } else { 1.0 };
    p[6] = levels.1;
    if let Some((vp, vm)) = schmitt {
        p[7] = 1.0;
        p[8] = vp;
        p[9] = vm;
    }
    p[10] = 5.0;
    p[11] = 0.008;
    p[12] = 10e-9;
    let mut blob = vec![slot as f64];
    blob.extend((0..12).map(|i| if i % 3 == 2 { 0.0 } else { 1.0 }));
    Device { kind: kinds::IC_74LS00, component_index: ci, pins, params: p, blob }
}

/// The rail's fall over the 1 us run, V/s.
fn drain_rate(p: &Program, t_end: f64) -> f64 {
    let mut e = Engine::load(p).unwrap();
    e.advance(1e-6).unwrap();
    let u0 = e.voltages()[1];
    e.advance(t_end).unwrap();
    (u0 - e.voltages()[1]) / (t_end - 1e-6)
}

/// SHIPV-E's astable (LED load, nothing else across the rail) on a
/// 0.5 ohm, 2e-5 Ah cell at 90 %, the rail falling about 0.8 V/s, with
/// `more` added: every member of the class below rides its coupled path.
fn on_draining_astable(more: Vec<Device>, nodes: usize) -> Program {
    let mut d = astable(0.5, 2e-5, 0.9, None, true);
    d.extend(more);
    prog(nodes, d)
}

#[test]
fn every_threshold_a_draining_cells_rail_moves_or_drives_is_crossed_with_a_1_us_run() {
    // CAD-3 item 2: the crossings R121 left unprotected were those the
    // closed-form solver searches on a draining cell's coupled path only to
    // `cell_until` (`schedule_driven_crossing`), and those a solve at the
    // crossing steps back across (`solve_rail_before_crossing`): every
    // watched pin of a closed-form partition whose threshold reads the rail
    // or whose node the rail drives. One board per member, each on the
    // draining astable (the rail falls at least 0.5 V/s, checked), each
    // flip held to the 1 us run's within the member's tau_w0 at 1 ms, 1/60 s
    // and 100 ms host stops. tau_w0 for an input at level v on the timing
    // capacitor (1.57 to 3.14 V at a 4.71 V rail): discharging through RB
    // its slope is v / (RB C), so W0_V(v) / slope = RB C (1e-4 / v + 1e-3),
    // least at the top, 474.6 us x 1.032e-3 = 0.490 us; charging through
    // RA + RB it is at least 0.86 us. Every input is held to 0.490 us.
    let tau_in = 1014.0 * 4.68e-7 * (1e-4 / 3.14 + 1e-3);
    let hosts = [1e-3, 1.0 / 60.0, 0.1];
    let t_end = 0.3;
    // A logic input of fixed levels (1.8 / 2.2 V) on the timing capacitor,
    // a node the rail drives through RA + RB.
    let fixed = on_draining_astable(vec![gate(9, 3, 9, 0, false, (1.8, 2.2), None, 2.0), r(10, 9, 0, 1e4)], 10);
    // A comparator-like supply-ratio input (CMOS ratio levels, 0.3 / 0.7 of
    // the supply), its levels moving with the rail, on the discharge node
    // (node 2): while the capacitor charges it is `vc + (u - vc) RB / (RA +
    // RB)`, 2.49 to 3.60 V at 4.71 V, crossing 0.7 u = 3.30 V each period
    // at 872 V/s (tau_w0 3.9 us, so 0.490 us is the tighter bound); the
    // discharge pulls it low at the 555's own flip.
    let ratio = on_draining_astable(vec![gate(9, 2, 9, 0, true, (0.0, 0.0), None, 2.0), r(10, 9, 0, 1e4)], 10);
    // A Schmitt input, 2.9 / 2.0 V at the nominal 5 V scaled with the
    // supply (2.73 / 1.88 V at 4.71 V).
    let schmitt = on_draining_astable(vec![gate(9, 3, 9, 0, false, (0.8, 2.0), Some((2.9, 2.0)), 2.0), r(10, 9, 0, 1e4)], 10);
    // A chip's power edge: the fixed-level gate powered from 4.6 V, which
    // the falling rail crosses near 0.14 s; its flips stop there.
    let power = on_draining_astable(vec![gate(9, 3, 9, 0, false, (1.8, 2.2), None, 4.6), r(10, 9, 0, 1e4)], 10);
    for (name, p) in [("fixed-level input", &fixed), ("supply-ratio input", &ratio), ("Schmitt input", &schmitt), ("power edge", &power)] {
        let rate = drain_rate(p, t_end);
        assert!(rate >= 0.5, "{name}: the rail falls {rate:.3} V/s");
        against_1_us(name, p, 0, t_end, &hosts, tau_in, 20);
        against_1_us(&format!("{name}'s 555"), p, 8, t_end, &hosts, astable_tau_w0(4.71), 400);
    }
}

#[test]
fn a_555_reset_an_led_knee_and_a_fuse_on_a_draining_cells_path_cross_with_a_1_us_run() {
    // CAD-3 item 2, the class's other members on the draining astable:
    // - the 555's reset, on a node the rail charges (47k into 1 uF from the
    //   rail): the 555 runs from its release, so every later flip carries
    //   the release's time; the reset node's slope at its level is the RC's,
    //   at least (4.5 - 1) / 47 ms = 74 V/s, so tau_w0 at a 1 V level is
    //   1.1e-3 / 74 = 15 us, and the flips are held to the astable's own
    //   0.504 us (tighter);
    // - an LED's knee on a curved closed-form partition (100 ohm into 10 uF
    //   with an LED across it, charging through the knee near 2 V), which
    //   keeps the 10 uV band on the cell's path (CAD-2): the 555's flips
    //   are held as above and the LED node at every host stop within W0 of
    //   the 1 us run's;
    // - a fuse (rated 50 mA, 1 ohm) feeding a 47 ohm load off the rail,
    //   ~95 mA: its blow is a slow latch the rail's drift drives; the 555's
    //   flips (whose load changes when it blows) are held as above.
    let hosts = [1e-3, 1.0 / 60.0, 0.1];
    let t_end = 0.3;
    let mut reset = astable(0.5, 2e-5, 0.9, None, true);
    reset[1].pins[4] = pin(9);
    reset.extend([r(9, 1, 9, 4.7e4), c(10, 9, 0, 1e-6)]);
    let reset = prog(10, reset);
    let knee = on_draining_astable(vec![r(9, 1, 9, 100.0), c(10, 9, 0, 1e-5), led(11, 9, 0)], 10);
    let fuse = on_draining_astable(vec![dev(kinds::FUSE, 9, &[1, 9], vec![1.0, 0.05], vec![]), r(10, 9, 0, 47.0)], 10);
    for (name, p) in [("reset", &reset), ("LED knee", &knee), ("fuse", &fuse)] {
        let rate = drain_rate(p, t_end);
        assert!(rate >= 0.5, "{name}: the rail falls {rate:.3} V/s");
        against_1_us(name, p, 8, t_end, &hosts, astable_tau_w0(4.71), 50);
    }
    // The LED node at each host stop against the 1 us run there.
    let mut fine = Engine::load(&knee).unwrap();
    let mut by_t = std::collections::HashMap::new();
    for t in stops(1e-6, t_end) {
        fine.advance(t).unwrap();
        by_t.insert((t * 1e6).round() as u64, fine.voltages()[9]);
    }
    for h in [1e-3, 0.1] {
        let mut e = Engine::load(&knee).unwrap();
        let mut worst = 0.0f64;
        for t in stops(h, t_end) {
            e.advance(t).unwrap();
            let want = by_t[&((t * 1e6).round() as u64)];
            worst = worst.max((e.voltages()[9] - want).abs() / (1e-4 + 1e-3 * want.abs()));
        }
        eprintln!("LED knee node at host {h:e}: worst {worst:.4} W0");
        assert!(worst <= 1.0, "the LED node {worst:.3} W0 off the 1 us run at host {h:e}");
    }
}

/// A small deterministic generator (xorshift64*).
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn log(&mut self, lo: f64, hi: f64) -> f64 {
        (lo.ln() + self.unit() * (hi / lo).ln()).exp()
    }
}

/// Board `seed` of the property: a 555 astable (even seeds) or a
/// monostable a 5 V clock triggers (odd), on a cell of 1e-6 to 1 Ah (log
/// uniform), 0.05 to 2 ohm, 30 to 95 % charged, with a load of 100 ohm to
/// 100 kohm across the rail or none (a quarter), and an LED load on the
/// output on half. Returns the program and its 555's tau_w0, taken at the
/// full cell's 4.88 V (tau_w0 shrinks as the rail rises): an astable's
/// trigger `RB C (3e-4 / v + 1e-3)` and threshold `(RA + RB) C (3e-4 / v +
/// 2e-3)` (W0_V of v/3 and 2v/3 over the capacitor's slope there), a
/// monostable's threshold `RT C (3e-4 / v + 2e-3)` (its triggers are the
/// clock's own edges).
fn property_board(seed: u64) -> (Program, f64) {
    let mut g = Rng(0x9e37_79b9_7f4a_7c15 ^ (seed + 1).wrapping_mul(0xbf58_476d_1ce4_e5b9));
    let cap_ah = g.log(1e-6, 1.0);
    let rint = g.log(0.05, 2.0);
    let soc = 0.3 + 0.65 * g.unit();
    let rl = if g.unit() < 0.25 { None } else { Some(g.log(100.0, 1e5)) };
    let led_load = g.unit() < 0.5;
    let vmax = 4.8837;
    let mut d = vec![cell(0, rint, cap_ah, soc)];
    if let Some(rl) = rl {
        d.push(r(1, 1, 0, rl));
    }
    let tau = if seed % 2 == 0 {
        let (ra, rb, cap) = (g.log(1e3, 3e4), g.log(1e3, 3e4), g.log(4.7e-8, 1e-6));
        d.extend([n555(2, 3, 4, 6, 3, 2, 8), r(3, 1, 2, ra), r(4, 2, 3, rb), c(5, 3, 0, cap), c(6, 6, 0, 1e-8)]);
        (rb * cap * (3e-4 / vmax + 1e-3)).min((ra + rb) * cap * (3e-4 / vmax + 2e-3))
    } else {
        let (rt, cap) = (g.log(1e3, 3e4), g.log(4.7e-8, 1e-6));
        let width = 1.1 * rt * cap;
        let freq = 1.0 / ((2.0 + 2.0 * g.unit()) * width);
        d.extend([n555(2, 5, 4, 6, 3, 3, 8), r(3, 1, 3, rt), c(4, 3, 0, cap), c(5, 6, 0, 1e-8), clock(6, 5, freq, 0.9, 1)]);
        rt * cap * (3e-4 / vmax + 2e-3)
    };
    if led_load {
        d.extend([r(7, 4, 5, 35.0), led(8, 5, 0)]);
    }
    (prog(7, d), tau)
}

/// Rail events (stat 18) of `p` run to `t_end` with the host stopping every
/// `h`, on R121's cadence or on the 10 uV band.
fn rail_events(p: &Program, h: f64, t_end: f64, band: bool) -> f64 {
    crate::rails::force_fixed_cell_band(band);
    let mut e = Engine::load(p).unwrap();
    for t in stops(h, t_end) {
        e.advance(t).unwrap();
    }
    crate::rails::force_fixed_cell_band(false);
    e.stat(18)
}

#[test]
fn a_small_cell_feeding_a_fast_monostable_solves_its_rail_no_more_often_than_the_band() {
    // CAD-4, SHIPV-G's M272: a 555 monostable (RT 1379 ohm, 219 nF, 4.7 k
    // on its output) fired by a 776 Hz clock, on a 3 uAh, 0.109 ohm cell at
    // 92 % with nothing else across the rail. The band solves every 10 uV
    // of the rail's path: the rail falls from E(0.919) = 3.4074 + 0.919 x
    // 1.4763 = 4.764 V to 4.621 V by 0.1275 s, 0.143 V, so about 14,300
    // solves (14.0k measured at 1 ms hosts; 2.0k at 1 us, where every stop
    // solves it). R121's time watch held the drain's line straight only as
    // long as `C rho_dot tau` kept the timing capacitor's current within
    // 0.2 of its W0, whose 1 nA floor binds: the line turns with every
    // charge of the 219 nF capacitor (its 0.30 ms time constant), rho_dot
    // about 1e3 V/s^2, so tau = 0.2 x 1.07 nA / (219 nF x 1e3 V/s^2) = 1 us
    // (0.6 us probed), and the cadence took 35.6k rail events at 1 ms hosts
    // (17.2k at 1 us). The band held the same line straight for its whole
    // 9 us passage, so within it the readings err no more than the band's;
    // the bound now never falls short of the band's passage. Margin: the
    // cadence also lands its own thresholds (the scan band every 20 mV of
    // travel, the curved partitions' bands, the logic levels), each passed
    // once per such travel; 100 covers them (SHIPV-G's 600 boards: none
    // above the band at coarse hosts, at most 87 above at 1 us).
    let d = vec![cell(0, 0.10869160147277165, 3.006505746061428e-6, 0.9189997502889509), n555(10, 5, 4, 6, 3, 3, 8), r(11, 1, 3, 1378.697367889984), c(12, 3, 0, 2.1865801889116618e-7), c(13, 6, 0, 1e-8), clock(14, 5, 776.4704769516004, 0.9, 1), r(15, 4, 0, 4700.0)];
    let p = prog(7, d);
    let t_end = 0.12747014170965318;
    for h in [1e-3, 1.0 / 60.0, 0.1, 1e-6] {
        let (cad, band) = (rail_events(&p, h, t_end, false), rail_events(&p, h, t_end, true));
        eprintln!("M272 at host {h:e}: {cad} rail events on the cadence, {band} on the band");
        assert!(cad <= band + 100.0, "M272 at host {h:e}: {cad} rail events on the cadence against the band's {band}");
    }
}

/// How an oscillator's flips at a coarse host stand against the 1 us
/// run's, as R127 judges them (the coordinator's ruling, replacing R121
/// (iii)'s "within tau_w0 of the band"): (1) the same flips over the whole
/// run; (2) its period, the mean over the run and the worst single one,
/// relative to the 1 us run's; (3) the worst edge, as a share of `tau_w0`,
/// over the first `per` periods after each edge `rephased` names (an edge
/// something outside the oscillator set: the load, a trigger), and over the
/// whole run for the record.
struct R127 {
    mean_period: f64,
    worst_period: f64,
    rephased_edge: f64,
    any_edge: f64,
}

fn r127(got: &[(f64, f64)], fine: &[(f64, f64)], tau_w0: f64, per: usize, rephased: &dyn Fn(usize) -> bool) -> Result<R127, String> {
    if got.len() != fine.len() {
        return Err(format!("{} flips against the 1 us run's {}", got.len(), fine.len()));
    }
    if let Some(k) = got.iter().zip(fine).position(|(g, f)| g.1 != f.1) {
        return Err(format!("flip {k} to {} at {} against {} at {}", got[k].1, got[k].0, fine[k].1, fine[k].0));
    }
    // A period is between two edges of the same level (two flips apart).
    let (mut worst_period, mut n) = (0.0f64, 0usize);
    for k in 2..fine.len() {
        let (pg, pf) = (got[k].0 - got[k - 2].0, fine[k].0 - fine[k - 2].0);
        worst_period = worst_period.max(((pg - pf) / pf).abs());
        n += 1;
    }
    let mean_period = if n == 0 {
        0.0
    } else {
        let last = fine.len() - 1 - (fine.len() - 1) % 2;
        let (pg, pf) = (got[last].0 - got[0].0, fine[last].0 - fine[0].0);
        ((pg - pf) / pf).abs()
    };
    let (mut rephased_edge, mut any_edge, mut since) = (0.0f64, 0.0f64, usize::MAX);
    for (k, (g, f)) in got.iter().zip(fine).enumerate() {
        if rephased(k) {
            since = 0;
        }
        let share = (g.0 - f.0).abs() / tau_w0;
        if since < 2 * per {
            rephased_edge = rephased_edge.max(share);
        }
        any_edge = any_edge.max(share);
        since = since.saturating_add(1);
    }
    Ok(R127 { mean_period, worst_period, rephased_edge, any_edge })
}

#[test]
#[cfg_attr(debug_assertions, ignore = "300 boards against 1 us runs: release only")]
fn random_555s_on_cells_of_any_drain_meet_r127_against_1_us_runs() {
    // CAD-3 item 3, judged by R127 (CAD-4): 300 random 555 astables and
    // monostables (`property_board`) on cells from 1e-6 Ah (empty within
    // the run under a 100 ohm load) to 1 Ah, at host stops of 1 ms, 1/60 s
    // and 100 ms against a run stopping every 1 us, to 80 ms: (1) no flip
    // lost or gained; (2) the period, the mean over the run and the worst
    // single one, within 1e-6 relative of the 1 us run's; (3) every edge
    // within the 555's tau_w0 over the first 100 periods after a re-phase.
    // An astable is phased once, at the load (its first edge); a
    // monostable by every trigger (each clock edge that fires it), so all
    // of its edges count.
    //
    // The cadence's edges drift from the 1 us run's as the rail travels,
    // not by a fixed offset as CAD-3 had it: board 98 (a 28 uAh, 0.148 ohm
    // cell, an LED on the 555's output) is 0.038 tau_w0 off at 80 ms and
    // 0.93 to 1.10 tau_w0 off over a full discharge, a period bias of about
    // 5e-8 (`a_555_on_a_cell_drained_from_full_to_flat_meets_r127` derives
    // it). Measured (CAD-4): 28,380 flips, none lost; period 1.4e-7 mean
    // and 2.1e-7 worst single, relative; edges within 0.043 tau_w0.
    let hosts = [1e-3, 1.0 / 60.0, 0.1];
    let t_end = 0.08;
    let (mut flips_seen, mut worst) = (0usize, (0.0f64, 0.0f64, 0.0f64, 0.0f64));
    for seed in 0..300u64 {
        let (p, tau) = property_board(seed);
        let fine = flips(&p, 8, &stops(1e-6, t_end));
        flips_seen += fine.len();
        let mono = seed % 2 == 1;
        for &h in &hosts {
            let got = flips(&p, 8, &stops(h, t_end));
            let m = r127(&got, &fine, tau, 100, &|k| mono || k == 0).unwrap_or_else(|e| panic!("board {seed} at host {h:e}: {e}"));
            assert!(m.mean_period <= 1e-6 && m.worst_period <= 1e-6, "board {seed} at host {h:e}: period {:.3e} mean, {:.3e} worst single, relative", m.mean_period, m.worst_period);
            assert!(m.rephased_edge <= 1.0, "board {seed} at host {h:e}: an edge {:.3} tau_w0 off within 100 periods of a re-phase", m.rephased_edge);
            worst = (worst.0.max(m.mean_period), worst.1.max(m.worst_period), worst.2.max(m.rephased_edge), worst.3.max(m.any_edge));
        }
    }
    eprintln!("R127 over 300 boards, {flips_seen} flips in the 1 us runs: period {:.3e} mean, {:.3e} worst single; edges {:.4} tau_w0 after a re-phase, {:.4} anywhere", worst.0, worst.1, worst.2, worst.3);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "3.2 s against a 1 us run: release only")]
fn a_555_on_a_cell_drained_from_full_to_flat_meets_r127() {
    // R127 on board 98 of the property (an astable, RA 5248, RB 2442,
    // C 60.7 nF, 35 ohm + LED on its output, a 28.3 uAh, 0.148 ohm cell,
    // nothing else across the rail) charged full: the rail falls 4.876 to
    // 3.425 V in 3.2 s and stays there. Measured (CAD-4): 14,991 flips at
    // every cadence, as at 1 us; period 4.6e-8 to 5.4e-8 mean and 7.5e-8
    // worst single, relative; edges within 0.0103 tau_w0 (157 ns) over
    // the first 100 periods; accumulated phase 0.93 tau_w0 (147 ns) at
    // 1 ms hosts and 1.10 tau_w0 (173 ns) at 1/60 s and 100 ms, 1.0e-7 to
    // 1.19e-7 s per volt of rail travel (0.64 to 0.76 tau_w0 per volt). The
    // pin, 1.6 tau_w0, fails a doubling. The 10 uV band: 0.004 tau_w0.
    //
    // Why a bias of this size. The charge time (output high) is t_c =
    // (RA + RB) C ln((u - v1)/(u - v2)), v1 and v2 the 1/3 and 2/3 levels.
    // If both levels read a rail off by e and the source does not (or the
    // source alone, with the opposite sign; on all three it cancels), dt_c/de
    // = (RA + RB) C (-1/(2u) + 2/u) = 1.5 (RA + RB) C / u = 1.668e-4 s/V at
    // 4.2 V (the discharge, RB C ln 2, is a ratio and does not move;
    // `a_555_where_the_held_lines_bound_binds_meets_r128_and_the_bands_worst_period`
    // derives both cases). Read
    // 0.2 W0 stale (0.86 mV at 4.2 V), as R127's note supposes, that would
    // be 1.43e-7 s a period of 426 us, 3.4e-4 relative: 7,000 times the
    // 5e-8 measured. So the levels are not read 0.2 W0 stale; they ride the
    // cell's path, and the path's own error is what they see. Probed at
    // every solve over 0.4 s (CAD-4, b98-cadpath.log), the solved rail
    // stands above the path's prediction by e = k dt^2 with k = 3.4 to 5.2
    // V/s^2 at every interval length, one-signed, only while the output is
    // high (rho -0.75 V/s; -0.09 V/s low): the drain's line held straight,
    // `rho_dot tau^2 / 2` with rho_dot about 8 V/s^2 (the LED's current
    // falls with the rail). The 0.2 W0 slack enters through the drift cap
    // (0.6 mV), which the rail's 0.2 mV travel in a charge phase never
    // reaches: the cadence holds the line over the whole phase (268 us, the
    // 10 uV band 15 us), the error reaching 3.75e-7 V by the flip, 1.25e-7 V
    // on average over the phase (a parabola's third). 1.668e-4 s/V x
    // 1.25e-7 V = 2.1e-11 s a period, 4.9e-8 relative: the measured bias.
    // The held line's own bound (`tau`, its error within RAIL_DRIFT_V) does
    // not bind here (1.6 ms); at that bound the same arithmetic gives
    // 1.668e-4 x 10 uV / 3 / 426 us = 1.3e-6, above R127's 1e-6.
    let (mut p, tau) = property_board(98);
    p.devices[0].params[7] = 1.0;
    let t_end = 3.2;
    let fine = flips(&p, 8, &stops(1e-6, t_end));
    let mut e = Engine::load(&p).unwrap();
    e.advance(1e-6).unwrap();
    let u0 = e.voltages()[1];
    e.advance(t_end).unwrap();
    let travel = u0 - e.voltages()[1];
    for h in [1e-3, 1.0 / 60.0, 0.1] {
        let got = flips(&p, 8, &stops(h, t_end));
        let m = r127(&got, &fine, tau, 100, &|k| k == 0).unwrap_or_else(|e| panic!("board 98 from full at host {h:e}: {e}"));
        let phase = got.last().unwrap().0 - fine.last().unwrap().0;
        eprintln!("board 98 from full at host {h:e}: {} flips, rail {u0:.4} V down {travel:.4} V; period {:.3e} mean, {:.3e} worst single; edges {:.4} tau_w0 in the first 100 periods, {:.4} anywhere; phase {phase:.3e} s = {:.4} tau_w0, {:.3e} s = {:.4} tau_w0 per volt", got.len(), m.mean_period, m.worst_period, m.rephased_edge, m.any_edge, phase / tau, phase / travel, phase / tau / travel);
        assert!(m.mean_period <= 1e-6 && m.worst_period <= 1e-6, "board 98 from full at host {h:e}: period {:.3e} mean, {:.3e} worst single", m.mean_period, m.worst_period);
        assert!(m.rephased_edge <= 1.0, "board 98 from full at host {h:e}: an edge {:.3} tau_w0 off in the first 100 periods", m.rephased_edge);
        assert!(m.any_edge <= 1.6, "board 98 from full at host {h:e}: {:.3} tau_w0 of accumulated phase", m.any_edge);
    }
}

/// Binding board `seed` (CAD-4, R128): a slow 555 astable (charge phase 3
/// to 40 ms) switching a heavy load on its output (30 to 300 ohm, or 35 ohm
/// and an LED on two boards in five) on a 2 to 30 uAh cell of 0.05 to 1 ohm,
/// 60 to 100 % charged; every third board a low cell (2.7 to 3.1 V, the rail
/// 2.84 to 3.05 V). A load switched at the 555's own flips turns the drain's
/// line at every flip and holds it curved for a whole charge phase, so the
/// held line's own bound (its error within `RAIL_DRIFT_V`) binds here: 5 to
/// 2,872 solves a run ended by that bound on every board (probed, CAD-4).
/// Returns the program, its run's end (ten periods, 0.3 to 1 s), and the
/// charge resistance times C, `(RA + RB) C`.
fn binding_board(seed: u64) -> (Program, f64, f64) {
    let mut g = Rng(0x5eed_cad4_0000_0001 ^ (seed + 11).wrapping_mul(0x9e37_79b9_7f4a_7c15));
    for _ in 0..3 {
        g.unit();
    }
    let low = seed % 3 == 2;
    let rint = g.log(0.05, 1.0);
    let cap_ah = g.log(2e-6, 3e-5);
    let soc = 0.6 + 0.4 * g.unit();
    let ocv = if low { vec![2.0, 0.0, 2.7, 1.0, 3.1] } else { vec![2.0, 0.0, 3.4074, 1.0, 4.8837] };
    let mut d = vec![dev(kinds::BATTERY_PACK, 0, &[1, 0], vec![1.0, rint, 1.0, 0.0, 2.0, 0.05, cap_ah, soc, 0.0], ocv)];
    let (ra, rb) = (g.log(1e3, 2e4), g.log(1e3, 2e4));
    let cc = g.log(3e-3, 4e-2) / ((ra + rb) * std::f64::consts::LN_2);
    d.extend([n555(10, 3, 4, 6, 3, 2, 8), r(11, 1, 2, ra), r(12, 2, 3, rb), c(13, 3, 0, cc), c(14, 6, 0, 1e-8)]);
    let led_load = g.unit() < 0.4;
    let rload = g.log(30.0, 300.0);
    if led_load {
        d.extend([r(15, 4, 5, 35.0), led(16, 5, 0)]);
    } else {
        d.push(r(15, 4, 0, rload));
    }
    let t_end = (10.0 * 0.693 * (ra + 2.0 * rb) * cc).clamp(0.3, 1.0);
    (prog(7, d), t_end, (ra + rb) * cc)
}

/// wip/rc2 (9e9aa01, the 10 uV band) on the 24 binding boards, measured by
/// CAD-4's harness (bat-perf-logs/cad4/bind1/rc2.log in the drafts folder;
/// the same boards and the same arithmetic as the test below): per board,
/// at host stops of 1 ms, 1/60 s and 100 ms, the period's error relative to
/// the 1 us run's, (mean over the run, worst single period). This test
/// cannot run that build, so the band's figures stand as recorded.
const BAND_9E9AA01: [[(f64, f64); 3]; 24] = [
    [(5.959e-9, 6.688e-9), (5.962e-9, 6.692e-9), (5.962e-9, 6.688e-9)],
    [(9.461e-9, 9.574e-9), (9.465e-9, 9.578e-9), (9.459e-9, 9.555e-9)],
    [(2.872e-9, 2.941e-9), (2.876e-9, 2.905e-9), (2.868e-9, 2.895e-9)],
    [(4.555e-9, 4.660e-9), (4.565e-9, 4.672e-9), (4.566e-9, 4.674e-9)],
    [(7.676e-9, 7.687e-9), (7.686e-9, 7.697e-9), (7.688e-9, 7.701e-9)],
    [(2.102e-9, 2.215e-9), (2.101e-9, 2.203e-9), (2.100e-9, 2.203e-9)],
    [(6.581e-9, 6.754e-9), (6.586e-9, 6.762e-9), (6.586e-9, 6.763e-9)],
    [(6.696e-9, 6.982e-9), (6.703e-9, 6.990e-9), (6.704e-9, 6.990e-9)],
    [(4.187e-10, 6.241e-10), (4.513e-10, 6.273e-10), (4.540e-10, 6.228e-10)],
    [(7.081e-9, 7.243e-9), (7.099e-9, 7.261e-9), (7.099e-9, 7.258e-9)],
    [(3.572e-9, 3.810e-9), (3.575e-9, 3.811e-9), (3.575e-9, 3.811e-9)],
    [(2.068e-9, 2.124e-9), (2.074e-9, 2.166e-9), (2.075e-9, 2.163e-9)],
    [(4.849e-9, 6.045e-9), (4.852e-9, 6.053e-9), (4.852e-9, 6.054e-9)],
    [(1.771e-8, 1.808e-7), (1.758e-8, 1.810e-7), (1.757e-8, 1.810e-7)],
    [(5.635e-10, 8.878e-10), (5.663e-10, 8.781e-10), (5.516e-10, 7.103e-10)],
    [(4.433e-9, 1.196e-7), (4.438e-9, 1.197e-7), (4.438e-9, 1.198e-7)],
    [(4.267e-9, 1.041e-7), (4.275e-9, 1.042e-7), (4.276e-9, 1.042e-7)],
    [(4.186e-9, 4.293e-9), (4.237e-9, 4.315e-9), (4.244e-9, 4.322e-9)],
    [(1.371e-9, 1.415e-9), (1.373e-9, 1.418e-9), (1.373e-9, 1.418e-9)],
    [(3.670e-9, 4.650e-8), (3.673e-9, 4.655e-8), (3.674e-9, 4.655e-8)],
    [(8.782e-10, 1.588e-9), (8.917e-10, 1.359e-9), (9.036e-10, 1.359e-9)],
    [(5.258e-9, 6.875e-9), (5.261e-9, 6.877e-9), (5.261e-9, 6.876e-9)],
    [(7.334e-10, 1.090e-7), (7.326e-10, 1.091e-7), (7.323e-10, 1.091e-7)],
    [(7.757e-9, 7.921e-9), (7.783e-9, 7.928e-9), (7.785e-9, 7.933e-9)],
];

#[test]
#[cfg_attr(debug_assertions, ignore = "24 boards of 0.3 to 0.5 s against 1 us runs: about 10 min in debug (11 s a board), 56 s in release")]
fn a_555_where_the_held_lines_bound_binds_meets_r128_and_the_bands_worst_period() {
    // R127 (2) as R128 (a) amends it for the boards where the held drain
    // line's own bound binds (`binding_board`), at host stops of 1 ms, 1/60 s
    // and 100 ms against a run stopping every 1 us: (1) no flip lost or
    // gained; (2) the period, mean over the run and worst single, within the
    // shift a constant RAIL_DRIFT_V rail error would give that board, and
    // within the flat 1e-6 as well (every board measured is); (3) R129: the
    // cadence's worst single period over the set no worse than the 10 uV
    // band's worst over the same set (`BAND_9E9AA01`). The engine is
    // deterministic, so neither side carries run-to-run noise: a rerun gives
    // the same figures to the last digit (CAD-5 reran CAD-4's 72 runs).
    //
    // The tolerance, by hand. The charge phase (output high) runs the timing
    // capacitor from v1 = u/3 to v2 = 2u/3 through RA + RB from the rail u:
    // t_c = (RA + RB) C ln((u - v1)/(u - v2)); the discharge runs it from v2
    // to v1 through RB toward ground: t_d = RB C ln(v2 / v1). A rail error e
    // on the source and both levels together cancels in every ratio and
    // moves neither: the period sees an error only where it falls on some of
    // these and not the others.
    // - On the levels alone (v1 = (u + e)/3, v2 = 2(u + e)/3, source true):
    //   dt_c/de = (RA + RB) C (-(1/3)/(u - u/3) + (2/3)/(u - 2u/3))
    //   = (RA + RB) C (-1/(2u) + 2/u) = 1.5 (RA + RB) C / u; t_d, a ratio of
    //   the levels, does not move.
    // - On the source alone (levels true): dt_c/de = (RA + RB) C (1/(u -
    //   u/3) - 1/(u - 2u/3)) = (RA + RB) C (1.5/u - 3/u) = -1.5 (RA + RB) C
    //   / u; t_d runs toward ground and does not move.
    // Either way |dP/de| = 1.5 (RA + RB) C / u, and the tolerance relative
    // to the period is 1.5 (RA + RB) C RAIL_DRIFT_V / (u P), with u the 1 us
    // run's mean rail at the host stops and P its mean period. Board 0: RA
    // 1031, RB 3778, C 4.418 uF, (RA + RB) C = 21.25 ms; u 4.319 V, P 26.30
    // ms: 1.5 x 21.25e-3 x 1e-5 / (4.319 x 26.30e-3) = 2.81e-6. Over the set
    // 2.8e-6 to 5.9e-6. (An error a solve at each flip resets is not
    // constant: carried on source and levels through one charge phase from a
    // true start it moves t_c by 0.5 (RA + RB) C e / u and the discharge
    // after it by RB C e / u, on the levels alone by 2 (RA + RB) C e / u and
    // RB C e / u, at most twice the constant form. Measured, every board is
    // about 100 times inside the constant form, so the choice decides
    // nothing here.)
    //
    // Measured (CAD-4, rerun by CAD-5 to the last digit): all flips kept at
    // every cadence; the cadence's worst single period 4.84e-8 (board 14 at
    // 1/60 s), the band's 1.81e-7 (board 13); worst means 4.26e-8 and
    // 1.77e-8. Board by board the cadence is worse on 42 of the 72 pairs
    // (board 14: 4.84e-8 against 8.8e-10), better on the rest (boards 13,
    // 15, 16, 22: 6e-9 to 1.2e-8 against 1e-7 to 1.8e-7); the band is the
    // same at every host cadence to three digits, the cadence varies up to
    // 4 times with it (board 14: 1.03e-8 at 1 ms, 4.84e-8 at 1/60 s).
    let hosts = [1e-3, 1.0 / 60.0, 0.1];
    let band_worst = BAND_9E9AA01.iter().flatten().map(|b| b.1).fold(0.0f64, f64::max);
    let (mut worst_mean, mut worst_single, mut at) = (0.0f64, 0.0f64, (0u64, 0.0f64));
    let mut worse_than_band = 0usize;
    eprintln!("board host     P (s)     u (V)  tol 10uV   | cadence mean  worst     | band mean     worst");
    for seed in 0..24u64 {
        let (p, t_end, rc_charge) = binding_board(seed);
        let st = stops(1e-6, t_end);
        let mut e = Engine::load(&p).unwrap();
        e.trace_enable(true);
        let (mut fine, mut usum) = (Vec::new(), 0.0);
        for &t in &st {
            e.advance(t).unwrap();
            fine.extend(e.trace().chunks(3).filter(|ch| ch[1] as usize == 8).map(|ch| (ch[0], ch[2])));
            e.trace_clear();
            usum += e.voltages()[1];
        }
        let u = usum / st.len() as f64;
        assert!(fine.len() >= 18, "binding board {seed}: {} flips in the 1 us run", fine.len());
        let last = fine.len() - 1 - (fine.len() - 1) % 2;
        let period = (fine[last].0 - fine[0].0) / (last / 2) as f64;
        let tol = 1.5 * rc_charge * crate::rails::RAIL_DRIFT_V / (u * period);
        for (hi, &h) in hosts.iter().enumerate() {
            let got = flips(&p, 8, &stops(h, t_end));
            let m = r127(&got, &fine, 1.0, 100, &|k| k == 0).unwrap_or_else(|e| panic!("binding board {seed} at host {h:e}: {e}"));
            let band = BAND_9E9AA01[seed as usize][hi];
            eprintln!("{seed:>5} {h:<8.5} {period:.3e} {u:.3} {tol:.3e} | {:.3e} {:.3e} | {:.3e} {:.3e}{}", m.mean_period, m.worst_period, band.0, band.1, if m.worst_period > band.1 { "  (cadence worse)" } else { "" });
            assert!(m.mean_period <= tol && m.worst_period <= tol, "binding board {seed} at host {h:e}: period {:.3e} mean, {:.3e} worst single, over its 10 uV tolerance {tol:.3e}", m.mean_period, m.worst_period);
            assert!(m.mean_period <= 1e-6 && m.worst_period <= 1e-6, "binding board {seed} at host {h:e}: period {:.3e} mean, {:.3e} worst single, over 1e-6", m.mean_period, m.worst_period);
            worse_than_band += usize::from(m.worst_period > band.1);
            worst_mean = worst_mean.max(m.mean_period);
            if m.worst_period > worst_single {
                (worst_single, at) = (m.worst_period, (seed, h));
            }
        }
    }
    eprintln!("binding boards: cadence worst single {worst_single:.3e} (board {} at host {:e}), worst mean {worst_mean:.3e}; the band (9e9aa01) worst single {band_worst:.3e}; the cadence worse on {worse_than_band} of 72", at.0, at.1);
    assert!(worst_single <= band_worst, "the cadence's worst single period over the binding boards {worst_single:.3e} (board {} at host {:e}) against the 10 uV band's {band_worst:.3e}", at.0, at.1);
}

#[test]
fn n20_an_owed_rail_slope_reads_what_its_rail_loop_left_bit_for_bit() {
    // N20 item 2 (N18V finding 2): R165's rail slope is owed at each rail
    // loop and computed at its first read, from the state as it is then.
    // EDGE2 plans a watching hub partition's trial again after the rail
    // loop (`handle_dynamic_event_with`), and a gate chase holds the rail's
    // ICs after it (`hold_on_rail`): both write what the slope reads before
    // the publish reads it, so each first seals the slope the rail loop
    // left (`seal_rail_slope`). The astable above (its LED load) on the cell
    // with a 10 uF rail capacitor, forced stepped, at 1 us and 10 us host
    // stops to 6 ms (four periods): every published value bit for bit what
    // the eager slope (N17's, computed at each rail loop:
    // `RAIL_SLOPE_EAGER`) publishes. With the seals off a debug build counts
    // the reads that found another slope than their rail loop's.
    // BATRAIL22 (ruling 2): on a cell of r = 0, the one cell whose rail nothing models between its solves since R124 (a capped cell of r > 0 rides the rail segment and owes no slope; the slope is then the drain's dE/dt).
    let mut d = astable(0.0, 2e-5, 0.9, Some(400.0), true);
    d.push(c(9, 1, 0, 10e-6));
    let mut p = prog(7, d);
    p.options.force_stepped = true;
    let run = |host: f64, eager: bool, seal: bool| {
        super::hub::RAIL_SLOPE_EAGER.with(|c| c.set(eager));
        super::hub::RAIL_SLOPE_NO_SEAL.with(|c| c.set(!seal));
        super::hub::RAIL_SLOPE_READS.with(|c| c.set([0; 5]));
        super::hub::RAIL_SLOPE_STALE.with(|c| c.set(0));
        let mut e = Engine::load(&p).unwrap();
        let mut out = Vec::new();
        for t in stops(host, 6e-3) {
            let r = e.advance(t);
            out.push((t, r.is_ok(), e.voltages().iter().chain(e.currents()).map(|x| x.to_bits()).collect::<Vec<_>>()));
            if r.is_err() {
                break;
            }
        }
        super::hub::RAIL_SLOPE_EAGER.with(|c| c.set(false));
        super::hub::RAIL_SLOPE_NO_SEAL.with(|c| c.set(false));
        (out, super::hub::RAIL_SLOPE_READS.with(|c| c.get()), super::hub::RAIL_SLOPE_STALE.with(|c| c.get()))
    };
    let differ = |a: &[(f64, bool, Vec<u64>)], b: &[(f64, bool, Vec<u64>)]| a.iter().zip(b).filter(|(a, b)| a.2 != b.2).count();
    for host in [1e-6, 1e-5] {
        let (eager, ..) = run(host, true, true);
        let (lazy, cl, stale) = run(host, false, true);
        let (open, _, stale_open) = run(host, false, false);
        println!(
            "N20 item 2 host {host:e}: {} stops; lazy slope reads {cl:?}, stale reads {stale}; seals off: stale reads {stale_open}, {} stops off the eager run",
            lazy.len(),
            differ(&eager, &open)
        );
        assert!(cl[0] > 0, "the lazy run reads the slope: {cl:?}");
        assert_eq!(stale, 0, "host {host:e}: a sealed run read a stale slope");
        assert_eq!(eager.len(), lazy.len());
        for (a, b) in eager.iter().zip(&lazy) {
            assert!(a.1 && b.1, "at {:e}: an advance failed", a.0);
            assert!(a.2 == b.2, "host {host:e} at {:e}: the lazy slope published other values than the eager one", a.0);
        }
    }
}

/// A bench supply from `pos` to ground (CV `v`, limit `i_limit`).
fn psu(ci: usize, pos: usize, v: f64, i_limit: f64) -> Device {
    dev(kinds::BENCH_PSU, ci, &[pos, 0], vec![v, i_limit], vec![])
}

fn inductor(ci: usize, a: usize, b: usize, l: f64) -> Device {
    dev(kinds::INDUCTOR, ci, &[a, b], vec![l, 0.0, 0.0], vec![])
}

/// Runs `p` at host stops every `host` to `t_end` with the rail slope eager
/// (N17's twin), lazy and sealed, and lazy with every seal off: each run's
/// published values, the lazy run's slope census and each lazy run's stale
/// reads (a read whose slope was not its rail loop's; debug builds only).
#[allow(clippy::type_complexity)]
fn slope_runs(p: &Program, host: f64, t_end: f64, edit: Option<(f64, (u32, u32, f64))>) -> [(Vec<(f64, bool, Vec<u64>)>, [u64; 5], u64); 3] {
    let run = |eager: bool, seal: bool| {
        super::hub::RAIL_SLOPE_EAGER.with(|c| c.set(eager));
        super::hub::RAIL_SLOPE_NO_SEAL.with(|c| c.set(!seal));
        super::hub::RAIL_SLOPE_READS.with(|c| c.set([0; 5]));
        super::hub::RAIL_SLOPE_STALE.with(|c| c.set(0));
        super::hub::RAIL_SLOPE_FRESH_FIRST.with(|c| c.set(0));
        let mut e = Engine::load(p).unwrap();
        let mut out = Vec::new();
        let mut edited = false;
        for t in stops(host, t_end) {
            let r = e.advance(t);
            out.push((t, r.is_ok(), e.voltages().iter().chain(e.currents()).map(|x| x.to_bits()).collect::<Vec<_>>()));
            if r.is_err() {
                break;
            }
            if let Some((at, triple)) = edit.filter(|&(at, _)| !edited && t >= at) {
                edited = true;
                let r = e.set_params(&[triple]);
                out.push((at, r.is_ok(), e.voltages().iter().chain(e.currents()).map(|x| x.to_bits()).collect::<Vec<_>>()));
            }
        }
        super::hub::RAIL_SLOPE_EAGER.with(|c| c.set(false));
        super::hub::RAIL_SLOPE_NO_SEAL.with(|c| c.set(false));
        let mut reads = super::hub::RAIL_SLOPE_READS.with(|c| c.get());
        // The census's last slot is unused; here it carries the first reads
        // `fresh_supply_currents` made.
        assert_eq!(reads[4], 0);
        reads[4] = super::hub::RAIL_SLOPE_FRESH_FIRST.with(|c| c.get());
        (out, reads, super::hub::RAIL_SLOPE_STALE.with(|c| c.get()))
    };
    [run(true, true), run(false, true), run(false, false)]
}

#[test]
fn n21_an_owed_rail_slope_beside_a_bench_supply_reads_what_its_rail_loop_left() {
    // N21 item 1 (a) (N20V): on a board with a bench supply, a publish
    // between host stops judges the supply's current from a copy of the
    // published state with the closed-form nodes moved to `now`
    // (`fresh_supply_currents`); its fixed-pair capacitors may be the first
    // read of the cell's owed rail slope, which `hub_draw_rate` would then
    // read off the copy: the slope is sealed first. Boards: the cell, a
    // 10 uF rail capacitor, every hub partition stepped (an inductor in
    // each), a 5 V supply charging 1 k / 100 nF (tau 100 us, a closed-form
    // partition), whose node a gate on the rail reads (its partition's
    // boundary), the 555 astable's reset on it too in the second. A bench
    // supply with a current limit is a hub candidate and a cell is too, so
    // only an unlimited one (an ideal source, `is_hub_candidate`) can sit
    // beside the cell's rail: the one case where `back_drive` is not empty
    // and the slope is owed (it is owed only on a cell's rail). A 6 V source
    // pushes 0.1 uA into the bench supply, so that only its KCL can judge it
    // (`supply_terms`) and the copy is made.
    let base = |reset_on_rc: bool, forced: bool| {
        let mut d = vec![
            // BATRAIL22 (ruling 2): on a cell of r = 0, the one cell whose rail nothing models between its solves since R124 (a capped cell of r > 0 rides the rail segment and owes no slope; the slope is then the drain's dE/dt).
            cell(0, 0.0, 2e-5, 0.9),
            dev(kinds::NE555, 2, &[1, 0, 3, 4, if reset_on_rc { 14 } else { 1 }, 6, 3, 2], vec![2.0, 18.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0], vec![8.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            inductor(3, 10, 2, 1e-3),
            r(4, 1, 10, 2438.0),
            r(5, 2, 3, 1014.0),
            c(6, 3, 0, 4.68e-7),
            c(7, 6, 0, 1e-8),
            r(8, 4, 5, 35.0),
            inductor(9, 5, 12, 1e-4),
            led(10, 12, 0),
            c(11, 1, 0, 10e-6),
            psu(12, 13, 5.0, 0.0),
            r(13, 13, 14, 1e3),
            c(14, 14, 0, 1e-7),
            gate(15, 14, 15, 0, true, (0.0, 0.0), None, 2.0),
            r(16, 15, 16, 1e4),
            inductor(17, 16, 0, 1e-3),
            dev(kinds::VOLTAGE_SOURCE, 18, &[17, 0], vec![6.0], vec![]),
            r(19, 17, 13, 1e7),
        ];
        d.sort_by_key(|d| d.component_index);
        let mut p = prog(18, d);
        p.options.force_stepped = forced;
        p
    };
    let differ = |a: &[(f64, bool, Vec<u64>)], b: &[(f64, bool, Vec<u64>)]| a.iter().zip(b).filter(|(a, b)| a.2 != b.2).count();
    let mut stale_open = 0;
    for (name, p) in [("gate on the RC", base(false, false)), ("gate and reset on the RC", base(true, false)), ("forced stepped", base(false, true))] {
        for host in [1e-6, 1e-5, 1e-4] {
            let [(eager, ..), (lazy, cl, stale), (open, _, so)] = slope_runs(&p, host, 6e-3, None);
            println!("N21 item 1 (a) {name} host {host:e}: {} stops; lazy slope reads {cl:?} (last: first reads in fresh_supply_currents), stale reads {stale}; seals off: stale reads {so}, {} stops off the eager run", lazy.len(), differ(&eager, &open));
            stale_open += so;
            assert!(cl[0] > 0, "{name}: the lazy run reads the slope: {cl:?}");
            assert!(cl[4] > 0, "{name} host {host:e}: no first read of the slope in fresh_supply_currents: {cl:?}");
            assert_eq!(stale, 0, "{name} host {host:e}: a sealed run read a stale slope");
            assert_eq!(eager.len(), lazy.len());
            for (a, b) in eager.iter().zip(&lazy) {
                assert!(a.1 && b.1, "{name} at {:e}: an advance failed", a.0);
                assert!(a.2 == b.2, "{name} host {host:e} at {:e}: the lazy slope published other values than the eager one", a.0);
            }
        }
    }
    // Measured: hundreds of first reads there on every board and cadence,
    // and with the seals off still no stale one: the copy moves only
    // closed-form nodes, which a stepped hub partition reads only as IC
    // inputs, and an input pin stamps nothing. The seal stands anyway.
    println!("N21 item 1 (a): seals off, {stale_open} stale reads in all");
}

#[test]
fn n21_a_host_edit_after_a_lazy_publish_reads_the_slope_its_rail_loop_left() {
    // N21 item 1 (b) (N20V): a lazy publish leaves the readout owed, and
    // with it the rail slope; a host edit (`set_params`: `live_params`,
    // which `hub_draw_rate` reads, and every power hold dropped) could then
    // move what a later read of the slope reads. The engine prepares the
    // readout at the end of every call, which reads the slope, so the edit
    // finds it read; `apply_params` and `drop_power_holds` seal it anyway
    // (a kernel driven without the engine). The forced-stepped astable with
    // a 10 uF rail capacitor (N20's board), a switch closing 70 ohm beside
    // its 35 ohm LED resistor at 2 ms: lazy == eager bit for bit, before and
    // after.
    // BATRAIL22 (ruling 2): on a cell of r = 0, the one cell whose rail nothing models between its solves since R124 (a capped cell of r > 0 rides the rail segment and owes no slope; the slope is then the drain's dE/dt).
    let mut d = astable(0.0, 2e-5, 0.9, Some(400.0), true);
    d.extend([c(9, 1, 0, 10e-6), r(10, 4, 7, 70.0), dev(kinds::SWITCH, 11, &[7, 5], vec![0.0], vec![])]);
    let mut p = prog(8, d);
    p.options.force_stepped = true;
    let sw = p.devices.iter().position(|d| d.kind == kinds::SWITCH).unwrap() as u32;
    for host in [1e-6, 1e-5] {
        let [(eager, ..), (lazy, cl, stale), (open, _, so)] = slope_runs(&p, host, 4e-3, Some((2e-3, (sw, 0, 1.0))));
        let differ = eager.iter().zip(&open).filter(|(a, b)| a.2 != b.2).count();
        println!("N21 item 1 (b) host {host:e}: {} stops; lazy slope reads {cl:?}, stale reads {stale}; seals off: stale reads {so}, {differ} stops off the eager run", lazy.len());
        assert!(cl[0] > 0, "the lazy run reads the slope: {cl:?}");
        assert_eq!(stale, 0);
        assert_eq!(so, 0, "the engine's prepared readout reads the slope before any host edit");
        assert_eq!(eager.len(), lazy.len());
        for (a, b) in eager.iter().zip(&lazy) {
            assert!(a.1 && b.1, "at {:e}: an advance or the edit failed", a.0);
            assert!(a.2 == b.2, "host {host:e} at {:e}: the lazy slope published other values than the eager one", a.0);
        }
    }
}

#[test]
fn batrail30_a_non_finite_rail_slope_fails_the_call_naming_the_current() {
    // `rail_end_slope` keeps every slope, so a non-finite one must end in an
    // error, not in a published rail-capacitor current. No finite board
    // reaches one; `RAIL_SLOPE_POISON` stands in for it, on n20's r = 0 cell
    // (the one cell whose rail nothing models between its solves).
    for bad in [f64::INFINITY, f64::NAN] {
        let mut d = astable(0.0, 2e-5, 0.9, Some(400.0), true);
        d.push(c(9, 1, 0, 10e-6));
        let mut p = prog(7, d);
        p.options.force_stepped = true;
        let mut e = Engine::load(&p).unwrap();
        super::hub::RAIL_SLOPE_POISON.with(|c| c.set(Some(bad)));
        let got = stops(1e-5, 6e-3).into_iter().find_map(|t| e.advance(t).err());
        super::hub::RAIL_SLOPE_POISON.with(|c| c.set(None));
        let got = got.expect("a non-finite slope went unreported");
        assert_eq!(got.code, crate::error::ERR_SOLVE_FAILED);
        assert!(got.message.contains("published current") && got.message.contains("is not finite"), "{}", got.message);
    }
}
