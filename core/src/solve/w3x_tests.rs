//! W3-X: `dcdc_converter` on the core, against closed forms of classic's law
//! (w3-classic-semantics section 14) and PLAN decision 8's UVLO hysteresis,
//! every sample within W0:
//!
//! 1. Legacy converter 12 V -> 5 V into 10 ohm: REG, `Iin = Pout / (eta Vin)`.
//! 2. The same into 2 ohm at a 1 A limit: CC, 2 V, the present-solve `Iin`.
//! 3. The identified buck asked for 20 V from 12 V: DROPOUT at `Vin - 1.5`.
//! 4. Vin 5 V from cold: OFF (under the 7 V turn-on), no output.
//! 5. UVLO hysteresis: a running buck stepped 12 -> 5 V stays on (DROPOUT,
//!    3.5 V); stepped to 1.5 V (under 7 - 5 = 2 V) it turns OFF; back at 5 V
//!    it stays OFF (under the turn-on); at 12 V it runs again.
//! 6. Decision 8, the limited-PSU case (D3): 12 V / 0.2 A bench supply into the
//!    buck driving 10 ohm, which needs 0.245 A at 12 V. Classic has no static
//!    point; here the input sags into the hysteresis band and the buck settles
//!    in DROPOUT at `(V - 1.5)^2 / (10 eta V) = 0.2`, V = 4.159 V, the supply
//!    at its limit; with and without a 100 uF input capacitor.
//! 7. The legacy converter behind the same supply (no DROPOUT, so no point):
//!    a clean lockout cycle, the supply never past its limit, no stall.
//! 8. The same with no input capacitance: the two-state slide on the 2 V
//!    turn-off (W3X6).

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

/// `kinds::DCDC_CONVERTER` (a literal, so the file builds before the kind lands).
const DCDC: u32 = 117;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn w0_i(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];

fn vsrc(component_index: usize, node: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index, pins: vec![pin(node), pin(0)], params: vec![v], blob: vec![] }
}

fn psu(component_index: usize, node: usize, v: f64, limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index, pins: vec![pin(node), pin(0)], params: vec![v, limit], blob: vec![] }
}

fn res(component_index: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn cap(component_index: usize, a: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index, pins: vec![pin(a), pin(0)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

/// `[in+, in-, out+, out-, X]`, params `[vout, eta, iLimit, vinMin, vinMax, vdropout, hysteresis]`.
fn dcdc(component_index: usize, i: usize, o: usize, x: usize, params: [f64; 7]) -> Device {
    Device { kind: DCDC, component_index, pins: vec![pin(i), pin(0), pin(o), pin(0), pin(x)], params: params.to_vec(), blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// Classic's legacy converter (no uid: no DROPOUT) and the identified buck
/// (`dcdc-buck-5v`, vdropout 1.5), the hysteresis at the datasheet's `vout`.
const LEGACY: [f64; 7] = [5.0, 0.85, 2.0, 7.0, 35.0, -1.0, 5.0];
const BUCK: [f64; 7] = [5.0, 0.85, 2.0, 7.0, 35.0, 1.5, 5.0];

fn with(base: [f64; 7], k: usize, v: f64) -> [f64; 7] {
    let mut p = base;
    p[k] = v;
    p
}

/// Source (device 0) on node 1, the converter (device 1) to node 2 (X on 3), the load (device 2) 2 -> 0.
fn board(vin: f64, params: [f64; 7], rl: f64) -> Program {
    program(4, vec![vsrc(0, 1, vin), dcdc(1, 1, 2, 3, params), res(2, 2, 0, rl)])
}

fn reg_of(e: &mut Engine) -> f64 {
    e.device_state(1).expect("the converter's regime")[0]
}

/// Runs `board` at every cadence: node 2 against `vo`, the converter's
/// elementI against `io`, the source's current against `-iin` (from the
/// second sample: the legacy converter's first solve draws the committed 0,
/// as classic's legacy converter's; the core couples it in every solve), and
/// the regime, on every sample.
fn at_six_cadences(name: &str, board: &Program, vo: f64, io: f64, iin: f64, reg: f64) {
    for host in HOST_CADENCES {
        let mut e = Engine::load(board).unwrap_or_else(|err| panic!("{name}: the board loads: {err:?}"));
        let mut t = 0.0;
        for n in 0..10 {
            t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
            e.advance(t).expect("advances");
            let v = e.voltages()[2];
            assert!((v - vo).abs() <= w0(vo), "{name}, host {host}: out {v} V at {t:e}, the closed form {vo} V");
            let i = e.currents()[1];
            assert!((i - io).abs() <= w0_i(io), "{name}, host {host}: elementI {i:e} at {t:e}, the closed form {io:e}");
            let is = e.currents()[0].abs();
            if n > 0 {
                assert!((is - iin).abs() <= w0_i(iin), "{name}, host {host}: input {is:e} A at {t:e}, the closed form {iin:e}");
            }
            assert_eq!(reg_of(&mut e), reg, "{name}, host {host}: regime at {t:e}");
        }
    }
}

#[test]
fn w3x_legacy_reg_draws_constant_power() {
    at_six_cadences("REG 12 -> 5 V, 10 ohm", &board(12.0, LEGACY, 10.0), 5.0, -0.5, 2.5 / (0.85 * 12.0), 0.0);
}

#[test]
fn w3x_cc_at_the_limit_with_present_solve_input() {
    at_six_cadences("CC 1 A into 2 ohm", &board(12.0, with(LEGACY, 2, 1.0), 2.0), 2.0, -1.0, 2.0 / (0.85 * 12.0), 2.0);
}

#[test]
fn w3x_buck_dropout_cannot_boost() {
    let vo = 12.0 - 1.5;
    at_six_cadences("buck 20 V from 12 V", &board(12.0, with(BUCK, 0, 20.0), 100.0), vo, -vo / 100.0, vo * vo / 100.0 / (0.85 * 12.0), 1.0);
}

#[test]
fn w3x_off_under_the_turn_on() {
    at_six_cadences("Vin 5 V from cold", &board(5.0, BUCK, 10.0), 0.0, 0.0, 0.0, 3.0);
}

/// Steps the source of `board` to `vin` and runs 5 ms.
fn step_to(e: &mut Engine, t: &mut f64, vin: f64) {
    e.set_params(&[(0, 0, vin)]).expect("live param");
    for _ in 0..5 {
        *t += 1e-3;
        e.advance(*t).expect("advances");
    }
}

#[test]
fn w3x_uvlo_hysteresis() {
    let mut e = Engine::load(&board(12.0, BUCK, 10.0)).expect("loads");
    let mut t = 0.0;
    step_to(&mut e, &mut t, 12.0);
    assert_eq!(reg_of(&mut e), 0.0, "running at 12 V");
    // In the band (2 V turn-off .. 7 V turn-on): a running buck stays on, in DROPOUT.
    step_to(&mut e, &mut t, 5.0);
    assert_eq!(reg_of(&mut e), 1.0, "a running buck at 5 V");
    let v = e.voltages()[2];
    assert!((v - 3.5).abs() <= w0(3.5), "DROPOUT output {v} V at 5 V in, want 3.5 V");
    step_to(&mut e, &mut t, 1.5);
    assert_eq!(reg_of(&mut e), 3.0, "under the 2 V turn-off");
    assert!(e.voltages()[2].abs() <= w0(0.0) && e.currents()[1].abs() <= 1e-9, "no output when OFF");
    step_to(&mut e, &mut t, 5.0);
    assert_eq!(reg_of(&mut e), 3.0, "a locked-out buck stays OFF under the 7 V turn-on");
    step_to(&mut e, &mut t, 12.0);
    assert_eq!(reg_of(&mut e), 0.0, "back on at 12 V");
    assert!((e.voltages()[2] - 5.0).abs() <= w0(5.0));
}

/// 12 V / 0.2 A bench supply (device 0) on node 4 behind 0.1 ohm (device 3)
/// to node 1, the converter (device 1) to node 2 (X on 3), 10 ohm (device 2),
/// and optionally `cin` on node 1 (device 4).
fn limited(params: [f64; 7], cin: Option<f64>) -> Program {
    let mut d = vec![psu(0, 4, 12.0, 0.2), dcdc(1, 1, 2, 3, params), res(2, 2, 0, 10.0), res(3, 4, 1, 0.1)];
    if let Some(c) = cin {
        d.push(cap(4, 1, c));
    }
    program(5, d)
}

/// The supply's current, positive delivering.
fn supply_current(e: &Engine) -> f64 {
    e.currents()[0].abs()
}

#[test]
fn w3x_limited_psu_buck_reaches_its_dropout_operating_point() {
    // (V - 1.5)^2 = 0.2 * 10 * 0.85 * V: V^2 - 4.7 V + 2.25 = 0.
    let vin = (4.7 + (4.7f64 * 4.7 - 9.0).sqrt()) / 2.0;
    let vo = vin - 1.5;
    for cin in [None, Some(100e-6)] {
        for host in HOST_CADENCES {
            let mut e = Engine::load(&limited(BUCK, cin)).unwrap_or_else(|err| panic!("loads: {err:?}"));
            let mut t = 0.0;
            // 50 ms: the 100 uF input capacitor's discharge to the point
            // (about 4 ms at 0.25 A net) and its settling inside W0.
            for n in 0..10_000 {
                t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
                e.advance(t).unwrap_or_else(|err| panic!("cin {cin:?}, host {host}: advances at {t:e}: {err:?}"));
                let is = supply_current(&e);
                assert!(is <= 0.2 + w0_i(0.2), "cin {cin:?}, host {host}: the supply delivers {is} A past its 0.2 A limit at {t:e}");
                if t >= 0.05 || (n >= 20 && host >= 0.1) {
                    break;
                }
            }
            let (v1, v2) = (e.voltages()[1], e.voltages()[2]);
            assert!((v1 - vin).abs() <= w0(vin), "cin {cin:?}, host {host}: input {v1} V at {t:e}, the operating point {vin} V");
            assert!((v2 - vo).abs() <= w0(vo), "cin {cin:?}, host {host}: output {v2} V, want {vo} V");
            assert!((supply_current(&e) - 0.2).abs() <= w0_i(0.2), "cin {cin:?}, host {host}: the supply at its limit");
            assert_eq!(reg_of(&mut e), 1.0, "cin {cin:?}, host {host}: DROPOUT");
        }
    }
}

#[test]
fn w3x_limited_psu_legacy_locks_out_cleanly() {
    // No DROPOUT: constant power all the way down, so no point with the part
    // on; it must lock out under 2 V, recover at 7 V, never pull the supply
    // past its limit and never stall. With the input capacitor that is a
    // relaxation cycle (the capacitor falls to 2 V, charges back to 7 V).
    legacy_cycle(Some(100e-6));
}

/// 8. W3X6: the legacy converter behind the 12 V / 0.2 A supply with no input
///    capacitance. The lock-out cycle has no time scale (on at the setpoint,
///    the limit collapses the input to the 2 V turn-off, off, back at 12 V at
///    once), so the core takes its Filippov average, the two-state slide
///    (R113, W3-G2's hold): REG held with OFF, the input on the turn-off, the
///    supply at its limit and the on share `a` where the averaged draw
///    `vout |x| / (eta V_i)` (OFF draws nothing, and `x = a x_on`) meets it:
///    `a vout^2 / (10 eta 2) = 0.2`, a = 0.136, the output `a vout`.
#[test]
fn w3x_limited_psu_legacy_no_cin_slides_on_its_turn_off() {
    let a = 0.2 * 10.0 * 0.85 * 2.0 / 25.0;
    for host in HOST_CADENCES {
        let mut e = Engine::load(&limited(LEGACY, None)).unwrap_or_else(|err| panic!("loads: {err:?}"));
        let mut t = 0.0;
        for n in 0..10_000 {
            t = if host > 0.0 { t + host } else { e.next_event_time().min(0.01).max(t + 1e-6) };
            let wall = std::time::Instant::now();
            e.advance(t).unwrap_or_else(|err| panic!("host {host}: advances at {t:e}: {err:?}"));
            if n == 0 {
                eprintln!("host {host}: first advance (to {t:e}) {:.3} s wall", wall.elapsed().as_secs_f64());
            }
            let (is, v1, v2, r) = (supply_current(&e), e.voltages()[1], e.voltages()[2], reg_of(&mut e));
            assert!(is <= 0.2 + w0_i(0.2), "host {host}: the supply delivers {is} A past its limit at {t:e}");
            assert!((v1 - 2.0).abs() <= w0(2.0), "host {host}: input {v1} V at {t:e}, the 2 V turn-off");
            assert!((is - 0.2).abs() <= w0_i(0.2), "host {host}: the supply at {is} A at {t:e}, its 0.2 A limit");
            assert!((v2 - a * 5.0).abs() <= w0(a * 5.0), "host {host}: output {v2} V at {t:e}, the slide's {} V", a * 5.0);
            assert_eq!(r, 0.0, "host {host}: REG held with OFF at {t:e}");
            if t >= 0.02 || (n >= 20 && host >= 0.1) {
                break;
            }
        }
    }
}

fn legacy_cycle(cin: Option<f64>) {
    {
        let mut e = Engine::load(&limited(LEGACY, cin)).expect("loads");
        let mut t = 0.0;
        for _ in 0..200 {
            t += 1e-3;
            e.advance(t).unwrap_or_else(|err| panic!("cin {cin:?}: advances at {t:e}: {err:?}"));
            let is = supply_current(&e);
            assert!(is <= 0.2 + w0_i(0.2), "cin {cin:?}: the supply delivers {is} A past its limit at {t:e}");
            let r = reg_of(&mut e);
            let v1 = e.voltages()[1];
            assert!(r == 3.0 || v1 >= 2.0 - w0(2.0), "cin {cin:?}: running at {v1} V, under the 2 V turn-off, at {t:e}");
            assert!(v1 <= 12.0 + w0(12.0));
        }
    }
}


// W3X4 (orchestrator ruling on f579f98e): the exact mode a dc-dc converter
// asks of a bench PSU is per hub, never per board. A converter whose input a
// hub does not carry (on another hub, or on an island an ideal source feeds)
// must leave that hub's mode, and so every reading of it, bit for bit.

/// Hub B: 9 V / 0.5 A bench supply on node `n` through 100 ohm to node
/// `n + 1`, 10 uF to ground there; devices `c`, `c + 1`, `c + 2`.
fn hub_b(c: usize, n: usize) -> Vec<Device> {
    vec![psu(c, n, 9.0, 0.5), res(c + 1, n, n + 1, 100.0), cap(c + 2, n + 1, 10e-6)]
}

/// Devices 0..4 of `limited(BUCK, None)` on nodes 1..4, the converter
/// (device 1) replaced by a 20 ohm resistor when `with_dcdc` is false.
fn hub_a(with_dcdc: bool) -> Vec<Device> {
    let conv = if with_dcdc { dcdc(1, 1, 2, 3, BUCK) } else { res(1, 1, 0, 20.0) };
    vec![psu(0, 4, 12.0, 0.2), conv, res(2, 2, 0, 10.0), res(3, 4, 1, 0.1)]
}

/// An island an ideal 12 V source feeds (node `n`), the converter (or a
/// 20 ohm resistor) to node `n + 1` (X on `n + 2`), 10 ohm there; devices
/// `c..c + 3`.
fn island(c: usize, n: usize, with_dcdc: bool) -> Vec<Device> {
    let conv = if with_dcdc { dcdc(c + 1, n, n + 1, n + 2, BUCK) } else { res(c + 1, n, 0, 20.0) };
    vec![vsrc(c, n, 12.0), conv, res(c + 2, n + 1, 0, 10.0)]
}

/// Every reading of nodes `nodes` and devices `devs` at every cadence, as
/// bits. The event-driven cadence (host 0) records its times in `ts` when
/// that is empty and replays them otherwise, so a board without the
/// converter is read at the times the converter's events set.
fn readings(board: &Program, nodes: &[usize], devs: &[usize], ts: &mut Vec<f64>) -> Vec<u64> {
    let replay = !ts.is_empty();
    let mut out = Vec::new();
    for host in HOST_CADENCES {
        let mut e = Engine::load(board).unwrap_or_else(|err| panic!("loads: {err:?}"));
        let mut t = 0.0;
        for n in 0..40 {
            t = if host > 0.0 {
                t + host
            } else if replay {
                ts[n]
            } else {
                let t = e.next_event_time().min(0.01).max(t + 1e-6);
                ts.push(t);
                t
            };
            e.advance(t).unwrap_or_else(|err| panic!("host {host}: advances at {t:e}: {err:?}"));
            out.push(t.to_bits());
            out.extend(nodes.iter().map(|&k| e.voltages()[k].to_bits()));
            out.extend(devs.iter().map(|&k| e.currents()[k].to_bits()));
        }
    }
    out
}

/// Bit equality of two `readings`, naming the first sample (cadence, step,
/// slot: 0 the time, then the nodes, then the devices) that differs.
fn same_bits(a: &[u64], b: &[u64], stride: usize, what: &str) {
    if let Some(k) = (0..a.len().max(b.len())).find(|&k| a.get(k) != b.get(k)) {
        let (sample, slot) = (k / stride, k % stride);
        let (a, b) = (a.get(k).map(|&x| f64::from_bits(x)), b.get(k).map(|&x| f64::from_bits(x)));
        panic!("{what}: host {} step {} slot {slot}: {a:?} with the converter, {b:?} without", HOST_CADENCES[sample / 40], sample % 40);
    }
}

#[test]
fn w3x_exact_mode_is_per_hub_two_hubs() {
    // Hub A carries the converter's input; hub B (nodes 5, 6) reads the same
    // bits with the converter there or a resistor in its place, with B's
    // section second and first.
    for b_first in [false, true] {
        let board = |with: bool| {
            let (a, b) = (hub_a(with), hub_b(4, 5));
            let d = if b_first { b.into_iter().chain(a).collect() } else { a.into_iter().chain(b).collect() };
            program(7, d)
        };
        let devs: Vec<usize> = if b_first { vec![0, 1, 2] } else { vec![4, 5, 6] };
        let ts = &mut Vec::new();
        same_bits(&readings(&board(true), &[5, 6], &devs, ts), &readings(&board(false), &[5, 6], &devs, ts), 6, &format!("B first: {b_first}"));
    }
}

#[test]
fn w3x_exact_mode_is_per_hub_island() {
    // A converter on an island an ideal source feeds is on no hub: hub B
    // (nodes 5, 6) reads the same bits with it or a resistor in its place,
    // alone (one hub) and beside hub A (the island rides with section 0).
    for with_a in [false, true] {
        let board = |with: bool| {
            let mut d = if with_a { hub_a(false) } else { (0..4).map(|c| res(c, 0, 0, 1.0)).collect() };
            d.extend(hub_b(4, 5));
            d.extend(island(7, 7, with));
            program(10, d)
        };
        let ts = &mut Vec::new();
        same_bits(&readings(&board(true), &[5, 6], &[4, 5, 6], ts), &readings(&board(false), &[5, 6], &[4, 5, 6], ts), 6, &format!("hub A present: {with_a}"));
    }
}

/// ITEM1B (release blocker 31): `dcOperatingPoint` of the buck edited 12 V
/// -> 5 V reads 3.5 V (classic 0 V). Accepted as the UVLO hysteresis, each
/// condition against the model's own parameters:
/// (a) 5 V lies between the falling threshold `vinMin - hysteresis` = 7 - 5
///     = 2 V and the rising one `vinMin` = 7 V (catalog `dcdc-buck-5v`
///     `vcc_range.min` 7; compile's hysteresis `vout`, TI LM2596 SNVS124G
///     section 8.3.2, Figure 8-4, module text of `devices::dcdc`);
/// (b) a running buck at 5 V input is in DROPOUT, `Vo = Vin - vdropout` =
///     3.5 V: the DC point after the edit and the transient after it agree;
/// (c) a fresh load at 5 V starts OFF: no output at its DC point or in its
///     transient (under the 7 V turn-on).
#[test]
fn item1b_dcdc_dc_point_after_12_to_5_v_is_the_uvlo_band() {
    let m = crate::devices::dcdc::Dcdc::from_params(&BUCK);
    assert_eq!((m.voff, m.von), (2.0, 7.0), "(a) the model's thresholds");
    assert!(m.voff < 5.0 && 5.0 < m.von, "(a) 5 V inside the hysteresis band");
    // 1 in+ (component 0), 2 out+, 3 X; 25 ohm load.
    let at = |vin: f64| program(4, vec![vsrc(0, 1, vin), dcdc(1, 1, 2, 3, BUCK), res(2, 2, 0, 25.0)]);
    let p = at(12.0);
    let mut live = Engine::load(&p).expect("loads");
    let mut running = Engine::load(&p).expect("loads");
    live.advance(0.05).expect("advance");
    running.advance(0.05).expect("advance");
    assert!((live.voltages()[2] - 5.0).abs() <= w0(5.0), "running at 12 V: REG 5 V");
    live.set_params(&[(0, 0, 5.0)]).expect("set_params");
    let op = crate::full::dcop::dc_operating_point(&mut live, &p, None);
    assert!(op.converged);
    let o = live.voltages()[2];
    assert!((o - 3.5).abs() <= w0(3.5), "(b) DC point after 12 -> 5 V: {o} V, want DROPOUT 5 - 1.5 = 3.5 V");
    running.set_params(&[(0, 0, 5.0)]).expect("set_params");
    running.advance(0.1).expect("advance");
    let o = running.voltages()[2];
    assert!((o - 3.5).abs() <= w0(3.5), "(b) running 50 ms after 12 -> 5 V: {o} V, want 3.5 V");
    let p = at(5.0);
    let mut fresh = Engine::load(&p).expect("loads");
    let op = crate::full::dcop::dc_operating_point(&mut fresh, &p, None);
    assert!(op.converged);
    let o = fresh.voltages()[2];
    assert!(o.abs() <= w0(0.0), "(c) fresh DC point at 5 V: {o} V, want OFF (0 V)");
    let mut fresh = Engine::load(&p).expect("loads");
    fresh.advance(0.05).expect("advance");
    let o = fresh.voltages()[2];
    assert!(o.abs() <= w0(0.0), "(c) fresh transient at 5 V: {o} V, want OFF (0 V)");
}
