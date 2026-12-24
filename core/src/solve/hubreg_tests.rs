//! HUBREG (ruling R182 (2)): a regime device on a hub rail (a bench supply's
//! or a battery's rail, solved by the hub's rail loop) loads and runs on the
//! core. Before HUBREG `partition::build` declined it at load
//! (`KERNEL_DECLINE_REGIME`), because only the stepped solver held a regime.
//!
//! 1. The lm393 sinking its own {9 V, 20 mA} bench supply's rail (W3-C4's
//!    chatter board, 7848499): the limit charges 10 nF at 2e6 V/s to the
//!    chip's power-on level (0.9 vcc_min = 1.8 V at 0.9 us, classic's
//!    reference up to there); powered, unit 1 sinks 36 mA through 50 ohm,
//!    past the limit, and releases under the level. Classic stops at the
//!    floor there; the reference after it is the regime's own chatter at the
//!    level (as the 1 kohm board, `w3c5_lm393_on_a_rail_that_powers_up_...`),
//!    with one `rail_ic_power_chatter` record naming the 20 mA limit.
//! 2. A tl431 straight across a battery's rail (REF tied to the cathode): a
//!    shunt regulator on the rail itself, against its closed form.
//! 3. An NPN and a PNP with a pin on a bench supply's rail in CV, against
//!    the same board on an ideal source (the core's own, checked against
//!    section 3.2 by `bjt_tests`).

use crate::devices::shunt_ref::Tl431;
use crate::engine::Engine;
use crate::kinds::{self, battery_param};
use crate::program::{Device, Options, PinRecord, Program, PIN_FLAG_OPEN};
use crate::solve::stepped::{H_MIN, REGIME_HOLD_LOG, REGIME_LOG};

const LM393_PARAMS: [f64; 4] = [2.0, 36.0, 0.016, 0.0];
const HOSTS: [f64; 4] = [2e-5, 1e-6, 1e-7, 0.0];

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn open(node: usize) -> PinRecord {
    PinRecord { node, flags: PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn psu(ci: usize, pos: usize, v: f64, i_limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index: ci, pins: vec![pin(pos), pin(0)], params: vec![v, i_limit], blob: vec![] }
}

fn vsrc(ci: usize, pos: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(0)], params: vec![v], blob: vec![] }
}

fn res(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn cap(ci: usize, a: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(0)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

fn battery(ci: usize, pos: usize, e: f64, r: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_A] = 0.5;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = 1.0;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(0)], params, blob: vec![2.0, 0.0, 0.0, 1.0, e] }
}

/// Steps `e` to `end` at host cadence `host` (0: event to event, at most
/// 1 us apart), calling `each(t, e)` after every advance.
fn run(e: &mut Engine, host: f64, end: f64, mut each: impl FnMut(f64, &mut Engine)) {
    let mut t = e.time();
    while t < end - 1e-15 {
        t = if host > 0.0 { t + host } else { e.next_event_time().min(t + 1e-6).max(t + 1e-9) }.min(end);
        e.advance(t).unwrap_or_else(|err| panic!("host {host}: the advance to {t:e} s failed at {:e} s: {err:?}", e.time()));
        each(t, e);
    }
}

/// The lm393 board: rail node 1 (the supply's pos), 10 nF to ground, unit 1
/// with IN1- and OUT1 on the rail, IN1+ on ground, unit 2 open.
fn lm393_board(feed: Device) -> Program {
    let chip = Device {
        kind: kinds::LM393,
        component_index: 2,
        pins: vec![pin(1), pin(1), pin(0), pin(0), open(2), open(3), open(4), pin(1)],
        params: LM393_PARAMS.to_vec(),
        blob: vec![],
    };
    program(5, vec![feed, cap(1, 1, 10e-9), chip])
}

#[test]
fn hubreg_lm393_sinking_its_own_bench_supply_rail_loads_and_chatters_at_its_power_on_level() {
    let p = lm393_board(psu(0, 1, 9.0, 0.02));
    let on = 1.8 / 2e6;
    for host in HOSTS {
        REGIME_LOG.with(|l| l.borrow_mut().clear());
        REGIME_HOLD_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("host {host}: a regime kernel on a bench supply's rail loads: {err:?}"));
        run(&mut e, host, 20e-6, |t, e| {
            let v = e.voltages()[1];
            // Classic's reference up to the power-on level: 20 mA into 10 nF
            // (the unpowered chip and the shunts draw under 1 nA).
            if t <= 0.95 * on {
                assert!((v - 2e6 * t).abs() <= w0(2e6 * t), "host {host}: the rail {v} V at {t:e} s, classic {} V", 2e6 * t);
            }
            // The stepped solver's own regime rule bounds the overshoot (a
            // crossing nearer a step's start than the floor step flipped at
            // the floor step's end, 2e6 V/s x 20 ns = 40 mV on). FLOORFLIP2:
            // flips are located inside the floor step, and the chip's
            // alternation at the level is the CHATTER run, held: it slides
            // on the level (floorflip_tests hold it within W0 of it).
            assert!(v <= 1.8 + 2e6 * 2.0 * H_MIN * 1.1, "host {host}: the rail {v} V at {t:e} s passes the power-on level");
            if t >= 2e-6 {
                assert!(v >= 1.7, "host {host}: the rail {v} V at {t:e} s falls from the power-on level");
            }
        });
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        // It sinks and releases at the power-on level, then (FLOORFLIP2) the
        // alternation is held there: a duty between sinking and unpowered.
        assert!(flips.len() >= 2, "host {host}: it sinks and releases at the power-on level: {flips:?}");
        let holds = REGIME_HOLD_LOG.with(|l| l.borrow().clone());
        assert!(holds.iter().any(|h| h.1 == 2 && h.2.duty > 0.0 && h.2.duty < 1.0 && h.2.regime & h.2.to == 0), "host {host}: the alternation is held: {holds:?}");
        assert_eq!((flips[0].1, flips[0].2), (2, 1), "host {host}: unit 1 sinks first: {flips:?}");
        // Located, or (a crossing on a host instant: 0.9 us at 1e-7) at the
        // floor step after it.
        assert!(flips[0].0 >= on * (1.0 - 1e-3) && flips[0].0 <= on * (1.0 + 1e-3) + 2.0 * H_MIN, "host {host}: first sinks at {:e} s, want {on:e} s", flips[0].0);
        // classic's warning, once: device 2, code 3, pin -1, since the
        // power-up, the floor 1.8 V, the supply's limit 20 mA, aux 0.
        let recs: Vec<f64> = e.records(1).expect("channel 1").to_vec();
        assert_eq!(recs.len(), 7, "host {host}: one record: {recs:?}");
        assert_eq!((recs[0], recs[1], recs[2], recs[6]), (2.0, 3.0, -1.0, 0.0), "host {host}: {recs:?}");
        assert!(recs[3] >= on * (1.0 - 1e-3) && recs[3] <= on * (1.0 + 1e-3) + 2.0 * H_MIN, "host {host}: since {:e} s, want the power-up at {on:e} s", recs[3]);
        assert_eq!(recs[4], 0.9 * 2.0, "host {host}: the floor");
        assert_eq!(recs[5], 0.02, "host {host}: the supply's limit");
    }
}

/// A snapshot taken mid-chatter restores the held regime: the replay is the
/// run, bit for bit.
#[test]
fn hubreg_lm393_on_a_bench_supply_rail_replays_bit_for_bit_from_a_snapshot() {
    let p = lm393_board(psu(0, 1, 9.0, 0.02));
    let mut e = Engine::load(&p).expect("loads");
    run(&mut e, 1e-7, 3.05e-6, |_, _| {});
    let mid = e.snapshot();
    run(&mut e, 1e-7, 6e-6, |_, _| {});
    let want = e.voltages()[1];
    e.restore(&mid);
    run(&mut e, 1e-7, 6e-6, |_, _| {});
    assert_eq!(e.voltages()[1].to_bits(), want.to_bits(), "the replay from the snapshot");
}

/// An lm393 on a battery's rail, its inputs on a divider of the rail
/// against a 1 V reference: the rail is up (9 V, 10 ohm), the chip powered,
/// IN1+ (3 V) over IN1- (1 V): released, OUT1 pulled to the rail by 10 k.
/// Swap the inputs and it sinks: the rail pull-up's current through 50 ohm.
#[test]
fn hubreg_lm393_powered_from_a_battery_rail_decides_its_output() {
    for (sinking, (inp, inm)) in [(false, (2usize, 3usize)), (true, (3, 2))] {
        let chip = Device {
            kind: kinds::LM393,
            component_index: 5,
            pins: vec![pin(4), pin(inm), pin(inp), pin(0), open(5), open(6), open(7), pin(1)],
            params: LM393_PARAMS.to_vec(),
            blob: vec![],
        };
        // node 2: 3 V from the rail's 9 V divided 2:1 (20k over 10k); node 3: 1 V.
        let p = program(8, vec![battery(0, 1, 9.0, 10.0), res(1, 1, 2, 2e4), res(2, 2, 0, 1e4), vsrc(3, 3, 1.0), res(4, 1, 4, 1e4), chip]);
        for host in HOSTS {
            let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("host {host}: loads: {err:?}"));
            run(&mut e, host, 5e-6, |_, _| {});
            let (u, out) = (e.voltages()[1], e.voltages()[4]);
            if sinking {
                // OUT1 sinks through R_out = max(50, min(1000, u / (4 io_max))).
                let r_out = (u / (4.0 * 0.016)).clamp(50.0, 1000.0);
                let want = u * r_out / (1e4 + r_out);
                assert!((out - want).abs() <= w0(want), "host {host}: sinking OUT1 {out} V, want {want} V (rail {u} V)");
            } else {
                assert!((out - u).abs() <= w0(u), "host {host}: released OUT1 {out} V, the rail {u} V");
            }
        }
    }
}

fn bisect(f: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == (f(hi) > 0.0) { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}

/// A tl431 straight across a battery's rail (REF and cathode on the rail,
/// anode on ground), the battery 5 V behind 100 ohm: the rail settles where
/// the shunt's law takes the battery's current, (5 - u)/100 = I(u) + shunt.
#[test]
fn hubreg_tl431_across_a_battery_rail_regulates_at_its_closed_form() {
    let k = Tl431::from_params(&[25.0]);
    let rshunt = crate::solve::static_part::NODE_RSHUNT_G;
    let law = |v: f64| k.law(v).0 + 1e-12 * v + rshunt * v;
    let p = program(2, vec![battery(0, 1, 5.0, 100.0), Device { kind: kinds::TL431, component_index: 1, pins: vec![pin(1), pin(0), pin(1)], params: vec![25.0], blob: vec![] }]);
    // The battery's E is its OCV at its state of charge, read from the
    // unloaded board's rail.
    let mut idle = Engine::load(&program(2, vec![battery(0, 1, 5.0, 100.0)])).expect("loads");
    idle.advance(1e-6).expect("advances");
    let big_e = idle.voltages()[1];
    let want = bisect(|v| law(v) - (big_e - v) / 100.0, 0.0, big_e);
    assert!((2.45..2.6).contains(&want), "the closed form {want} V");
    for host in HOSTS {
        let mut e2 = Engine::load(&p).expect("a tl431 across a battery's rail loads");
        run(&mut e2, host, 1e-4, |t, e| {
            let v = e.voltages()[1];
            assert!((v - want).abs() <= w0(want), "host {host}: the rail {v} V at {t:e} s, the closed form {want} V");
        });
    }
}

/// An NPN (collector on the rail, base through 100k from it, emitter
/// through 1k to ground) and a PNP (emitter on the rail, base through 100k
/// to ground, collector through 1k to ground) on a {5 V, 100 mA} bench
/// supply in CV: every node as on an ideal 5 V source.
#[test]
fn hubreg_bjts_with_a_pin_on_a_bench_supply_rail_match_the_ideal_source_board() {
    let npn = Device { kind: kinds::BJT_NPN, component_index: 3, pins: vec![pin(1), pin(2), pin(3)], params: vec![1e-14, 100.0, 1.0, 1.0, 1.0, 75.0, 0.0], blob: vec![] };
    let pnp = Device { kind: kinds::BJT_PNP, component_index: 6, pins: vec![pin(5), pin(4), pin(1)], params: vec![1e-14, 100.0, 1.0, 1.0, 1.0, 100.0, 0.0], blob: vec![] };
    let board = |feed: Device| program(6, vec![feed, res(1, 1, 2, 1e5), res(2, 3, 0, 1e3), npn.clone(), res(4, 4, 0, 1e5), res(5, 5, 0, 1e3), pnp.clone()]);
    let mut ideal = Engine::load(&board(vsrc(0, 1, 5.0))).expect("the ideal-source board loads");
    ideal.advance(1e-3).expect("advances");
    let want = ideal.voltages().to_vec();
    assert!(want[3] > 0.5 && want[5] > 0.5, "both conduct: {want:?}");
    for host in HOSTS {
        let mut e = Engine::load(&board(psu(0, 1, 5.0, 0.1))).unwrap_or_else(|err| panic!("host {host}: BJTs on a bench supply's rail load: {err:?}"));
        run(&mut e, host, 1e-3, |_, _| {});
        for n in 1..6 {
            let v = e.voltages()[n];
            assert!((v - want[n]).abs() <= w0(want[n]), "host {host}: node {n} {v} V, the ideal board {} V", want[n]);
        }
    }
}


/// HUBREG2 (ruling R184 (Q1)): a gate whose inputs sit on ground (every
/// output HIGH), 1y on node 2, its other outputs on nodes 3-5 with nothing
/// else on them: a 74LS00 (TTL, 4.75-5.25 V, io_max 8 mA) or a 74HC00
/// (CMOS, 2-6 V, io_max 4 mA), its supply on node 1.
fn gate(hc: bool) -> Device {
    use crate::kinds::ic_param;
    let mut pins = vec![pin(1), pin(0)];
    pins.extend([0usize, 0, 2, 0, 0, 3, 0, 0, 4, 0, 0, 5].iter().map(|&n| pin(n)));
    let mut params = vec![0.0; ic_param::COUNT];
    if hc {
        params[ic_param::VCC_MIN] = 2.0;
        params[ic_param::VCC_MAX] = 6.0;
        params[ic_param::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
        params[ic_param::IO_MAX] = 0.004;
    } else {
        params[ic_param::VCC_MIN] = 4.75;
        params[ic_param::VCC_MAX] = 5.25;
        params[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
        params[ic_param::VIL_FIXED] = 1.0;
        params[ic_param::VIL] = 0.8;
        params[ic_param::VIH_FIXED] = 1.0;
        params[ic_param::VIH] = 2.0;
        params[ic_param::IO_MAX] = 0.008;
    }
    params[ic_param::NOMINAL] = 5.0;
    params[ic_param::DELAY] = 10e-9;
    let mut blob = vec![0.0];
    blob.extend((0..12).map(|i| if i % 3 == 2 { 0.0 } else { kinds::PIN_FLOATING_INPUT as f64 }));
    Device { kind: if hc { kinds::IC_74HC00 } else { kinds::IC_74LS00 }, component_index: 1, pins, params, blob }
}

/// An lm393 powered from node 9 (a hub's rail), unit 1 sinking OUT1 (node 6)
/// through 10 kohm from the rail, unit 2's output open.
fn rail_lm393(ci: usize) -> [Device; 2] {
    [
        Device { kind: kinds::LM393, component_index: ci, pins: vec![pin(6), pin(9), pin(0), pin(0), pin(0), pin(9), open(7), pin(9)], params: LM393_PARAMS.to_vec(), blob: vec![] },
        res(ci + 1, 9, 6, 1e4),
    ]
}

/// `gate(hc)` fed from an ideal `e` through 5 ohm (node 8 to its supply,
/// node 1: a series-fed supply in a partition of its own, R113 (3)), 1y
/// into 1 kohm; a hub (`feed`) on node 9 with 100 nF, and with `lm393` an
/// lm393 on that rail: the regime kind that puts the hub in exact mode
/// (partition.rs, `regime_on_rail`).
fn gate_board(hc: bool, e: f64, feed: Device, lm393: bool) -> Program {
    let mut devices = vec![feed, gate(hc), res(2, 2, 0, 1e3), cap(3, 9, 100e-9), vsrc(4, 8, e), res(5, 8, 1, 5.0)];
    if lm393 {
        devices.extend(rail_lm393(6));
    }
    Program { carry: Vec::new(), node_count: 10, options: Options::default(), digital_slot_count: 4, channel_slot_count: 0, devices }
}

/// The gate's power floor and its powered 1y current at it: R_out =
/// floor / (4 io_max) into 1 kohm (classic's output stage, ruling R92's hand
/// values in `rail_tests`).
fn gate_floor(hc: bool) -> (f64, f64) {
    let (floor, io_max) = if hc { (0.9 * 2.0, 0.004) } else { (0.9 * 4.75, 0.008) };
    (floor, floor / (floor / (4.0 * io_max) + 1e3))
}

/// Ruling R184 (Q1): an lm393 on a hub's rail puts the whole board in exact
/// mode, which before HUBREG2 turned every chip's slide off (solve/mod.rs
/// `slide_ok`, the `t.exact` term). A 74LS00 or a 74HC00 starving on a
/// series-fed supply elsewhere on that board was then held off with no
/// warning; it slides along its power floor (ruling R92, R113 (3)) and
/// latches classic's `rail_ic_power_chatter` (R89), as the same board
/// without the lm393 does. By hand: the feed delivers (E - floor) / 5 ohm,
/// 0.8 mA, at the floor, all of it through 1y, so 1y's mean is 0.8 V.
#[test]
fn hubreg2_a_starving_gate_on_a_board_an_lm393_forces_exact_slides_along_its_floor_and_warns() {
    for hc in [false, true] {
        let (floor, i_on) = gate_floor(hc);
        let e = floor + 0.004;
        let i_feed = (e - floor) / 5.0;
        assert!(i_feed < i_on, "the feed {i_feed} A starves the gate's {i_on} A at its floor");
        let want_1y = 1e3 * i_feed;
        for (bench, feed) in [(false, battery(0, 9, 9.0, 1.0)), (true, psu(0, 9, 9.0, 0.1))] {
            let name = format!("{} beside an lm393 on a {} rail", if hc { "74HC00" } else { "74LS00" }, if bench { "bench supply's" } else { "battery's" });
            let mut control = Engine::load(&gate_board(hc, e, feed.clone(), false)).expect("the control loads");
            control.advance(1e-3).expect("the control advances");
            let ctl = control.voltages().to_vec();
            let ctl_recs = control.records(1).expect("channel 1").to_vec();
            assert_eq!(ctl_recs.len(), 7, "{name}: the control's one record: {ctl_recs:?}");
            for host in HOSTS {
                let mut eng = Engine::load(&gate_board(hc, e, feed.clone(), true)).unwrap_or_else(|err| panic!("{name}, host {host}: loads: {err:?}"));
                run(&mut eng, host, 1e-3, |_, _| {});
                let v = eng.voltages().to_vec();
                assert!((v[1] - floor).abs() <= w0(floor), "{name}, host {host}: the supply {} V, the floor {floor} V", v[1]);
                assert!((v[2] - want_1y).abs() <= w0(want_1y), "{name}, host {host}: 1y {} V, by hand {want_1y} V", v[2]);
                for n in [1, 2] {
                    assert!((v[n] - ctl[n]).abs() <= w0(ctl[n]), "{name}, host {host}: node {n} {} V, without the lm393 {} V", v[n], ctl[n]);
                }
                // The lm393 sinks OUT1 through R_out = max(50, min(1000, u / (4 io_max))).
                let r_out = (v[9] / (4.0 * 0.016)).clamp(50.0, 1000.0);
                let out = v[9] * r_out / (1e4 + r_out);
                assert!((v[6] - out).abs() <= w0(out), "{name}, host {host}: the lm393 sinks OUT1: {} V, by hand {out} V", v[6]);
                let recs: Vec<f64> = eng.records(1).expect("channel 1").to_vec();
                assert_eq!(recs.len(), 7, "{name}, host {host}: one record: {recs:?}");
                assert_eq!(recs[..3], [1.0, 3.0, -1.0], "{name}, host {host}: the gate's rail_ic_power_chatter: {recs:?}");
                assert_eq!((recs[4], recs[6]), (floor, 0.0), "{name}, host {host}: {recs:?}");
                assert!(recs[5].is_nan(), "{name}, host {host}: a series feed names no limit: {recs:?}");
                assert_eq!(recs[3], ctl_recs[3], "{name}, host {host}: since, as without the lm393");
            }
        }
    }
}

/// HUBREG2 (open, N1V item 1): a chip whose supply is the rail an lm393
/// also sits on shares the rail's partition with the lm393, and a kernel
/// beside a chip whose supply moves has no two-state view yet, so the board
/// declines at load (`KERNEL_DECLINE_SLIDING`; the app runs it on classic),
/// even where no slide is needed (a 74HC00 on a {5 V, 100 mA} bench supply).
/// Pins the decline until the kernel two-state view is built.
#[test]
fn hubreg2_a_gate_and_an_lm393_on_one_hub_rail_decline_until_a_kernel_has_a_two_state_view() {
    for feed in [psu(0, 1, 5.0, 0.1), battery(0, 1, 5.0, 1.0)] {
        let mut g = gate(true);
        g.component_index = 1;
        let lm = Device { kind: kinds::LM393, component_index: 4, pins: vec![open(6), pin(1), pin(0), pin(0), pin(0), pin(1), open(7), pin(1)], params: LM393_PARAMS.to_vec(), blob: vec![] };
        let p = Program { carry: Vec::new(), node_count: 8, options: Options::default(), digital_slot_count: 4, channel_slot_count: 0, devices: vec![feed, g, res(2, 2, 0, 1e3), cap(3, 1, 100e-9), lm] };
        match Engine::load(&p) {
            Err(err) => assert!(err.message.contains(crate::partition::KERNEL_DECLINE_SLIDING), "{err:?}"),
            Ok(_) => panic!("loads: the kernel two-state view is built, so this test should now compare against classic"),
        }
    }
}

/// HUBREG2 item 6: an lm393 on a {5 V, 100 mA} bench supply's rail in CV,
/// IN1+ a 0-5 V 100 kHz clock, IN1- at 2.5 V (10k:10k from the rail), OUT1
/// pulled up 10 kohm to the rail: every node at every host instant as on an
/// ideal 5 V source once the limit has charged the rail's 100 nF (the
/// stepped solver's own regime, checked against classic by the W3-C suites).
#[test]
fn hubreg2_an_lm393_switched_by_a_clock_on_a_bench_supply_in_cv_matches_the_ideal_source_board() {
    let board = |feed: Device| Program {
        carry: Vec::new(),
        node_count: 8,
        options: Options::default(),
        digital_slot_count: 1,
        channel_slot_count: 0,
        devices: vec![
            feed,
            Device { kind: kinds::CLOCK, component_index: 1, pins: vec![pin(2), pin(0)], params: vec![1e5, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] },
            res(2, 1, 3, 1e4),
            res(3, 3, 0, 1e4),
            res(4, 1, 4, 1e4),
            Device { kind: kinds::LM393, component_index: 5, pins: vec![pin(4), pin(3), pin(2), pin(0), open(5), open(6), open(7), pin(1)], params: LM393_PARAMS.to_vec(), blob: vec![] },
            cap(6, 1, 100e-9),
        ],
    };
    let mut ideal = Engine::load(&board(vsrc(0, 1, 5.0))).expect("the ideal-source board loads");
    for host in [1e-6, 1e-7] {
        let mut e = Engine::load(&board(psu(0, 1, 5.0, 0.1))).unwrap_or_else(|err| panic!("host {host}: loads: {err:?}"));
        let mut i = Engine::load(&board(vsrc(0, 1, 5.0))).expect("loads");
        let (mut hi, mut lo) = (0, 0);
        run(&mut e, host, 50e-6, |t, e| {
            i.advance(t).expect("the ideal board advances");
            // The limit charges the rail's 100 nF at about 1e6 V/s to 5 V
            // by 5 us (the ideal source's is charged at load).
            if t < 10e-6 {
                return;
            }
            for n in 1..5 {
                let (v, want) = (e.voltages()[n], i.voltages()[n]);
                assert!((v - want).abs() <= w0(want), "host {host}: node {n} {v} V at {t:e} s, the ideal board {want} V");
            }
            if e.voltages()[4] > 4.0 { hi += 1 } else { lo += 1 }
        });
        assert!(hi > 10 && lo > 10, "host {host}: OUT1 follows the clock: {hi} high, {lo} low");
    }
    ideal.advance(1e-6).expect("advances");
}

/// HUBREG2 item 4: a fresh engine loaded from the program and restored
/// from a snapshot taken mid-chatter replays the run: every node voltage
/// and device current bit for bit, the warning record, and the regime log
/// and hold logs after the snapshot.
#[test]
fn hubreg2_lm393_on_a_bench_supply_rail_restored_into_a_fresh_engine_replays_every_record() {
    let p = lm393_board(psu(0, 1, 9.0, 0.02));
    let mut e = Engine::load(&p).expect("loads");
    run(&mut e, 1e-7, 3.05e-6, |_, _| {});
    let mid = e.snapshot();
    let log = |from: (usize, usize)| (REGIME_LOG.with(|l| format!("{:?}", &l.borrow()[from.0..])), REGIME_HOLD_LOG.with(|l| format!("{:?}", &l.borrow()[from.1..])));
    let len = || (REGIME_LOG.with(|l| l.borrow().len()), REGIME_HOLD_LOG.with(|l| l.borrow().len()));
    let at = len();
    run(&mut e, 1e-7, 6e-6, |_, _| {});
    let want = (e.voltages().to_vec(), e.currents().to_vec(), e.records(1).expect("channel 1").to_vec(), log(at));
    assert_eq!(want.2.len(), 7, "the warning latched before the snapshot: {:?}", want.2);
    let mut fresh = Engine::load(&p).expect("loads");
    fresh.restore(&mid);
    let at = len();
    run(&mut fresh, 1e-7, 6e-6, |_, _| {});
    let got = (fresh.voltages().to_vec(), fresh.currents().to_vec(), fresh.records(1).expect("channel 1").to_vec(), log(at));
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&got.0), bits(&want.0), "voltages");
    assert_eq!(bits(&got.1), bits(&want.1), "currents");
    assert_eq!(bits(&got.2), bits(&want.2), "the warning record");
    assert_eq!(got.3, want.3, "the regime and hold logs");
}

/// HUBREG2 item 4: a load() edit mid-chatter (a 1 Mohm across the rail
/// added) carries the rail's charge and the lm393's held regime (family 13,
/// carry.rs `kernel_record_regime`): the reloaded board starts at the
/// power-on level and stays there, never recharging from 0 V.
#[test]
fn hubreg2_lm393_on_a_bench_supply_rail_carries_its_held_regime_across_an_edit() {
    let p = lm393_board(psu(0, 1, 9.0, 0.02));
    let mut e = Engine::load(&p).expect("loads");
    run(&mut e, 1e-7, 3.05e-6, |_, _| {});
    let u = e.voltages()[1];
    let carry = e.carry_take().expect("a carry").to_vec();
    let recs = crate::carry::records(&carry).expect("a whole block");
    let r = recs.iter().find(|r| r.family == crate::carry::FAMILY_KERNEL_REGIME && r.device == 2).expect("the lm393's regime record (family 13)");
    let held = crate::carry::kernel_record_regime(kinds::LM393, &r.values).expect("the lm393's own record");
    let mut q = p.clone();
    q.node_count = 5;
    q.devices.push(res(3, 1, 0, 1e6));
    q.carry = carry;
    for host in HOSTS {
        let mut w = Engine::load(&q).unwrap_or_else(|err| panic!("host {host}: the edited board loads: {err:?}"));
        let u0 = w.voltages()[1];
        assert!((u0 - u).abs() <= w0(u), "host {host}: the carried rail {u0} V, before the edit {u} V (held {held:?})");
        let end = w.time() + 5e-6;
        run(&mut w, host, end, |t, w| {
            let v = w.voltages()[1];
            assert!((1.7..=1.8 + 2e6 * 2.0 * H_MIN * 1.1).contains(&v), "host {host}: the rail {v} V at {t:e} s leaves the power-on level");
        });
    }
}

/// HUBREG2 item 5 (review point 6): `regime_on_rail` reads the primary hub's
/// rail only, and partition.rs's debug_assert checks that rail only. A
/// regime kernel on a second section's supply (W3-H) must either step in a
/// partition or decline (`KERNEL_DECLINE_REGIME`), never be read as fixed.
/// Two sections: a 9 V cell on node 1 (to ground), a 5 V cell on node 5
/// returning to an anchor on node 4; the lm393 on either rail, IN1- on it,
/// IN1+ on its return, OUT1 (node 6) pulled up 10 kohm from it: it loads
/// and sinks OUT1 through R_out = max(50, min(1000, u / (4 io_max))) at
/// every host, on either section's rail.
#[test]
fn hubreg2_a_regime_kernel_on_a_second_sections_rail_steps_or_declines() {
    let anchor = Device { kind: kinds::SECTION_ANCHOR, component_index: 3, pins: vec![pin(4)], params: vec![], blob: vec![] };
    let mut b = battery(4, 5, 5.0, 0.2);
    b.pins[1] = pin(4);
    let board = |rail: usize, ret: usize| {
        let lm = Device { kind: kinds::LM393, component_index: 6, pins: vec![pin(6), pin(rail), pin(ret), pin(ret), pin(ret), pin(rail), open(7), pin(rail)], params: LM393_PARAMS.to_vec(), blob: vec![] };
        program(8, vec![battery(0, 1, 9.0, 0.5), res(1, 1, 2, 1e3), cap(2, 2, 1e-6), anchor.clone(), b.clone(), res(5, 5, 4, 100.0), lm, res(7, rail, 6, 1e4)])
    };
    for (rail, ret) in [(1, 0), (5, 4)] {
        for host in HOSTS {
            let mut e = match Engine::load(&board(rail, ret)) {
                Ok(e) => e,
                Err(err) => {
                    assert!(err.message.contains(crate::partition::KERNEL_DECLINE_REGIME), "rail {rail}: {err:?}");
                    continue;
                }
            };
            run(&mut e, host, 1e-4, |_, _| {});
            let v = e.voltages();
            let u = v[rail] - v[ret];
            let r_out = (u / (4.0 * 0.016)).clamp(50.0, 1000.0);
            let want = u * r_out / (1e4 + r_out);
            let out = v[6] - v[ret];
            assert!((out - want).abs() <= w0(want), "rail {rail}, host {host}: OUT1 {out} V, by hand {want} V (supply {u} V)");
        }
    }
}

/// FLOORFLIP3 item 3: classic's `rail_ic_power_chatter` names a bench
/// supply's limit only when the supply sits on the chip's vcc net
/// (sim-engine.ts `_latchPowerChatter`: a part starved on such a rail has
/// the supply at its limit). The lm393 of the board above with OUT1 and
/// IN1- still on the {9 V, 20 mA} rail, so the rail's partition holds it
/// (forced exact), but VCC fed from the rail through 10 ohm (node 5): it
/// alternates at its power-on level as before, and its one record names no
/// limit (`NaN`), as a rail IC fed through a series path. Before FLOORFLIP3
/// the record read the partition (`p == part`) and named 20 mA.
#[test]
fn floorflip3_lm393_fed_through_a_series_part_from_a_bench_supply_rail_names_no_limit() {
    let chip = Device {
        kind: kinds::LM393,
        component_index: 2,
        pins: vec![pin(1), pin(1), pin(0), pin(0), open(2), open(3), open(4), pin(5)],
        params: LM393_PARAMS.to_vec(),
        blob: vec![],
    };
    let p = program(6, vec![psu(0, 1, 9.0, 0.02), cap(1, 1, 10e-9), chip, res(3, 1, 5, 10.0)]);
    for host in HOSTS {
        let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("host {host}: the series-fed lm393 on a bench supply's rail loads: {err:?}"));
        run(&mut e, host, 20e-6, |_, _| {});
        let recs: Vec<f64> = e.records(1).expect("channel 1").to_vec();
        assert_eq!(recs.len(), 7, "host {host}: one record: {recs:?}");
        assert_eq!((recs[0], recs[1], recs[2], recs[6]), (2.0, 3.0, -1.0, 0.0), "host {host}: {recs:?}");
        assert_eq!(recs[4], 0.9 * 2.0, "host {host}: the floor");
        assert!(recs[5].is_nan(), "host {host}: the supply is not on the chip's vcc net, so no limit: {recs:?}");
    }
    // The control: VCC on the rail itself names the limit (the first test).
    let mut e = Engine::load(&lm393_board(psu(0, 1, 9.0, 0.02))).expect("loads");
    run(&mut e, 1e-7, 20e-6, |_, _| {});
    assert_eq!(e.records(1).expect("channel 1")[5], 0.02, "the supply on the vcc net: its limit");
}
