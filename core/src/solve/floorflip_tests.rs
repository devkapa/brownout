//! FLOORFLIP (R174): a regime crossing that lies inside the first floor step
//! (2 H_MIN = 20 ns) of a step flips at the crossing, not at that floor
//! step's end.
//!
//! 1. A plain lm393 on a 5 V source, IN1- on an RC ramp (1 k, 1 nF from
//!    5 V: tau 1 us), IN1+ on a reference: unit 1 sinks where the ramp
//!    passes the reference by the 1 mV band, at the closed form's
//!    `t* = -tau ln(1 - (vref + HYST) / 5)`. Each reference puts `t*` a few
//!    ns past a host instant (1.2 us), where a step starts. The fine
//!    reference is that closed form (classic at a fine step brackets the
//!    same instant to its step); the flip must land within W0's relative
//!    share (1e-3) of it. Before FLOORFLIP it landed at the floor step's
//!    end: up to 20 ns late, 17x the share.
//! 2. The lm393 sinking its own {9 V, 20 mA} bench supply's rail (HUBREG's
//!    board): the rail charges at 2e6 V/s to the power-on level 1.8 V and
//!    then stays at it (the Filippov slide). Before FLOORFLIP each flip
//!    landed up to a floor step late and the rail swung 1.775-1.830 V.
//! 3. The same board's chatter at the power edge is held (FLOORFLIP2): the
//!    CHATTER hold of a power-edge reversal fitted unit 1's input (the
//!    first boundary, -1.8 V, which no duty moves) instead of the power
//!    edge, so the instant's joint fit released it at once.

use crate::devices::comparator::HYST;
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program, PIN_FLAG_OPEN};
use crate::solve::stepped::{REGIME_HOLD_LOG, REGIME_LOG};

const LM393_PARAMS: [f64; 4] = [2.0, 36.0, 0.016, 0.0];

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn open(node: usize) -> PinRecord {
    PinRecord { node, flags: PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: &[f64]) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params: params.to_vec(), blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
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

const TAU: f64 = 1e-6;

/// Node 1: 5 V (VCC); node 2: the ramp (1 k from 5 V, 1 nF to ground) on
/// IN1-; node 3: `vref` on IN1+; node 4: OUT1, 10 k to 5 V; unit 2 open.
fn ramp_board(vref: f64) -> Program {
    let chip = Device {
        kind: kinds::LM393,
        component_index: 5,
        pins: vec![pin(4), pin(2), pin(3), pin(0), open(5), open(6), open(7), pin(1)],
        params: LM393_PARAMS.to_vec(),
        blob: vec![],
    };
    program(
        8,
        vec![
            dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], &[5.0]),
            dev(kinds::RESISTOR, 1, &[1, 2], &[1e3]),
            dev(kinds::CAPACITOR, 2, &[2, 0], &[1e-9, 0.0, 0.0]),
            dev(kinds::VOLTAGE_SOURCE, 3, &[3, 0], &[vref]),
            dev(kinds::RESISTOR, 4, &[1, 4], &[1e4]),
            chip,
        ],
    )
}

#[test]
fn floorflip_lm393_on_a_ramp_flips_at_its_crossing_inside_the_first_floor_step() {
    // The flip's time is judged twice: against the closed form's crossing
    // within W0 read as time (1e-3 t*, plus the W0 band of the input over
    // the ramp's slope there: R172's tolerance on the reference's input),
    // and, where a host instant reads the core's ramp at 1.2 us, against the
    // core's own crossing (t* plus that ramp's lag, its error over the
    // slope) within 1e-3 t*.
    let (mut worst, mut worst_own): (f64, f64) = (0.0, 0.0);
    let mut bad = Vec::new();
    for delta in [1e-9, 3e-9, 7e-9, 12e-9, 17e-9] {
        let t_star = 1.2e-6 + delta;
        // The ramp passes vref + HYST (where unit 1 sinks) at t*.
        let v_star = 5.0 * (1.0 - (-t_star / TAU).exp());
        let vref = v_star - HYST;
        let slope = 5.0 / TAU * (-t_star / TAU).exp();
        for host in [1e-7, 2e-7, 4e-7, 1.2e-6, 0.0] {
            REGIME_LOG.with(|l| l.borrow_mut().clear());
            let mut e = Engine::load(&ramp_board(vref)).expect("the board loads");
            let mut lag = None;
            run(&mut e, host, 2e-6, |t, e| {
                // The reference holds where the crossing is read (the first
                // steps from the cold start carry the integrator's start-up).
                if t < 1e-6 {
                    return;
                }
                let want = 5.0 * (1.0 - (-t / TAU).exp());
                let v = e.voltages()[2];
                if (t - 1.2e-6).abs() < 1e-12 {
                    lag = Some((want - v) / slope);
                }
                assert!((v - want).abs() <= w0(want), "delta {delta:e} host {host}: the ramp {v} V at {t:e} s, its closed form {want} V");
            });
            let flips = REGIME_LOG.with(|l| l.borrow().clone());
            let first = flips.iter().find(|f| f.1 == 5).unwrap_or_else(|| panic!("delta {delta:e} host {host}: unit 1 sinks: {flips:?}"));
            assert_eq!(first.2, 1, "delta {delta:e} host {host}: unit 1 sinks first: {flips:?}");
            let off = first.0 - t_star;
            let own = lag.map(|l| off - l);
            println!("delta {delta:e} host {host}: sinks {:+.3} ns from t*, {:+.3} ns from the core's own ramp crossing", off * 1e9, own.unwrap_or(f64::NAN) * 1e9);
            worst = worst.max(off.abs() / t_star);
            if off.abs() > 1e-3 * t_star + w0(v_star) / slope {
                bad.push(format!("delta {delta:e} host {host}: {:+.2} ns from t*", off * 1e9));
            }
            if let Some(o) = own {
                worst_own = worst_own.max(o.abs() / t_star);
                if o.abs() > 1e-3 * t_star {
                    bad.push(format!("delta {delta:e} host {host}: {:+.2} ns from the core's own crossing", o * 1e9));
                }
            }
        }
    }
    println!("FLOORFLIP ramp: worst flip offset {worst:e} of t* from the closed form, {worst_own:e} from the core's own ramp");
    assert!(bad.is_empty(), "flips off the crossing: {bad:?}");
}

/// HUBREG's board: rail node 1 (the supply's pos), 10 nF to ground, unit 1
/// with IN1- and OUT1 on the rail, IN1+ on ground, unit 2 open.
#[test]
fn floorflip_lm393_sinking_its_bench_supply_rail_holds_it_at_the_power_on_level() {
    let chip = Device {
        kind: kinds::LM393,
        component_index: 2,
        pins: vec![pin(1), pin(1), pin(0), pin(0), open(2), open(3), open(4), pin(1)],
        params: LM393_PARAMS.to_vec(),
        blob: vec![],
    };
    let p = program(5, vec![dev(kinds::BENCH_PSU, 0, &[1, 0], &[9.0, 0.02]), dev(kinds::CAPACITOR, 1, &[1, 0], &[10e-9, 0.0, 0.0]), chip]);
    let on = 1.8 / 2e6;
    let mut bad = Vec::new();
    for host in [2e-5, 1e-6, 1e-7, 0.0] {
        REGIME_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&p).expect("loads");
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        run(&mut e, host, 20e-6, |t, e| {
            let v = e.voltages()[1];
            if t >= 1.5 * on {
                (lo, hi) = (lo.min(v), hi.max(v));
            }
        });
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        println!("host {host}: the rail after the power-up {lo:.6}-{hi:.6} V, {} flips, first {:?}, last {:?}", flips.len(), flips.first(), flips.last());
        if !(hi - 1.8 <= w0(1.8) && 1.8 - lo <= w0(1.8)) {
            bad.push(format!("host {host}: the rail swings {lo}-{hi} V about the 1.8 V power-on level"));
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

fn bench_board() -> Program {
    let chip = Device {
        kind: kinds::LM393,
        component_index: 2,
        pins: vec![pin(1), pin(1), pin(0), pin(0), open(2), open(3), open(4), pin(1)],
        params: LM393_PARAMS.to_vec(),
        blob: vec![],
    };
    program(5, vec![dev(kinds::BENCH_PSU, 0, &[1, 0], &[9.0, 0.02]), dev(kinds::CAPACITOR, 1, &[1, 0], &[10e-9, 0.0, 0.0]), chip])
}

/// FLOORFLIP2 item 1: on the bench supply's exact hub partition, the lm393's
/// alternation at its power edge (sink at 1.8 V, the rail under the level
/// unpowers it, the supply recharges it) is the CHATTER run, and its hold
/// takes: a duty strictly inside (0, 1) between the sinking regime (1) and
/// the unpowered one (0), logged at a commit.
#[test]
fn floorflip_lm393_power_edge_chatter_on_its_bench_supply_hub_is_held() {
    let p = bench_board();
    let mut bad = Vec::new();
    for host in [1e-7, 0.0] {
        REGIME_HOLD_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&p).expect("loads");
        run(&mut e, host, 2e-6, |_, _| {});
        let holds = REGIME_HOLD_LOG.with(|l| l.borrow().clone());
        let held = holds.iter().find(|h| h.1 == 2 && h.2.duty > 0.0 && h.2.duty < 1.0 && (h.2.regime, h.2.to) != (0, 0) && h.2.regime & h.2.to == 0);
        println!("host {host}: {} hold changes, first held {held:?}", holds.len());
        if held.is_none() {
            bad.push(format!("host {host}: the power-edge chatter is never held: {holds:?}"));
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}
