//! The board as a kernel device (W4-AVR P2): `Family::Avr` in a loaded
//! program, its pins driven and read by the circuit through the engine.

use super::board::{AvrBoard, Stop};
use super::gpio::PinState;
use super::host::CLOCK_HZ;
use super::periph_tests::hex_words;
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

const BLINK: &str = include_str!("../../../../test/sim/engine/__fixtures__/blink.hex");
const PIN_ECHO: &str = include_str!("../../../../test/sim/engine/__fixtures__/pin_echo.hex");

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] }
}

/// An Uno on a 5 V source (node 1, `gnd` the datum), board pin `i` on node
/// `2 + i` with 1 Mohm to ground, D13 loaded by 1 kohm, and D2 behind 1 kohm
/// from a second source on node 22 (device 1, volts param 0).
fn uno(hex: &str) -> Program {
    let mut board = dev(kinds::ARDUINO_UNO, 0, &[1, 0], vec![5.0, 1.0, 0.045]);
    board.pins.extend((0..20).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 21];
    board.blob.extend(hex_words(hex).iter().map(|&w| f64::from(w)));
    let mut devices = vec![board, dev(kinds::VOLTAGE_SOURCE, 1, &[22, 0], vec![0.0]), dev(kinds::VOLTAGE_SOURCE, 2, &[1, 0], vec![5.0])];
    devices.push(dev(kinds::RESISTOR, 3, &[1, 0], vec![5.0 / 0.045]));
    devices.push(dev(kinds::RESISTOR, 4, &[22, 4], vec![1000.0]));
    for i in 0..20 {
        devices.push(dev(kinds::RESISTOR, 5 + i, &[2 + i, 0], vec![if i == 13 { 1000.0 } else { 1e6 }]));
    }
    Program { carry: Vec::new(), node_count: 23, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn d13_high(e: &Engine) -> bool {
    e.voltages()[15] > 2.5
}

#[test]
fn a_board_in_the_kernel_drives_its_pins_at_the_program_s_edge_times() {
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((2.5 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    // The setup's pinMode edge (Input to Low, both read LOW) is at 4 us.
    let edges: Vec<(f64, bool)> = b.take_edges().into_iter().filter(|e| e.pin == 13 && e.cycle > 16_000).map(|e| (e.cycle as f64 / CLOCK_HZ, e.state == PinState::High)).collect();
    assert!(edges.len() >= 4, "blink toggles D13 every 500 ms: {edges:?}");
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    for &(t, high) in &edges {
        e.advance(t - 1e-6).unwrap();
        assert_eq!(d13_high(&e), !high, "before the edge at {t}");
        e.advance(t + 1e-6).unwrap();
        assert_eq!(d13_high(&e), high, "after the edge at {t}");
        // 50 ohm out into 1 kohm.
        let v = e.voltages()[15];
        if high {
            assert!((v - 5.0 * 1000.0 / 1050.0).abs() < 1e-6, "{v}");
        } else {
            assert!(v.abs() < 1e-9, "{v}");
        }
    }
}

#[test]
fn an_outage_stops_the_board_and_its_clock_resumes_at_power_up() {
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(1.2).unwrap();
    // 2.9 V is not above 3 V: the board stops and stamps nothing.
    e.set_params(&[(2, 0, 2.9)]).unwrap();
    e.advance(1.25).unwrap();
    assert!(e.voltages()[15].abs() < 1e-9, "an unpowered board drives nothing");
    e.advance(3.0).unwrap();
    assert!(e.voltages()[15].abs() < 1e-9);
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    // Off from 1.2 to 3.0: the clock lost 1.8 s, so blink's 1.5 s edge comes
    // at 3.3 s.
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((2.0 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let after: Vec<f64> = b.take_edges().into_iter().filter(|x| x.pin == 13 && x.cycle as f64 / CLOCK_HZ > 1.2).map(|x| x.cycle as f64 / CLOCK_HZ + 1.8).collect();
    let t = after[0];
    e.advance(t - 1e-6).unwrap();
    let before = d13_high(&e);
    e.advance(t + 1e-6).unwrap();
    assert_ne!(d13_high(&e), before, "the edge at {t} after the outage");
}

#[test]
fn pin_echo_reads_d2_through_the_circuit_and_echoes_it_on_d13() {
    let mut e = Engine::load(&uno(PIN_ECHO)).unwrap();
    e.advance(0.3).unwrap();
    assert!(!d13_high(&e));
    for (k, &(t, v)) in [(0.3, 5.0), (0.6, 0.0), (0.9, 3.2), (1.2, 2.9), (1.5, 5.0)].iter().enumerate() {
        e.set_params(&[(1, 0, v)]).unwrap();
        // D2's node: the source behind 1 kohm into 1 Mohm; HIGH at >= 3 V.
        let high = v * 1e6 / (1e6 + 1000.0) >= 3.0;
        e.advance(t + 1e-4).unwrap();
        assert_eq!(d13_high(&e), high, "step {k}: D2 at {v} V");
        e.advance(t + 0.3 - 1e-3).unwrap();
        assert_eq!(d13_high(&e), high, "step {k} holds");
    }
}

/// P3-a: a board's power window is the strict 3 V verdict with no ceiling:
/// its floor is the least `f64` above 3.0 (base's `vcc_min * 0.9`, W4AVR-14)
/// and its ceiling infinite, which every edge list skips.
#[test]
fn a_board_s_power_window_is_its_strict_3_v_verdict() {
    let mut board = dev(kinds::ARDUINO_UNO, 0, &[1, 0], vec![5.0, 1.0, 0.045]);
    board.pins.extend((0..20).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 21];
    let ic = crate::digital::IcRecord::from_device(&board);
    let (lo, hi) = crate::digital::levels::power_window(&ic);
    assert_eq!(hi, f64::INFINITY);
    assert!(lo.is_finite() && lo > 3.0 && lo == f64::from_bits(3.0f64.to_bits() + 1));
    assert_eq!(lo, crate::digital::power::BOARD_POWER_FLOOR);
    assert!(!crate::digital::power::powered(&ic, 3.0, 0.0));
    assert!(crate::digital::power::powered(&ic, lo, 0.0));
    // The nearer edge of any finite supply is the floor.
    assert!((1e9f64 - lo).abs() <= (1e9f64 - hi).abs());
}

/// P3-a: a supply ramping up through 3 V (5 V behind 10 ohm into 1 mF, the
/// board's idle load across it) powers the board up at the crossing instant:
/// blink's first D13 edges come that long after the board's own.
#[test]
fn a_supply_ramp_through_3_v_powers_the_board_up_at_the_crossing_instant() {
    let mut p = uno(BLINK);
    // The board's 5v (node 1) is fed by a ramp now, not the fixed source.
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![5.0]);
    p.devices.push(dev(kinds::RESISTOR, 25, &[23, 1], vec![10.0]));
    p.devices.push(dev(kinds::CAPACITOR, 26, &[1, 0], vec![1e-3, 0.0, 0.0]));
    p.node_count = 24;
    let r_idle: f64 = 5.0 / 0.045;
    let v_th = 5.0 * r_idle / (r_idle + 10.0);
    let tau = 10.0 * r_idle / (r_idle + 10.0) * 1e-3;
    let t_up = -tau * (1.0 - 3.0 / v_th).ln();
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((1.2 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let first_high = b.take_edges().into_iter().find(|x| x.pin == 13 && x.state == PinState::High).expect("blink drives D13 HIGH").cycle as f64 / CLOCK_HZ;
    // The instant each first holds, bisected over fresh engines (one
    // advance each, so no step grid lands on it by construction).
    let first = |holds: &dyn Fn(&Engine) -> bool| {
        let (mut a, mut b) = (0.0f64, t_up + first_high + 1e-3);
        while b - a > 1e-10 {
            let m = 0.5 * (a + b);
            let mut e = Engine::load(&p).unwrap();
            e.advance(m).unwrap();
            if holds(&e) { b = m } else { a = m }
        }
        b
    };
    let up = first(&|e| e.voltages()[1] > 3.0);
    // Loose: the engine integrates the RC; the exact claim is the next one.
    assert!((up - t_up).abs() < 1e-3 * t_up, "the RC ramp crosses 3 V at {up}, analytically {t_up}");
    let high = first(&d13_high);
    assert!((high - (up + first_high)).abs() < 1e-9, "blink's first HIGH at {high}: the board's own {first_high} after power-up at {up}");
}

const INT_EDGES: &str = include_str!("../../../../test/sim/engine/__fixtures__/int_edges.hex");

/// P3b: the kernel's crossing watch on an interrupt input. D2 charges
/// through 1 kohm into 1 uF (a Stepped partition) when its source steps to
/// 5 V; INT0 (RISING, empty loop) answers at the 3 V crossing, so D13 rises
/// one ISR latency after it, not at the board's next 1 ms horizon.
#[test]
fn an_int0_input_is_watched_and_interrupts_at_its_crossing() {
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.05).unwrap();
    assert!(!d13_high(&e));
    let t0 = 0.05;
    e.set_params(&[(1, 0, 5.0)]).unwrap();
    // 1 kohm || 1 Mohm into 1 uF, toward 5 V * 1M / (1M + 1k).
    let r: f64 = 1000.0 * 1e6 / (1e6 + 1000.0);
    let v_inf: f64 = 5.0 * 1e6 / (1e6 + 1000.0);
    let cross = t0 - r * 1e-6 * (1.0 - 3.0 / v_inf).ln();
    e.advance(cross - 2e-6).unwrap();
    assert!(!d13_high(&e), "before the crossing at {cross}");
    e.advance(cross + 20e-6).unwrap();
    assert!(d13_high(&e), "the ISR answered the crossing at {cross} within 20 us");
}

/// W4AVR-17 (0b): a crossing just after the sketch enables INT0 is taken
/// at its instant. `attachInterrupt` sets EIMSK at t_w, 2 ms into setup,
/// inside a run-ahead that began with no interrupt input (so no checkpoint);
/// the cap is sized so D2's 3 V crossing is 30 us after t_w. Before the
/// board stopped at that store, the crossing was given where the run-ahead
/// stood, up to a horizon (1 ms) late.
#[test]
fn a_crossing_just_after_int0_is_enabled_is_taken_at_its_instant() {
    // t_w from the program alone, one instruction at a time: the cycle the
    // EIMSK store runs, with the straps (D4, D5) read HIGH as the circuit
    // gives them (35 kohm pull-up against 1 Mohm), so the mode is RISING.
    let mut b = AvrBoard::new(hex_words(INT_EDGES));
    b.set_input(4, true);
    b.set_input(5, true);
    while b.interrupt_inputs() == 0 {
        let end = b.cpu.cycles + 1;
        b.advance(end, false);
        assert!(b.cpu.cycles < (0.01 * CLOCK_HZ) as u64, "INT0 is enabled 2 ms into setup");
    }
    let t_w = b.cpu.cycles as f64 / CLOCK_HZ;
    assert!(t_w > 2e-3 && t_w < 2.2e-3, "{t_w}");
    let r: f64 = 1000.0 * 1e6 / (1e6 + 1000.0);
    let v_inf: f64 = 5.0 * 1e6 / (1e6 + 1000.0);
    let tau = (t_w + 30e-6) / -(1.0 - 3.0 / v_inf).ln();
    let mut p = uno(INT_EDGES);
    p.devices[1].params[0] = 5.0;
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![tau / r, 0.0, 0.0]));
    let cross = t_w + 30e-6;
    let mut e = Engine::load(&p).unwrap();
    e.advance(cross - 2e-6).unwrap();
    assert!(!d13_high(&e), "before the crossing at {cross}");
    e.advance(cross + 20e-6).unwrap();
    assert!(d13_high(&e), "the ISR answered the crossing at {cross} (INT0 enabled at {t_w}) within 20 us");
}

/// W4AVR-16 (0a): a watch change inside an instant that fails is rolled back
/// with it. The board's `watched` goes back with its family; before the fix
/// the solver kept the change, so a rolled-back disable left D2 unwatched
/// while the board believed it watched, and the pin never fired again.
#[test]
fn a_rolled_back_watch_change_puts_the_solver_s_watch_back() {
    use crate::events::DeviceId;
    use crate::solve::PartitionSolver;
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.05).unwrap();
    let s = e.debug_solver_concrete_mut();
    assert!(s.debug_board_watch(4, DeviceId(0)).0, "INT0 enabled watches D2");
    let token = s.begin_instant();
    s.set_board_watches(DeviceId(0), 0);
    assert!(!s.debug_board_watch(4, DeviceId(0)).0);
    s.rollback_instant(token);
    assert!(s.debug_board_watch(4, DeviceId(0)).0, "the rolled-back disable is undone");
    e.set_params(&[(1, 0, 5.0)]).unwrap();
    e.advance(0.06).unwrap();
    assert!(d13_high(&e), "the ISR still answers D2");
}

/// W4AVR-16 (0c): the last board watch leaving a partition takes the
/// suppliers its watches brought. A board's pins share its 5v/gnd partition,
/// so its own watches bring none; the supplier here is planted the way a
/// watch adds one (`add_supply_dependency`), on a forced-stepped RC that is a
/// partition of its own.
#[test]
fn unwatching_a_board_pin_drops_the_supplier_its_watch_added() {
    use crate::events::DeviceId;
    use crate::solve::PartitionSolver;
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    p.node_count = 25;
    p.devices.push(dev(kinds::RESISTOR, 26, &[1, 24], vec![1000.0]));
    p.devices.push(dev(kinds::CAPACITOR, 27, &[24, 0], vec![1e-6, 0.0, 0.0]));
    p.options.force_stepped = true;
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.05).unwrap();
    let s = e.debug_solver_concrete_mut();
    assert_ne!(s.partition_of_node(4), s.partition_of_node(24));
    s.debug_add_supplier(4, 24);
    assert_eq!(s.debug_board_watch(4, DeviceId(0)), (true, 1), "D2 watched, reading node 24's partition");
    s.set_board_watches(DeviceId(0), 0);
    assert_eq!(s.debug_board_watch(4, DeviceId(0)), (false, 0), "no watch, no supplier");
}

/// The reload carry (W4-AVR P3b, item 2): `uno(hex)` loaded at `t` with the
/// records `taken` off another engine.
fn reloaded(hex: &str, t: f64, taken: &[f64]) -> Engine {
    let mut p = uno(hex);
    p.options.start_time = t;
    p.carry = taken.to_vec();
    Engine::load(&p).unwrap()
}

fn d13_trace(e: &mut Engine, from: f64, to: f64) -> Vec<bool> {
    let mut out = Vec::new();
    let mut t = from;
    while t < to {
        e.advance(t).unwrap();
        out.push(d13_high(e));
        t += 0.01;
    }
    out
}

#[test]
fn a_reload_with_the_same_hex_carries_the_running_board() {
    let mut whole = Engine::load(&uno(BLINK)).unwrap();
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    assert_eq!(super::host::carried_held(), 1, "the take stashes the board");
    let mut carried = reloaded(BLINK, 0.73, &taken);
    assert_eq!(super::host::carried_held(), 0, "the load claims it");
    drop(first);
    let want = d13_trace(&mut whole, 0.74, 2.3);
    assert_eq!(d13_trace(&mut carried, 0.74, 2.3), want, "the carried board runs on as the one never reloaded");
    // Cold, the program restarts at the reload: its toggles move by 0.73 s.
    let mut cold = reloaded(BLINK, 0.73, &[]);
    assert_ne!(d13_trace(&mut cold, 0.74, 2.3), want);
}

/// W4AVR-20: a load that fails after it seeded the board (its settle
/// fails: two sources at 1e308 in series make a node non-finite) leaves the
/// board in the store, so a retry with the same records still carries it.
#[test]
fn a_load_that_fails_after_seeding_leaves_the_board_for_a_retry() {
    let mut whole = Engine::load(&uno(BLINK)).unwrap();
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    let mut bad = uno(BLINK);
    bad.options.start_time = 0.73;
    bad.carry = taken.clone();
    bad.node_count = 25;
    bad.devices.push(dev(kinds::VOLTAGE_SOURCE, 25, &[23, 0], vec![1e308]));
    bad.devices.push(dev(kinds::VOLTAGE_SOURCE, 26, &[24, 23], vec![1e308]));
    assert!(Engine::load(&bad).is_err(), "the settle fails");
    assert_eq!(super::host::carried_held(), 1, "the failed load leaves the board in the store");
    let mut carried = reloaded(BLINK, 0.73, &taken);
    assert_eq!(super::host::carried_held(), 0, "the load that commits claims it");
    let want = d13_trace(&mut whole, 0.74, 2.3);
    assert_eq!(d13_trace(&mut carried, 0.74, 2.3), want, "the retry carries the running board");
}

/// W4AVR-20: a cold board on a load at a nonzero start time powers up at
/// that time, as classic's: its `ArduinoMcu` is built at the load with
/// `cpu.cycles` 0 and the next step runs it one step, not the time before
/// the load. So it runs as a board loaded at 0, shifted by the start time.
#[test]
fn a_cold_board_loaded_at_a_start_time_powers_up_then() {
    let mut fresh = Engine::load(&uno(BLINK)).unwrap();
    let mut late = reloaded(BLINK, 0.73, &[]);
    // Samples 3 ms off blink's 12.5 ms grid, so a cycle's rounding cannot move an edge across one.
    assert_eq!(d13_trace(&mut late, 0.733, 2.3), d13_trace(&mut fresh, 0.003, 2.3 - 0.73));
}

#[test]
fn a_reload_with_another_hex_or_no_record_starts_the_board_cold() {
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    let mut other = reloaded(PIN_ECHO, 0.73, &taken);
    let mut cold = reloaded(PIN_ECHO, 0.73, &[]);
    assert_eq!(d13_trace(&mut other, 0.74, 1.5), d13_trace(&mut cold, 0.74, 1.5));
    // A second take drops the first's board; dropping the engine, its own.
    first.carry_take().unwrap();
    assert_eq!(super::host::carried_held(), 1);
    drop(first);
    assert_eq!(super::host::carried_held(), 0, "a take nobody loads is released with its engine");
}

#[test]
fn a_snapshot_restores_the_board_with_the_circuit() {
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(0.37).unwrap();
    let snap = e.snapshot();
    let want = d13_trace(&mut e, 0.38, 1.9);
    e.restore(&snap);
    assert_eq!(d13_trace(&mut e, 0.38, 1.9), want);
    assert_eq!(super::host::carried_held(), 0, "a snapshot stashes nothing");
}

/// W4AVR-25: the board's supply past the ATmega328P's 6.0 V latches
/// `supply_overvoltage` (code 5) on its `5v` (pin 0) with the supply it saw,
/// as classic `_checkMcuSupplyOvervoltage`; it stays latched once the supply
/// comes back down, `reset_failures` clears it, and a supply at or under
/// 6.0 V latches nothing.
#[test]
fn a_supply_past_6_v_latches_supply_overvoltage_until_reset() {
    let failures = |e: &mut Engine| e.records(0).unwrap().to_vec();
    let mut p = uno(BLINK);
    p.devices[2].params[0] = 6.0;
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.01).unwrap();
    assert!(failures(&mut e).is_empty(), "6.0 V is the limit, not past it");
    // The supply source is device 2, its volts param 0.
    e.set_params(&[(2, 0, 9.0)]).unwrap();
    e.advance(0.02).unwrap();
    let r = failures(&mut e);
    assert_eq!(r.len(), 7, "{r:?}");
    assert_eq!(&r[..3], &[0.0, 5.0, 0.0], "device 0, code 5, pin 0 (5v): {r:?}");
    assert_eq!((r[4], r[5]), (9.0, 6.0), "value and limit: {r:?}");
    assert!((0.01..=0.02).contains(&r[3]), "since at the edit: {r:?}");
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    e.advance(0.03).unwrap();
    assert_eq!(failures(&mut e), r, "latched once the supply is back");
    e.reset_failures().unwrap();
    assert!(failures(&mut e).is_empty(), "cleared by reset");
    e.set_params(&[(2, 0, 7.0)]).unwrap();
    e.advance(0.04).unwrap();
    let r = failures(&mut e);
    assert_eq!((r.len(), r[4]), (7, 7.0), "latches again after a reset: {r:?}");
}
