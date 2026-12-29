//! EXACT-R0 (release blocker 50, round R0 of EXACT1's design): the stepped
//! paths and decline reasons are counted (stats 30-70, `stepped::census`),
//! and counting changes no step. The reference for each count is the
//! partition rule itself, read from the circuit: what the partition holds
//! decides its path (a running sine on capacitors only: the exact step,
//! CAPF1; two capacitors from a fixed source: the extrapolated trapezoid,
//! CAPERR2; a junction: neither).
use super::stepped::census::*;
use crate::engine::Engine;
use crate::kinds::{self, signal_gen_param as sg};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices, carry: Vec::new() }
}

fn cap(ci: usize, a: usize, b: usize, c: f64) -> Device {
    dev(kinds::CAPACITOR, ci, &[a, b], vec![c, 0.0, 0.0])
}

/// 5 V, 1 kohm into 1 uF, 1 kohm into 1 uF (two states, a fixed source).
fn ladder() -> Program {
    program(4, vec![
        dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![1e3]),
        cap(2, 2, 0, 1e-6),
        dev(kinds::RESISTOR, 3, &[2, 3], vec![1e3]),
        cap(4, 3, 0, 1e-6),
    ])
}

/// The ladder with an LED from its second node to ground through 220 ohm.
fn ladder_led() -> Program {
    let mut p = ladder();
    p.node_count = 5;
    p.devices.push(dev(kinds::RESISTOR, 5, &[3, 4], vec![220.0]));
    p.devices.push(dev(kinds::LED, 6, &[4, 0], vec![1.8, 2.0, 0.02, 0.0, 0.0, 0.0]));
    p
}

/// Board 93: 2 V at 1 kHz about 2.5 V into 47 kohm and 1 uF.
fn sine_rc() -> Program {
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    params[sg::AMPLITUDE] = 2.0;
    params[sg::OFFSET] = 2.5;
    params[sg::FREQUENCY] = 1000.0;
    params[sg::DUTY] = 0.5;
    params[sg::TR] = 1e-6;
    params[sg::TF] = 1e-6;
    params[sg::PW] = 5e-4;
    params[sg::SEED] = 1.0;
    params[sg::ENABLED] = 1.0;
    let mut sg_dev = dev(kinds::SIGNAL_GEN, 0, &[1, 0], params);
    sg_dev.blob = vec![0.0];
    program(3, vec![sg_dev, dev(kinds::RESISTOR, 1, &[1, 2], vec![47e3]), cap(2, 2, 0, 1e-6)])
}

/// One capacitor behind a resistor from a fixed source: ClosedForm.
fn one_rc() -> Program {
    program(3, vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]), dev(kinds::RESISTOR, 1, &[1, 2], vec![1e3]), cap(2, 2, 0, 1e-6)])
}

fn run(p: &Program, t: f64) -> Engine {
    let mut e = Engine::load(p).unwrap();
    e.advance(t).unwrap();
    e
}

fn steps(e: &Engine, path: u8) -> f64 {
    e.stat(30 + u32::from(path))
}

fn parts_on(e: &Engine, path: u8) -> f64 {
    e.stat(40 + u32::from(path))
}

fn parts_declined(e: &Engine, reason: usize) -> f64 {
    e.stat(53 + reason as u32)
}

#[test]
fn the_census_counts_each_committed_step_once_by_its_path() {
    for (p, states) in [(ladder(), 2.0), (ladder_led(), 2.0), (sine_rc(), 1.0)] {
        let e = run(&p, 0.02);
        let by_path: f64 = (0..PATHS as u8).map(|k| steps(&e, k)).sum();
        assert!(by_path > 0.0);
        assert_eq!(by_path, e.stat(10), "every committed stepped step (stat 10) has one path");
        assert_eq!(e.stat(51), 1.0, "one Stepped partition");
        assert_eq!(e.stat(50), 0.0, "no ClosedForm partition");
        assert_eq!(e.stat(52), states, "the largest Stepped partition's state count");
    }
    let e = run(&one_rc(), 0.02);
    assert_eq!((e.stat(50), e.stat(51), e.stat(52)), (1.0, 0.0, 0.0), "one RC from a fixed source is ClosedForm");
    assert!(e.stat(70).is_finite() && e.stat(99).is_nan());
}

#[test]
fn a_sine_driven_rc_steps_exactly_and_declines_nothing() {
    let e = run(&sine_rc(), 0.02);
    assert!(steps(&e, PATH_EXACT) > 0.0);
    assert_eq!(parts_on(&e, PATH_EXACT), 1.0);
    assert_eq!(parts_declined(&e, DECLINE_NO_WINDING_OR_SINE), 0.0);
    assert_eq!(parts_declined(&e, DECLINE_JUNCTION), 0.0);
}

#[test]
fn a_two_capacitor_ladder_steps_exactly_and_declines_nothing() {
    // EXACT-R2 round 1: a capacitor-only partition under a constant boundary
    // takes the exact step (it took the extrapolated trapezoid, declined for
    // its DC drive, before). Every committed step is the exact one.
    let e = run(&ladder(), 0.02);
    assert!(steps(&e, PATH_EXACT) > 0.0);
    assert_eq!(steps(&e, PATH_EXACT), e.stat(10), "every committed step exact");
    assert_eq!(parts_on(&e, PATH_EXACT), 1.0);
    for r in [DECLINE_NO_WINDING_OR_SINE, DECLINE_JUNCTION, DECLINE_FREE_SUPPLY, DECLINE_IC_PIN, DECLINE_WATCH, DECLINE_STATES] {
        assert_eq!(parts_declined(&e, r), 0.0, "reason {r}");
    }
}

#[test]
fn with_the_exact_step_off_the_ladder_takes_the_extrapolated_trapezoid() {
    crate::solve::stepped::LINEXP_OFF.with(|c| c.set(true));
    let e = run(&ladder(), 0.02);
    assert_eq!(steps(&e, PATH_EXACT), 0.0);
    assert!(steps(&e, PATH_EXTRAP_TRAP) + steps(&e, PATH_EXTRAP_TRBDF2) > 0.0, "CAPERR2/4 path");
    // The first steps (backward Euler after the load, then a trapezoid pair at
    // the floor, which the extrapolation skips) are plain; 55 to 1 measured.
    assert!(steps(&e, PATH_PLAIN_TRAP) <= 2.0 && steps(&e, PATH_EXTRAP_TRAP) > 20.0 * steps(&e, PATH_PLAIN_TRAP));
    for r in [DECLINE_JUNCTION, DECLINE_FREE_SUPPLY, DECLINE_IC_PIN, DECLINE_WATCH, DECLINE_STATES] {
        assert_eq!(parts_declined(&e, r), 0.0, "reason {r}");
    }
}

#[test]
fn a_junction_on_the_ladder_declines_the_exact_step_and_the_extrapolated_trapezoid() {
    let e = run(&ladder_led(), 0.02);
    assert_eq!(steps(&e, PATH_EXACT) + steps(&e, PATH_EXTRAP_TRAP) + steps(&e, PATH_EXTRAP_TRBDF2), 0.0);
    assert_eq!(parts_declined(&e, DECLINE_JUNCTION), 1.0);
    // EXACT-R2 round 1: the capacitors alone no longer decline.
    assert_eq!(parts_declined(&e, DECLINE_NO_WINDING_OR_SINE), 0.0);
}
