//! W3-H H1: hub rails in separate sections (D-K 2.2 (b)). Each expected value
//! is the same section loaded alone, as a one-hub program, which the gates
//! already hold within W0 of classic (R172); a two-section board is two
//! independent circuits, so it must agree with its halves.

use crate::engine::Engine;
use crate::error::ERR_UNSUPPORTED_TOPOLOGY;
use crate::kinds::{self, battery_param};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

fn led(ci: usize, anode: usize, cathode: usize) -> Device {
    Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![2.0, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
}

fn anchor(ci: usize, node: usize) -> Device {
    Device { kind: kinds::SECTION_ANCHOR, component_index: ci, pins: vec![pin(node)], params: vec![], blob: vec![] }
}

fn psu(ci: usize, pos: usize, neg: usize, v: f64, i_limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v, i_limit], blob: vec![] }
}

/// A battery with the generic shape (depletion 0.5, knee 0.05), the table
/// `[(0, 0), (1, e)]`, so its OCV moves as it drains.
fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64, capacity_ah: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_A] = 0.5;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = capacity_ah;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![2.0, 0.0, 0.0, 1.0, e] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// Section A on node 0: a 9 V cell into an RC and an LED branch.
fn section_a(base: usize, ci: usize, ret: usize) -> Vec<Device> {
    let (rail, mid, led_a) = (base, base + 1, base + 2);
    vec![
        battery(ci, rail, ret, 9.0, 0.5, 1e-4),
        resistor(ci + 1, rail, mid, 1e3),
        capacitor(ci + 2, mid, ret, 10e-6),
        resistor(ci + 3, rail, led_a, 330.0),
        led(ci + 4, led_a, ret),
    ]
}

/// Section B: a 5 V cell with a heavier load and a slower RC.
fn section_b(base: usize, ci: usize, ret: usize) -> Vec<Device> {
    let (rail, mid) = (base, base + 1);
    vec![battery(ci, rail, ret, 5.0, 0.2, 5e-5), resistor(ci + 1, rail, mid, 470.0), capacitor(ci + 2, mid, ret, 22e-6), resistor(ci + 3, rail, ret, 100.0)]
}

/// The two-section board: A on nodes 1-3 returning to node 0; B on nodes
/// 5-6 returning to an anchor at node 4 (its own section, as the compiler
/// writes a section with no ground).
fn two_sections() -> Program {
    let mut d = section_a(1, 0, 0);
    d.push(anchor(5, 4));
    d.extend(section_b(5, 6, 4));
    program(7, d)
}

const CADENCES: [f64; 6] = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];
const T_END: f64 = 6e-3;

fn agree(got: f64, want: f64, what: &str) {
    // Far inside W0: the halves are the same arithmetic.
    assert!((got - want).abs() <= 1e-9 + 1e-9 * want.abs(), "{what}: {got} vs {want}");
}

#[test]
fn two_batteries_in_separate_sections_load_instead_of_declining() {
    let e = Engine::load(&two_sections());
    assert!(e.is_ok(), "{:?}", e.err());
}

#[test]
fn two_bench_supplies_in_separate_sections_load_instead_of_declining() {
    let mut d = vec![psu(0, 1, 0, 5.0, 0.01), resistor(1, 1, 2, 100.0), capacitor(2, 2, 0, 100e-6)];
    d.extend([anchor(3, 3), psu(4, 4, 3, 12.0, 0.02), resistor(5, 4, 5, 220.0), capacitor(6, 5, 3, 47e-6)]);
    assert!(Engine::load(&program(6, d)).is_ok());
}

#[test]
fn two_hubs_in_one_component_still_decline_naming_h2() {
    // Two cells on one net through a resistor: a joint rail solve (H2).
    let d = vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), resistor(1, 1, 2, 10.0), battery(2, 2, 0, 5.0, 0.2, 1e-3), resistor(3, 2, 0, 100.0)];
    let e = Engine::load(&program(3, d)).err().expect("declines");
    assert_eq!(e.code, ERR_UNSUPPORTED_TOPOLOGY);
    assert!(e.message.contains("W3-H H2"), "{}", e.message);
}

/// Every node and device of the two-section board against each half loaded
/// alone, at six host cadences: each section is solved by its own one-hub
/// solver, so the halves' values come back.
#[test]
fn each_section_agrees_with_itself_loaded_alone_at_six_cadences() {
    for h in CADENCES {
        let mut both = Engine::load(&two_sections()).unwrap();
        let mut a = Engine::load(&program(4, section_a(1, 0, 0))).unwrap();
        // B alone returns to node 0: nodes 4, 5, 6 become 0, 1, 2.
        let mut b = Engine::load(&program(3, section_b(1, 0, 0))).unwrap();
        let steps = (T_END / h).round() as usize;
        for k in 1..=steps {
            let t = k as f64 * h;
            both.advance(t).unwrap();
            a.advance(t).unwrap();
            b.advance(t).unwrap();
        }
        let (v, i) = (both.voltages(), both.currents());
        for n in 1..4 {
            agree(v[n], a.voltages()[n], &format!("h {h}: section A node {n}"));
        }
        for n in 5..7 {
            agree(v[n], b.voltages()[n - 4], &format!("h {h}: section B node {n}"));
        }
        assert_eq!(v[4], 0.0, "the anchor node");
        for d in 0..5 {
            agree(i[d], a.currents()[d], &format!("h {h}: section A device {d}"));
        }
        for d in 6..10 {
            agree(i[d], b.currents()[d - 6], &format!("h {h}: section B device {d}"));
        }
        // The halves moved: the cells drained and the RCs charged.
        assert!(v[2] > 1.0 && v[6] > 1.0, "h {h}: {v:?}");
    }
}

/// Two current-limited bench supplies, each charging an RC through CC into
/// CV, against each loaded alone at six cadences (the CC exit is a rail event
/// of its own section, so this runs the tagged rail versions).
#[test]
fn two_bench_supplies_through_cc_exit_agree_with_each_alone_at_six_cadences() {
    let a = |base: usize, ret: usize| vec![psu(0, base, ret, 5.0, 0.01), resistor(1, base, base + 1, 100.0), capacitor(2, base + 1, ret, 100e-6)];
    let b = |base: usize, ret: usize, ci: usize| vec![psu(ci, base, ret, 12.0, 0.02), resistor(ci + 1, base, base + 1, 220.0), capacitor(ci + 2, base + 1, ret, 47e-6)];
    for h in CADENCES {
        let mut d = a(1, 0);
        d.push(anchor(3, 3));
        d.extend(b(4, 3, 4));
        let mut both = Engine::load(&program(6, d)).unwrap();
        let mut ea = Engine::load(&program(3, a(1, 0))).unwrap();
        let mut eb = Engine::load(&program(3, b(1, 0, 0))).unwrap();
        let steps = (60e-3 / h).round() as usize;
        for k in 1..=steps {
            let t = k as f64 * h;
            both.advance(t).unwrap();
            ea.advance(t).unwrap();
            eb.advance(t).unwrap();
        }
        let v = both.voltages();
        for n in 1..3 {
            agree(v[n], ea.voltages()[n], &format!("h {h}: supply A node {n}"));
            agree(v[n + 3], eb.voltages()[n], &format!("h {h}: supply B node {}", n + 3));
        }
        for d in 0..3 {
            agree(both.currents()[d], ea.currents()[d], &format!("h {h}: supply A device {d}"));
            agree(both.currents()[d + 4], eb.currents()[d], &format!("h {h}: supply B device {}", d + 4));
        }
        // Both left CC: 5 V and 12 V on their capacitors within a few RC.
        assert!(v[2] > 4.0 && v[5] - v[3] > 9.0, "h {h}: {v:?}");
    }
}
