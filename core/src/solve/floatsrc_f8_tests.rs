//! FLOATSRC2 F8: every program that loads today runs as it did. Separate
//! from `floatsrc_tests` because it names `partition::expand_floating_sources`,
//! which the base does not have (its red on the base is a compile error).

use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob }
}

fn vsrc(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    dev(kinds::VOLTAGE_SOURCE, ci, &[pos, neg], vec![v], vec![])
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    dev(kinds::RESISTOR, ci, &[a, b], vec![r], vec![])
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    dev(kinds::CAPACITOR, ci, &[a, b], vec![c, 0.0, 0.0], vec![])
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { node_count, options: Options::default(), digital_slot_count: 1, channel_slot_count: 0, devices, carry: Vec::new() }
}

fn loop_program(va: f64, source: Device) -> Program {
    program(4, vec![vsrc(0, 1, 0, va), resistor(1, 1, 2, 1000.0), source, resistor(3, 3, 0, 1000.0)])
}


#[test]
fn f8_no_program_without_a_floating_source_is_rewritten() {
    use crate::partition::expand_floating_sources;
    let anchored = program(3, vec![vsrc(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), vsrc(2, 2, 0, 3.0)]);
    let chained = program(4, vec![vsrc(0, 1, 0, 5.0), vsrc(1, 2, 1, 1.0), resistor(2, 2, 3, 1000.0), resistor(3, 3, 0, 1000.0)]);
    let clocked = program(3, vec![dev(kinds::CLOCK, 0, &[1, 0], vec![37.0, 0.3, 5.0, 0.0, 0.0], vec![0.0]), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0, 1e-6)]);
    let passive = program(3, vec![resistor(0, 1, 2, 1000.0), resistor(1, 2, 0, 1000.0)]);
    for (what, p) in [("anchored", anchored), ("chained", chained), ("clocked", clocked), ("no source", passive)] {
        assert!(expand_floating_sources(&p).unwrap().is_none(), "{what}: rewritten");
    }
    // The rewrite itself: the record keeps its index, the copy is appended.
    let (expanded, pairs) = expand_floating_sources(&loop_program(5.0, vsrc(2, 3, 2, 3.0))).unwrap().unwrap();
    assert_eq!(pairs, vec![(2, 4)]);
    assert_eq!(expanded.devices[2].kind, kinds::FLOATING_SOURCE);
    assert_eq!(expanded.devices[4].kind, kinds::VOLTAGE_SOURCE);
    assert_eq!((expanded.node_count, expanded.devices[4].pins[0].node, expanded.devices[4].pins[1].node), (5, 4, 0));
}
