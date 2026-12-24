//! W3R2 item 5: a regulator pin on a bench supply's or a battery's rail (a
//! hub). On wip/w3r the hub's rail shortcut declines a regime kernel on its
//! rail (`partition.rs`'s KERNEL_DECLINE_REGIME); wip/hubreg 532e315
//! (ruling R182 (2)) puts such a hub in exact mode (`classify_hub`), so the
//! rail joins the stepped partition whose regime code holds the kernel.
//!
//! NOT WIRED on wip/w3r (no `mod` line in solve/mod.rs): these fail until
//! hubreg is merged. int3 adds `#[cfg(test)] mod w3r_hub_tests;` to
//! solve/mod.rs with the hubreg merge (ship-logs/w3r/NOTES.md lists it).
//! Nothing else is needed from hubreg: the regulator is a plain regime
//! kernel, so exact mode's stepped partition holds it as it holds the lm393.

use crate::engine::Engine;
use crate::kinds::{self, battery_param};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

fn psu(ci: usize, pos: usize, v: f64, i_limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index: ci, pins: vec![pin(pos), pin(0)], params: vec![v, i_limit], blob: vec![] }
}

fn res(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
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

/// A 7805 (`[in, gnd, out, datum, X]`, params `[vreg, vdropout, iLimit, iq, r_pull]`) on node 1, out node 2, X node 3.
fn r7805(ci: usize) -> Device {
    Device { kind: kinds::LINEAR_REG, component_index: ci, pins: vec![pin(1), pin(0), pin(2), pin(0), pin(3)], params: vec![5.0, 2.0, 1.0, 6.5e-3, 0.0], blob: vec![] }
}

#[test]
fn w3r_hub_7805_on_a_bench_supply_rail_loads_and_regulates() {
    // 9 V / 1 A supply on node 1; the 7805 into 100 ohm: REG, 5 V; the supply delivers 50 mA + Iq.
    let b = program(4, vec![psu(0, 1, 9.0, 1.0), r7805(1), res(2, 2, 0, 100.0)]);
    let mut e = Engine::load(&b).expect("a regulator on a bench supply's rail loads (hubreg)");
    e.advance(0.01).expect("advances");
    let o = e.voltages()[2];
    assert!((o - 5.0).abs() <= w0(5.0), "V_out {o} V, want 5 V (REG)");
    assert!((e.voltages()[1] - 9.0).abs() <= w0(9.0), "the supply's rail {} V", e.voltages()[1]);
}

#[test]
fn w3r_hub_7805_on_a_battery_rail_loads_and_drops_out_by_its_internal_resistance() {
    // 7.4 V battery with 0.5 ohm on node 1; 7805 into 10 ohm: 0.5 A + Iq sags the rail 0.25 V,
    // headroom 7.15 V >= 7 V: REG at 5 V.
    let b = program(4, vec![battery(0, 1, 7.4, 0.5), r7805(1), res(2, 2, 0, 10.0)]);
    let mut e = Engine::load(&b).expect("a regulator on a battery's rail loads (hubreg)");
    e.advance(0.01).expect("advances");
    let (rail, o) = (e.voltages()[1], e.voltages()[2]);
    assert!(rail < 7.4 && rail > 7.0, "the battery's rail {rail} V sags under the 0.5 A draw");
    assert!((o - 5.0).abs() <= w0(5.0), "V_out {o} V, want 5 V (REG)");
}
