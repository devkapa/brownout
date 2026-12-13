//! W7-R7g: the Pico's 3V3(OUT) back-fed regime (classic
//! `_commitPicoRegulatorRegime`, src/sim/engine/sim-engine.ts 6920-6938; its
//! constants 1272-1284; the stamp 7600-7625; the step-end commit 7300-7302;
//! the seed's re-solve in the decided regime 3601-3618).
//!
//! Classic: regulating, 3V3 is `vcc` behind `PICO_REG_R_OUT` (10 mohm, not a
//! datasheet figure); once that branch would SINK more than
//! `PICO_REG_BACKFED_A` (1 mA, classic's threshold) the regulator is off (its
//! branch current pinned to 0), and back on once 3V3 falls below `vcc`.
//! Classic's comment reads the Pico datasheet ("Powering Pico": the RT6150B
//! in power-save mode, GPIO23 low, does not sink); not yet checked against
//! the PDF here (the port is blocked, below).
//!
//! The board as `compilePicoKind` (src/core/compile/boards.ts) emits it: a
//! `voltage_source` of `vcc` into the internal node `m`, 10 mohm from `m` to
//! 3v3, the idle load `vcc / 25 mA` = 132 ohm across 3v3. An external 3.4 V
//! through 1 ohm on 3v3, USB on: classic lets go, so 3v3 is the divider
//! 3.4 * 132 / 133 = 3.374436 V (classic 3.37444, I(U1) 0, I(RS) 25.56 mA,
//! W7-R7f's probe); the core keeps regulating (3.30071 V, the regulator
//! sinking 71.1 mA).

use super::r7d_tests::pico_doc;
use crate::devices::kernel::TEST_CLAMP_KIND;
use crate::engine::Engine;
use crate::kinds;
use crate::partition::KERNEL_DECLINE_SLIDING;
use crate::program::{Device, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

const V3: usize = 1;
const VCC: f64 = 3.3;
const R_OUT: f64 = 0.01;
const R_IDLE: f64 = VCC / 0.025;
const V_EXT: f64 = 3.4;
const R_EXT: f64 = 1.0;

/// `pico_doc` with the supply `compilePicoKind` emits (USB on) and the
/// external supply on 3v3. Returns the program and the regulator's internal
/// node `m`.
fn backfed_doc() -> (Program, usize) {
    let mut p = pico_doc("", 1e-4);
    let m = p.node_count;
    let ext = m + 1;
    p.node_count += 2;
    // pico_doc's 3.3 V source straight on 3v3 becomes the regulator's.
    p.devices[1].pins = vec![pin(m), pin(0)];
    p.devices.push(Device { kind: kinds::RESISTOR, component_index: 100, pins: vec![pin(m), pin(V3)], params: vec![R_OUT], blob: vec![] });
    p.devices.push(Device { kind: kinds::RESISTOR, component_index: 101, pins: vec![pin(V3), pin(0)], params: vec![R_IDLE], blob: vec![] });
    p.devices.push(Device { kind: kinds::VOLTAGE_SOURCE, component_index: 102, pins: vec![pin(ext), pin(0)], params: vec![V_EXT], blob: vec![] });
    p.devices.push(Device { kind: kinds::RESISTOR, component_index: 103, pins: vec![pin(ext), pin(V3)], params: vec![R_EXT], blob: vec![] });
    (p, m)
}

fn w0_v(v: f64) -> f64 {
    100e-6 + 1e-3 * v.abs()
}

fn w0_i(i: f64) -> f64 {
    1e-9 + 1e-3 * i.abs()
}

/// The brief's fail-first case. Fails on the core as it is: no regime device
/// can sit on the Pico's 3v3 (the decline below), so the regulator regulates.
#[test]
#[ignore = "W7-R7g blocked: a regime kernel beside the Pico (a chip whose supply moves) declines, KERNEL_DECLINE_SLIDING"]
fn an_external_supply_above_the_setpoint_turns_the_regulator_off() {
    let (p, m) = backfed_doc();
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.01).unwrap();
    let v = e.voltages();
    let v3 = v[V3];
    let i_reg = (v[m] - v3) / R_OUT;
    let want = V_EXT * R_IDLE / (R_IDLE + R_EXT);
    assert!((v3 - want).abs() <= w0_v(want), "3v3 back-fed: core {v3} V, classic {want} V (I(reg) {i_reg} A)");
    assert!(i_reg.abs() <= w0_i(0.0), "the regulator is off: I(reg) {i_reg} A");
}

/// Why the port is blocked on this branch: the W3-G framework places a
/// regime device only in a stepped partition, and N2's SLIDING decline keeps
/// every kernel out of a partition holding a pin of a chip whose supply is a
/// free node. The Pico's 3v3 is its own supply, so a regulator kernel there
/// declines whatever its law (here W3-G's clamp, with a capacitor so the
/// partition steps).
#[test]
fn a_regime_kernel_on_the_picos_3v3_declines_as_beside_a_sliding_chip() {
    let (mut p, _) = backfed_doc();
    let n = p.devices.len();
    p.devices.push(Device { kind: kinds::CAPACITOR, component_index: n, pins: vec![pin(V3), pin(0)], params: vec![1e-6, 0.0, 0.0], blob: vec![] });
    p.devices.push(Device { kind: TEST_CLAMP_KIND, component_index: n + 1, pins: vec![pin(V3), pin(0)], params: vec![5.0, 10.0, 1e-9], blob: vec![] });
    let err = Engine::load(&p).err().expect("a regime kernel on the Pico's 3v3 declines");
    assert!(format!("{err:?}").contains(KERNEL_DECLINE_SLIDING), "{err:?}");
}
