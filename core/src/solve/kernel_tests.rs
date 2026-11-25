//! N1 (D-K, ruling R120): the device-kernel scaffold through a real `Engine`.
//!
//! Two gates. A test-only diode kernel carrying an LED's own law must give
//! the `Junction` path's numbers to 4 ulp on a static partition: the same
//! law through the generic stamp, the one-polish Newton and the KCL and
//! readout terms. A three-terminal transconductor kernel must give its
//! closed form, computed here by hand from the circuit's KCL (node shunts
//! included).

use crate::devices::kernel::{TEST_DIODE_KIND, TEST_VCCS_KIND};
use crate::devices::led;
use crate::engine::Engine;
use crate::error::ERR_UNSUPPORTED_TOPOLOGY;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::static_part::NODE_RSHUNT_G;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

/// A catalog red `led`: `[vf, n, iRated, isSet, is, burnt]`.
fn red_led(ci: usize, anode: usize, cathode: usize) -> Device {
    Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![1.8, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
}

/// The test diode kernel carrying exactly the law `led` would stamp at the
/// program's ambient (25 C, `Options::default`).
fn kernel_diode_like(led: &Device, ci: usize) -> Device {
    let law = led::junctions(0, led, Options::default().ambient_c)[0].law;
    Device { kind: TEST_DIODE_KIND, component_index: ci, pins: led.pins.clone(), params: vec![law.vtn, law.is, law.vsat], blob: vec![] }
}

fn vccs(ci: usize, ctrl: usize, out: usize, reference: usize, gm: f64) -> Device {
    Device { kind: TEST_VCCS_KIND, component_index: ci, pins: vec![pin(ctrl), pin(out), pin(reference)], params: vec![gm], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// The distance in units in the last place between two finite doubles of one sign.
fn ulps(a: f64, b: f64) -> u64 {
    if a == b {
        return 0;
    }
    assert_eq!(a.is_sign_negative(), b.is_sign_negative(), "{a:e} and {b:e} differ in sign");
    (a.to_bits() as i64 - b.to_bits() as i64).unsigned_abs()
}

/// Loads `devices` twice, once with the LED at `led_at` and once with the
/// diode kernel in its place, and holds every node voltage to 4 ulp. A
/// current is the law at those voltages, whose exponential multiplies a
/// voltage's last place by up to `V / vtn` (about 35 at 1.8 V on a red LED),
/// so currents are held to the bound that carries: 1e-12 relative. Returns
/// the largest voltage and current distances in ulp.
fn assert_kernel_matches_junction(name: &str, node_count: usize, devices: Vec<Device>, led_at: usize) -> (u64, u64) {
    let with_led = program(node_count, devices.clone());
    let mut kernel_devices = devices;
    kernel_devices[led_at] = kernel_diode_like(&kernel_devices[led_at], kernel_devices[led_at].component_index);
    let with_kernel = program(node_count, kernel_devices);
    let (a, b) = (Engine::load(&with_led).expect("the LED board loads"), Engine::load(&with_kernel).expect("the kernel board loads"));
    assert_eq!(a.stat(0), b.stat(0), "{name}: the kernel partitions as the junction does");
    if b.stat(0) > 0.0 {
        assert!(b.stat(11) >= 2.0, "{name}: the kernel partition is iterated and polished: {}", b.stat(11));
    }
    let (mut worst_v, mut worst_i) = (0, 0);
    for (node, (&va, &vb)) in a.voltages().iter().zip(b.voltages()).enumerate() {
        assert!(ulps(va, vb) <= 4, "{name}: node {node}: junction {va:e}, kernel {vb:e} ({} ulp)", ulps(va, vb));
        worst_v = worst_v.max(ulps(va, vb));
    }
    for (d, (&ia, &ib)) in a.currents().iter().zip(b.currents()).enumerate() {
        assert!((ia - ib).abs() <= 1e-12 * ia.abs(), "{name}: device {d}: junction {ia:e}, kernel {ib:e} ({} ulp)", ulps(ia, ib));
        worst_i = worst_i.max(ulps(ia, ib));
    }
    if worst_v == 0 {
        assert_eq!(a.currents(), b.currents(), "{name}: equal voltages give equal currents, bit for bit");
    }
    (worst_v, worst_i)
}

#[test]
fn n1_a_diode_kernel_with_an_leds_law_gives_the_junction_paths_numbers_to_4_ulp() {
    let mut worst = Vec::new();
    // `5 V --220-- anode --D-- gnd`: one free node, the cathode on the datum.
    worst.push(assert_kernel_matches_junction("one node", 3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), red_led(2, 2, 0)], 2));
    // On the tangent past vsat (0.1 ohm).
    worst.push(assert_kernel_matches_junction("past vsat", 3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 0.1), red_led(2, 2, 0)], 2));
    // Both ends free: `5 V --150-- a --D-- k --330-- gnd`, one two-node
    // partition (the union joins the kernel's pins), both terminals local.
    worst.push(assert_kernel_matches_junction("both ends free", 4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 150.0), red_led(2, 2, 3), resistor(3, 3, 0, 330.0)], 2));
    // The cathode on a 1.2 V source: the source's current carries the
    // kernel's terminal (`Term::Kernel`) as it carries the junction's.
    worst.push(assert_kernel_matches_junction("cathode on a source", 4, vec![source(0, 1, 0, 5.0), source(1, 3, 0, 1.2), resistor(2, 1, 2, 220.0), red_led(3, 2, 3)], 3));
    // Across two fixed nodes: no partition, only the KCL and the readout.
    worst.push(assert_kernel_matches_junction("across two sources", 3, vec![source(0, 1, 0, 1.75), resistor(1, 1, 2, 1e3), source(2, 2, 0, 0.5), red_led(3, 1, 0)], 3));
    // The measured distances, for the report (`--nocapture`).
    println!("N1 diode kernel vs junction, (worst voltage ulp, worst current ulp) per case: {worst:?}");
}

#[test]
fn n1_a_three_terminal_vccs_kernel_gives_its_closed_form() {
    // ctrl (node 2) is a divider of 2 V; out (node 3) hangs from 5 V through
    // 1 kohm; ref is a 1 V source (node 5). gm (v2 - v5) flows into out and
    // back out of ref; ctrl draws nothing.
    let (r1, r2, r3, gm) = (1e3, 2e3, 1e3, 1e-3);
    let p = program(6, vec![
        source(0, 1, 0, 2.0),
        resistor(1, 1, 2, r1),
        resistor(2, 2, 0, r2),
        source(3, 4, 0, 5.0),
        resistor(4, 4, 3, r3),
        source(5, 5, 0, 1.0),
        vccs(6, 2, 3, 5, gm),
    ]);
    let e = Engine::load(&p).expect("the board loads");
    assert_eq!(e.stat(0), 1.0, "ctrl and out are one partition (the kernel's pins union)");
    let gs = NODE_RSHUNT_G;
    let v2 = (2.0 / r1) / (1.0 / r1 + 1.0 / r2 + gs);
    let v3 = (5.0 / r3 - gm * (v2 - 1.0)) / (1.0 / r3 + gs);
    let close = |what: &str, got: f64, want: f64| assert!((got - want).abs() <= 1e-12 * want.abs().max(1e-3), "{what}: got {got:e}, want {want:e}");
    close("ctrl", e.voltages()[2], v2);
    close("out", e.voltages()[3], v3);
    close("elementI", e.currents()[6], gm * (v2 - 1.0));
    // The ref source's current is KCL at node 5: the kernel's `-gm (v2 -
    // v5)` and the node shunt leave it, so the source (child positive)
    // carries the negative of their sum.
    close("ref source", e.currents()[5], -(-gm * (v2 - 1.0) + gs * 1.0));
    // The out side's 5 V source carries the 1 kohm's current.
    close("5 V source", e.currents()[3], -(5.0 - v3) / r3 - gs * 5.0);
}

#[test]
fn n1_a_kernel_beside_a_capacitor_declines_until_n2() {
    // Beside one capacitor the partition steps, which N1 does not stamp.
    let led = red_led(2, 2, 0);
    let stepped = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), kernel_diode_like(&led, 2), capacitor(3, 2, 0, 1e-6)]);
    assert_eq!(Engine::load(&stepped).err().map(|e| e.code), Some(ERR_UNSUPPORTED_TOPOLOGY));
    // The same board without it loads.
    let fine = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), kernel_diode_like(&led, 2)]);
    assert!(Engine::load(&fine).is_ok());
}
