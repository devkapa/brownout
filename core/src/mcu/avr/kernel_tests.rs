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
