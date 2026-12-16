//! W7-R7 P2: the Pico (kind 102) in the kernel. The program is
//! hand-assembled Thumb in the record's flash image, run from the XIP base:
//! GP25 (the LED) and GP14 on SIO, GP14's pad with its pull-up, then forever
//! GP25 := GP14 (`ldr GPIO_IN; lsls #17; bmi; str OUT_CLR / OUT_SET`).

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

const ECHO: [u32; 14] = [
    0x23054a08, 0x4a086013, 0x4a086013, 0x6013235a, 0x49084807, 0x68426241, 0xd4010452, 0xe7fa6181, 0xe7f86141, 0x400140cc, 0x40014074,
    0x4001c03c, 0xd0000000, 0x0200_0000,
];

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] }
}

const LED_NODE: usize = 2 + 23;
const GP14_NODE: usize = 2 + 14;
/// The device whose volts drive GP14 through 1 kohm (node 29).
const BUTTON: u32 = 1;

/// A Pico (USB `usb`) on a 3.3 V source (node 1, `gnd` the datum), logic
/// pin `i` on node `2 + i` with 1 Mohm to ground, the LED loaded by 1 kohm,
/// and GP14 behind 1 kohm from a source on node 29 (device 1), present only
/// when `button`.
fn pico(usb: bool, button: bool) -> Program {
    let mut board = dev(kinds::RASPBERRY_PI_PICO, 0, &[1, 0], vec![3.3, if usb { 1.0 } else { 0.0 }, 0.0, 1e-4]);
    board.pins.extend((0..kinds::PICO_LOGIC_PINS).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 1 + kinds::PICO_LOGIC_PINS];
    board.blob.push(0.0);
    board.blob.push(ECHO.len() as f64);
    board.blob.extend(ECHO.iter().map(|&w| f64::from(w)));
    let mut devices = vec![board, dev(kinds::VOLTAGE_SOURCE, 1, &[29, 0], vec![0.0]), dev(kinds::VOLTAGE_SOURCE, 2, &[1, 0], vec![3.3])];
    if button {
        devices.push(dev(kinds::RESISTOR, 3, &[29, GP14_NODE], vec![1000.0]));
    }
    for i in 0..kinds::PICO_LOGIC_PINS {
        devices.push(dev(kinds::RESISTOR, 4 + i, &[2 + i, 0], vec![if i == 23 { 1000.0 } else { 1e6 }]));
    }
    Program { carry: Vec::new(), node_count: 30, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn a_pico_echoes_gp14_onto_its_led_through_the_circuit() {
    let mut e = Engine::load(&pico(true, true)).unwrap();
    e.advance(1e-3).unwrap();
    assert!(e.voltages()[LED_NODE].abs() < 1e-9, "GP14 low: the LED pin drives LOW");
    e.set_params(&[(BUTTON, 0, 3.3)]).unwrap();
    e.advance(1.1e-3).unwrap();
    // 50 ohm out into 1 kohm (classic GATE_R_OUT).
    let v = e.voltages()[LED_NODE];
    assert!((v - 3.3 * 1000.0 / 1050.0).abs() < 1e-6, "GP14 high: the LED pin drives HIGH, {v}");
    e.set_params(&[(BUTTON, 0, 1.9)]).unwrap();
    e.advance(1.2e-3).unwrap();
    // 1.9 V * (65k || 1M ...) is under 0.6 * 3.3 = 1.98 V at the pin.
    assert!(e.voltages()[GP14_NODE] < 1.98);
    assert!(e.voltages()[LED_NODE].abs() < 1e-9, "below 0.6 vcc reads LOW");
}

#[test]
fn a_pico_pad_pull_up_is_65_kohm_to_3v3() {
    // GP14 open but for its 1 Mohm: the pull-up lifts it and the LED follows.
    let mut e = Engine::load(&pico(true, false)).unwrap();
    e.advance(1e-3).unwrap();
    let v = e.voltages()[GP14_NODE];
    let want = 3.3 * 1e6 / (1e6 + 65_000.0);
    assert!((v - want).abs() < 1e-6, "pull-up divider {v} vs {want}");
    assert!(e.voltages()[LED_NODE] > 3.0);
}

#[test]
fn a_pico_without_usb_power_drives_nothing() {
    let mut e = Engine::load(&pico(false, true)).unwrap();
    e.set_params(&[(BUTTON, 0, 3.3)]).unwrap();
    e.advance(1e-3).unwrap();
    assert!(e.voltages()[LED_NODE].abs() < 1e-9);
}

/// W7-R7c item 3: the board a carry stashed (`carry::FAMILY_BOARD`), its
/// clock in ns, claimed from the store by the test.
fn carried_board_nanos(block: &[f64]) -> Option<f64> {
    let r = crate::carry::records(block).unwrap().into_iter().find(|r| r.family == crate::carry::FAMILY_BOARD && r.device == 0)?;
    crate::mcu::avr::host::claim_carried_pico(r.values[0] as u32).map(|h| h.board.nanos())
}

#[test]
fn a_reload_with_the_same_image_carries_the_running_pico() {
    let mut first = Engine::load(&pico(true, true)).unwrap();
    first.advance(0.05).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    let at_take = carried_board_nanos(&taken).expect("the take stashes the Pico");
    assert!(at_take >= 0.05e9, "the board ran to the take ({at_take} ns)");
    let reload = |carry: &[f64]| {
        let mut p = pico(true, true);
        p.options.start_time = 0.05;
        p.carry = carry.to_vec();
        Engine::load(&p).unwrap()
    };
    // Carried: the reloaded board is the one taken, its clock where it was.
    let mut carried = reload(&taken);
    let again = carried.carry_take().unwrap().to_vec();
    assert!(carried_board_nanos(&again).unwrap() >= at_take, "the carried board keeps its clock");
    // Cold (no carry): the program restarts at the reload.
    let mut cold = reload(&[]);
    let fresh = cold.carry_take().unwrap().to_vec();
    assert!(carried_board_nanos(&fresh).unwrap() < 0.01e9, "a cold board starts at 0");
    drop(first);
}
