//! W7-R7d: classic's Pico from a board document. Classic's board is the
//! MicroPython UF2 plus `params.script`, which `RP2040Mcu.runScript` feeds to
//! the REPL from `pumpRepl`, once at the end of every `step(h)`. The kind-102
//! record carries the script and classic's step `h` (`pico_param::STEP_S`),
//! and the board pumps at the same board-clock instants classic does.

use super::board::{PicoBoard, Stop};
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

pub(super) fn uf2() -> Vec<u8> {
    std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap()
}

/// The UF2's payload as flash words from the XIP base (classic `loadUF2IntoFlash`).
fn flash_words() -> Vec<u32> {
    let f = uf2();
    let mut bytes = vec![0u8; 2 << 20];
    let mut top = 0;
    for b in f.chunks(512) {
        let u = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
        if b.len() < 512 || u(0) != 0x0A32_4655 || u(4) != 0x9E5D_5157 {
            continue;
        }
        let (addr, size) = (u(12) as usize, u(16) as usize);
        let dest = addr - 0x1000_0000;
        bytes[dest..dest + size].copy_from_slice(&b[32..32 + size]);
        top = top.max(dest + size);
    }
    bytes[..top.div_ceil(4) * 4].chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
}

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

const LED_NODE: usize = 2 + 23;

/// A USB-powered Pico on a 3.3 V source, every logic pin on its own node
/// with 1 Mohm to ground (the LED 1 kohm), running `script` at step `h`.
pub(super) fn pico_doc(script: &str, h: f64) -> Program {
    let rom = super::r7_tests::bootrom();
    let flash = flash_words();
    let mut blob = vec![0.0; 1 + kinds::PICO_LOGIC_PINS];
    blob.push(rom.len() as f64);
    blob.extend(rom.iter().map(|&w| f64::from(w)));
    blob.push(flash.len() as f64);
    blob.extend(flash.iter().map(|&w| f64::from(w)));
    blob.extend(script.chars().map(|c| f64::from(c as u32 & 0xff)));
    let mut pins: Vec<PinRecord> = vec![pin(1), pin(0)];
    pins.extend((0..kinds::PICO_LOGIC_PINS).map(|i| pin(2 + i)));
    let board = Device { kind: kinds::RASPBERRY_PI_PICO, component_index: 0, pins, params: vec![3.3, 1.0, 0.0, h], blob };
    let mut devices = vec![board, Device { kind: kinds::VOLTAGE_SOURCE, component_index: 1, pins: vec![pin(1), pin(0)], params: vec![3.3], blob: vec![] }];
    for i in 0..kinds::PICO_LOGIC_PINS {
        devices.push(Device { kind: kinds::RESISTOR, component_index: 2 + i, pins: vec![pin(2 + i), pin(0)], params: vec![if i == 23 { 1000.0 } else { 1e6 }], blob: vec![] });
    }
    Program { carry: Vec::new(), node_count: 2 + kinds::PICO_LOGIC_PINS, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn a_board_document_script_runs_on_the_core() {
    // Classic: the REPL answers the nudges, raw mode takes the program, and
    // the program lights GP25.
    let mut e = Engine::load(&pico_doc("from machine import Pin\nPin(25, Pin.OUT).value(1)\n", 1e-4)).unwrap();
    e.advance(0.005).unwrap();
    assert!(e.voltages()[LED_NODE].abs() < 1e-9, "the LED is dark before the program runs");
    e.advance(0.8).unwrap();
    let v = e.voltages()[LED_NODE];
    assert!((v - 3.3 * 1000.0 / 1050.0).abs() < 1e-6, "the program lit GP25: {v}");
}

#[test]
fn a_pico_record_checks_its_step_and_script() {
    let p = pico_doc("x=1\n", 1e-4);
    let d = &p.devices[0];
    let check = kinds::shape(kinds::RASPBERRY_PI_PICO).unwrap().check;
    assert!(check(d.pins.len(), &d.params, &d.blob).is_ok());
    let mut params = d.params.clone();
    params[kinds::pico_param::STEP_S] = 0.0;
    assert!(check(d.pins.len(), &params, &d.blob).is_err(), "step 0 is rejected");
    let mut blob = d.blob.clone();
    blob.push(256.0);
    assert!(check(d.pins.len(), &d.params, &blob).is_err(), "a script byte past 255 is rejected");
}

/// Classic `pumpRepl`'s nudge cadence: one CR LF on the first pump and then
/// on every 15th, while connected and no prompt has shown; the pumps fall at
/// the end of each `step(h)`, each step running from where the last one's
/// last instruction left the clock.
#[test]
fn the_repl_pump_nudges_every_fifteen_steps_until_the_prompt() {
    let mut b = PicoBoard::new(&super::r7_tests::bootrom(), &uf2());
    b.set_script(b"print(6*7)\n", 1e5);
    let mut t = 0.0;
    let mut seen_raw = false;
    while t < 1.2e9 {
        t += 1e8;
        loop {
            match b.run(t) {
                Stop::Deadline => break,
                Stop::Halt(h) => panic!("halted {h:?}"),
                _ => {}
            }
        }
        seen_raw |= String::from_utf8_lossy(b.serial_out()).contains("raw REPL");
    }
    let out = String::from_utf8_lossy(b.serial_out()).to_string();
    assert!(seen_raw, "raw mode entered: {out:?}");
    assert!(out.contains("42"), "the program ran: {out:?}");
    let (nudges, phase) = b.repl_state().unwrap();
    assert_eq!(phase, 2);
    assert!(nudges > 0, "nudged {nudges} times");
}
