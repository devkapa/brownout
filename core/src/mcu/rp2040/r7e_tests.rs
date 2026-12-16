//! W7-R7e: the Pico's pads as the circuit sees them, and its USB CDC text.
//!
//! RP2040 Datasheet (RP-008371-DS-2, release 13, build date 19/11/2026),
//! section 2.19.6.3, Table 346 "GPIO0... GPIO29 Registers" (PADS_BANK0,
//! offsets 0x004..0x078), p. 292: PUE (bit 3) resets to 0x0 and PDE (bit 2)
//! to 0x1, so every user GPIO comes out of reset pulled down. Classic shows
//! the pad through rp2040js's `GPIOPin.value`, computed from the pad register
//! each time it is read, so the pull-down is on the circuit before any
//! program runs.

use super::board::{PicoBoard, GPIO_PINS};
use super::host::PicoHost;
use super::r7d_tests::pico_doc;
use super::sio::{PIN_INPUT, PIN_INPUT_BUSKEEPER, PIN_INPUT_PULLDOWN, PIN_INPUT_PULLUP};
use super::Rp2040;
use crate::engine::Engine;

const PADS_BANK0: u32 = 0x4001_c000;
const GP14_NODE: usize = 2 + 14;

#[test]
fn every_gpio_pad_is_shown_pulled_down_from_reset() {
    let host = PicoHost::new(PicoBoard::from_machine(Rp2040::new()), 0.0);
    for pin in 0..GPIO_PINS {
        assert_eq!(host.shown(pin), PIN_INPUT_PULLDOWN, "GPIO{pin} at reset (PDE resets to 1)");
    }
}

#[test]
fn the_pad_pulls_follow_the_pad_register() {
    // PUE bit 3, PDE bit 2, both the bus keeper; IE bit 6 kept set.
    let mut b = PicoBoard::from_machine(Rp2040::new());
    for (value, want) in [(0x48, PIN_INPUT_PULLUP), (0x40, PIN_INPUT), (0x4c, PIN_INPUT_BUSKEEPER), (0x44, PIN_INPUT_PULLDOWN)] {
        b.m.write_u32(PADS_BANK0 + 4 + 4 * 14, value);
        assert_eq!(b.drive_state(14), want, "pad 0x{value:02x}");
    }
}

/// A Pico doc whose GP14 has 1 Mohm to the 3.3 V rail instead of to ground.
fn gp14_to_rail(script: &str) -> Engine {
    let mut p = pico_doc(script, 1e-4);
    p.devices[2 + 14].pins[1].node = 1;
    Engine::load(&p).unwrap()
}

/// 3.3 V across 1 Mohm and classic's 65 kohm pad pull (`RP2040_PULL_R`).
const PULLED_DOWN_V: f64 = 3.3 * 65_000.0 / 1_065_000.0;

#[test]
fn the_circuit_sees_the_reset_pull_down_before_the_script_runs() {
    let mut e = gp14_to_rail("x = 1\n");
    e.advance(0.002).unwrap();
    let v = e.voltages()[GP14_NODE];
    assert!((v - PULLED_DOWN_V).abs() < 1e-6, "GP14 pulled down at boot: {v} V, want {PULLED_DOWN_V}");
}

#[test]
fn micropython_moves_the_pulls_from_their_reset_state() {
    let mut e = gp14_to_rail("from machine import Pin\nPin(14, Pin.IN, Pin.PULL_UP)\n");
    e.advance(0.002).unwrap();
    assert!((e.voltages()[GP14_NODE] - PULLED_DOWN_V).abs() < 1e-6, "pulled down before the script");
    e.advance(0.8).unwrap();
    assert!((e.voltages()[GP14_NODE] - 3.3).abs() < 1e-4, "the script's pull-up: {} V", e.voltages()[GP14_NODE]);
    let mut e = gp14_to_rail("from machine import Pin\nPin(14, Pin.IN, Pin.PULL_UP)\nPin(14, Pin.IN, Pin.PULL_DOWN)\n");
    e.advance(0.8).unwrap();
    assert!((e.voltages()[GP14_NODE] - PULLED_DOWN_V).abs() < 1e-6, "the script's pull-down: {} V", e.voltages()[GP14_NODE]);
}

/// W7-R7e P4: the board's USB CDC text through the host's serial drain (board
/// call op 1, as the AVR's): classic's `cdc.onSerialData` bytes, each once.
#[test]
fn the_cdc_text_drains_once_through_the_board_call() {
    let mut e = Engine::load(&pico_doc("print('hel' + 'lo')\n", 1e-4)).unwrap();
    e.advance(0.8).unwrap();
    let take = |e: &mut Engine| -> String { e.board_call(0, 1, &[]).unwrap().iter().map(|&b| b as u8 as char).collect() };
    let first = take(&mut e);
    assert!(first.contains("MicroPython") && first.contains("raw REPL"), "the banner and raw mode: {first:?}");
    assert!(first.contains("OKhello\r\n"), "the program's output: {first:?}");
    assert_eq!(take(&mut e), "", "drained bytes are not given again");
    e.advance(0.9).unwrap();
    let rest = take(&mut e);
    assert!(!rest.contains("hello"), "no repeat after more time: {rest:?}");
}

/// W7-R7f: the pads the circuit sees, one GPIOPinState code a header pin in
/// record order (`PICO_LOGIC_PINS`), through the read-only board call op 16
/// (test-only use: the Pico corpus builds the board's current per pin from
/// it). Off the hot path: it reads `PicoHost::shown` and changes nothing.
#[test]
fn the_pad_states_read_through_the_board_call() {
    use super::sio::{PIN_HIGH, PIN_INPUT_PULLUP};
    use crate::kinds::PICO_LOGIC_PINS;
    let mut e = gp14_to_rail("from machine import Pin\nPin(14, Pin.IN, Pin.PULL_UP)\nPin(15, Pin.OUT).value(1)\n");
    e.advance(0.002).unwrap();
    let at_boot: Vec<u32> = e.board_call(0, 16, &[]).unwrap().iter().map(|&c| c as u32).collect();
    assert_eq!(at_boot, vec![PIN_INPUT_PULLDOWN; PICO_LOGIC_PINS], "every pad pulled down at boot");
    e.advance(0.8).unwrap();
    let after: Vec<u32> = e.board_call(0, 16, &[]).unwrap().iter().map(|&c| c as u32).collect();
    assert_eq!((after[14], after[15], after[16]), (PIN_INPUT_PULLUP, PIN_HIGH, PIN_INPUT_PULLDOWN), "the script's pads");
    assert_eq!(e.board_call(0, 16, &[]).unwrap().len(), PICO_LOGIC_PINS, "a read: the same answer again");
}
