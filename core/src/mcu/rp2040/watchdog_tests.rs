//! PICOWDG (release blocker 74, interim): a watchdog reset the model cannot
//! carry out is reported, never run past.
//!
//! References: RP2040 Datasheet (build of 17 December 2026) 4.7.1 p.520 (the
//! watchdog resets what the PSM and RESETS WDSEL registers select), 4.7.3
//! p.520 (the counter is decremented twice per tick, RP2040-E1, so LOAD 2000
//! is 1000 us at the 1 us tick), Table 567 p.523 (CTRL bit 31 TRIGGER, bit 30
//! ENABLE), 2.13.4 p.166 (the power-on state machine's WDSEL).
//!
//! The assertions read the stop through `Debug`, so this file compiles on the
//! base commit for the fail-first run.

use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const STACK: u32 = 0x2000_8000;
const PSM_WDSEL: u32 = 0x4001_0008;
const WATCHDOG_CTRL: u32 = 0x4005_8000;
/// Everything but ROSC and XOSC, as pico-sdk's `_watchdog_enable` sets it.
const ALL: u32 = 0x1_fffc;
const TRIGGER: u32 = 1 << 31;
const ENABLE: u32 = 1 << 30;

const ADD: u16 = 0x3001; // ADDS r0, #1
const FEED: u16 = 0x606a; // STR r2, [r5, #4] (LOAD)
const WFI: u16 = 0xbf30;

/// Hand-assembled Thumb, position independent: WDSEL, LOAD, CTRL, then
/// `body; B body` for ever.
fn image(body: u16, wdsel: u32, load: u32, ctrl: u32) -> Vec<u32> {
    let halves: [u16; 10] = [
        0x4c04, // LDR r4, =PSM_WDSEL
        0x4d05, // LDR r5, =WATCHDOG_CTRL
        0x4905, // LDR r1, =wdsel
        0x4a06, // LDR r2, =load
        0x4b06, // LDR r3, =ctrl
        0x6021, // STR r1, [r4]
        0x606a, // STR r2, [r5, #4]
        0x602b, // STR r3, [r5]
        body,
        0xe7fd, // B body
    ];
    let mut words: Vec<u32> = halves.chunks(2).map(|c| u32::from(c[0]) | (u32::from(c[1]) << 16)).collect();
    words.extend([PSM_WDSEL, WATCHDOG_CTRL, wdsel, load, ctrl]);
    words
}

/// Runs the image until a stop or `nanos`.
fn run(words: &[u32], nanos: f64) -> Rp2040 {
    let mut m = Rp2040::new();
    let o = (CODE - RAM) as usize;
    for (i, w) in words.iter().enumerate() {
        m.sram[o + 4 * i..o + 4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    m.cpu.vtor = RAM;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    while m.stop.is_none() && m.clock.nanos < nanos {
        m.step();
    }
    m
}

fn stop(m: &Rp2040) -> String {
    format!("{:?}", m.stop)
}

#[test]
fn a_ctrl_trigger_stops_at_the_instruction() {
    let m = run(&image(ADD, ALL, 0, TRIGGER), 1e6);
    assert!(stop(&m).starts_with("Some(WatchdogReset"), "ran on: {} with r0 = {}", stop(&m), m.cpu.r[0]);
    assert_eq!(m.cpu.r[0], 0, "nothing after the trigger ran");
}

#[test]
fn the_timer_reaching_zero_stops_at_that_instant() {
    for body in [ADD, WFI] {
        let m = run(&image(body, ALL, 2000, ENABLE), 5e6);
        assert!(stop(&m).starts_with("Some(WatchdogReset"), "body {body:#06x} ran on: {}", stop(&m));
        // Enabled within a few cycles of the start, so 1000 us after it.
        assert!((m.clock.nanos - 1e6).abs() < 200.0, "{} ns", m.clock.nanos);
    }
}

#[test]
fn a_fed_watchdog_never_stops() {
    let m = run(&image(FEED, ALL, 2000, ENABLE), 5e6);
    assert_eq!(stop(&m), "None");
}

#[test]
fn with_nothing_selected_in_wdsel_nothing_is_reset() {
    for (load, ctrl) in [(0, TRIGGER), (2000, ENABLE)] {
        let m = run(&image(ADD, 0, load, ctrl), 3e6);
        assert_eq!(stop(&m), "None");
        assert!(m.cpu.r[0] > 0);
    }
}

/// Through the engine: the advance fails with the reason at the instant of the
/// reset (`-4`, as CORE1R's launch), and stays failed.
#[cfg(feature = "avr")]
#[test]
fn the_engine_advance_fails_with_the_watchdog_reset_reason() {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let dev = |kind: u32, ci: usize, pins: &[usize], params: Vec<f64>| Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] };
    for (load, ctrl, before) in [(0, TRIGGER, 0.0), (2000, ENABLE, 0.9e-3)] {
        let words = image(ADD, ALL, load, ctrl);
        let mut board = dev(kinds::RASPBERRY_PI_PICO, 0, &[1, 0], vec![3.3, 1.0, 0.0, 1e-4]);
        board.pins.extend((0..kinds::PICO_LOGIC_PINS).map(|i| pin(2 + i)));
        board.blob = vec![0.0; 1 + kinds::PICO_LOGIC_PINS];
        board.blob.push(0.0);
        board.blob.push(words.len() as f64);
        board.blob.extend(words.iter().map(|&w| f64::from(w)));
        let mut devices = vec![board, dev(kinds::VOLTAGE_SOURCE, 1, &[1, 0], vec![3.3])];
        for i in 0..kinds::PICO_LOGIC_PINS {
            devices.push(dev(kinds::RESISTOR, 2 + i, &[2 + i, 0], vec![1e6]));
        }
        let program = Program { carry: Vec::new(), node_count: 30, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices };
        let mut e = Engine::load(&program).unwrap();
        if before > 0.0 {
            e.advance(before).expect("the watchdog has not expired yet");
        }
        let err = e.advance(2e-3).expect_err("the reset fails the run");
        assert_eq!(err.code, -4);
        assert!(err.message.starts_with("pico-watchdog-reset: "), "{}", err.message);
        let again = e.advance(2e-3).expect_err("still failing");
        assert!(again.message.starts_with("pico-watchdog-reset: "), "{}", again.message);
    }
}
