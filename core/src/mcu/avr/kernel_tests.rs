//! The board as a kernel device (W4-AVR P2): `Family::Avr` in a loaded
//! program, its pins driven and read by the circuit through the engine.

use super::board::{AvrBoard, Stop};
use super::gpio::PinState;
use super::host::{AVR_START_UP_S, CLOCK_HZ};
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
fn the_start_up_delay_is_16k_ck_plus_14_ck_plus_65_ms_on_the_boards_fuses() {
    // ATmega328/P Atmel-42735B Table 13-4 p.52 on low fuse 0xFF (EDGEIC5):
    // 66.024875 ms at 16 MHz. Classic's AVR_START_UP_S pins the same bits.
    // EDGEIC5c: carried as whole cycles, 16K CK + 14 CK + 65 ms x 16 MHz.
    assert_eq!(super::host::AVR_START_UP_CYCLES, 16 * 1024 + 14 + 1_040_000);
    assert_eq!(super::host::AVR_START_UP_CYCLES, 1_056_398);
    assert_eq!(AVR_START_UP_S.to_bits(), 0x3FB0_E701_96D8_F4F9_u64, "{AVR_START_UP_S:e}");
    assert!((AVR_START_UP_S - 66.024875e-3).abs() < 1e-15);
}

#[test]
fn a_sketch_s_first_pin_write_comes_after_the_start_up_delay() {
    // EDGEIC5: from power-up the ATmega328P waits out its start-up from
    // reset (AVR_START_UP_S, 66.02 ms) before cycle 0, its pins inputs until
    // then. Blink's first digitalWrite(13, HIGH) at its own time t0 shows at
    // AVR_START_UP_S + t0, not at t0.
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((0.1 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let t0 = b.take_edges().into_iter().find(|e| e.pin == 13 && e.state == PinState::High).map(|e| e.cycle as f64 / CLOCK_HZ).expect("blink drives D13 high");
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(t0 + 1e-6).unwrap();
    assert!(!d13_high(&e), "D13 high at {} s, before the start-up delay ran out", t0 + 1e-6);
    e.advance(AVR_START_UP_S + t0 - 1e-6).unwrap();
    assert!(!d13_high(&e), "D13 high before {} s", AVR_START_UP_S + t0);
    e.advance(AVR_START_UP_S + t0 + 1e-6).unwrap();
    assert!(d13_high(&e), "D13 low after {} s", AVR_START_UP_S + t0);
}

#[test]
fn under_avr_running_a_board_loads_past_its_start_up_and_writes_at_the_program_s_own_times() {
    // AVRLEAD: option key 8 (AVR_RUNNING) is classic's test/helpers
    // avrRunningEngine(): the board's cycle 0 runs at the load, so each of
    // Blink's D13 edges shows at its own cycle time, and at a later
    // START_TIME the same edges shift by exactly that time.
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((1.2 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let edges: Vec<(f64, bool)> = b.take_edges().into_iter().filter(|e| e.pin == 13 && e.cycle > 16).map(|e| (e.cycle as f64 / CLOCK_HZ, e.state == PinState::High)).collect();
    assert!(edges.len() >= 2, "blink toggles D13 every 500 ms: {edges:?}");
    for start in [0.0, 0.25] {
        let mut p = uno(BLINK);
        p.options.avr_running = true;
        p.options.start_time = start;
        let mut e = Engine::load(&p).unwrap();
        for &(t, high) in &edges {
            let t = start + t;
            e.advance(t - 1e-6).unwrap();
            assert_eq!(d13_high(&e), !high, "start {start}: before the edge at {t}");
            e.advance(t + 1e-6).unwrap();
            assert_eq!(d13_high(&e), high, "start {start}: after the edge at {t}");
        }
    }
}

#[test]
fn under_avr_running_a_board_whose_supply_charges_a_capacitor_from_the_load_loads_past_its_start_up() {
    // DECAP1: a 10 uF decoupling capacitor on the 5 V the board runs from
    // starts at 0 V, so at the load instant the board reads unpowered and
    // its supply crosses 3 V some 5 us later. That is this load's own
    // power-up, which the seed covers (classic's avrRunningEngine() clears
    // the hold at the load and first judges the board after a step's
    // solve): the board must not wait 66 ms of start-up as after an outage.
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((0.1 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let t0 = b.take_edges().into_iter().find(|e| e.pin == 13 && e.state == PinState::High).map(|e| e.cycle as f64 / CLOCK_HZ).expect("blink drives D13 high");
    let mut p = uno(BLINK);
    p.options.avr_running = true;
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![5.0]);
    p.devices.push(dev(kinds::RESISTOR, 25, &[23, 1], vec![0.5]));
    p.devices.push(dev(kinds::CAPACITOR, 26, &[1, 0], vec![10e-6, 0.0, 0.0]));
    p.node_count = 24;
    let mut e = Engine::load(&p).unwrap();
    assert!(e.voltages()[1] < 1.0, "the capacitor starts discharged: {} V at the load", e.voltages()[1]);
    e.advance(1e-6).unwrap();
    assert!(!d13_high(&e), "D13 high at 1 us, with the supply at {} V", e.voltages()[1]);
    e.advance(t0 + 1e-4).unwrap();
    assert!(d13_high(&e), "D13 low {} s after the load: the board waited out a start-up", t0 + 1e-4);
}

#[test]
fn under_avr_running_a_reset_still_waits_out_the_start_up() {
    // AVRLEAD: the seed covers the load only; resetArduino boots the board
    // through its start-up from reset as classic's _avrBooted does.
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((0.1 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let t0 = b.take_edges().into_iter().find(|e| e.pin == 13 && e.state == PinState::High).map(|e| e.cycle as f64 / CLOCK_HZ).expect("blink drives D13 high");
    let mut p = uno(BLINK);
    p.options.avr_running = true;
    let mut e = Engine::load(&p).unwrap();
    e.advance(t0 + 1e-6).unwrap();
    assert!(d13_high(&e), "D13 low at {} s under AVR_RUNNING", t0 + 1e-6);
    e.advance(0.6).unwrap();
    e.board_call(0, 11, &[]).unwrap();
    e.advance(0.6 + t0 + 1e-6).unwrap();
    assert!(!d13_high(&e), "D13 high {} s after a reset, inside the start-up", t0 + 1e-6);
    e.advance(0.6 + AVR_START_UP_S + t0 + 1e-6).unwrap();
    assert!(d13_high(&e), "D13 low after the reset's start-up and the first write");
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
        // The board's cycle 0 runs AVR_START_UP_S after power-up (EDGEIC5).
        let t = t + AVR_START_UP_S;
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

/// The first D13 edge after `after` seconds of a fresh blink board's own
/// clock (cycle 0 at 0 s).
fn blink_edge_after(after: f64) -> f64 {
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((after.max(0.0) + 2.5) as u64 * CLOCK_HZ as u64, false) != Stop::Deadline {}
    b.take_edges().into_iter().filter(|x| x.pin == 13 && x.cycle as f64 / CLOCK_HZ > after).map(|x| x.cycle as f64 / CLOCK_HZ).next().expect("blink toggles D13")
}

/// D13 flips across `t` (it holds just before and changes just after).
fn d13_flips_at(e: &mut Engine, t: f64) -> bool {
    e.advance(t - 1e-6).unwrap();
    let before = d13_high(e);
    e.advance(t + 1e-6).unwrap();
    d13_high(e) != before
}

/// R176 (EDGEIC6): the battery pulled and put back. Below the power-on reset
/// threshold the ATmega328P resets; when power returns it takes the start-up
/// from reset (AVR_START_UP_S) and runs the sketch from address 0, so blink's
/// first edge after the outage is a fresh board's first edge, counted from
/// the power-up (it was freeze-and-resume before: the old clock went on).
#[test]
fn r176_the_battery_pulled_and_restored_restarts_the_sketch_after_the_start_up() {
    const T: f64 = AVR_START_UP_S;
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(1.2 + T).unwrap();
    e.set_params(&[(2, 0, 0.0)]).unwrap();
    e.advance(1.25 + T).unwrap();
    assert!(e.voltages()[15].abs() < 1e-9, "an unpowered board drives nothing");
    e.advance(3.0 + T).unwrap();
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    // In the start-up the pins are inputs: D13 reads its 1 kohm to ground.
    e.advance(3.0 + 1.5 * T).unwrap();
    assert!(e.voltages()[15].abs() < 1e-6, "D13 is an input during the start-up");
    let t = 3.0 + 2.0 * T + blink_edge_after(0.0);
    assert!(d13_flips_at(&mut e, t), "the restarted sketch's first edge at {t}");
}

/// R176 (EDGEIC6): the boards' extended fuse 0xFD enables the brown-out
/// detector at BODLEVEL 101, VBOT 2.7 V typical (ATmega328/P 42735B Table
/// 32-8). A dip to 2.0 V (below VBOT, above the power-on reset threshold
/// VPOT, 1.5 V typical rising, Table 32-7) resets the board as an outage
/// does; a sag to 2.8 V (above VBOT) leaves it running on its own clock.
#[test]
fn r176_a_dip_below_the_bod_level_resets_the_board_and_a_sag_above_it_does_not() {
    const T: f64 = AVR_START_UP_S;
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(1.2 + T).unwrap();
    e.set_params(&[(2, 0, 2.0)]).unwrap();
    e.advance(1.3 + T).unwrap();
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    let t = 1.3 + 2.0 * T + blink_edge_after(0.0);
    assert!(d13_flips_at(&mut e, t), "the dip restarts the sketch: first edge at {t}");

    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(1.2 + T).unwrap();
    e.set_params(&[(2, 0, 2.8)]).unwrap();
    let t = T + blink_edge_after(1.2);
    assert!(d13_flips_at(&mut e, t), "at 2.8 V the board runs on: its edge at {t}");
}

const BOOT_COUNT: &str = include_str!("../../../../test/sim/engine/__fixtures__/boot_count.hex");

/// R176 (EDGEIC6): the EEPROM keeps its bytes through an outage (it is
/// non-volatile; the outage resets the core only). boot_count counts its
/// boots in EEPROM byte 0 and sets D13 from the second.
#[test]
fn r176_the_eeprom_survives_an_outage() {
    const T: f64 = AVR_START_UP_S;
    let mut e = Engine::load(&uno(BOOT_COUNT)).unwrap();
    e.advance(0.2 + T).unwrap();
    assert_eq!(e.board_call(0, 4, &[]).unwrap()[0], 1.0, "the first boot");
    assert!(!d13_high(&e));
    e.set_params(&[(2, 0, 0.0)]).unwrap();
    e.advance(0.5 + T).unwrap();
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    e.advance(0.7 + 2.0 * T).unwrap();
    assert_eq!(e.board_call(0, 4, &[]).unwrap()[0], 2.0, "the EEPROM kept boot 1 and the sketch ran again");
    assert!(d13_high(&e));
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

/// P3-a: a board's power window is the strict VBOT- (2.675 V, R176 with the
/// BOD's hysteresis, EDGEIC6b) verdict with no ceiling: its floor is the least
/// `f64` above VBOT- (base's `vcc_min * 0.9`, W4AVR-14) and its ceiling
/// infinite, which every edge list skips.
#[test]
fn a_board_s_power_window_is_its_strict_3_v_verdict() {
    use crate::digital::power::{AVR_BOD_VHYST, AVR_VBOT};
    let mut board = dev(kinds::ARDUINO_UNO, 0, &[1, 0], vec![5.0, 1.0, 0.045]);
    board.pins.extend((0..20).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 21];
    let ic = crate::digital::IcRecord::from_device(&board);
    let (lo, hi) = crate::digital::levels::power_window(&ic);
    let minus = AVR_VBOT - AVR_BOD_VHYST / 2.0;
    assert_eq!(minus, 2.6750000000000003, "VBOT- = 2.7 - 0.05 / 2 in f64, classic's AVR_VBOT_MINUS");
    assert_eq!(hi, f64::INFINITY);
    assert!(lo.is_finite() && lo > minus && lo == f64::from_bits(minus.to_bits() + 1));
    assert_eq!(lo, crate::digital::power::BOARD_POWER_FLOOR);
    assert!(!crate::digital::power::powered(&ic, minus, 0.0));
    assert!(crate::digital::power::powered(&ic, lo, 0.0));
    // The nearer edge of any finite supply is the floor.
    assert!((1e9f64 - lo).abs() <= (1e9f64 - hi).abs());
}

/// EDGEIC6b: the BOD's hysteresis (ATmega328/P 42735B Table 32-7 p.370,
/// VHYST 50 mV; section 15.5 p.74: VBOT- = VBOT - VHYST/2, VBOT+ = VBOT +
/// VHYST/2). The supply is 10 ohm into 1 mF with the board's idle load
/// across it, so every change is a slow RC sag or recovery (tau about 9 ms).
/// A running board sagging to 2.69 V (below VBOT, above VBOT- 2.675) runs on;
/// a board held in reset by an outage and brought back to 2.71 V (above VBOT,
/// below VBOT+ 2.725) stays held; above VBOT+ it is released and boots.
/// boot_count counts its boots in EEPROM byte 0.
#[test]
fn the_bod_resets_below_vbot_minus_and_releases_above_vbot_plus() {
    const T: f64 = AVR_START_UP_S;
    let mut p = uno(BOOT_COUNT);
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![5.0]);
    p.devices.push(dev(kinds::RESISTOR, 25, &[23, 1], vec![10.0]));
    p.devices.push(dev(kinds::CAPACITOR, 26, &[1, 0], vec![1e-3, 0.0, 0.0]));
    p.node_count = 24;
    let r_idle: f64 = 5.0 / 0.045;
    let source_for = |v: f64| v * (r_idle + 10.0) / r_idle;
    let boots = |e: &mut Engine| e.board_call(0, 4, &[]).unwrap()[0];
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.3 + T).unwrap();
    assert_eq!(boots(&mut e), 1.0, "the first boot");
    // A slow sag to 2.69 V and back: the board never resets.
    e.set_params(&[(2, 0, source_for(2.69))]).unwrap();
    e.advance(0.5 + T).unwrap();
    let v = e.voltages()[1];
    assert!(v > 2.6750000000000003 && v < 2.7, "settled between VBOT- and VBOT: {v}");
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    e.advance(0.8 + 2.0 * T).unwrap();
    assert_eq!(boots(&mut e), 1.0, "a sag that stays above VBOT- does not reset the board");
    // An outage, then a slow recovery to 2.71 V: held in reset there.
    e.set_params(&[(2, 0, 0.0)]).unwrap();
    e.advance(1.0 + 2.0 * T).unwrap();
    e.set_params(&[(2, 0, source_for(2.71))]).unwrap();
    e.advance(1.4 + 3.0 * T).unwrap();
    let v = e.voltages()[1];
    assert!(v > 2.7 && v < 2.725, "settled between VBOT and VBOT+: {v}");
    assert_eq!(boots(&mut e), 1.0, "below VBOT+ the BOD still holds the reset");
    assert!(e.voltages()[15].abs() < 1e-6, "D13 tri-stated while held");
    // On to 5 V: released above VBOT+, it boots again.
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    e.advance(1.7 + 4.0 * T).unwrap();
    assert_eq!(boots(&mut e), 2.0, "released above VBOT+, the sketch ran again");
    assert!(d13_high(&e));
}

/// P3-a: a supply ramping up from 0 V (5 V behind 10 ohm into 1 mF, the
/// board's idle load across it) powers the board up at the instant it crosses
/// VBOT+, 2.725 V, where the BOD releases the reset it held from the load
/// (EDGEIC6b; ATmega328/P 42735B section 15.5 p.74; it was 2.7 V, one
/// threshold, before): blink's first D13 edges come that long after the
/// board's own.
#[test]
fn a_supply_ramp_through_3_v_powers_the_board_up_at_the_crossing_instant() {
    let mut p = uno(BLINK);
    // The board's 5v (node 1) is fed by a ramp now, not the fixed source.
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![5.0]);
    p.devices.push(dev(kinds::RESISTOR, 25, &[23, 1], vec![10.0]));
    p.devices.push(dev(kinds::CAPACITOR, 26, &[1, 0], vec![1e-3, 0.0, 0.0]));
    p.node_count = 24;
    let r_idle: f64 = 5.0 / 0.045;
    let v_th = 5.0 * r_idle / (r_idle + 10.0);
    let tau = 10.0 * r_idle / (r_idle + 10.0) * 1e-3;
    let plus = crate::digital::power::AVR_VBOT_PLUS;
    assert_eq!(plus, 2.725, "VBOT+ = 2.7 + 0.05 / 2 in f64, classic's AVR_VBOT_PLUS");
    let t_up = -tau * (1.0 - plus / v_th).ln();
    let mut b = AvrBoard::new(hex_words(BLINK));
    while b.advance((1.2 * CLOCK_HZ) as u64, false) != Stop::Deadline {}
    let first_high = b.take_edges().into_iter().find(|x| x.pin == 13 && x.state == PinState::High).expect("blink drives D13 HIGH").cycle as f64 / CLOCK_HZ;
    // The instant each first holds, bisected over fresh engines (one
    // advance each, so no step grid lands on it by construction).
    let first = |holds: &dyn Fn(&Engine) -> bool| {
        let (mut a, mut b) = (0.0f64, t_up + AVR_START_UP_S + first_high + 1e-3);
        while b - a > 1e-10 {
            let m = 0.5 * (a + b);
            let mut e = Engine::load(&p).unwrap();
            e.advance(m).unwrap();
            if holds(&e) { b = m } else { a = m }
        }
        b
    };
    let up = first(&|e| e.voltages()[1] > plus);
    // Loose: the engine integrates the RC; the exact claim is the next one.
    assert!((up - t_up).abs() < 1e-3 * t_up, "the RC ramp crosses VBOT+ at {up}, analytically {t_up}");
    let high = first(&d13_high);
    // The start-up delay counts from the power-up (EDGEIC5).
    assert!((high - (up + AVR_START_UP_S + first_high)).abs() < 1e-9, "blink's first HIGH at {high}: the board's own {first_high} after its start-up delay from power-up at {up}");
}

const INT_EDGES: &str = include_str!("../../../../test/sim/engine/__fixtures__/int_edges.hex");

/// P3b: the kernel's crossing watch on an interrupt input. D2 charges
/// through 1 kohm into 1 uF (a Stepped partition) when its source steps to
/// 5 V; INT0 (RISING, empty loop) answers at the 3 V crossing, so D13 rises
/// one ISR latency after it, not at the board's next 1 ms horizon.
#[test]
fn an_int0_input_is_watched_and_interrupts_at_its_crossing() {
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    let mut e = Engine::load(&p).unwrap();
    // 50 ms into the sketch, after the board's start-up delay (EDGEIC5).
    let t0 = 0.05 + AVR_START_UP_S;
    e.advance(t0).unwrap();
    assert!(!d13_high(&e));
    e.set_params(&[(1, 0, 5.0)]).unwrap();
    // 1 kohm || 1 Mohm into 1 uF, toward 5 V * 1M / (1M + 1k).
    let r: f64 = 1000.0 * 1e6 / (1e6 + 1000.0);
    let v_inf: f64 = 5.0 * 1e6 / (1e6 + 1000.0);
    let cross = t0 - r * 1e-6 * (1.0 - 3.0 / v_inf).ln();
    e.advance(cross - 2e-6).unwrap();
    assert!(!d13_high(&e), "before the crossing at {cross}");
    e.advance(cross + 20e-6).unwrap();
    assert!(d13_high(&e), "the ISR answered the crossing at {cross} within 20 us");
}

/// W4AVR-17 (0b): a crossing just after the sketch enables INT0 is taken
/// at its instant. `attachInterrupt` sets EIMSK at t_w, 2 ms into setup,
/// inside a run-ahead that began with no interrupt input (so no checkpoint);
/// the cap is sized so D2's 3 V crossing is 30 us after t_w. Before the
/// board stopped at that store, the crossing was given where the run-ahead
/// stood, up to a horizon (1 ms) late.
#[test]
fn a_crossing_just_after_int0_is_enabled_is_taken_at_its_instant() {
    // t_w from the program alone, one instruction at a time: the cycle the
    // EIMSK store runs, with the straps (D4, D5) read HIGH as the circuit
    // gives them (35 kohm pull-up against 1 Mohm), so the mode is RISING.
    let mut b = AvrBoard::new(hex_words(INT_EDGES));
    b.set_input(4, true);
    b.set_input(5, true);
    while b.interrupt_inputs() == 0 {
        let end = b.cpu.cycles + 1;
        b.advance(end, false);
        assert!(b.cpu.cycles < (0.01 * CLOCK_HZ) as u64, "INT0 is enabled 2 ms into setup");
    }
    let t_w = b.cpu.cycles as f64 / CLOCK_HZ;
    assert!(t_w > 2e-3 && t_w < 2.2e-3, "{t_w}");
    let r: f64 = 1000.0 * 1e6 / (1e6 + 1000.0);
    let v_inf: f64 = 5.0 * 1e6 / (1e6 + 1000.0);
    // The engine runs the board's cycle 0 at AVR_START_UP_S (EDGEIC5).
    let tau = (AVR_START_UP_S + t_w + 30e-6) / -(1.0 - 3.0 / v_inf).ln();
    let mut p = uno(INT_EDGES);
    p.devices[1].params[0] = 5.0;
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![tau / r, 0.0, 0.0]));
    let cross = AVR_START_UP_S + t_w + 30e-6;
    let mut e = Engine::load(&p).unwrap();
    e.advance(cross - 2e-6).unwrap();
    assert!(!d13_high(&e), "before the crossing at {cross}");
    e.advance(cross + 20e-6).unwrap();
    assert!(d13_high(&e), "the ISR answered the crossing at {cross} (INT0 enabled at {t_w}) within 20 us");
}

/// W4AVR-16 (0a): a watch change inside an instant that fails is rolled back
/// with it. The board's `watched` goes back with its family; before the fix
/// the solver kept the change, so a rolled-back disable left D2 unwatched
/// while the board believed it watched, and the pin never fired again.
#[test]
fn a_rolled_back_watch_change_puts_the_solver_s_watch_back() {
    use crate::events::DeviceId;
    use crate::solve::PartitionSolver;
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    let mut e = Engine::load(&p).unwrap();
    // 50 ms into the sketch, after the board's start-up delay (EDGEIC5).
    e.advance(0.05 + AVR_START_UP_S).unwrap();
    let s = e.debug_solver_concrete_mut();
    assert!(s.debug_board_watch(4, DeviceId(0)).0, "INT0 enabled watches D2");
    let token = s.begin_instant();
    s.set_board_watches(DeviceId(0), 0);
    assert!(!s.debug_board_watch(4, DeviceId(0)).0);
    s.rollback_instant(token);
    assert!(s.debug_board_watch(4, DeviceId(0)).0, "the rolled-back disable is undone");
    e.set_params(&[(1, 0, 5.0)]).unwrap();
    e.advance(0.06 + AVR_START_UP_S).unwrap();
    assert!(d13_high(&e), "the ISR still answers D2");
}

/// W4AVR-16 (0c): the last board watch leaving a partition takes the
/// suppliers its watches brought. A board's pins share its 5v/gnd partition,
/// so its own watches bring none; the supplier here is planted the way a
/// watch adds one (`add_supply_dependency`), on a forced-stepped RC that is a
/// partition of its own.
#[test]
fn unwatching_a_board_pin_drops_the_supplier_its_watch_added() {
    use crate::events::DeviceId;
    use crate::solve::PartitionSolver;
    let mut p = uno(INT_EDGES);
    p.devices.push(dev(kinds::CAPACITOR, 25, &[4, 0], vec![1e-6, 0.0, 0.0]));
    p.node_count = 25;
    p.devices.push(dev(kinds::RESISTOR, 26, &[1, 24], vec![1000.0]));
    p.devices.push(dev(kinds::CAPACITOR, 27, &[24, 0], vec![1e-6, 0.0, 0.0]));
    p.options.force_stepped = true;
    let mut e = Engine::load(&p).unwrap();
    // 50 ms into the sketch, after the board's start-up delay (EDGEIC5).
    e.advance(0.05 + AVR_START_UP_S).unwrap();
    let s = e.debug_solver_concrete_mut();
    assert_ne!(s.partition_of_node(4), s.partition_of_node(24));
    s.debug_add_supplier(4, 24);
    assert_eq!(s.debug_board_watch(4, DeviceId(0)), (true, 1), "D2 watched, reading node 24's partition");
    s.set_board_watches(DeviceId(0), 0);
    assert_eq!(s.debug_board_watch(4, DeviceId(0)), (false, 0), "no watch, no supplier");
}

/// The reload carry (W4-AVR P3b, item 2): `uno(hex)` loaded at `t` with the
/// records `taken` off another engine.
fn reloaded(hex: &str, t: f64, taken: &[f64]) -> Engine {
    let mut p = uno(hex);
    p.options.start_time = t;
    p.carry = taken.to_vec();
    Engine::load(&p).unwrap()
}

fn d13_trace(e: &mut Engine, from: f64, to: f64) -> Vec<bool> {
    let mut out = Vec::new();
    let mut t = from;
    while t < to {
        e.advance(t).unwrap();
        out.push(d13_high(e));
        t += 0.01;
    }
    out
}

#[test]
fn a_reload_with_the_same_hex_carries_the_running_board() {
    let mut whole = Engine::load(&uno(BLINK)).unwrap();
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    assert_eq!(super::host::carried_held(), 1, "the take stashes the board");
    let mut carried = reloaded(BLINK, 0.73, &taken);
    assert_eq!(super::host::carried_held(), 0, "the load claims it");
    drop(first);
    let want = d13_trace(&mut whole, 0.74, 2.3);
    assert_eq!(d13_trace(&mut carried, 0.74, 2.3), want, "the carried board runs on as the one never reloaded");
    // Cold, the program restarts at the reload: its toggles move by 0.73 s.
    let mut cold = reloaded(BLINK, 0.73, &[]);
    assert_ne!(d13_trace(&mut cold, 0.74, 2.3), want);
}

/// W4AVR-20: a load that fails after it seeded the board (its settle
/// fails: two sources at 1e308 in series make a node non-finite) leaves the
/// board in the store, so a retry with the same records still carries it.
#[test]
fn a_load_that_fails_after_seeding_leaves_the_board_for_a_retry() {
    let mut whole = Engine::load(&uno(BLINK)).unwrap();
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    let mut bad = uno(BLINK);
    bad.options.start_time = 0.73;
    bad.carry = taken.clone();
    bad.node_count = 25;
    bad.devices.push(dev(kinds::VOLTAGE_SOURCE, 25, &[23, 0], vec![1e308]));
    bad.devices.push(dev(kinds::VOLTAGE_SOURCE, 26, &[24, 23], vec![1e308]));
    assert!(Engine::load(&bad).is_err(), "the settle fails");
    assert_eq!(super::host::carried_held(), 1, "the failed load leaves the board in the store");
    let mut carried = reloaded(BLINK, 0.73, &taken);
    assert_eq!(super::host::carried_held(), 0, "the load that commits claims it");
    let want = d13_trace(&mut whole, 0.74, 2.3);
    assert_eq!(d13_trace(&mut carried, 0.74, 2.3), want, "the retry carries the running board");
}

/// W4AVR-20: a cold board on a load at a nonzero start time powers up at
/// that time, as classic's: its `ArduinoMcu` is built at the load with
/// `cpu.cycles` 0 and the next step runs it one step, not the time before
/// the load. So it runs as a board loaded at 0, shifted by the start time.
#[test]
fn a_cold_board_loaded_at_a_start_time_powers_up_then() {
    let mut fresh = Engine::load(&uno(BLINK)).unwrap();
    let mut late = reloaded(BLINK, 0.73, &[]);
    // Samples 3 ms off blink's 12.5 ms grid, so a cycle's rounding cannot move an edge across one.
    assert_eq!(d13_trace(&mut late, 0.733, 2.3), d13_trace(&mut fresh, 0.003, 2.3 - 0.73));
}

#[test]
fn a_reload_with_another_hex_or_no_record_starts_the_board_cold() {
    let mut first = Engine::load(&uno(BLINK)).unwrap();
    first.advance(0.73).unwrap();
    let taken = first.carry_take().unwrap().to_vec();
    let mut other = reloaded(PIN_ECHO, 0.73, &taken);
    let mut cold = reloaded(PIN_ECHO, 0.73, &[]);
    assert_eq!(d13_trace(&mut other, 0.74, 1.5), d13_trace(&mut cold, 0.74, 1.5));
    // A second take drops the first's board; dropping the engine, its own.
    first.carry_take().unwrap();
    assert_eq!(super::host::carried_held(), 1);
    drop(first);
    assert_eq!(super::host::carried_held(), 0, "a take nobody loads is released with its engine");
}

#[test]
fn a_snapshot_restores_the_board_with_the_circuit() {
    let mut e = Engine::load(&uno(BLINK)).unwrap();
    e.advance(0.37).unwrap();
    let snap = e.snapshot();
    let want = d13_trace(&mut e, 0.38, 1.9);
    e.restore(&snap);
    assert_eq!(d13_trace(&mut e, 0.38, 1.9), want);
    assert_eq!(super::host::carried_held(), 0, "a snapshot stashes nothing");
}

/// W4AVR-25: the board's supply past the ATmega328P's 6.0 V latches
/// `supply_overvoltage` (code 5) on its `5v` (pin 0) with the supply it saw,
/// as classic `_checkMcuSupplyOvervoltage`; it stays latched once the supply
/// comes back down, `reset_failures` clears it, and a supply at or under
/// 6.0 V latches nothing.
#[test]
fn a_supply_past_6_v_latches_supply_overvoltage_until_reset() {
    let failures = |e: &mut Engine| e.records(0).unwrap().to_vec();
    let mut p = uno(BLINK);
    p.devices[2].params[0] = 6.0;
    let mut e = Engine::load(&p).unwrap();
    e.advance(0.01).unwrap();
    assert!(failures(&mut e).is_empty(), "6.0 V is the limit, not past it");
    // The supply source is device 2, its volts param 0.
    e.set_params(&[(2, 0, 9.0)]).unwrap();
    e.advance(0.02).unwrap();
    let r = failures(&mut e);
    assert_eq!(r.len(), 7, "{r:?}");
    assert_eq!(&r[..3], &[0.0, 5.0, 0.0], "device 0, code 5, pin 0 (5v): {r:?}");
    assert_eq!((r[4], r[5]), (9.0, 6.0), "value and limit: {r:?}");
    assert!((0.01..=0.02).contains(&r[3]), "since at the edit: {r:?}");
    e.set_params(&[(2, 0, 5.0)]).unwrap();
    e.advance(0.03).unwrap();
    assert_eq!(failures(&mut e), r, "latched once the supply is back");
    e.reset_failures().unwrap();
    assert!(failures(&mut e).is_empty(), "cleared by reset");
    e.set_params(&[(2, 0, 7.0)]).unwrap();
    e.advance(0.04).unwrap();
    let r = failures(&mut e);
    assert_eq!((r.len(), r[4]), (7, 7.0), "latches again after a reset: {r:?}");
}

// W4AVR-45 (R173): batched reads give what stopping at every read gives.
// Each run below goes twice, once as loaded and once with every board's
// batch mask forced to 0 (`ics::TEST_STOP_PER_READ`), and the two must
// agree bit for bit on the whole board, not only the edges it shows.

const BUSY_NOINT: &str = include_str!("../../../../test/sim/engine/__fixtures__/busy_noint.hex");
const BUSY_INT: &str = include_str!("../../../../test/sim/engine/__fixtures__/busy_int.hex");
const BUSY_SERIAL: &str = include_str!("../../../../test/sim/engine/__fixtures__/busy_serial.hex");
const ANALOG_DIGITAL: &str = include_str!("../../../../test/sim/engine/__fixtures__/analog_digital.hex");
const PWM_LEVELS: &str = include_str!("../../../../test/sim/engine/__fixtures__/pwm_levels.hex");

/// One input to a run at its instant: parameter edits, or bytes typed on a
/// board's serial receiver.
#[derive(Clone)]
enum Edit {
    Params(Vec<(u32, u32, f64)>),
    Serial(u32, Vec<f64>),
}

fn fnv(words: &[f64]) -> u64 {
    words.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, w| (h ^ w.to_bits()).wrapping_mul(0x0100_0000_01b3))
}

/// What a run shows at its present: every node's voltage, and per board the
/// CPU (op 9: pc, sp, sreg, cycles, r0-r31), a hash of its whole data space
/// (op 10: registers, I/O and SRAM, then a hash of the CPU state over both),
/// and the serial bytes (op 1) and bus events (op 2) it made since the last
/// look.
fn look(e: &mut Engine, boards: &[u32]) -> Vec<u64> {
    let mut out: Vec<u64> = e.voltages().iter().map(|v| v.to_bits()).collect();
    for &b in boards {
        for op in [9u32, 1, 2] {
            out.push(u64::MAX - u64::from(op));
            out.extend(e.board_call(b, op, &[]).unwrap().iter().map(|v| v.to_bits()));
        }
        let mut data = e.board_call(b, 10, &[0.0, 4096.0]).unwrap().to_vec();
        assert!(data.len() >= 2048, "the data space: {}", data.len());
        // PINB, PINC, PIND are not compared: between a level's change and
        // the next read, the board stopping at reads holds it from the
        // cycle it stood at when given (often past the instant of a look),
        // the batched board from the cycle it was rewound to. Every read of
        // them is compared through what it made (registers, SRAM, edges).
        for a in [0x23, 0x26, 0x29] {
            data[a] = 0.0;
        }
        // The data space word by word (a difference names its address),
        // then the hash of the CPU state: op 9's words and the data.
        out.push(u64::MAX - 10);
        out.extend(data.iter().map(|v| v.to_bits()));
        let cpu = e.board_call(b, 9, &[]).unwrap().to_vec();
        out.push(fnv(&cpu) ^ fnv(&data).rotate_left(1));
    }
    out
}

fn apply(e: &mut Engine, edit: &Edit) {
    match edit {
        Edit::Params(p) => e.set_params(p).unwrap(),
        Edit::Serial(b, bytes) => {
            e.board_call(*b, 3, bytes).unwrap();
        }
    }
}

/// `load` run to `end`, looked at every `step` and at each edit's instant
/// (before the edit goes on), with the mask as loaded or forced to 0. Also
/// the mask the last board registration worked out.
fn run_mode(load: &dyn Fn() -> Engine, stop_per_read: bool, end: f64, step: f64, edits: &[(f64, Edit)], boards: &[u32]) -> (Vec<(f64, Vec<u64>)>, u32) {
    crate::devices::ics::TEST_STOP_PER_READ.with(|s| s.set(stop_per_read));
    let mut e = load();
    crate::devices::ics::TEST_STOP_PER_READ.with(|s| s.set(false));
    let mask = crate::devices::ics::TEST_LAST_MASK.with(|m| m.get());
    let t0 = e.time();
    let mut times: Vec<f64> = (1..).map(|k| t0 + k as f64 * step).take_while(|&t| t <= end).collect();
    times.extend(edits.iter().map(|x| x.0));
    times.sort_by(f64::total_cmp);
    times.dedup();
    let mut out = Vec::new();
    for t in times {
        e.advance(t).unwrap();
        out.push((t, look(&mut e, boards)));
        for (_, edit) in edits.iter().filter(|x| x.0 == t) {
            apply(&mut e, edit);
        }
    }
    (out, mask)
}

/// Both runs of `load`; they must agree at every look. The batched run's
/// mask is returned. `end` and the edits' times are the sketch's own: the
/// board's cycle 0 runs AVR_START_UP_S after the load (EDGEIC5), so both
/// move by that much (the looks through the start-up must agree too).
fn agree(name: &str, load: &dyn Fn() -> Engine, end: f64, step: f64, edits: &[(f64, Edit)], boards: &[u32]) -> u32 {
    let edits: Vec<(f64, Edit)> = edits.iter().map(|(t, x)| (t + AVR_START_UP_S, x.clone())).collect();
    let (end, edits) = (end + AVR_START_UP_S, &edits[..]);
    let (want, _) = run_mode(load, true, end, step, edits, boards);
    let (got, mask) = run_mode(load, false, end, step, edits, boards);
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(&want) {
        assert!(g.1 == w.1, "{name}: batched (mask {mask:#x}) and stop-per-read runs differ first at {} s: {}", w.0, first_difference(&g.1, &w.1));
    }
    mask
}

/// Where two looks first differ: the word's index, and both looks from
/// there (a voltage as volts, a board's words as the values `look` gave).
fn first_difference(got: &[u64], want: &[u64]) -> String {
    let k = got.iter().zip(want).position(|(a, b)| a != b).unwrap_or(got.len().min(want.len()));
    let show = |v: &[u64]| v.iter().skip(k).take(6).map(|&x| if x > u64::MAX - 16 { format!("op{}", u64::MAX - x) } else { format!("{}", f64::from_bits(x)) }).collect::<Vec<_>>().join(" ");
    let mark = want[..k].iter().rposition(|&x| x > u64::MAX - 16).map_or("voltages".to_string(), |m| format!("op{} word {}", u64::MAX - want[m], k - m - 1));
    format!("word {k} of {}/{} ({mark}): batched [{}] stop-per-read [{}]", got.len(), want.len(), show(got), show(want))
}

/// Changes of a source between 0 and 5 V: off the cycle grid, on it, and in
/// close pairs (the second 23 us after the first, after its rewind).
fn toggles(device: u32, first: f64, every: f64, n: usize) -> Vec<(f64, Edit)> {
    let mut out = Vec::new();
    for k in 0..n {
        let t = first + k as f64 * every;
        let t = if k % 3 == 1 { (t * CLOCK_HZ).round() / CLOCK_HZ } else { t };
        out.push((t, Edit::Params(vec![(device, 0, if k % 2 == 0 { 5.0 } else { 0.0 })])));
        if k % 4 == 2 {
            out.push((t + 2.3e-5, Edit::Params(vec![(device, 0, if k % 2 == 0 { 0.0 } else { 5.0 })])));
            out.push((t + 4.1e-5, Edit::Params(vec![(device, 0, if k % 2 == 0 { 5.0 } else { 0.0 })])));
        }
    }
    out
}

/// `uno(hex)` with one more source behind 1 kohm onto each node of `pins`
/// (board pins), devices 25, 27, ... (their resistors 26, 28, ...).
fn uno_driven(hex: &str, pins: &[usize]) -> Program {
    let mut p = uno(hex);
    for (k, &pin) in pins.iter().enumerate() {
        let n = p.node_count;
        p.devices.push(dev(kinds::VOLTAGE_SOURCE, 25 + 2 * k, &[n, 0], vec![0.0]));
        p.devices.push(dev(kinds::RESISTOR, 26 + 2 * k, &[n, 2 + pin], vec![1000.0]));
        p.node_count += 1;
    }
    p
}

/// A busy loop echoing D3 with INT0 (CHANGE) watching D2: both change, on
/// and off the cycle grid, alone, together and in close pairs.
#[test]
fn batched_reads_agree_with_read_stops_on_an_int0_board() {
    let p = uno_driven(BUSY_INT, &[3]);
    let mut edits = toggles(1, 1.1e-3, 7.3e-4, 24);
    edits.extend(toggles(25, 1.3e-3, 5.9e-4, 30));
    edits.push((9.0e-3, Edit::Params(vec![(1, 0, 5.0), (25, 0, 5.0)])));
    edits.push((9.5e-3, Edit::Params(vec![(1, 0, 0.0), (25, 0, 0.0)])));
    edits.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mask = agree("busy_int", &|| Engine::load(&p).unwrap(), 0.022, 1e-4, &edits, &[0]);
    assert_eq!(mask & 0b1100, 0b1100, "D2 and D3 batch: {mask:#x}");
}

/// Pins turning input, pulled up and output under the loop's reads (A4,
/// A5), with A0, A2 and D2 changing.
#[test]
fn batched_reads_agree_with_read_stops_as_pins_change_mode() {
    let p = uno_driven(ANALOG_DIGITAL, &[14, 16]);
    let mut edits = toggles(25, 0.9e-3, 6.1e-4, 30);
    edits.extend(toggles(27, 1.7e-3, 8.3e-4, 20));
    edits.extend(toggles(1, 2.2e-3, 1.9e-3, 8));
    edits.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mask = agree("analog_digital", &|| Engine::load(&p).unwrap(), 0.024, 1e-4, &edits, &[0]);
    assert_ne!(mask, 0);
}

/// Serial input typed while D3 changes: the echoed bytes (op 1) and the
/// UART's bus events (op 2) as well as the board.
#[test]
fn batched_reads_agree_with_read_stops_with_serial_and_bus_events() {
    let p = uno_driven(BUSY_SERIAL, &[3]);
    let mut edits = toggles(25, 1.05e-3, 6.7e-4, 30);
    for k in 0..12 {
        edits.push((2.0e-3 + k as f64 * 1.37e-3, Edit::Serial(0, vec![f64::from(65 + k as u8), 10.0])));
    }
    edits.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mask = agree("busy_serial", &|| Engine::load(&p).unwrap(), 0.022, 1e-4, &edits, &[0]);
    assert_ne!(mask & 0b1000, 0);
}

/// PWM from a second board (pwm_levels: D3 at 64, D5 at 128) is what a
/// busy_int board reads on D3 and watches with INT0 on D2: an input edge at
/// every PWM edge, off the reading board's own grid of stops.
#[test]
fn batched_reads_agree_with_read_stops_on_pwm_inputs() {
    let mut p = uno(PWM_LEVELS);
    let base = p.node_count;
    let mut reader = dev(kinds::ARDUINO_UNO, 40, &[1, 0], vec![5.0, 1.0, 0.045]);
    reader.pins.extend((0..20).map(|i| pin(match i {
        2 => 2 + 5,
        3 => 2 + 3,
        _ => base + i,
    })));
    reader.blob = vec![0.0; 21];
    reader.blob.extend(hex_words(BUSY_INT).iter().map(|&w| f64::from(w)));
    let reader_index = p.devices.len() as u32;
    p.devices.push(reader);
    for i in 0..20 {
        p.devices.push(dev(kinds::RESISTOR, 41 + i, &[base + i, 0], vec![if i == 13 { 1000.0 } else { 1e6 }]));
    }
    p.node_count = base + 20;
    let mask = agree("pwm", &|| Engine::load(&p).unwrap(), 0.02, 1e-4, &[], &[0, reader_index]);
    assert_ne!(mask & 0b1100, 0);
}

/// W4AVR-45 (2): a board's thresholds are 0.6 of its own supply, so a pin
/// on a fixed node reads a new level whenever that supply moves. Here a
/// triangle (4.5 V to 5.5 V at 50 Hz, a fixed node that moves along a line
/// between events) feeds the board while D3 sits on a fixed 3 V: D3 reads
/// LOW while the supply is past 5 V, a crossing no event marks. Stopping at
/// each read, the board sees it at its next read; batched, it took HIGH
/// until its next evaluation. A stepped supply (10 ohm into 1 mF) agrees
/// either way: its value moves only at the steps, which evaluate the board.
#[test]
fn batched_reads_agree_with_read_stops_on_a_moving_supply() {
    use crate::kinds::signal_gen_param as sg;
    let mut p = uno(BUSY_NOINT);
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_TRIANGLE as f64;
    params[sg::AMPLITUDE] = 0.5;
    params[sg::OFFSET] = 5.0;
    params[sg::FREQUENCY] = 50.0;
    params[sg::DUTY] = 0.5;
    params[sg::ENABLED] = 1.0;
    p.devices[2] = Device { kind: kinds::SIGNAL_GEN, component_index: 2, pins: vec![pin(1), pin(0)], params, blob: vec![0.0] };
    p.devices.push(dev(kinds::VOLTAGE_SOURCE, 25, &[5, 0], vec![3.0]));
    let (stop, _) = run_mode(&|| Engine::load(&p).unwrap(), true, 0.05 + AVR_START_UP_S, 1e-3, &[], &[0]);
    let shown: Vec<bool> = stop.iter().map(|(_, v)| f64::from_bits(v[15]) > 2.5).collect();
    assert!(shown.iter().any(|&h| h) && shown.iter().any(|&h| !h), "D13 echoes D3 HIGH and LOW: {shown:?}");
    let mask = agree("triangle supply", &|| Engine::load(&p).unwrap(), 0.05, 1e-3, &[], &[0]);
    assert_eq!(mask, 0, "a board on a moving supply does not batch");
    let mut p = uno(BUSY_NOINT);
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![6.0]);
    p.devices.push(dev(kinds::RESISTOR, 25, &[23, 1], vec![10.0]));
    p.devices.push(dev(kinds::CAPACITOR, 26, &[1, 0], vec![1e-3, 0.0, 0.0]));
    p.devices.push(dev(kinds::VOLTAGE_SOURCE, 27, &[5, 0], vec![3.0]));
    p.node_count = 24;
    let mask = agree("stepped supply", &|| Engine::load(&p).unwrap(), 0.03, 2e-3, &[], &[0]);
    assert_eq!(mask, 0, "a board on a moving supply does not batch");
}

/// W4AVR-45 (1): a reload that carries the board onto a circuit with
/// another mask (D3 now behind 1 kohm into 1 uF, which moves between
/// events), then a change on D2 at the reload's instant, which rewinds the
/// board below the cycle its new mask was logged at. The rewound board
/// keeps the new mask (POLL1: D3 batched, its crossings watched).
#[test]
fn batched_reads_agree_with_read_stops_after_a_reload_changes_the_mask() {
    // 7.1 ms into the sketch, after the board's start-up delay (EDGEIC5).
    let t = 0.0071 + AVR_START_UP_S;
    let load = |stop: bool| {
        let first = run_first(stop, t);
        move || {
            let mut p = uno_driven(BUSY_NOINT, &[3]);
            p.devices.push(dev(kinds::CAPACITOR, 27, &[5, 0], vec![1e-6, 0.0, 0.0]));
            p.options.start_time = t;
            p.carry = first.clone();
            Engine::load(&p).unwrap()
        }
    };
    fn run_first(stop: bool, t: f64) -> Vec<f64> {
        crate::devices::ics::TEST_STOP_PER_READ.with(|s| s.set(stop));
        let mut e = Engine::load(&uno_driven(BUSY_NOINT, &[3])).unwrap();
        crate::devices::ics::TEST_STOP_PER_READ.with(|s| s.set(false));
        e.advance(t).unwrap();
        e.carry_take().unwrap().to_vec()
    }
    let edits = vec![(t, Edit::Params(vec![(1, 0, 5.0), (25, 0, 5.0)])), (t + 4.0e-3, Edit::Params(vec![(25, 0, 0.0)])), (t + 6.0e-3, Edit::Params(vec![(1, 0, 0.0), (25, 0, 5.0)]))];
    let (want, _) = run_mode(&load(true), true, t + 0.012, 5e-5, &edits, &[0]);
    let (got, mask) = run_mode(&load(false), false, t + 0.012, 5e-5, &edits, &[0]);
    // POLL1: D3 on the RC is on a Stepped partition, which the board watches
    // (its crossings come with an evaluation at their instant), so it batches.
    assert_ne!(mask & 0b1000, 0, "D3 on the RC batches, watched: {mask:#x}");
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(&want) {
        assert!(g.1 == w.1, "after the reload: batched and stop-per-read runs differ first at {} s: {}", w.0, first_difference(&g.1, &w.1));
    }
    assert_eq!(super::host::carried_held(), 0);
}


/// UNOIDLE1: an Uno loaded with an empty hex (the shipped starter's: the
/// compiler's image is 16384 zero words, all NOP). Nothing it runs can
/// configure a pin, so its pins stay as reset leaves them, inputs with no
/// pull-up (ATmega328P 7810D section 14.2.1, Table 14-1: DDxn = PORTxn = 0
/// is "Input, No, Tri-state (Hi-Z)"), and the supply carries only the
/// board's idle draw. Closed form for `uno`'s circuit: every pin node is
/// held at 0 V by its resistor to ground (D2's source is at 0 V too), no pin
/// sources or sinks current, and the 5 V source carries the idle load `uno`
/// puts across it (5 V / (5 V / 45 mA) = 45 mA, classic's
/// `MCU_BOARD_IDLE_CURRENT_A`). Printed each step, so a run before and after
/// a change can be compared bit for bit.
#[test]
fn unoidle1_an_empty_hex_uno_keeps_its_pins_high_z_and_draws_its_idle_current() {
    let mut p = uno("");
    p.devices[0].blob.extend(std::iter::repeat_n(0.0, kinds::BOARD_FLASH_WORDS));
    let mut e = Engine::load(&p).unwrap();
    for t in [0.01, 0.07, 0.5, 1.0, 2.5] {
        e.advance(t).unwrap();
        let v = e.voltages();
        let i = e.currents();
        let bits: Vec<u64> = v.iter().chain(i.iter()).map(|x| x.to_bits()).collect();
        println!("unoidle1 t={t} i[0..5]={:?} bits={bits:x?}", &i[..5]);
        for pin in 0..20 {
            assert!(v[2 + pin].abs() <= 1e-9, "t {t}: pin {pin} at {} V", v[2 + pin]);
        }
        assert_eq!(i[0], 0.0, "t {t}: the board's pins carry no current");
        assert!((i[2].abs() - 0.045).abs() <= 1e-9, "t {t}: supply current {} A", i[2]);
    }
}

const ADAFRUIT_SSD1306: &str = include_str!("../../../../test/sim/engine/__fixtures__/adafruit_ssd1306.hex");

/// AVRCYC4: `uno(ADAFRUIT_SSD1306)` with an SSD1306 (device 25) on its bus,
/// supplied from the board's 5 V.
fn uno_with_oled() -> Program {
    use kinds::{ic_param, ssd1306_param};
    let mut p = uno(ADAFRUIT_SSD1306);
    let mut params = vec![0.0; ssd1306_param::COUNT];
    params[ic_param::VCC_MIN] = 1.65;
    params[ic_param::VCC_MAX] = 5.5;
    params[ic_param::NOMINAL] = 3.3;
    params[ssd1306_param::ADDRESS] = 0x3c as f64;
    params[ssd1306_param::HEIGHT] = 64.0;
    params[ssd1306_param::EXTERNAL_VCC] = 0.0;
    p.digital_slot_count = 1;
    p.devices.push(Device { kind: kinds::SSD1306, component_index: 25, pins: vec![pin(1), pin(0)], params, blob: vec![0.0, 1.0] });
    p
}

/// AVRCYC4 item 1: the panel's lit load (classic oled.ts: 250 ohm lit,
/// 500 kohm asleep) switches at the instant the display-on byte (AFh after
/// the charge pump's 8Dh 14h, SSD1306 rev 1.1 Table 9-1 and the charge pump
/// app note) reaches the panel, to the cycle, not where the board's
/// run-ahead (up to `HORIZON_CYCLES` past the evaluation) has got to.
/// Reference: the sketch cycle of that byte, 431660, from the manual-timed
/// avr8js re-run (ship-logs/avrcyc3/NOTES.md, AVRCYC3's bus events held to
/// it exactly), found again here on a bare board instruction by instruction;
/// its time is (cycle + the start-up from reset) / 16 MHz.
#[test]
fn an_ssd1306_s_lit_load_switches_at_the_display_on_byte_s_cycle() {
    use super::parts::I2cPart;
    use super::ssd1306::Ssd1306;
    let mut b = AvrBoard::new(hex_words(ADAFRUIT_SSD1306));
    let mut oled = Ssd1306::new(0x3c, 64);
    oled.powered = true;
    b.cpu.p.parts.i2c.push(I2cPart::Ssd1306(oled));
    let lit = |b: &AvrBoard| matches!(&b.cpu.p.parts.i2c[0], I2cPart::Ssd1306(d) if d.lit());
    while !lit(&b) {
        assert!(b.cpu.cycles < 2_000_000, "the sketch never lit the panel");
        let _ = b.advance(b.cpu.cycles + 1, false);
    }
    let byte = b.cpu.cycles;
    assert_eq!(byte, 431_660, "the display-on byte's cycle");
    let t = (byte + super::host::AVR_START_UP_CYCLES) as f64 / CLOCK_HZ;
    let cycle = 1.0 / CLOCK_HZ;
    let mut e = Engine::load(&uno_with_oled()).unwrap();
    let mut seen = Vec::new();
    // Every millisecond up to the byte (the frames a 1 ms host would see),
    // then the cycle before it and the cycle it lands in.
    let mut at = 1e-3;
    while at < t - cycle {
        e.advance(at).unwrap();
        seen.push((at, e.currents()[25]));
        at += 1e-3;
    }
    for at in [t - cycle, t - 0.5 * cycle, t + 0.5 * cycle, t + cycle] {
        e.advance(at).unwrap();
        seen.push((at, e.currents()[25]));
    }
    for &(at, i) in &seen {
        // Lit, the 250 ohm replaces the asleep 500 kohm (`lit.conductance`).
        let want = if at < t { 5.0 / 500e3 } else { 5.0 / 250.0 };
        assert!((i - want).abs() <= 1e-9 + 1e-3 * want, "t {at:.9} s (byte at {t:.9} s): panel current {i} A, want {want} A");
    }
}

// AVCC1 (release blocker 61): the ADC reads against the board's own AVCC.
// ATmega328/P (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016) section
// 28.7 p.315: ADC = VIN * 1024 / VREF; Table 28-3 p.316: REFS 01 is AVCC,
// which the Uno ties to its 5 V rail. adc_bits.ino (`analogRead(A0)` every
// 1 ms; REFS 01, A0) shows the 10 bits on D2-D11.

const ADC_BITS: &str = include_str!("../../../../test/sim/engine/__fixtures__/adc_bits.hex");

/// The count adc_bits shows: D2..D11 (nodes 4..13 in `uno`), bit k on D(2+k),
/// HIGH above half the rail (node 1).
fn adc_bits_shown(e: &Engine) -> u32 {
    let v = e.voltages();
    let rail = v[1] - v[0];
    (0..10).fold(0, |m, k| m | (u32::from(v[4 + k] - v[0] > rail / 2.0) << k))
}

/// A0 (node 16) on a 10k/10k divider of the board's 5 V (node 1); with
/// `uno`'s 1 Mohm from A0 to ground the ratio is (10k || 1M) / (10k + 10k || 1M),
/// whatever the rail: the datasheet's count is floor(ratio * 1024) = 509.
fn ratiometric_count() -> u32 {
    let rp: f64 = 1.0 / (1.0 / 1e4 + 1.0 / 1e6);
    ((rp / (1e4 + rp)) * 1024.0).floor() as u32
}

fn with_rail_divider(mut p: Program) -> Program {
    p.devices.push(dev(kinds::RESISTOR, 40, &[1, 16], vec![1e4]));
    p.devices.push(dev(kinds::RESISTOR, 41, &[16, 0], vec![1e4]));
    p
}

/// The Uno's 5 V fed from a 5 V source through 2 ohm with a 50 ohm load on
/// the rail beside the board's own idle draw sits near 4.73 V; a divider of
/// that rail on A0 reads the ratiometric count (509), not A0's volts over a
/// fixed 5.0 V (481, what both engines read before AVCC1).
#[test]
fn avcc1_analog_read_of_a_sagging_rail_divider_reads_against_the_rail() {
    assert_eq!(ratiometric_count(), 509);
    let mut p = with_rail_divider(uno(ADC_BITS));
    p.devices[2] = dev(kinds::VOLTAGE_SOURCE, 2, &[23, 0], vec![5.0]);
    p.devices.push(dev(kinds::RESISTOR, 42, &[23, 1], vec![2.0]));
    p.devices.push(dev(kinds::RESISTOR, 43, &[1, 0], vec![50.0]));
    p.node_count = 24;
    let mut e = Engine::load(&p).unwrap();
    for t in [0.15, 0.2, 0.25] {
        e.advance(t).unwrap();
        let v = e.voltages();
        let (rail, a0) = (v[1] - v[0], v[16] - v[0]);
        assert!(rail < 4.8 && rail > 4.6, "the rail sags measurably: {rail}");
        let fixed = (a0 * 1024.0 / 5.0).floor() as u32;
        assert_eq!(adc_bits_shown(&e), ratiometric_count(), "t {t}: A0 {a0} V on a {rail} V rail; floor(A0 * 1024 / AVCC) = 509 (a fixed 5.0 V gives {fixed})");
    }
}

/// The rail moving under the board (a 4.0-5.0 V, 50 Hz triangle as its
/// supply): AVCC is read at each sample's sample-and-hold instant with A0,
/// so every sample of the rail's divider reads the ratiometric count; a
/// reference read at another instant (or a fixed 5.0 V) would read the
/// rail's motion (407-509 over the triangle at a fixed 5.0 V).
#[test]
fn avcc1_analog_read_of_a_moving_rail_divider_takes_avcc_at_the_sample_instant() {
    use crate::kinds::signal_gen_param as sg;
    let mut p = with_rail_divider(uno(ADC_BITS));
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_TRIANGLE as f64;
    params[sg::AMPLITUDE] = 0.5;
    params[sg::OFFSET] = 4.5;
    params[sg::FREQUENCY] = 50.0;
    params[sg::DUTY] = 0.5;
    params[sg::ENABLED] = 1.0;
    p.devices[2] = Device { kind: kinds::SIGNAL_GEN, component_index: 2, pins: vec![pin(1), pin(0)], params, blob: vec![0.0] };
    let mut e = Engine::load(&p).unwrap();
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    let mut seen = std::collections::BTreeMap::new();
    let mut t = 0.1;
    while t < 0.14 {
        e.advance(t).unwrap();
        let rail = e.voltages()[1];
        lo = lo.min(rail);
        hi = hi.max(rail);
        *seen.entry(adc_bits_shown(&e)).or_insert(0) += 1;
        t += 2.5e-4;
    }
    assert!(lo < 4.1 && hi > 4.9, "the rail moves over the triangle: {lo}..{hi}");
    assert_eq!(seen.keys().copied().collect::<Vec<_>>(), vec![ratiometric_count()], "every sample reads floor(ratio * 1024): {seen:?}");
}

/// SLEEP3: `uno`'s circuit running `tail` after a 16.4 ms delay loop
/// (r19:r18 counted down from 0: 65,536 x 4 cycles), its idle resistor the
/// board's rest without the awake chip (compile/boards.ts for a program
/// that can sleep): 45 mA less `ICC_ACTIVE_A`.
fn sleeper(tail: &[u16]) -> Program {
    let mut words = vec![0xE020, 0xE030, 0x5021, 0x4030, 0xF7E9];
    words.extend_from_slice(tail);
    let mut p = uno("");
    p.devices[0].blob.truncate(21);
    p.devices[0].blob.extend(words.iter().map(|&w| f64::from(w)));
    p.devices[3].params[0] = 5.0 / (0.045 - super::sleep::ICC_ACTIVE_A);
    p
}

/// The 5 V source's current (device 2) at `t`: 5 pA over the loads, the
/// solver's 1e-12 S gmin on the 5 V node, so the checks hold to 0.1 nA.
fn supply_at(e: &mut Engine, t: f64) -> f64 {
    e.advance(t).unwrap();
    e.currents()[2].abs()
}

/// Awake (4 ms after the start-up) the board draws its 45 mA; asleep (the
/// delay loop ends 16.4 ms after it) the chip draws `asleep_a` in place of
/// its awake share: the board's 5 V current drops by the datasheet's
/// difference, and the regulator, USB chip and LED's 35 mA stay.
fn assert_sleep_current(tail: &[u16], asleep_a: f64) {
    use super::sleep::ICC_ACTIVE_A;
    let mut e = Engine::load(&sleeper(tail)).unwrap();
    let awake = supply_at(&mut e, AVR_START_UP_S + 4e-3);
    let asleep = supply_at(&mut e, AVR_START_UP_S + 30e-3);
    assert!((awake - 0.045).abs() < 1e-10, "awake {awake}");
    assert!((asleep - (0.045 - ICC_ACTIVE_A + asleep_a)).abs() < 1e-10, "asleep {asleep}, want {}", 0.045 - ICC_ACTIVE_A + asleep_a);
}

#[test]
fn a_board_in_power_down_draws_figure_34_11_in_place_of_figure_34_2() {
    // SMCR = SM power-down | SE; SLEEP; RJMP . (no interrupt, no watchdog:
    // it sleeps on).
    assert_sleep_current(&[0xE005, 0xBF03, 0x9588, 0xCFFF], super::sleep::ICC_POWER_DOWN_A);
}

#[test]
fn a_board_in_power_down_with_the_watchdog_on_draws_figure_34_12() {
    // WDTCSR = WDIE (interrupt mode, no reset; SREG.I clear, so it wakes
    // nothing), then power-down.
    use super::sleep::{ICC_POWER_DOWN_A, ICC_WDT_A};
    assert_sleep_current(&[0xE400, 0x9300, 0x0060, 0xE005, 0xBF03, 0x9588, 0xCFFF], ICC_POWER_DOWN_A + ICC_WDT_A);
    assert!((ICC_POWER_DOWN_A + ICC_WDT_A - 6.54e-6).abs() < 1e-18);
}

#[test]
fn a_board_idle_with_the_adc_on_draws_figure_34_7_and_table_34_2_s_adc() {
    // ADCSRA = ADEN, then SMCR = SM idle | SE; SLEEP.
    use super::sleep::{ICC_ADC_IDLE_A, ICC_IDLE_A};
    assert_sleep_current(&[0xE800, 0x9300, 0x007A, 0xE001, 0xBF03, 0x9588, 0xCFFF], ICC_IDLE_A + ICC_ADC_IDLE_A);
    assert!((ICC_ADC_IDLE_A - 0.221 * 2.405e-3).abs() < 1e-18);
}

#[test]
fn power_save_and_extended_standby_draw_the_32_khz_oscillator_only_while_as2_runs_it() {
    // 14.6 p.65: with ASSR.AS2 clear the Timer/Counter oscillator is stopped
    // in sleep, so power-save draws power-down's figure 34-11 and extended
    // standby standby's (an Uno or Nano has no TOSC crystal); figure 34-13's
    // 0.651 uA holds only with AS2 set (orchestrator review of SLEEP3).
    use super::sleep::{ICC_EXTENDED_STANDBY_A, ICC_POWER_DOWN_A, ICC_POWER_SAVE_A, ICC_STANDBY_A};
    // SMCR = SM power-save | SE; SLEEP; RJMP .
    assert_sleep_current(&[0xE007, 0xBF03, 0x9588, 0xCFFF], ICC_POWER_DOWN_A);
    // SMCR = SM extended standby | SE; SLEEP; RJMP .
    assert_sleep_current(&[0xE00F, 0xBF03, 0x9588, 0xCFFF], ICC_STANDBY_A);
    // ASSR = AS2 first: the oscillator runs and its share is drawn.
    assert_sleep_current(&[0xE200, 0x9300, 0x00B6, 0xE007, 0xBF03, 0x9588, 0xCFFF], ICC_POWER_SAVE_A);
    assert_sleep_current(&[0xE200, 0x9300, 0x00B6, 0xE00F, 0xBF03, 0x9588, 0xCFFF], ICC_EXTENDED_STANDBY_A);
}

#[test]
fn a_program_with_no_sleep_keeps_the_one_idle_resistor() {
    // The same delay loop then RJMP .: no SLEEP in flash, no chip load; the
    // full 45 mA resistor alone draws the board's current, as classic.
    let mut p = sleeper(&[0xCFFF]);
    p.devices[3].params[0] = 5.0 / 0.045;
    let mut e = Engine::load(&p).unwrap();
    for t in [AVR_START_UP_S + 4e-3, AVR_START_UP_S + 30e-3] {
        let i = supply_at(&mut e, t);
        assert!((i - 0.045).abs() < 1e-10, "{i}");
    }
}
