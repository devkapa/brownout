//! SLEEP2 / RESETAREF2: the Uno's and the Nano's reset path through the
//! registered bootloader run from flash (boot.rs), against the bare
//! ATmega328P's (sleep_tests.rs, Atmel-42735B 15.9.1-15.9.2). The image is
//! arduino:avr 1.8.7's optiboot_atmega328.hex, read at test time
//! (`boot::test_bootloader_words`, override `BROWNOUT_AVR_BOOTLOADER_HEX`)
//! and never copied here; without it the image tests print a SKIPPED line
//! naming the missing file and pass, and the gate fails on that line.
//!
//! The program (sleep_tests.rs WDT_RESET, behind the same 57-word vector
//! table): `rjmp main` (2); main: ldi r16,0x38; out DDRB,r16; in r16,MCUSR;
//! sbrc r16,3; sbi PORTB,5 (D13: only with WDRF set); sbi PORTB,4 (D12);
//! ldi r16,0x08; sts WDTCSR,r16 (system reset mode, 16 ms); rjmp .

use super::board::{AvrBoard, Edge, Stop};
use super::boot::{reset_vector_of, with_test_bootloader, EXTRF};
use super::sleep::{MCUSR, WDT_CK_CYCLES};
use super::gpio::PinState;
use super::host::AVR_START_UP_CYCLES;

const WDT_CK: u64 = 125;
const PERIOD: u64 = 2048 * WDT_CK;
const D12: u8 = 12;
const D13: u8 = 13;

fn program() -> Vec<u16> {
    let mut p = vec![0xC000 | 56];
    for i in 1..=51u16 {
        p.push(0xC000 | (51 - i));
    }
    // isr (unused here), then main.
    p.extend_from_slice(&[0x9a2d, 0xb556, 0x2711, 0xbb1d, 0x9518, 0xe308, 0xb904]);
    p.extend_from_slice(&[0xb704, 0xfd03, 0x9a2d, 0x9a2c, 0xe008, 0x9300, 0x0060, 0xcfff]);
    p
}

fn run(b: &mut AvrBoard, end: u64) {
    while b.advance(end, true) != Stop::Deadline {}
}

fn rises(edges: &[Edge], pin: u8) -> Vec<u64> {
    edges.iter().filter(|e| e.pin == pin && e.state == PinState::High).map(|e| e.cycle).collect()
}

fn inputs(edges: &[Edge], pin: u8) -> Vec<u64> {
    edges.iter().filter(|e| e.pin == pin && e.state == PinState::Input).map(|e| e.cycle).collect()
}

/// From main's first instruction to D12's sbi with MCUSR 0: rjmp (2), ldi,
/// out, in (3), sbrc skipping the one-word sbi (2).
const TO_D12_CLEAR: u64 = 7;

/// The Nano's boot reset address is 768 words below the image (boot.rs).
const NANO_SLIDE: u64 = 0x3f00 - 0x3c00;

/// Cycles from the image's first instruction to the sketch's first after a
/// watchdog reset (MCUSR holds WDRF, not EXTRF), measured by running
/// arduino:avr 1.8.7's image in this core; SLEEP2 counted the same 26 by
/// hand from the image's instructions (Atmel AVR Instruction Set Manual
/// cycle counts), a second, independent reference.
const IMAGE_APP_START_CYCLES: u64 = 26;

/// The image, or the visible skip: the test returns after printing it.
fn image_or_skip(sketch: Vec<u16>, test: &str) -> Option<Vec<u16>> {
    match with_test_bootloader(sketch) {
        Ok(p) => Some(p),
        Err(e) => {
            eprintln!("SKIPPED (no bootloader image) {test}: missing file {e}");
            None
        }
    }
}

/// The Uno (word 0x3F00) and the Nano (word 0x3C00: 768 erased words, one
/// cycle each, run first) with the image in flash: power-on starts the
/// sketch at cycle 0 (the board is made without a `boot_reset`; the host's
/// power-on is tested in test/core/bootloader-power-on.test.ts); the watchdog reset starts at the
/// reset vector and the image's own code runs, which clears MCUSR and stops
/// the watchdog, so the sketch sees no WDRF (no D13) and its own `sts
/// WDTCSR` starts the next count. The bare chip's next reset comes 16 ms
/// after the first one's release instead (WDE forced on by WDRF, 15.9.2).
#[test]
fn a_watchdog_reset_runs_the_registered_image_which_clears_mcusr_and_stops_the_watchdog() {
    for (kind, slide) in [(crate::kinds::ARDUINO_UNO, 0u64), (crate::kinds::ARDUINO_NANO, NANO_SLIDE)] {
        let Some(prog) = image_or_skip(program(), "a_watchdog_reset_runs_the_registered_image") else { return };
        let mut b = AvrBoard::new(prog);
        b.cpu.pw.boot_start = reset_vector_of(kind, &b.cpu.prog);
        assert_eq!(u64::from(b.cpu.pw.boot_start), 0x3f00 - slide, "kind {kind}");
        let boot = slide + IMAGE_APP_START_CYCLES;
        run(&mut b, 2 * (PERIOD + AVR_START_UP_CYCLES) + 2_000);
        let edges = b.take_edges();
        let d12 = rises(&edges, D12);
        assert_eq!(d12[0], TO_D12_CLEAR, "kind {kind}: the sketch runs from cycle 0");
        let reset1 = d12[0] + 3 + PERIOD;
        assert_eq!(inputs(&edges, D12)[0], reset1, "kind {kind}");
        assert_eq!(d12[1], reset1 + AVR_START_UP_CYCLES + boot + TO_D12_CLEAR, "kind {kind}: {edges:?}");
        assert!(rises(&edges, D13).is_empty(), "kind {kind}: the sketch read WDRF: {edges:?}");
        assert_eq!(inputs(&edges, D12)[1], d12[1] + 3 + PERIOD, "kind {kind}: the sketch's own sts starts the count");
    }
}

/// No image registered: the reset vector is word 0 (BOOTRST unprogrammed,
/// Table 31-6), so the watchdog reset starts the sketch directly after the
/// start-up, MCUSR keeps WDRF (the sketch's D13), and WDE stays forced on:
/// the next reset 16 ms after the release (15.9.2). The same for the bare
/// chip and for the Uno and Nano records without an image.
#[test]
fn without_an_image_the_watchdog_reset_starts_the_sketch_directly_and_reset_loops_at_16_ms() {
    for kind in [0, crate::kinds::ARDUINO_UNO, crate::kinds::ARDUINO_NANO] {
        let mut b = AvrBoard::new(program());
        b.cpu.pw.boot_start = reset_vector_of(kind, &b.cpu.prog);
        assert_eq!(b.cpu.pw.boot_start, 0, "kind {kind}");
        run(&mut b, 2 * (PERIOD + AVR_START_UP_CYCLES) + 2_000);
        let edges = b.take_edges();
        let d12 = rises(&edges, D12);
        assert_eq!(d12[0], TO_D12_CLEAR, "kind {kind}");
        let reset1 = d12[0] + 3 + PERIOD;
        assert_eq!(rises(&edges, D13)[0], reset1 + AVR_START_UP_CYCLES + 6, "kind {kind}");
        assert_eq!(inputs(&edges, D12)[1], reset1 + AVR_START_UP_CYCLES + PERIOD, "kind {kind}");
    }
}

/// RESETAREF2 (blocker 71): released from an external reset (MCUSR.EXTRF,
/// 15.9.1 p.79) with the image in flash, the chip runs the image's
/// external-reset path from the reset vector (cycle 0 here; the Nano's 768
/// erased words first). In outline, the image (optiboot 4.4, described in
/// our words): with EXTRF set it starts Timer1 at clk/1024, sets up the
/// UART and a 1 s watchdog and makes D13 an output; then six times it
/// presets Timer1 976 ticks short of overflow, waits for the overflow flag,
/// toggles D13 and kicks the watchdog; then it waits for a serial byte
/// without kicking, so the watchdog (128K cycles of its 128 kHz oscillator)
/// resets the chip 1 s after the sixth kick, and that reset (WDRF) takes the
/// short path into the sketch. Every number below was measured by running
/// the image in this core and agrees with a hand count of its instructions
/// (Atmel AVR Instruction Set Manual cycles, the datasheet's Timer1 and
/// watchdog): D13 an output at 35; Timer1's first tick at 6, so the preset's
/// overflow falls on 6 + 976 x 1024 = 999,430 and the polling loop's toggle
/// lands at 999,435; each later toggle 976 x 1024 = 999,424 on; the kick 2
/// cycles after a toggle. The sketch (`sbi DDRB,4; sbi PORTB,4; rjmp .`)
/// raises D12 2 cycles after its start.
#[test]
fn an_external_reset_runs_the_registered_image_s_external_reset_path() {
    for (kind, slide) in [(crate::kinds::ARDUINO_UNO, 0u64), (crate::kinds::ARDUINO_NANO, NANO_SLIDE)] {
        let Some(prog) = image_or_skip(vec![0x9a24, 0x9a2c, 0xcfff], "an_external_reset_runs_the_registered_image") else { return };
        let mut b = AvrBoard::new(prog);
        b.cpu.pw.boot_start = reset_vector_of(kind, &b.cpu.prog);
        b.cpu.data[MCUSR] = EXTRF;
        b.cpu.boot_reset();
        while b.advance(3 * 16_000_000, true) != Stop::Deadline {}
        let edges = b.take_edges();
        let d13: Vec<(u64, PinState)> = edges.iter().filter(|e| e.pin == D13).map(|e| (e.cycle, e.state)).collect();
        let mut want = vec![(slide + 35, PinState::Low)];
        for k in 0..6u64 {
            want.push((slide + 999_435 + k * 976 * 1024, if k % 2 == 0 { PinState::High } else { PinState::Low }));
        }
        let wdt_reset = want[6].0 + 2 + 128 * 1024 * WDT_CK_CYCLES;
        want.push((wdt_reset, PinState::Input));
        assert_eq!(d13, want, "kind {kind}");
        assert_eq!(rises(&edges, D12), vec![wdt_reset + AVR_START_UP_CYCLES + slide + IMAGE_APP_START_CYCLES + 2], "kind {kind}");
    }
}

/// RESETAREF2: released from an external reset with no image, the sketch
/// starts at word 0 directly (no bootloader time), MCUSR.EXTRF set for it.
#[test]
fn without_an_image_an_external_reset_starts_the_sketch_at_word_0() {
    for kind in [crate::kinds::ARDUINO_UNO, crate::kinds::ARDUINO_NANO] {
        // in r16,MCUSR; sbi DDRB,4; sbrc r16,1 (EXTRF clear skips); sbi PORTB,4; rjmp .
        let mut b = AvrBoard::new(vec![0xb704, 0x9a24, 0xfd01, 0x9a2c, 0xcfff]);
        b.cpu.pw.boot_start = reset_vector_of(kind, &b.cpu.prog);
        b.cpu.data[MCUSR] = EXTRF;
        b.cpu.boot_reset();
        run(&mut b, 1_000);
        // in 1, sbi DDRB 2, sbrc (no skip) 1: sbi PORTB,4 starts at 4.
        assert_eq!(rises(&b.take_edges(), D12), vec![4], "kind {kind}");
    }
}
