//! SLEEP2: the Uno's and the Nano's reset path through optiboot (boot.rs),
//! cycle for cycle per arduino:avr 1.8.7's optiboot_atmega328.lst, against
//! the bare ATmega328P's (sleep_tests.rs, Atmel-42735B 15.9.1-15.9.2).
//!
//! The program (sleep_tests.rs WDT_RESET, behind the same 57-word vector
//! table): `rjmp main` (2); main: ldi r16,0x38; out DDRB,r16; in r16,MCUSR;
//! sbrc r16,3; sbi PORTB,5 (D13: only with WDRF set); sbi PORTB,4 (D12);
//! ldi r16,0x08; sts WDTCSR,r16 (system reset mode, 16 ms); rjmp .

use super::board::{AvrBoard, Edge, Stop};
use super::boot::{boot_start_of, OPTIBOOT_APP_START_CYCLES};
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

/// The Uno (word 0x3F00) and the Nano (word 0x3C00: 768 erased words, one
/// cycle each, run first): a watchdog reset runs optiboot's 26 cycles
/// (`main` to `appStart`'s ijmp), which leave MCUSR 0 and the watchdog off,
/// so the sketch sees no WDRF (no D13) and its own `sts WDTCSR` starts the
/// next count. The bare chip's next reset comes 16 ms after the first
/// one's release instead (WDE forced on by WDRF).
#[test]
fn a_watchdog_reset_runs_optiboot_which_clears_mcusr_and_stops_the_watchdog() {
    for (kind, slide) in [(crate::kinds::ARDUINO_UNO, 0u64), (crate::kinds::ARDUINO_NANO, 768)] {
        let mut b = AvrBoard::new(program());
        b.cpu.pw.boot_start = boot_start_of(kind);
        b.cpu.run_bootloader();
        let boot = slide + OPTIBOOT_APP_START_CYCLES;
        run(&mut b, 2 * (PERIOD + AVR_START_UP_CYCLES) + 2_000);
        let edges = b.take_edges();
        let d12 = rises(&edges, D12);
        assert_eq!(d12[0], boot + TO_D12_CLEAR, "kind {kind}: optiboot run from cycle 0");
        let reset1 = d12[0] + 3 + PERIOD;
        assert_eq!(inputs(&edges, D12)[0], reset1, "kind {kind}");
        assert_eq!(d12[1], reset1 + AVR_START_UP_CYCLES + boot + TO_D12_CLEAR, "kind {kind}: {edges:?}");
        assert!(rises(&edges, D13).is_empty(), "kind {kind}: the sketch read WDRF: {edges:?}");
        assert_eq!(inputs(&edges, D12)[1], d12[1] + 3 + PERIOD, "kind {kind}: the sketch's own sts starts the count");
        // What optiboot leaves: r24 0 (WATCHDOG_OFF), r25 0x18 (WDCE|WDE),
        // Z 0, and the return word of main's unreturned rcall (0x3F05).
        let top = b.cpu.data.len() - 1;
        assert_eq!((b.cpu.data[24], b.cpu.data[25], b.cpu.data[30], b.cpu.data[31]), (0, 0x18, 0, 0), "kind {kind}");
        assert_eq!((b.cpu.sp() as usize, b.cpu.data[top], b.cpu.data[top - 1]), (top - 2, 0x05, 0x3F), "kind {kind}");
    }
}

/// The bare chip (no boot section): no bootloader, MCUSR keeps WDRF.
#[test]
fn a_bare_chip_runs_no_bootloader_and_reset_loops_at_16_ms() {
    let mut b = AvrBoard::new(program());
    b.cpu.run_bootloader();
    run(&mut b, 2 * (PERIOD + AVR_START_UP_CYCLES) + 2_000);
    let edges = b.take_edges();
    let d12 = rises(&edges, D12);
    assert_eq!(d12[0], TO_D12_CLEAR);
    let reset1 = d12[0] + 3 + PERIOD;
    assert_eq!(rises(&edges, D13)[0], reset1 + AVR_START_UP_CYCLES + 6);
    assert_eq!(inputs(&edges, D12)[1], reset1 + AVR_START_UP_CYCLES + PERIOD);
}
