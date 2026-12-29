//! SLEEP1 (release blocker 56): the ATmega328P's sleep modes and watchdog
//! timer on the run-ahead board, each wake held to its closed form from the
//! datasheet (Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016, the same
//! sections as Microchip DS40002061B):
//! - 14.2 p.62: an enabled interrupt wakes the MCU, which is "halted for four
//!   cycles in addition to the start-up time, executes the interrupt routine,
//!   and resumes execution from the instruction following SLEEP";
//!   Table 14-1 p.62: the clock domains each mode keeps and its wake sources.
//! - Table 13-4 p.52: the start-up from Power-down and Power-save the Uno's
//!   low fuse 0xFF selects (CKSEL0 = 1, SUT = 11): 16K CK. Idle and ADC Noise
//!   Reduction keep the main oscillator (Table 14-1), so they have none.
//! - 6.7.1 p.15 (and ruling 38): interrupt entry takes four cycles.
//! - 15.8 p.76-81: the watchdog counts a 128 kHz oscillator (13.7 p.55),
//!   Table 15-2 the cycles per WDP setting; at 16 MHz one oscillator cycle is
//!   exactly 125 CPU cycles. Table 15-1: WDE alone resets, WDIE alone
//!   interrupts. 15.9.1: a watchdog reset sets MCUSR.WDRF.
//!
//! The programs (hand-assembled, sources in devolt ship-logs/sleep1/asm)
//! share one vector table: every vector word jumps to `isr` (word 52), which
//! sets PB5 (D13), reads TCNT0 into r21, clears EIMSK and returns. Each marks
//! a known instant with `sbi PORTB,4` (D12), so the wake's D13 edge has a
//! closed form from it. An edge's cycle is its write's, the instruction's
//! first cycle (gpio.rs `PortEvent`).

use super::board::{AvrBoard, Edge, Stop, STEPS};
use super::gpio::PinState;
use super::host::AVR_START_UP_CYCLES;

/// Table 13-4, CKSEL0 = 1, SUT[1:0] = 11 (low fuse 0xFF): 16K CK.
const START_UP: u64 = 16 * 1024;
/// 14.2: the wake's halt before the interrupt is served.
const WAKE_HALT: u64 = 4;
/// 6.7.1: interrupt response (PC pushed, I cleared, jump).
const ENTRY: u64 = 4;
/// The vector word's RJMP to `isr`.
const RJMP: u64 = 2;
/// 16 MHz / 128 kHz: CPU cycles per watchdog oscillator cycle.
const WDT_CK: u64 = 125;

const D11: u8 = 11;
const D12: u8 = 12;
const D13: u8 = 13;

/// Word 0 jumps to `main` (word 57), words 1-51 to `isr` (word 52); `body`
/// starts at `isr`.
fn program(body: &[u16]) -> Vec<u16> {
    let mut p = vec![0xC000 | 56];
    for i in 1..=51u16 {
        p.push(0xC000 | (51 - i));
    }
    p.extend_from_slice(body);
    p
}

/// To `end` through every stop (an ADC sample stop gives no volts).
fn run(b: &mut AvrBoard, end: u64) {
    while b.advance(end, true) != Stop::Deadline {}
}

fn steps() -> u64 {
    STEPS.with(|s| s.get())
}

fn first(edges: &[Edge], pin: u8, state: PinState) -> u64 {
    edges.iter().find(|e| e.pin == pin && e.state == state).map(|e| e.cycle).unwrap_or_else(|| panic!("no D{pin} {state:?} edge in {edges:?}"))
}

// Shared head: isr (sbi PORTB,5; in r21,TCNT0; clr r17; out EIMSK,r17;
// reti), then main's ldi r16,0x38; out DDRB,r16.
const HEAD: [u16; 7] = [0x9a2d, 0xb556, 0x2711, 0xbb1d, 0x9518, 0xe308, 0xb904];

fn with_head(rest: &[u16]) -> Vec<u16> {
    let mut v = HEAD.to_vec();
    v.extend_from_slice(rest);
    program(&v)
}

/// (a) Power-down, INT0 armed LOW (EICRA 0), Timer0 at clk/1:
/// ldi r16,1; out TCCR0B,r16; ldi r16,1; out EIMSK,r16; ldi r16,0x05;
/// out SMCR,r16; sei; in r20,TCNT0; sleep; sbi PORTB,3; rjmp .
const PD_INT0: [u16; 11] = [0xe001, 0xbd05, 0xe001, 0xbb0d, 0xe005, 0xbf03, 0x9478, 0xb546, 0x9588, 0x9a2b, 0xcfff];

#[test]
fn power_down_stops_timer0_and_an_int0_low_level_wakes_after_the_start_up() {
    let mut b = AvrBoard::new(with_head(&PD_INT0));
    b.set_input(2, true);
    run(&mut b, 1_000);
    // Asleep from here: the board jumps to its deadline, no instruction runs.
    let s0 = steps();
    let t = 200_000;
    run(&mut b, t);
    assert!(steps() - s0 < 4, "asleep in power-down, yet {} instructions ran", steps() - s0);
    assert_eq!(b.cpu.cycles, t, "a sleeping board stands at its deadline");
    b.set_input(2, false);
    run(&mut b, t + 40_000);
    let edges = b.take_edges();
    let wake = first(&edges, D13, PinState::High);
    assert_eq!(wake, t + START_UP + WAKE_HALT + ENTRY + RJMP, "INT0's vector runs 16K CK + 4 + 4 after the level");
    // The instruction after SLEEP runs after the routine returns.
    assert!(first(&edges, D11, PinState::High) > wake);
    // Timer0 (clkIO) counted none of the sleep and start-up: between the two
    // reads (r20 one cycle before SLEEP, r21 four cycles into the vector's
    // routine) it counted 14 clk/1 ticks besides the run between them.
    // From r20's read at s - 1 to r21's at t + 16K + 12, minus the stopped
    // span [s + 1, t + 16K): 16K + 12 + 1 - 16K + 1 + 1 = 14 (mod 256).
    assert_eq!(b.cpu.data[21].wrapping_sub(b.cpu.data[20]), 14, "TCNT0 kept counting through power-down");
}

/// (b) Idle, Timer0 at clk/64 with its overflow interrupt:
/// ldi r16,1; sts TIMSK0,r16; ldi r16,0x01; out SMCR,r16; sei; sbi PORTB,4;
/// ldi r16,3; out TCCR0B,r16; sleep; sbi PORTB,3; rjmp .
const IDLE_T0: [u16; 12] = [0xe001, 0x9300, 0x006e, 0xe001, 0xbf03, 0x9478, 0x9a2c, 0xe003, 0xbd05, 0x9588, 0x9a2b, 0xcfff];

#[test]
fn idle_keeps_timer0_running_and_its_overflow_wakes_with_no_start_up() {
    let mut b = AvrBoard::new(with_head(&IDLE_T0));
    run(&mut b, 2_000);
    let s0 = steps();
    run(&mut b, 12_000);
    assert!(steps() - s0 < 4, "asleep in idle, yet {} instructions ran", steps() - s0);
    run(&mut b, 60_000);
    let edges = b.take_edges();
    let e = first(&edges, D12, PinState::High);
    // OUT TCCR0B at e + 3; its update event fires at the tick after it,
    // e + 4, which starts the count (timer.rs `update_divider`); TCNT0 wraps
    // after 256 x 64 cycles, then the wake: no start-up, 4 + 4 + RJMP.
    let overflow = e + 4 + 256 * 64;
    assert_eq!(first(&edges, D13, PinState::High), overflow + WAKE_HALT + ENTRY + RJMP);
    assert!(first(&edges, D11, PinState::High) > overflow);
}

/// (c) Power-save: Timer2 at clk/64 with its overflow interrupt wakes;
/// Timer0 (clk/1) stops:
/// ldi r16,1; out TCCR0B,r16; ldi r16,1; sts TIMSK2,r16; ldi r16,0x07;
/// out SMCR,r16; sei; sbi PORTB,4; ldi r16,4; sts TCCR2B,r16;
/// in r20,TCNT0; sleep; sbi PORTB,3; rjmp .
const PSAVE_T2: [u16; 16] = [0xe001, 0xbd05, 0xe001, 0x9300, 0x0070, 0xe007, 0xbf03, 0x9478, 0x9a2c, 0xe004, 0x9300, 0x00b1, 0xb546, 0x9588, 0x9a2b, 0xcfff];

#[test]
fn power_save_runs_only_timer2_whose_overflow_wakes_after_the_start_up() {
    let mut b = AvrBoard::new(with_head(&PSAVE_T2));
    run(&mut b, 2_000);
    let s0 = steps();
    run(&mut b, 12_000);
    assert!(steps() - s0 < 4, "asleep in power-save, yet {} instructions ran", steps() - s0);
    // To before Timer2's second overflow (its routine would read r21 again).
    run(&mut b, 40_000);
    let edges = b.take_edges();
    let e = first(&edges, D12, PinState::High);
    // STS TCCR2B at e + 3 (two cycles); its update event fires at the tick
    // after it, e + 5. 14.7 p.64: Timer2 keeps counting in power-save.
    let overflow = e + 5 + 256 * 64;
    assert_eq!(first(&edges, D13, PinState::High), overflow + START_UP + WAKE_HALT + ENTRY + RJMP);
    // Timer0 stopped from SLEEP to the end of the start-up (as in (a)).
    assert_eq!(b.cpu.data[21].wrapping_sub(b.cpu.data[20]), 14, "TCNT0 kept counting through power-save");
}

/// (d) The watchdog in interrupt mode wakes power-down:
/// ldi r16,0x05; out SMCR,r16; sei; wdr; sbi PORTB,4; ldi r16,0x18;
/// sts WDTCSR,r16; ldi r16,0x40|WDP; sts WDTCSR,r16; sleep; sbi PORTB,3;
/// rjmp .  (the timed sequence of 15.8.2 p.77: WDCE|WDE, then within four
/// cycles WDIE and WDP with WDCE and WDE clear).
const WDT_INT: [u16; 14] = [0xe005, 0xbf03, 0x9478, 0x95a8, 0x9a2c, 0xe108, 0x9300, 0x0060, 0xe400, 0x9300, 0x0060, 0x9588, 0x9a2b, 0xcfff];

#[test]
fn the_watchdog_interrupt_wakes_power_down_after_each_prescale_period() {
    for wdp in 0..=9u16 {
        let mut body = WDT_INT;
        // ldi r16,K: 1110 KKKK dddd KKKK; WDP3 is bit 5, WDP2:0 bits 2:0.
        let k = 0x40 | ((wdp & 8) << 2) | (wdp & 7);
        body[8] = 0xE000 | ((k & 0xF0) << 4) | (k & 0x0F);
        let mut b = AvrBoard::new(with_head(&body));
        run(&mut b, 2_000);
        let s0 = steps();
        // Table 15-2: 2K << WDP oscillator cycles.
        let period = (2048u64 << wdp) * WDT_CK;
        run(&mut b, period / 2);
        assert!(steps() - s0 < 4, "WDP {wdp}: asleep, yet {} instructions ran", steps() - s0);
        run(&mut b, period + 60_000);
        let edges = b.take_edges();
        let e = first(&edges, D12, PinState::High);
        // The first STS (WDCE|WDE, at e + 3) turns the watchdog on, which
        // starts the count from zero (sleep.rs: the count stands at zero
        // while the watchdog is stopped; WDR at e - 1 restarts it too); the
        // second, inside the four-cycle window, makes it interrupt-only.
        let timeout = e + 3 + period;
        assert_eq!(first(&edges, D13, PinState::High), timeout + START_UP + WAKE_HALT + ENTRY + RJMP, "WDP {wdp}");
        // Interrupt mode: WDIF cleared by the vector, WDIE kept (15.9.2).
        assert_eq!(b.cpu.data[0x60] & 0xC0, 0x40, "WDP {wdp}: WDTCSR {:#04x}", b.cpu.data[0x60]);
    }
}

/// (d) System reset mode: WDE alone, 16 ms. The program raises D13 only
/// when MCUSR.WDRF is set:
/// in r16,MCUSR; sbrc r16,3; sbi PORTB,5; sbi PORTB,4; ldi r16,0x08;
/// sts WDTCSR,r16; rjmp .
const WDT_RESET: [u16; 8] = [0xb704, 0xfd03, 0x9a2d, 0x9a2c, 0xe008, 0x9300, 0x0060, 0xcfff];

#[test]
fn the_watchdog_in_system_reset_mode_resets_the_board_with_wdrf_set() {
    let mut b = AvrBoard::new(with_head(&WDT_RESET));
    let period = 2048 * WDT_CK;
    run(&mut b, period + AVR_START_UP_CYCLES + 1_000);
    let edges = b.take_edges();
    let e = first(&edges, D12, PinState::High);
    // STS WDTCSR at e + 3 starts the count; the reset comes at its timeout.
    let reset = e + 3 + period;
    let input = edges.iter().find(|x| x.pin == D12 && x.state == PinState::Input).map(|x| x.cycle);
    assert_eq!(input, Some(reset), "the reset makes D12 an input at the timeout: {edges:?}");
    // 13.2.2: from reset, the time-out delay and the start-up time; then
    // the reset vector's rjmp (2), ldi, out, in, sbrc (WDRF set: no skip),
    // sbi PORTB,5.
    assert_eq!(first(&edges, D13, PinState::High), reset + AVR_START_UP_CYCLES + 6);
    assert_ne!(b.cpu.data[0x54] & 0x08, 0, "MCUSR.WDRF");
    // 15.9.2: WDE is forced on while WDRF is set.
    assert_ne!(b.cpu.data[0x60] & 0x08, 0, "WDTCSR.WDE");
}

/// ADC Noise Reduction: entering it starts a conversion (14.5 p.63), whose
/// interrupt wakes with no start-up; Timer0 (clkIO) stops:
/// ldi r16,0x40; sts ADMUX,r16; ldi r16,0x8f; sts ADCSRA,r16; ldi r16,1;
/// out TCCR0B,r16; ldi r16,0x03; out SMCR,r16; sei; in r20,TCNT0;
/// sbi PORTB,4; sleep; sbi PORTB,3; rjmp .
const ADC_NR: [u16; 16] = [0xe400, 0x9300, 0x007c, 0xe80f, 0x9300, 0x007a, 0xe001, 0xbd05, 0xe003, 0xbf03, 0x9478, 0xb546, 0x9a2c, 0x9588, 0x9a2b, 0xcfff];

#[test]
fn adc_noise_reduction_starts_a_conversion_whose_interrupt_wakes() {
    let mut b = AvrBoard::new(with_head(&ADC_NR));
    run(&mut b, 20_000);
    let edges = b.take_edges();
    let e = first(&edges, D12, PinState::High);
    let sleep = e + 2;
    // The conversion starts as SLEEP ends (sleep + 1) and its result lands
    // 25 ADC clocks of clk/128 later (a first conversion: the port's
    // `conversion_cycles`, adc.rs).
    let done = sleep + 1 + 25 * 128;
    assert_eq!(first(&edges, D13, PinState::High), done + WAKE_HALT + ENTRY + RJMP);
    // r20 at sleep - 3, r21 at done + 12, Timer0 stopped over [sleep + 1, done).
    assert_eq!(b.cpu.data[21].wrapping_sub(b.cpu.data[20]), 16, "TCNT0 kept counting through ADC noise reduction");
}
