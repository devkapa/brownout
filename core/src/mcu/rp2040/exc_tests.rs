//! PICOEXC (blocker 70): Cortex-M0+ exception entry cycles.
//!
//! Reference: "The worst case interrupt latency, for the highest priority
//! active interrupt in a zero wait-state system not using jitter
//! suppression, is 15 cycles." ARM Cortex-M0+ Technical Reference Manual,
//! DDI 0484C (ID011713), 3.6.1 "Exception handling", p.3-10; the same
//! sentence in the RP2040 Datasheet (release 14, build 23a2d62c06e7),
//! 2.4.3.6.1, p.75. RP2040 SRAM is zero-wait (2.6.2 p.123, 2.1 p.15), and
//! the model charges every access zero wait states, so the figure applies
//! as written: 15 cycles from the pend to the handler's first instruction.
//!
//! Each case pends at an instruction boundary (NOPs of 1 cycle, 8 ns at
//! 125 MHz), so nothing of an instruction in progress adds to the latency.
//! The handler's first instruction toggles GPIO2 through SIO GPIO_OUT_XOR;
//! its step's start time is when that instruction runs.

use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const HANDLER: u32 = 0x2000_0400;
const STACK: u32 = 0x2000_8000;
const TIMER: u32 = 0x4005_4000;
const IO_BANK0: u32 = 0x4001_4000;
const PADS_BANK0: u32 = 0x4001_c000;
const SIO_GPIO_OUT_XOR: u32 = 0xd000_001c;
const NOP: u16 = 0xbf00;
const WFI: u16 = 0xbf30;
const STR_R1_R0: u16 = 0x6001; // STR r1, [r0, #0]
const BX_LR: u16 = 0x4770;
const NVIC_ISER: u32 = 0x100;

/// The sourced figure (TRM 3.6.1 p.3-10; RP2040 DS 2.4.3.6.1 p.75).
const ENTRY: f64 = 15.0;

/// `code` at CODE, then NOPs; every vector to an ISR whose first
/// instruction toggles GPIO2 via SIO (r0, r1 set up by Thread code and
/// stacked/unchanged across the entry), then BX LR.
fn machine(code: &[u16]) -> Rp2040 {
    let mut m = Rp2040::new();
    for i in 0..1024usize {
        let h = code.get(i).copied().unwrap_or(NOP);
        let o = (CODE - RAM) as usize + 2 * i;
        m.sram[o..o + 2].copy_from_slice(&h.to_le_bytes());
    }
    m.cpu.vtor = RAM;
    for n in 1..48u32 {
        let o = (4 * n) as usize;
        m.sram[o..o + 4].copy_from_slice(&(HANDLER | 1).to_le_bytes());
    }
    let h = (HANDLER - RAM) as usize;
    m.sram[h..h + 2].copy_from_slice(&STR_R1_R0.to_le_bytes());
    m.sram[h + 2..h + 4].copy_from_slice(&BX_LR.to_le_bytes());
    m.cpu.r[0] = SIO_GPIO_OUT_XOR;
    m.cpu.r[1] = 1 << 2;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    m
}

/// Steps until GPIO2 toggles; returns the clock at the start of the step
/// that ran the toggling store (the handler's first instruction).
fn first_toggle_nanos(m: &mut Rp2040) -> f64 {
    let g0 = m.sio.gpio_value;
    for _ in 0..10_000 {
        let t = m.clock.nanos;
        m.step();
        if m.sio.gpio_value != g0 {
            assert_eq!(m.cpu.ipsr != 0, true, "the toggle ran in Handler mode");
            return t;
        }
    }
    panic!("the ISR never ran");
}

fn latency_cycles(pend_nanos: f64, first_nanos: f64) -> f64 {
    (first_nanos - pend_nanos) / CYCLE_NANOS
}

#[test]
fn gpio_edge_irq_reaches_the_isr_s_first_instruction_15_cycles_after_the_pend() {
    let mut m = machine(&[]);
    m.write_u32(PADS_BANK0 + 4 + 4 * 3, 0x40); // GPIO3 pad: input enable
    m.write_u32(IO_BANK0 + 0x100, 0b1000 << 12); // PROC0_INTE0: GPIO3 EDGE_HIGH
    m.ppb_write(NVIC_ISER, 1 << 13); // IO_IRQ_BANK0
    for _ in 0..10 {
        m.step();
    }
    let pend = m.clock.nanos; // an instruction boundary
    m.set_input_value(3, true);
    assert_ne!(m.cpu.pending_interrupts & (1 << 13), 0, "IO_IRQ_BANK0 pended");
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(pend, first), ENTRY, "pend at {pend} ns, first ISR instruction at {first} ns");
}

#[test]
fn timer_alarm_irq_reaches_the_isr_s_first_instruction_15_cycles_after_the_pend() {
    let mut m = machine(&[]);
    m.write_u32(TIMER + 0x38, 1); // INTE: ALARM0
    m.ppb_write(NVIC_ISER, 1 << 0); // TIMER_IRQ_0
    m.write_u32(TIMER + 0x10, 2); // ALARM0 = 2 us
    // The alarm fires as the counter reaches 2 us (4.6.3 p.511): 2000 ns,
    // the end of the 250th NOP, an instruction boundary.
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(2000.0, first), ENTRY, "first ISR instruction at {first} ns");
}

#[test]
fn wfi_wake_reaches_the_isr_s_first_instruction_15_cycles_after_the_pend() {
    // The entry is the same path from WFI (2.4.2.8.3 p.70-71: the wake-up
    // exception is taken): the TRM's latency, nothing for the wake itself
    // (no source gives a wake-up adder for the M0+).
    let mut m = machine(&[WFI]);
    m.write_u32(TIMER + 0x38, 1);
    m.ppb_write(NVIC_ISER, 1 << 0);
    m.write_u32(TIMER + 0x10, 2);
    m.step(); // WFI
    assert!(m.cpu.waiting, "asleep until the alarm");
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(2000.0, first), ENTRY, "first ISR instruction at {first} ns");
}
