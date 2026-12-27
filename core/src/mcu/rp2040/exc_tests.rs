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
//! The 15 cycles run from the request, so the instruction in progress when
//! it is raised counts towards them; a request that cannot preempt when
//! raised (PRIMASK) is timed from when it can. The first three cases pend at
//! an instruction boundary (NOPs of 1 cycle, 8 ns at 125 MHz), the rest
//! inside a 2-cycle instruction or under PRIMASK.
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
const SYST_CSR: u32 = 0x010;
const SYST_RVR: u32 = 0x014;
const SYST_CVR: u32 = 0x018;
/// LDR r2, [r3, #0]: 2 cycles from SRAM (TRM Table 3-1).
const LDR_R2_R3: u16 = 0x681a;
const CPSID: u16 = 0xb672;
const CPSIE: u16 = 0xb662;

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

/// NOPs, then an LDR from SRAM starting at cycle `at`.
fn ldr_at(at: usize) -> Rp2040 {
    let mut code = vec![NOP; at];
    code.push(LDR_R2_R3);
    let mut m = machine(&code);
    m.cpu.r[3] = RAM + 0x100;
    m
}

#[test]
fn a_request_during_an_ldr_is_15_cycles_from_the_request() {
    // The LDR runs over cycles 249-250; the alarm fires at 2000 ns, cycle 250.
    let mut m = ldr_at(249);
    m.write_u32(TIMER + 0x38, 1);
    m.ppb_write(NVIC_ISER, 1 << 0);
    m.write_u32(TIMER + 0x10, 2);
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(2000.0, first), ENTRY, "first ISR instruction at {first} ns");
}

#[test]
fn a_scheduled_input_due_during_an_ldr_is_15_cycles_from_its_cycle() {
    // The LDR runs over cycles 10-11; GPIO3 rises at cycle 11.
    let mut m = ldr_at(10);
    m.write_u32(PADS_BANK0 + 4 + 4 * 3, 0x40);
    m.write_u32(IO_BANK0 + 0x100, 0b1000 << 12);
    m.ppb_write(NVIC_ISER, 1 << 13);
    m.inputs.push(ScheduledInput { at_cycle: 11.0, pin: 3, level: true });
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(11.0 * CYCLE_NANOS, first), ENTRY, "first ISR instruction at {first} ns");
}

#[test]
fn a_systick_during_an_ldr_is_15_cycles_from_the_request() {
    // A NOP, then LDRs: each starts on an odd cycle and covers the next.
    let mut code = vec![LDR_R2_R3; 200];
    code[0] = NOP;
    let mut m = machine(&code);
    m.cpu.r[3] = RAM + 0x100;
    m.ppb_write(SYST_RVR, 101);
    m.ppb_write(SYST_CVR, 0);
    m.ppb_write(SYST_CSR, 0b111);
    let at = m.clock.alarms.iter().find(|a| a.0 == clock::AlarmId::Systick).expect("SysTick scheduled").1;
    assert_eq!((at / CYCLE_NANOS) % 2.0, 0.0, "the reload at {at} ns is inside an LDR");
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(at, first), ENTRY, "first ISR instruction at {first} ns");
}

#[test]
fn a_request_during_the_wfi_instruction_is_15_cycles_from_the_request() {
    // WFI (2 cycles) over cycles 249-250, the alarm at cycle 250.
    let mut code = vec![NOP; 249];
    code.push(WFI);
    let mut m = machine(&code);
    m.write_u32(TIMER + 0x38, 1);
    m.ppb_write(NVIC_ISER, 1 << 0);
    m.write_u32(TIMER + 0x10, 2);
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(2000.0, first), ENTRY, "first ISR instruction at {first} ns");
}

#[test]
fn a_request_pending_under_primask_is_15_cycles_from_the_cpsie() {
    // CPSID; the alarm fires at cycle 250 while masked; CPSIE at cycle 400
    // (1 cycle) completes at cycle 401.
    let mut code = vec![NOP; 401];
    code[0] = CPSID;
    code[400] = CPSIE;
    let mut m = machine(&code);
    m.write_u32(TIMER + 0x38, 1);
    m.ppb_write(NVIC_ISER, 1 << 0);
    m.write_u32(TIMER + 0x10, 2);
    let first = first_toggle_nanos(&mut m);
    assert_eq!(latency_cycles(401.0 * CYCLE_NANOS, first), ENTRY, "first ISR instruction at {first} ns");
}
