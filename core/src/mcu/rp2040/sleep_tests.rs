//! SLEEP4 (blocker 56): WFI/WFE at the SDK sleep level.
//!
//! References (RP2040 Datasheet, release 14, build 23a2d62c06e7):
//! - 4.6.1 p.510 and 4.6.3 p.511: the timer counts once per microsecond and an
//!   alarm fires when the counter's low 32 bits equal ALARMn;
//! - 2.4.2.8.2 p.70 (WFE wake-up events, the Event Register, SEV, WFE);
//! - 2.4.2.8.3 p.70-71 (WFI wake-up events, PRIMASK);
//! - 2.4.5.1.2 p.77 and Table 109 p.90 (SCR: SEVONPEND, SLEEPONEXIT).

use super::board::PicoBoard;
use super::*;

/// What a MicroPython run records about the core's sleeps.
#[derive(Debug, Default)]
pub(super) struct SleepLog {
    /// (clock nanos at the wake, the fired alarm's target in microseconds).
    pub wakes: Vec<(f64, u32)>,
    /// Steps that executed an instruction / steps spent waiting.
    pub executed: u64,
    pub waited: u64,
    /// Nanos spent waiting.
    pub asleep_nanos: f64,
}

/// MicroPython on a board with `script` fed through the REPL as classic
/// does, then the machine stepped directly to `until_nanos` with every
/// wake from a timer alarm recorded from `from_nanos` on.
pub(super) fn micropython_sleeps(script: &str, from_nanos: f64, until_nanos: f64) -> (PicoBoard, SleepLog) {
    let rom = super::r7_tests::bootrom();
    let uf2 = std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let mut b = PicoBoard::new(&rom, &uf2);
    b.set_script(script.as_bytes(), 100_000.0);
    while b.repl_state().map_or(true, |(_, p)| p < 2) {
        let end = b.nanos() + 1e6;
        let st = b.run(end);
        if let super::board::Stop::Halt(h) = st { panic!("halted {h:?} at {}", b.nanos()); }
        assert!(b.nanos() < 2e9, "the REPL never took the script");
    }
    b.m.input_trap = false;
    b.m.adc_trap = false;
    let mut log = SleepLog::default();
    while b.m.clock.nanos < until_nanos {
        let was = b.m.cpu.waiting;
        let armed: Vec<u32> = b.m.periph.timer.alarms.iter().filter(|a| a.armed).map(|a| a.target_micros).collect();
        let before = b.m.clock.nanos;
        b.m.step();
        if b.m.stop == Some(Stop::Idle) {
            // Asleep with nothing scheduled: the board idles to its deadline.
            b.m.stop = None;
            let dn = until_nanos - b.m.clock.nanos;
            b.m.clock_tick(dn);
            if before >= from_nanos { log.waited += 1; log.asleep_nanos += dn; }
            continue;
        }
        if b.m.stop == Some(Stop::Core1Wake) {
            // PICO2C: an SEV woke core 1 in its boot ROM wait; it runs (with
            // core 0, as the board would) until it sleeps again.
            b.m.stop = None;
            b.m.dual_enter();
            while b.m.core_runnable(1) && b.m.step_dual() {}
            b.m.switch_to(0);
            continue;
        }
        if let Some(s) = b.m.stop {
            panic!("stopped {s:?} at {} ns", b.m.clock.nanos);
        }
        if before < from_nanos {
            continue;
        }
        if was {
            log.waited += 1;
            log.asleep_nanos += b.m.clock.nanos - before;
            if !b.m.cpu.waiting {
                let fired: Vec<u32> =
                    armed.iter().copied().filter(|t| !b.m.periph.timer.alarms.iter().any(|a| a.armed && a.target_micros == *t)).collect();
                if let Some(&t) = fired.first() {
                    log.wakes.push((b.m.clock.nanos, t));
                }
            }
        } else {
            log.executed += 1;
        }
    }
    (b, log)
}

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const HANDLER: u32 = 0x2000_0400;
const STACK: u32 = 0x2000_8000;
const TIMER: u32 = 0x4005_4000;
const CPSID_I: u16 = 0xb672;
const WFI: u16 = 0xbf30;
const WFE: u16 = 0xbf20;
const NOP: u16 = 0xbf00;
const SCR_OFFSET: u32 = 0xd10;

/// `code` at CODE in SRAM, every vector to a BX LR handler, the PC at CODE.
fn machine(code: &[u16]) -> Rp2040 {
    let mut m = Rp2040::new();
    for (i, h) in code.iter().enumerate() {
        let o = (CODE - RAM) as usize + 2 * i;
        m.sram[o..o + 2].copy_from_slice(&h.to_le_bytes());
    }
    m.cpu.vtor = RAM;
    for n in 1..48u32 {
        let o = (4 * n) as usize;
        m.sram[o..o + 4].copy_from_slice(&(HANDLER | 1).to_le_bytes());
    }
    let h = (HANDLER - RAM) as usize;
    m.sram[h..h + 2].copy_from_slice(&0x4770u16.to_le_bytes()); // BX LR
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    m
}

#[test]
fn micropython_sleep_ms_wakes_on_the_alarm_s_microsecond_tick() {
    // The board's firmware (MicroPython 1.28, pico-sdk): time.sleep_ms sets a
    // timer alarm and waits in WFE. Each wake by an alarm falls on the tick
    // the counter reaches ALARMn (4.6.1/4.6.3), a whole microsecond: exact to
    // the cycle (125 cycles a microsecond). The reference fired the alarm
    // `trunc(target - now)` us after the write, early by the write's fraction.
    let script = "import time\nfrom machine import Pin\np=Pin(25,Pin.OUT)\nfor i in range(3):\n    p.value(1)\n    time.sleep_ms(20)\n    p.value(0)\n    time.sleep_ms(20)\n";
    let (b, log) = micropython_sleeps(script, 0.0, 400e6);
    assert!(String::from_utf8_lossy(b.serial_out()).contains(">OK"), "the script ran");
    eprintln!(
        "SPEED executed {} waited {} steps, asleep {:.3} ms = {} cycles; wakes {:?}",
        log.executed,
        log.waited,
        log.asleep_nanos / 1e6,
        log.asleep_nanos / CYCLE_NANOS,
        log.wakes
    );
    assert!(log.wakes.len() >= 6, "each sleep_ms woke on its alarm: {:?}", log.wakes);
    for &(at, target) in &log.wakes {
        assert_eq!(at, target as f64 * 1000.0, "woke {} ns off the alarm's tick", at - target as f64 * 1000.0);
    }
    // The speed figure: each 20 ms sleep is ONE waiting step that skips its
    // cycles, not 2.5 million single-cycle steps.
    assert!(log.waited <= 8 && log.asleep_nanos / CYCLE_NANOS > 10_000_000.0, "{log:?}");
}

#[test]
fn an_alarm_written_mid_microsecond_fires_on_the_counter_s_tick() {
    let mut m = Rp2040::new();
    m.clock_tick(100_500.0); // 100.5 us: the counter reads 100
    assert_eq!(m.read_u32(TIMER + 0x28), 100);
    m.write_u32(TIMER + 0x10, 103);
    m.write_u32(TIMER + 0x14, 101);
    let at: Vec<f64> = m.clock.alarms.iter().map(|&(_, t)| t).collect();
    assert_eq!(at, vec![101_000.0, 103_000.0], "the reference: 100 500 + 0 and + 2000");
    m.clock_tick(499.0);
    assert_eq!(m.read_u32(TIMER + 0x34), 0, "ALARM1 (101) not yet at 100.999 us");
    m.clock_tick(1.0);
    assert_eq!(m.read_u32(TIMER + 0x34), 0b10, "ALARM1 fires as the counter reaches 101");
}

#[test]
fn wfi_with_primask_set_wakes_without_taking_the_interrupt() {
    // 2.4.2.8.3: with PRIMASK.PM 1 an interrupt that would preempt ends the
    // WFI, and the core runs on from the instruction after it.
    let mut m = machine(&[CPSID_I, WFI, NOP]);
    m.ppb_write(0x100, 1 << 5); // NVIC_ISER
    m.execute_instruction();
    m.execute_instruction();
    assert!(m.cpu.waiting);
    m.set_interrupt(5, true);
    assert!(!m.cpu.waiting, "the WFI ended");
    assert_eq!(m.cpu.ipsr, 0, "the interrupt is not taken");
    assert_eq!(m.cpu.r[15], CODE + 4);
}

#[test]
fn wfe_with_primask_set_sleeps_through_an_interrupt() {
    // 2.4.2.8.2: WFE wakes on an exception that preempts; with PM 1 none
    // does, and without SEVONPEND a pending interrupt is no wake-up event.
    let mut m = machine(&[CPSID_I, WFE, NOP]);
    m.ppb_write(0x100, 1 << 5);
    m.execute_instruction();
    m.execute_instruction();
    m.set_interrupt(5, true);
    assert!(m.cpu.waiting);
    assert_eq!(m.cpu.ipsr, 0);
}

#[test]
fn sevonpend_wakes_wfe_on_a_disabled_interrupt_and_registers_the_event() {
    // Table 109 SEVONPEND: any interrupt becoming pending, disabled ones
    // included, wakes WFE; if no WFE waits, the event is registered and the
    // next WFE returns at once.
    let mut m = machine(&[WFE, NOP, WFE, NOP]);
    m.ppb_write(SCR_OFFSET, 1 << 4);
    assert_eq!(m.ppb_read(SCR_OFFSET), 1 << 4);
    m.execute_instruction();
    assert!(m.cpu.waiting);
    m.set_interrupt(7, true); // not enabled in the NVIC
    assert!(!m.cpu.waiting, "the pending disabled IRQ woke the WFE");
    assert_eq!(m.cpu.ipsr, 0);
    m.execute_instruction(); // NOP
    m.set_interrupt(8, true);
    m.execute_instruction(); // WFE: the registered event
    assert!(!m.cpu.waiting, "the event registered while running ends the next WFE at once");
}

#[test]
fn sleeponexit_sleeps_on_the_return_to_thread_mode() {
    // 2.4.5.1.2 / Table 109 SLEEPONEXIT: a return from the handler to
    // Thread mode enters sleep instead of running Thread code.
    // IRQ 26 is software-only (above IRQ.RTC): it clears on entry, where a
    // hardware line held high would pend again and rightly keep the core up.
    let mut m = machine(&[NOP, NOP, NOP]);
    m.ppb_write(SCR_OFFSET, 1 << 1);
    m.ppb_write(0x100, 1 << 26);
    m.set_interrupt(26, true);
    assert_eq!(m.execute_instruction(), super::core::ENTRY_CYCLES, "PICOEXC: takes IRQ 26, the entry's step");
    m.execute_instruction(); // runs BX LR
    assert_eq!(m.cpu.ipsr, 0, "back in Thread mode");
    assert!(m.cpu.waiting, "asleep on exit");
    assert_eq!(m.cpu.r[15], CODE);
}

#[test]
fn systick_wakes_wfi() {
    // 2.4.2.8.3: the SysTick exception, an asynchronous exception that
    // preempts Thread mode, ends the WFI and is taken.
    let mut m = machine(&[WFI, NOP]);
    m.ppb_write(0x014, 99); // SYST_RVR
    m.ppb_write(0x010, 0b111); // SYST_CSR: enable, interrupt, processor clock
    m.step(); // WFI
    m.step(); // asleep to the reload
    assert!(!m.cpu.waiting);
    assert_eq!(m.cpu.ipsr, 15);
}

#[test]
fn wfi_with_an_interrupt_already_pending_does_not_sleep() {
    // 2.4.2.8.3: the wake-up event is the pending exception, not its arrival.
    // `__disable_irq(); if (!flag) __wfi(); __enable_irq();` relies on it: an
    // interrupt that pends between the check and the WFI must not be missed.
    let mut m = machine(&[CPSID_I, NOP, WFI, NOP]);
    m.ppb_write(0x100, 1 << 5); // NVIC_ISER
    m.execute_instruction(); // CPSID i
    m.set_interrupt(5, true); // pends while running
    m.execute_instruction(); // NOP
    m.execute_instruction(); // WFI
    assert!(!m.cpu.waiting, "the pending IRQ ends the WFI at once");
    assert_eq!(m.cpu.ipsr, 0, "with PM set it is not taken");
    assert_eq!(m.cpu.r[15], CODE + 6);
}

#[test]
fn sleeponexit_tail_chains_into_a_pending_interrupt_instead_of_sleeping() {
    // 2.4.5.1.2: sleep-on-exit is a WFI on the return to Thread mode, so an
    // exception that pended during the handler is taken, not slept through.
    let mut m = machine(&[NOP, NOP, NOP]);
    m.ppb_write(SCR_OFFSET, 1 << 1);
    m.ppb_write(0x100, (1 << 26) | (1 << 27));
    m.set_interrupt(26, true); // software-only IRQs: they clear on entry
    m.set_interrupt(27, true);
    assert_eq!(m.execute_instruction(), super::core::ENTRY_CYCLES, "PICOEXC: takes IRQ 26, the entry's step");
    m.execute_instruction(); // runs BX LR: IRQ 27 still pending
    assert!(!m.cpu.waiting, "IRQ 27 pending: no sleep");
    // Takes IRQ 27 by tail-chaining: no sourced figure, 0 cycles (PICOEXC),
    // so the entry and the handler's BX LR are one step.
    assert_eq!(m.execute_instruction(), 2); // BX LR (2 cycles, TRM Table 3-1)
    assert!(m.cpu.waiting, "nothing pending now: asleep on exit");
    assert_eq!(m.cpu.ipsr, 0);
}
