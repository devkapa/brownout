//! PICO2C-F (blocker 74): the watchdog resets what WDSEL selects and the
//! program restarts (PICOWDG's interim stop is gone).
//!
//! References (none is classic, which has no watchdog reset): RP2040
//! Datasheet (build of 17 December 2026) 4.7.1 p.520 (the watchdog is reset
//! by rst_n_run only and feeds the PSM and RESETS WDSEL), 4.7.3 p.520 (the
//! counter is decremented twice per tick, RP2040-E1, so LOAD 2000 is 1000 us
//! at the 1 us tick), 4.7.4 p.521 (scratch survives), Table 567 p.523 (CTRL
//! bit 31 TRIGGER, bit 30 ENABLE), Table 569 p.523 (REASON bit 0 TIMER, bit 1
//! FORCE), 2.13.2 Figure 27 p.165 and 2.13.4 p.166 (each PSM block selected
//! and every one after it in the sequence resets), Table 200 p.168 (PSM
//! WDSEL bits), Table 204 p.172 (RESETS WDSEL), 2.8.1.1 p.131 and
//! pico-bootrom-rp2040 `bootrom_rt0.S` (watchdog boot: scratch4 0xb007c0d3,
//! scratch5 = scratch7 ^ -0xb007c0d3, MSP scratch6, PC scratch7, scratch4
//! zeroed).
//!
//! Everything here compiles on the base commit, for the fail-first run.

use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const STACK: u32 = 0x2000_8000;
/// The program's boot count, in SRAM (kept by every reset here).
const COUNT: u32 = 0x2000_3000;
const PSM_WDSEL: u32 = 0x4001_0008;
const RESETS_WDSEL: u32 = 0x4000_c004;
const WATCHDOG_CTRL: u32 = 0x4005_8000;
const TIMER_INTE: u32 = 0x4005_4038;
/// Everything but ROSC and XOSC, as pico-sdk's `_watchdog_enable` sets it.
const ALL: u32 = 0x1_fffc;
const PSM_RESETS: u32 = 1 << 3;
const PSM_SIO: u32 = 1 << 14;
const PSM_PROC1: u32 = 1 << 16;
const RESETS_TIMER: u32 = 1 << 21;
const TRIGGER: u32 = 1 << 31;
const ENABLE: u32 = 1 << 30;
const MAGIC: u32 = 0xb007_c0d3;
const ENTRY: u32 = CODE | 1;

/// Hand-assembled Thumb, run from `CODE` (position independent): counts
/// its boot in `COUNT`, writes PSM WDSEL, RESETS WDSEL, the watchdog-boot
/// scratch4-7 (back to `ENTRY` with SP `STACK`) and LOAD, then CTRL = `ctrl`
/// while the boot count is below `boots` and 0 from then on, and counts in
/// r7 for ever.
fn image(psm: u32, resets: u32, load: u32, ctrl: u32, boots: u8) -> Vec<u32> {
    image_at(ENTRY, psm, resets, load, ctrl, boots)
}

/// `image` for a program linked at `entry & !1`.
fn image_at(entry: u32, psm: u32, resets: u32, load: u32, ctrl: u32, boots: u8) -> Vec<u32> {
    let pool = [COUNT, PSM_WDSEL, WATCHDOG_CTRL, psm, RESETS_WDSEL, resets, MAGIC, entry ^ MAGIC.wrapping_neg(), STACK, entry, load, ctrl];
    // (half, literal index for LDR Rt, [PC, #imm]).
    let code: [(u16, Option<usize>); 28] = [
        (0x4e00, Some(0)),  // LDR r6, =COUNT
        (0x6830, None),     // LDR r0, [r6]
        (0x3001, None),     // ADDS r0, #1
        (0x6030, None),     // STR r0, [r6]
        (0x4c00, Some(1)),  // LDR r4, =PSM_WDSEL
        (0x4d00, Some(2)),  // LDR r5, =WATCHDOG_CTRL
        (0x4900, Some(3)),  // LDR r1, =psm
        (0x6021, None),     // STR r1, [r4]
        (0x4c00, Some(4)),  // LDR r4, =RESETS_WDSEL
        (0x4900, Some(5)),  // LDR r1, =resets
        (0x6021, None),     // STR r1, [r4]
        (0x4900, Some(6)),  // LDR r1, =MAGIC
        (0x61e9, None),     // STR r1, [r5, #0x1c] (SCRATCH4)
        (0x4900, Some(7)),  // LDR r1, =ENTRY ^ -MAGIC
        (0x6229, None),     // STR r1, [r5, #0x20] (SCRATCH5)
        (0x4900, Some(8)),  // LDR r1, =STACK
        (0x6269, None),     // STR r1, [r5, #0x24] (SCRATCH6)
        (0x4900, Some(9)),  // LDR r1, =ENTRY
        (0x62a9, None),     // STR r1, [r5, #0x28] (SCRATCH7)
        (0x4900, Some(10)), // LDR r1, =load
        (0x6069, None),     // STR r1, [r5, #4] (LOAD)
        (0x4900, Some(11)), // LDR r1, =ctrl
        (0x2800 | boots as u16, None), // CMP r0, #boots
        (0xdb00, None),     // BLT +0 (over the MOVS)
        (0x2100, None),     // MOVS r1, #0
        (0x6029, None),     // STR r1, [r5] (CTRL)
        (0x3701, None),     // spin: ADDS r7, #1
        (0xe7fd, None),     // B spin
    ];
    let pool_at = CODE + 2 * code.len() as u32;
    let halves: Vec<u16> = code
        .iter()
        .enumerate()
        .map(|(i, &(h, lit))| match lit {
            Some(k) => {
                let pc = (CODE + 2 * i as u32 + 4) & !3;
                h | ((pool_at + 4 * k as u32 - pc) / 4) as u16
            }
            None => h,
        })
        .collect();
    let mut words: Vec<u32> = halves.chunks(2).map(|c| u32::from(c[0]) | (u32::from(c[1]) << 16)).collect();
    words.extend(pool);
    words
}

/// A bare machine with the image loaded at `CODE`.
fn machine(words: &[u32]) -> Rp2040 {
    let mut m = Rp2040::new();
    let o = (CODE - RAM) as usize;
    for (i, w) in words.iter().enumerate() {
        m.sram[o + 4 * i..o + 4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    m.cpu.vtor = RAM;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    m
}

/// Runs until a stop or `nanos`.
fn run_to(m: &mut Rp2040, nanos: f64) {
    while m.stop.is_none() && m.clock.nanos < nanos {
        m.step();
    }
}

fn boots(m: &mut Rp2040) -> u32 {
    m.read_u32(COUNT)
}

fn stop(m: &Rp2040) -> String {
    format!("{:?}", m.stop)
}

#[test]
fn a_ctrl_trigger_restarts_the_program_keeping_sram_and_scratch() {
    let mut m = machine(&image(ALL, 0, 0, TRIGGER, 3));
    m.periph.watchdog.scratch[0] = 0x1234_5678;
    run_to(&mut m, 1e5);
    assert_eq!(stop(&m), "None");
    // Boots 1 and 2 trigger; the count in SRAM survives each restart.
    assert_eq!(boots(&mut m), 3);
    assert!(m.cpu.r[7] > 100, "boot 3 spins: r7 = {}", m.cpu.r[7]);
    let wd = &m.periph.watchdog;
    assert_eq!(wd.scratch[0], 0x1234_5678, "scratch kept (4.7.4)");
    assert_eq!(wd.reason, 0b10, "REASON FORCE (Table 569)");
    // The watchdog boot zeroed scratch4; boot 3 wrote it again.
    assert_eq!(wd.scratch[4], MAGIC);
    assert_eq!(m.cpu.sp_main() & !7, STACK & !7);
}

#[test]
fn the_timer_reaching_zero_restarts_the_program_at_that_instant() {
    // LOAD 2000 is 1000 us (4.7.3). Boot 1 enables; boot 2 disables, so
    // the count stays 2.
    let mut m = machine(&image(ALL, 0, 2000, ENABLE, 2));
    // The CTRL store (halfword 25) writes at its instruction's start.
    const STR_CTRL: u32 = CODE + 50;
    while m.cpu.r[15] != STR_CTRL {
        m.step();
    }
    let enabled = m.clock.nanos;
    m.step();
    // The restart puts the PC back at CODE at the reset's instant, where
    // the step that fired it ends.
    while m.cpu.r[15] != CODE && m.clock.nanos < 2e6 {
        m.step();
    }
    assert_eq!(boots(&mut m), 1);
    assert_eq!(m.clock.nanos, enabled + 1e6, "the reset 1000 us after ENABLE");
    run_to(&mut m, 5e6);
    assert_eq!(stop(&m), "None");
    assert_eq!(boots(&mut m), 2);
    assert_eq!(m.periph.watchdog.reason, 0b01, "REASON TIMER (Table 569)");
}

#[test]
fn a_watchdog_short_of_zero_resets_nothing() {
    // LOAD 0xffffff is ~8.4 s at two decrements per 1 us tick.
    let mut m = machine(&image(ALL, 0, 0xff_ffff, ENABLE, 2));
    run_to(&mut m, 3e6);
    assert_eq!(stop(&m), "None");
    assert_eq!(boots(&mut m), 1);
}

#[test]
fn with_nothing_selected_in_wdsel_nothing_is_reset() {
    for (load, ctrl) in [(0, TRIGGER), (2000, ENABLE)] {
        let mut m = machine(&image(0, 0, load, ctrl, 9));
        run_to(&mut m, 3e6);
        assert_eq!(stop(&m), "None");
        assert_eq!(boots(&mut m), 1);
        assert!(m.cpu.r[7] > 0);
    }
}

#[test]
fn resets_wdsel_alone_resets_only_those_peripherals_and_the_core_runs_on() {
    let mut m = machine(&image(0, RESETS_TIMER, 0, TRIGGER, 9));
    m.write_u32(TIMER_INTE, 0xf);
    run_to(&mut m, 1e5);
    assert_eq!(stop(&m), "None");
    assert_eq!(boots(&mut m), 1, "the core was not restarted");
    assert!(m.cpu.r[7] > 100);
    assert_eq!(m.read_u32(TIMER_INTE), 0, "TIMER reset (Table 204)");
}

#[test]
fn psm_wdsel_resets_the_selected_block_and_every_one_after_it() {
    // SIO is after RESETS in the sequence: the cores restart, the TIMER
    // (a RESETS peripheral) keeps its INTE.
    let mut m = machine(&image(PSM_SIO, 0, 0, TRIGGER, 2));
    m.write_u32(TIMER_INTE, 0xf);
    run_to(&mut m, 1e5);
    assert_eq!(boots(&mut m), 2, "SIO cascades to the processors");
    assert_eq!(m.read_u32(TIMER_INTE), 0xf);
    // RESETS cascades to everything after it, and resetting RESETS resets
    // every peripheral it holds (2.14.1 p.169).
    let mut m = machine(&image(PSM_RESETS, 0, 0, TRIGGER, 2));
    m.write_u32(TIMER_INTE, 0xf);
    run_to(&mut m, 1e5);
    assert_eq!(boots(&mut m), 2);
    assert_eq!(m.read_u32(TIMER_INTE), 0);
    // PROC1 alone: core 0 runs on (a bare machine has no core 1).
    let mut m = machine(&image(PSM_PROC1, 0, 0, TRIGGER, 9));
    run_to(&mut m, 1e5);
    assert_eq!(boots(&mut m), 1);
    assert!(m.cpu.r[7] > 100);
}

#[test]
fn without_the_scratch_vector_core0_restarts_at_the_flash_and_boot2_is_in_sram5() {
    let mut words = image(ALL, 0, 0, TRIGGER, 2);
    // MAGIC -> 0: no watchdog boot vector.
    let k = words.iter().position(|&w| w == MAGIC).unwrap();
    words[k] = 0;
    let mut m = machine(&words);
    let boot2: Vec<u8> = (0..=255u8).collect();
    m.flash_mut(0, 256)[..256].copy_from_slice(&boot2);
    // Run until the trigger's restart, not past (the flash holds no code).
    while m.stop.is_none() && m.cpu.r[15] != 0x1000_0000 && m.clock.nanos < 1e5 {
        m.step();
    }
    assert_eq!(m.cpu.r[15], 0x1000_0000);
    let o = (0x2004_1f00 - RAM) as usize;
    assert_eq!(&m.sram[o..o + 256], &boot2[..], "boot2 copied into SRAM5 (2.8.1 p.131)");
    assert_eq!(m.flash[0..256], boot2[..], "the restart does not refill flash");
}

#[test]
fn core1_reboots_its_rom_on_a_watchdog_reset() {
    use super::board::{PicoBoard, Stop as BoardStop};
    const SIO_FIFO_ST: u32 = 0xd000_0050;
    const SIO_FIFO_RD: u32 = 0xd000_0058;
    let mut m = machine(&image(ALL, 0, 2000, ENABLE, 2));
    m.load_bootrom(&super::r7_tests::bootrom());
    m.cpu.vtor = RAM;
    m.cpu.r[15] = CODE;
    m.cpu.set_sp(STACK);
    let mut b = PicoBoard::from_machine(m);
    let mut run = |b: &mut PicoBoard, end: f64| loop {
        match b.advance(end, false) {
            BoardStop::Deadline => return "Deadline".to_string(),
            BoardStop::Halt(h) => return format!("{h:?}"),
            _ => {}
        }
    };
    assert_eq!(run(&mut b, 0.5e6), "Deadline");
    assert_eq!(b.m.read_u32(SIO_FIFO_RD), 0, "the power-on handshake");
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 0);
    // The reset at ~1 ms: core 1 runs its ROM again and pushes its 0.
    assert_eq!(run(&mut b, 1.5e6), "Deadline");
    assert_eq!(boots(&mut b.m), 2);
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 1, "core 1's ROM handshake after the reset");
    assert_eq!(b.m.read_u32(SIO_FIFO_RD), 0);
}

/// Through the engine: a watchdog reset no longer fails the run (PICOWDG's
/// `pico-watchdog-reset` is gone); the program restarts and runs on.
#[cfg(feature = "avr")]
#[test]
fn the_engine_runs_on_through_a_watchdog_reset() {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let dev = |kind: u32, ci: usize, pins: &[usize], params: Vec<f64>| Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] };
    for (load, ctrl, before) in [(0, TRIGGER, 0.0), (2000, ENABLE, 0.9e-3)] {
        // The record's image is the flash from the XIP base.
        let words = image_at(0x1000_0001, ALL, 0, load, ctrl, 3);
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
        e.advance(2e-3).expect("the program restarts and runs on");
        e.advance(4e-3).expect("and keeps running");
    }
}

/// MicroPython's `machine.reset()` (pico-sdk `watchdog_reboot`: every PSM
/// block but the oscillators, no scratch vector) reboots the firmware from
/// flash. The script runs in the raw REPL; after the reboot the firmware is
/// back at its friendly REPL, which runs a line on its carriage return (the
/// raw REPL would wait for Ctrl-D), so `print(6*7)` answers 42.
#[test]
fn micropython_machine_reset_reboots_the_firmware() {
    use super::board::{PicoBoard, Stop as BoardStop};
    let rom = super::r7_tests::bootrom();
    let uf2 = std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let mut b = PicoBoard::new(&rom, &uf2);
    b.set_script(b"import machine\nmachine.reset()\n", 100_000.0);
    let mut serial = Vec::new();
    let mut sent = false;
    while b.nanos() < 4e9 {
        if !sent && b.m.periph.watchdog.triggers > 0 && b.nanos() > 3e9 {
            b.m.cdc_send(b"print(6*7)\r");
            sent = true;
        }
        let end = b.nanos() + 1e6;
        if let BoardStop::Halt(h) = b.run(end) {
            panic!("{h:?} at {} ns", b.nanos());
        }
        serial.extend(b.take_serial(f64::INFINITY).into_iter().map(|(_, c)| c));
    }
    let s = String::from_utf8_lossy(&serial).into_owned();
    assert_eq!(b.m.periph.watchdog.reason, 0b10, "REASON FORCE");
    assert!(sent, "the reset never came: {s:?}");
    let after = &s[s.find(">OK").expect("the script reached the raw REPL")..];
    assert!(after.contains("42"), "{after:?}");
}

/// PICO2C-J (R-D): one writable register per block the watchdog can reset,
/// (block, address, value written, power-on value, RESETS bit (Table 202
/// p.171) or `None` for a PSM block). Power-on values from the register
/// tables of the RP2040 datasheet (build of 17 December 2026): ADC DIV 0
/// (Table 593 p.542); BUSCTRL PERFSEL0 0x1f (Table 9 p.20); DMA
/// CH0_READ_ADDR 0 (Table 122 p.111); I2C IC_SAR 0x055 (Table 476 p.453)
/// and IC_CON 0x65 (Table 474 p.451: SLAVE_DISABLE 1, RESTART_EN 1, SPEED
/// 2, MASTER_MODE 1); IO_BANK0 GPIO0_CTRL FUNCSEL 0x1f (Table 286 p.240);
/// IO_QSPI GPIO_QSPI_SCLK_CTRL FUNCSEL 0x1f (Table 329 p.279); PADS_BANK0
/// GPIO0 and PADS_QSPI GPIO_QSPI_SCLK 0x56 (Tables 346 p.292 and 351 p.294:
/// IE 1, DRIVE 1, PDE 1, SCHMITT 1); PIO SM0_CLKDIV 0x00010000 (Table 390
/// p.361) and SM0_PINCTRL 0x14000000 (Table 395 p.363: SET_COUNT 5); PWM
/// CH0_TOP 0xffff (Table 542 p.508); RTC SETUP_0 0 (Table 575 p.529); SPI
/// SSPCPSR 0 (Table 522 p.493); SYSCFG PROC0_NMI_MASK 0 (Table 362 p.299);
/// TIMER INTE 0 (Table 563 p.519); UART UARTIBRD 0 (Table 451 p.417);
/// USBCTRL ADDR_ENDP 0 (Table 419 p.389); XOSC COUNT 0 (Table 264 p.216:
/// STARTUP and CTRL reset "undef", so not used); CLOCKS CLK_GPOUT0_DIV
/// 0x100 (Table 210 p.191: INT 1); SSI BAUDR 0 (Table 609 p.575); SIO
/// GPIO_OUT 0 (Table 21 p.47).
const MARKS: [(&str, u32, u32, u32, Option<u32>); 26] = [
    ("ADC", 0x4004_c010, 0x100, 0, Some(0)),
    ("BUSCTRL", 0x4003_000c, 0x3, 0x1f, Some(1)),
    ("DMA", 0x5000_0000, 0x2000_0100, 0, Some(2)),
    ("I2C0", 0x4004_4008, 0x22, 0x55, Some(3)),
    ("I2C1", 0x4004_8008, 0x22, 0x55, Some(4)),
    ("IO_BANK0", 0x4001_4004, 5, 0x1f, Some(5)),
    ("IO_QSPI", IO_QSPI_SCLK_CTRL, 5, 0x1f, Some(6)),
    ("PADS_BANK0", 0x4001_c004, 0x10, 0x56, Some(8)),
    ("PADS_QSPI", 0x4002_0004, 0x10, 0x56, Some(9)),
    ("PIO0", 0x5020_00c8, 0x0002_0000, 0x0001_0000, Some(10)),
    ("PIO1", 0x5030_00c8, 0x0002_0000, 0x0001_0000, Some(11)),
    ("PWM", 0x4005_0010, 0x1234, 0xffff, Some(14)),
    ("RTC", 0x4005_c004, 0x007e_5101, 0, Some(15)),
    ("SPI0", 0x4003_c010, 2, 0, Some(16)),
    ("SPI1", 0x4004_0010, 2, 0, Some(17)),
    ("SYSCFG", 0x4000_4000, 1, 0, Some(18)),
    ("TIMER", TIMER_INTE, 0xf, 0, Some(21)),
    ("UART0", 0x4003_4024, 0x1234, 0, Some(22)),
    ("UART1", 0x4003_8024, 0x1234, 0, Some(23)),
    ("USBCTRL", 0x5011_0000, 5, 0, Some(24)),
    ("XOSC", 0x4002_401c, 0x80, 0, None),
    ("CLOCKS", 0x4000_8004, 0x200, 0x100, None),
    ("XIP", 0x1800_0014, 4, 0, None),
    ("SIO", 0xd000_0010, 1, 0, None),
    // Two more blocks' second register, so a RESETS arm that resets its
    // neighbour's block (bit 3 vs 4, 10 vs 11, ...) is caught both ways.
    ("I2C1 IC_CON", 0x4004_8000, 0x63, 0x65, Some(4)),
    ("PIO1 SM0_PINCTRL", 0x5030_00dc, 0, 0x1400_0000, Some(11)),
];

const IO_QSPI_SCLK_CTRL: u32 = 0x4001_8004;

/// A mark's register. IO_QSPI is not on the model's bus (an unimplemented
/// block, as in rp2040js), so GPIO_QSPI_SCLK_CTRL is the model's own field.
fn mark_get(m: &mut Rp2040, at: u32) -> u32 {
    if at == IO_QSPI_SCLK_CTRL { m.sio.qspi[0].ctrl } else { m.read_u32(at) }
}

fn mark_set(m: &mut Rp2040, at: u32, v: u32) {
    if at == IO_QSPI_SCLK_CTRL { m.sio.qspi[0].ctrl = v } else { m.write_u32(at, v) }
}

/// `image` (CTRL TRIGGER while the boot count is below `boots`) with every
/// mark written; panics if a mark does not read back as written.
fn marked(psm: u32, resets: u32, boots: u8) -> Rp2040 {
    let mut m = machine(&image(psm, resets, 0, TRIGGER, boots));
    for (name, at, v, _, _) in MARKS {
        mark_set(&mut m, at, v);
        assert_eq!(mark_get(&mut m, at), v, "{name} reads back");
    }
    m
}

/// The marks that are not as `reset` says (power-on for the named blocks,
/// as written for the rest), one line each.
fn wrong_marks(m: &mut Rp2040, case: &str, reset: impl Fn(&str, Option<u32>) -> bool) -> Vec<String> {
    let mut out = Vec::new();
    for (name, at, v, po, bit) in MARKS {
        let want = if reset(name, bit) { po } else { v };
        let got = mark_get(m, at);
        if got != want {
            out.push(format!("{case}: {name} {got:#x}, want {want:#x} ({})", if want == po { "reset" } else { "kept" }));
        }
    }
    out
}

#[test]
fn each_resets_wdsel_bit_resets_its_own_block_alone() {
    // RESETS WDSEL (Table 204 p.172) selects one peripheral per bit, the
    // bits of RESETS itself (Table 202 p.171); the PSM is not involved, so
    // the core runs on and the PSM blocks keep.
    let mut wrong = Vec::new();
    let mut bits: Vec<u32> = MARKS.iter().filter_map(|m| m.4).collect();
    bits.sort_unstable();
    bits.dedup();
    for b in bits {
        let mut m = marked(0, 1 << b, 9);
        run_to(&mut m, 1e5);
        assert_eq!(stop(&m), "None");
        assert_eq!(boots(&mut m), 1, "RESETS bit {b}: the core was not restarted");
        wrong.extend(wrong_marks(&mut m, &format!("RESETS bit {b}"), |_, bit| bit == Some(b)));
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn psm_wdsel_xosc_clocks_xip_and_proc0_reset_their_block_and_those_after_it() {
    // The power-on sequence (Figure 27 p.165, 2.13.2): ROSC, XOSC, CLOCKS,
    // RESETS, the SRAMs and XIP, BUSFABRIC, SIO, PROC0, PROC1. Each WDSEL
    // bit resets its block and every one after it (2.13.4 p.166); RESETS
    // resets every peripheral it holds (2.14.1 p.169). Every case here
    // reaches PROC0, so the program boots again.
    let cases: [(&str, u32, &[&str]); 4] = [
        ("XOSC", 1 << 1, &["XOSC", "CLOCKS", "RESETS", "XIP", "SIO"]),
        ("CLOCKS", 1 << 2, &["CLOCKS", "RESETS", "XIP", "SIO"]),
        ("XIP", 1 << 12, &["XIP", "SIO"]),
        ("PROC0", 1 << 15, &[]),
    ];
    let mut wrong = Vec::new();
    for (case, psm, blocks) in cases {
        let mut m = marked(psm, 0, 2);
        run_to(&mut m, 1e5);
        assert_eq!(stop(&m), "None");
        assert_eq!(boots(&mut m), 2, "PSM {case}: the processors restart");
        wrong.extend(wrong_marks(&mut m, &format!("PSM {case}"), |name, bit| if bit.is_some() { blocks.contains(&"RESETS") } else { blocks.contains(&name) }));
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
