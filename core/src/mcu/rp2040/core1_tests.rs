
//! PICO2C (blocker 69, ruling 61, review R-A): core 1 runs. It boots the
//! real boot ROM to its WFE wait, and a program that launches it runs on
//! both cores, interleaved by instruction (`dualcore.rs`, `mcu::dual`).
//!
//! References (none is classic, which has no core 1):
//! - RP2040 Datasheet (build 17/12/2026): 2.8.2 p.132-133 (core 1 boots
//!   into the ROM's wait; the launch sequence `0, 0, 1, VTOR, SP, entry`,
//!   each word echoed), 2.3.1.4 p.30-31 and Table 37 p.52 (FIFO_ST VLD, RDY,
//!   WOF, ROE; the FIFO IRQ of each core on IRQ 15/16), 2.3.2 p.64 (each
//!   core's NVIC has the same IRQs), 2.3.3 p.65 (SEV sets the other core's
//!   event), 2.3.1 p.27 (SIO accesses are single-cycle), Table 199 p.167
//!   (PSM FRCE_OFF.PROC1);
//! - pico-bootrom-rp2040 `bootrom/bootrom_rt0.S`: `_start` sends core 1 to
//!   `wait_for_vector`, which drains its FIFO, pushes 0, SEVs and WFEs;
//! - closed forms from instruction cycles (the port's cycle table, which
//!   the lock-step checks against rp2040js).
//!
//! The images are `core1_tests.s` (assembly and build commands there).
//! Everything here compiles on the base commit, for the fail-first run.

use super::board::{PicoBoard, Stop as BoardStop};
use super::*;

const RAM: u32 = 0x2000_0000;
const CODE: u32 = 0x2000_1000;
const STACK: u32 = 0x2000_8000;
const RESULT: u32 = 0x2000_3000;
const SIO_FIFO_ST: u32 = 0xd000_0050;
const SIO_FIFO_WR: u32 = 0xd000_0054;
const SIO_FIFO_RD: u32 = 0xd000_0058;
const PSM_FRCE_OFF: u32 = 0x4001_0004;
/// `core1_tests.s` entry points.
const A_START: u32 = 0x2000_1000;
const B_START: u32 = 0x2000_104c;
const SPIN: u32 = 0x2000_104a;
/// SIO single-cycle STR (2.3.1 p.27; `cycles_io` 0) + 1, and a taken B, 2
/// cycles: a toggle loop's period, 8 ns per cycle.
const TOGGLE_PERIOD_NS: f64 = 3.0 * 8.0;

/// `core1_tests.s` assembled (build commands there), from 0x20001000.
const IMAGE: &[u32] = &[
    0x4f424c41, 0x21054842, 0x60816001, 0x60786820, 0x08496d21, 0x6da0d3fc, 0xa52f6038, 0xf825f000,
    0x62634b3c, 0x65662601, 0x6d21bf40, 0xd2010849, 0xe7fabf20, 0x1c726da1, 0xd1054291, 0x360161e3,
    0xd1f02e05, 0xbe0161e3, 0xe7febe02, 0x48304c2e, 0x60012105, 0x6d216081, 0xd3fc0849, 0xf000a524,
    0x4b2cf804, 0x61e36263, 0x462be7fd, 0x2606461d, 0x28006828, 0x6d21d105, 0xd3010849, 0xe7fa6da1,
    0x6d21bf40, 0xd3fc0889, 0xbf406560, 0x08496d21, 0xbf20d201, 0x6da1e7fa, 0xd1e74281, 0x3e013504,
    0x4770d1e6, 0x4f194c18, 0x60b86820, 0x62634b1a, 0x481a6520, 0x6001491a, 0xbf30b662, 0x4c12e7fd,
    0x30016da0, 0xbf406560, 0x61e32304, 0x4c0e4770, 0x62634b11, 0xe7fd61e3, 0x00000000, 0x00000000,
    0x00000001, 0x20001400, 0x20041000, 0x200010a5, 0x00000000, 0x00000000, 0x00000001, 0x20001400,
    0x20041000, 0x200010cf, 0xd0000000, 0x20003000, 0x40014014, 0x00000008, 0x00000004, 0xe000e100,
    0x00010000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x20041000, 0x200010a5, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x200010bf,
];

/// `core1_tests.s` linked at the XIP base 0x10000000 (flash), for the
/// engine.
const IMAGE_XIP: &[u32] = &[
    0x4f424c41, 0x21054842, 0x60816001, 0x60786820, 0x08496d21, 0x6da0d3fc, 0xa52f6038, 0xf825f000,
    0x62634b3c, 0x65662601, 0x6d21bf40, 0xd2010849, 0xe7fabf20, 0x1c726da1, 0xd1054291, 0x360161e3,
    0xd1f02e05, 0xbe0161e3, 0xe7febe02, 0x48304c2e, 0x60012105, 0x6d216081, 0xd3fc0849, 0xf000a524,
    0x4b2cf804, 0x61e36263, 0x462be7fd, 0x2606461d, 0x28006828, 0x6d21d105, 0xd3010849, 0xe7fa6da1,
    0x6d21bf40, 0xd3fc0889, 0xbf406560, 0x08496d21, 0xbf20d201, 0x6da1e7fa, 0xd1e74281, 0x3e013504,
    0x4770d1e6, 0x4f194c18, 0x60b86820, 0x62634b1a, 0x481a6520, 0x6001491a, 0xbf30b662, 0x4c12e7fd,
    0x30016da0, 0xbf406560, 0x61e32304, 0x4c0e4770, 0x62634b11, 0xe7fd61e3, 0x00000000, 0x00000000,
    0x00000001, 0x10000400, 0x20041000, 0x100000a5, 0x00000000, 0x00000000, 0x00000001, 0x10000400,
    0x20041000, 0x100000cf, 0xd0000000, 0x20003000, 0x40014014, 0x00000008, 0x00000004, 0xe000e100,
    0x00010000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x20041000, 0x100000a5, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
    0x100000bf,
];

/// A board with the boot ROM and `IMAGE` in SRAM, core 0 at `start`.
fn board(start: u32) -> PicoBoard {
    let mut m = Rp2040::new();
    m.load_bootrom(&super::r7_tests::bootrom());
    let mut o = (CODE - RAM) as usize;
    for w in IMAGE {
        m.sram[o..o + 4].copy_from_slice(&w.to_le_bytes());
        o += 4;
    }
    m.cpu.vtor = RAM;
    m.cpu.r[15] = start;
    m.cpu.set_sp(STACK);
    PicoBoard::from_machine(m)
}

/// Runs to `end` ns or a halt; the stop's `Debug` text.
fn run_to(b: &mut PicoBoard, end: f64) -> String {
    loop {
        match b.advance(end, false) {
            BoardStop::Deadline => return "Deadline".into(),
            BoardStop::Halt(h) => return format!("{h:?}"),
            _ => {}
        }
    }
}

fn edges(b: &mut PicoBoard, pin: u32) -> Vec<f64> {
    b.take_edges().into_iter().filter(|e| e.pin == pin).map(|e| e.nanos).collect()
}

#[test]
fn program_a_launches_core1_and_its_irq_handler_answers_each_word() {
    let mut b = board(A_START);
    let stop = run_to(&mut b, 1e6);
    assert_eq!(stop, "Break { code: 1 }", "core 0 got every echo and every N + 1");
    // The 0 core 1's ROM pushed at boot, then CPUID read on each core.
    assert_eq!([b.m.read_u32(RESULT), b.m.read_u32(RESULT + 4), b.m.read_u32(RESULT + 8)], [0, 0, 1]);
    let all = b.take_edges();
    let gp2: Vec<f64> = all.iter().filter(|e| e.pin == 2 && e.nanos > 0.0).map(|e| e.nanos).collect();
    let gp3: Vec<f64> = all.iter().filter(|e| e.pin == 3 && e.nanos > 0.0).map(|e| e.nanos).collect();
    // The first two edges of each are its FUNCSEL and OE_SET, then the
    // toggles (GP3's last after the exchange).
    assert_eq!((gp2.len(), gp3.len()), (6, 7), "{:?}", all.iter().map(|e| (e.pin, e.state, e.nanos)).collect::<Vec<_>>());
    // Each reply: core 1's handler toggles GP2 before core 0 sees the word,
    // the same number of cycles before every time (deterministic).
    for i in 2..6 {
        assert!(gp2[i] < gp3[i], "{gp2:?} {gp3:?}");
        assert_eq!(gp3[i] - gp2[i], gp3[2] - gp2[2], "{gp2:?} {gp3:?}");
    }
}

#[test]
fn both_cores_toggle_at_their_single_core_rate() {
    let mut b = board(B_START);
    assert_eq!(run_to(&mut b, 200_000.0), "Deadline");
    b.take_edges();
    run_to(&mut b, 201_000.0);
    let all = b.take_edges();
    for pin in [2u32, 3] {
        let t: Vec<f64> = all.iter().filter(|e| e.pin == pin).map(|e| e.nanos).collect();
        assert!(t.len() > 30, "GP{pin} toggles: {}", t.len());
        for w in t.windows(2) {
            assert_eq!(w[1] - w[0], TOGGLE_PERIOD_NS, "GP{pin}");
        }
    }
}

#[test]
fn the_fifo_to_a_sleeping_core1_fills_after_eight_words() {
    // Core 1 asleep in the ROM's WFE does not drain its FIFO: eight words
    // fill it (RDY clears), a ninth sets WOF (Table 37 p.52).
    let mut b = board(SPIN);
    run_to(&mut b, 50_000.0);
    let m = &mut b.m;
    assert_eq!(m.read_u32(SIO_FIFO_ST) & 0b11, 0b11, "the ROM's 0 is waiting, RDY");
    assert!(m.cpu.pending_interrupts & (1 << 15) != 0, "SIO_IRQ_PROC0 pending");
    assert_eq!(m.read_u32(SIO_FIFO_RD), 0);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b10);
    for i in 0..8 {
        m.write_u32(SIO_FIFO_WR, 100 + i);
    }
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0, "full: RDY clear");
    m.write_u32(SIO_FIFO_WR, 999);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b100, "WOF");
    m.read_u32(SIO_FIFO_RD);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0b1100, "ROE too");
    m.write_u32(SIO_FIFO_ST, 0);
    assert_eq!(m.read_u32(SIO_FIFO_ST), 0);
}

#[test]
fn core1_released_from_reset_boots_the_rom_again() {
    let mut b = board(SPIN);
    run_to(&mut b, 50_000.0);
    assert_eq!(b.m.read_u32(SIO_FIFO_RD), 0, "the power-on handshake");
    b.m.write_u32(PSM_FRCE_OFF, 1 << 16);
    b.m.write_u32(PSM_FRCE_OFF, 0);
    // The ROM has not run yet at the release's instant.
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 0, "no word before the ROM runs");
    run_to(&mut b, 100_000.0);
    assert_eq!(b.m.read_u32(SIO_FIFO_ST) & 1, 1);
    assert_eq!(b.m.read_u32(SIO_FIFO_RD), 0, "the ROM's handshake 0 again");
}

#[test]
fn rewind_across_the_launch_replays_both_cores_bit_identically() {
    let mut b = board(A_START);
    let snap = b.snapshot();
    let first = run_to(&mut b, 1e6);
    let (e1, t1, r1) = (b.take_edges().iter().map(|e| (e.pin, e.state, e.nanos.to_bits())).collect::<Vec<_>>(), b.nanos().to_bits(), b.m.cpu.r);
    assert_eq!(first, "Break { code: 1 }");
    b.restore(&snap);
    b.take_edges();
    let second = run_to(&mut b, 1e6);
    let (e2, t2, r2) = (b.take_edges().iter().map(|e| (e.pin, e.state, e.nanos.to_bits())).collect::<Vec<_>>(), b.nanos().to_bits(), b.m.cpu.r);
    assert_eq!((first, t1, r1), (second, t2, r2));
    assert_eq!(e1, e2);
    // A snapshot taken while both cores run (program B) replays too.
    let mut b = board(B_START);
    run_to(&mut b, 150_000.0);
    let snap = b.snapshot();
    b.take_edges();
    run_to(&mut b, 151_000.0);
    let e1 = edges(&mut b, 2);
    b.restore(&snap);
    b.take_edges();
    run_to(&mut b, 151_000.0);
    assert_eq!(e1, edges(&mut b, 2));
}

#[test]
fn micropython_start_new_thread_runs_the_thread_on_core1() {
    let rom = super::r7_tests::bootrom();
    let uf2 = std::fs::read(super::r7_tests::repo_file("test/fixtures/firmware/pico-micropython.uf2")).unwrap();
    let mut b = PicoBoard::new(&rom, &uf2);
    let script = "import _thread, time\ndef f():\n    print('thread', 7 * 6)\n_thread.start_new_thread(f, ())\ntime.sleep_ms(20)\nprint('main')\n";
    b.set_script(script.as_bytes(), 100_000.0);
    let mut serial = Vec::new();
    let mut halt = None;
    while b.nanos() < 3e9 {
        let end = b.nanos() + 1e6;
        if let BoardStop::Halt(h) = b.run(end) {
            halt = Some(format!("{h:?} at {} ns", b.nanos()));
            break;
        }
        serial.extend(b.take_serial(f64::INFINITY).into_iter().map(|(_, c)| c));
        let s = String::from_utf8_lossy(&serial);
        if s.contains("thread 42") && s.contains("main") {
            break;
        }
    }
    serial.extend(b.take_serial(f64::INFINITY).into_iter().map(|(_, c)| c));
    let s = String::from_utf8_lossy(&serial).into_owned();
    assert!(halt.is_none(), "{halt:?}: {s}");
    assert!(s.contains("thread 42") && s.contains("main"), "{s}");
}

/// The launch through the engine: program A from flash runs on both cores
/// to its BKPT, and the advance goes on (CORE1R failed it with
/// `pico-core1-launch`; that report is gone).
#[cfg(feature = "avr")]
#[test]
fn the_engine_runs_a_program_that_launches_core1() {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};
    let pin = |node: usize| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
    let dev = |kind: u32, ci: usize, pins: &[usize], params: Vec<f64>| Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob: vec![] };
    let words: Vec<u32> = IMAGE_XIP.to_vec();
    let mut board = dev(kinds::RASPBERRY_PI_PICO, 0, &[1, 0], vec![3.3, 1.0, 0.0, 1e-4]);
    board.pins.extend((0..kinds::PICO_LOGIC_PINS).map(|i| pin(2 + i)));
    board.blob = vec![0.0; 1 + kinds::PICO_LOGIC_PINS];
    // The boot ROM, which core 1 runs (`[slotBase, pinFlags x L, n, bootrom
    // x n, m, flash x m]`).
    let rom = super::r7_tests::bootrom();
    board.blob.push(rom.len() as f64);
    board.blob.extend(rom.iter().map(|&w| f64::from(w)));
    board.blob.push(words.len() as f64);
    board.blob.extend(words.iter().map(|&w| f64::from(w)));
    let mut devices = vec![board, dev(kinds::VOLTAGE_SOURCE, 1, &[1, 0], vec![3.3])];
    for i in 0..kinds::PICO_LOGIC_PINS {
        devices.push(dev(kinds::RESISTOR, 2 + i, &[2 + i, 0], vec![1e6]));
    }
    let program = Program { carry: Vec::new(), node_count: 30, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices };
    let mut e = Engine::load(&program).unwrap();
    e.advance(1e-3).expect("the run goes on with core 1");
    e.advance(2e-3).expect("and on");
    // GP3 (logic pin 3, node 5) ends high once core 1 answered every word.
    let v = e.voltages()[5];
    assert!((v - 3.3).abs() < 0.1, "GP3 {v} V");
}

